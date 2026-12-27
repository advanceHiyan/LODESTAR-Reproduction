#include "lodestar/filter.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lodestar::detail {
namespace {
using Six = Eigen::Matrix<double,6,1>;
using Gram = Eigen::Matrix<double,6,6>;

// Express angular derivatives in frame 0. All measurements can now share
// three rotation columns and three translation columns for (13)-(16).
Six geometry(const std::vector<Pose>& poses, int i, const Plane& m) {
    Six h;
    h.head<3>() = poses.front().R.transpose() * ((poses[i].R*m.d).cross(m.normal));
    h.tail<3>() = m.normal;
    return h;
}

Matrix lift(const std::vector<Pose>& poses, int i) {
    Matrix L = Matrix::Zero(6, offset(static_cast<int>(poses.size())));
    for (int j=0; j<=i; ++j) {
        L.block<3,3>(0,offset(j)) = poses.front().R.transpose()*poses[j].R;
        L.block<3,3>(3,offset(j)+3).setIdentity();
    }
    return L;
}

double condition(double lo, double hi) {
    // Ratios of singular values, not ratios of eigenvalues of H^T H.
    return (hi>0 && lo>hi*1e-12) ? std::sqrt(hi/lo) : inf;
}

double block(const Mat& g, Vec& sigma, Mat& V) {
    Eigen::SelfAdjointEigenSolver<Mat> eig(g);
    if (eig.info()!=Eigen::Success) throw std::runtime_error("Invalid geometry");
    const auto& e = eig.eigenvalues();
    sigma = e.reverse().cwiseMax(0.).cwiseSqrt();
    V = eig.eigenvectors().rowwise().reverse();
    return condition(e[0],e[2]);
}

Spectrum spectrum(const Gram& g, Metric metric) {
    Spectrum s;
    const double cp = block(g.bottomRightCorner<3,3>(),s.p,s.Vp);
    const double cr = block(g.topLeftCorner<3,3>(),s.r,s.Vr);
    s.chi = cp;
    if (metric==Metric::WorstBlock) s.chi = std::max(cp,cr);
    if (metric==Metric::Joint) {
        Eigen::SelfAdjointEigenSolver<Matrix> eig(g,Eigen::EigenvaluesOnly);
        if (eig.info()!=Eigen::Success) throw std::runtime_error("Invalid joint geometry");
        s.chi = condition(eig.eigenvalues()[0],eig.eigenvalues()[5]);
    }
    return s;
}

double score(const Six& h, const Spectrum& s, bool weak_only, bool normalize) {
    Vec a = h.head<3>();
    if (normalize && a.squaredNorm()>1e-20) a.normalize();
    // Absolute projections remove normal and SVD sign ambiguities.
    if (weak_only)
        return std::max(std::abs(a.dot(s.Vr.col(2))), std::abs(h.tail<3>().dot(s.Vp.col(2))));
    return std::max((s.Vr.transpose()*a).cwiseAbs().maxCoeff(),
                    (s.Vp.transpose()*h.tail<3>()).cwiseAbs().maxCoeff());
}
} // namespace

std::vector<Pose> coupledPoses(const std::vector<Pose>& prior, const std::vector<Pose>& iter) {
    // (6)-(7). Freeze relative transforms at prediction, apply a local
    // perturbation at each link. These virtual poses are for h(x) only.
    std::vector<Pose> poses = iter;
    for (size_t i=1; i<iter.size(); ++i) {
        poses[i].R = poses[i-1].R * prior[i-1].R.transpose() * iter[i].R;
        poses[i].p = poses[i-1].p - prior[i-1].p + iter[i].p;
    }
    return poses;
}

Eigen::RowVectorXd row(const std::vector<Pose>& poses, int i, const Plane& m) {
    return geometry(poses,i,m).transpose()*lift(poses,i);
}

Selection select(const std::vector<Pose>& poses, const Data& data, int active, const Options& opt) {
    Selection out;
    const int n = static_cast<int>(poses.size());
    const bool exploit = opt.mode==Mode::Full || opt.mode==Mode::Prune;
    out.keep.resize(n);
    out.individual.resize(n);
    Gram sum = Gram::Zero();
    std::vector<Six> rows;
    for (int i=0; i<n; ++i) {
        rows.clear();
        rows.reserve(data[i]->size());
        Gram raw = Gram::Zero();
        for (const auto& m : *data[i]) {
            rows.push_back(geometry(poses,i,m));
            raw.noalias() += rows.back()*rows.back().transpose();
        }
        const Spectrum s = spectrum(raw,opt.metric);
        if (i==0) out.current = s;
        out.individual[i] = s.chi;
        if (exploit && i>active) continue;
        // (15) Prune in each scan's own principal directions.
        for (int j=0; j<static_cast<int>(rows.size()); ++j) {
            const auto& h = rows[j];
            if (exploit && score(h,s,false,opt.normalize_rotation)<=opt.contribution) continue;
            sum.noalias() += h*h.transpose();
            out.keep[i].push_back(j);
        }
    }
    out.pruned = out.final = spectrum(sum,opt.metric);
    if (!exploit || out.pruned.chi<opt.threshold || active+1>=n) return out;

    // (16) Rank once along the two weakest directions of the pruned stack.
    // Re-evaluate chi after every accepted point to get the shortest prefix.
    struct Candidate { double score; int frame, index; };
    std::vector<Candidate> candidates;
    for (int i=active+1; i<n; ++i) {
        for (int j=0; j<static_cast<int>(data[i]->size()); ++j) {
            const Six h = geometry(poses,i,(*data[i])[j]);
            const double c = score(h,out.pruned,true,opt.normalize_rotation);
            if (c>opt.contribution) candidates.push_back({c,i,j});
        }
    }
    std::stable_sort(candidates.begin(),candidates.end(),
                     [](auto a, auto b){ return a.score>b.score; });
    out.candidates = static_cast<int>(candidates.size());
    for (auto c : candidates) {
        const Six h = geometry(poses,c.frame,(*data[c.frame])[c.index]);
        out.keep[c.frame].push_back(c.index);
        sum.noalias() += h*h.transpose();
        out.final = spectrum(sum,opt.metric);
        if (out.final.chi<opt.threshold) break;
    }
    return out;
}

NormalEquations accumulate(const std::vector<Pose>& poses, const Data& data,
                           const Selection& selected, double variance) {
    // Eq. (9) factorizes into h_0^T L_i. This avoids materializing N x state
    // or N x N matrices and still includes ALL intervening pose blocks.
    const int dim = offset(static_cast<int>(poses.size()));
    NormalEquations eq{Matrix::Zero(dim,dim),Vector::Zero(dim)};
    for (int i=0; i<static_cast<int>(poses.size()); ++i) {
        if (selected.keep[i].empty()) continue;
        Gram g = Gram::Zero();
        Six v = Six::Zero();
        for (int j : selected.keep[i]) {
            const auto& m = (*data[i])[j];
            const Six h = geometry(poses,i,m);
            const double z = m.normal.dot(poses[i].transform(m.d)) + m.b;
            g.noalias() += h*h.transpose();
            v += z*h;
        }
        const Matrix L = lift(poses,i);
        eq.info.noalias() += L.transpose()*g*L;
        eq.grad.noalias() += L.transpose()*v;
    }
    eq.info /= variance;
    eq.grad /= variance;
    return eq;
}
} // namespace lodestar::detail
