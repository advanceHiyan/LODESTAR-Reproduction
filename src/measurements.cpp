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
    // Nonlinear reference for (6)-(7). Only the first perturbation is
    // absolute. Each later perturbation is the innovation of one link.
    std::vector<Pose> poses = iter;
    for (size_t i=1; i<iter.size(); ++i) {
        poses[i].R = poses[i-1].R * prior[i-1].R.transpose() * iter[i].R;
        poses[i].p = poses[i-1].p - prior[i-1].p + iter[i].p;
    }
    return poses;
}

Matrix linkDifferential(const std::vector<Pose>& poses) {
    // Differentiate (7) at the current linearization point. Given right
    // perturbations a of the ABSOLUTE pose clones, the link error l is
    // l_Ri = a_Ri - R_i^T R_(i-1) a_R(i-1), l_pi = a_pi - a_p(i-1).
    // This also covers an age gap left by partial sliding. The IMU's 12
    // non-pose columns stay in place. D maps from the chart of P to H_9.
    const int dim=offset(static_cast<int>(poses.size()));
    Matrix D=Matrix::Identity(dim,dim);
    for (int i=1; i<static_cast<int>(poses.size()); ++i) {
        D.block<3,3>(offset(i),offset(i-1))=-poses[i].R.transpose()*poses[i-1].R;
        D.block<3,3>(offset(i)+3,offset(i-1)+3)=-Mat::Identity();
    }
    return D;
}

Eigen::RowVectorXd row(const std::vector<Pose>& poses, int i, const Plane& m) {
    return geometry(poses,i,m).transpose()*lift(poses,i);
}

double informationWeight(const Plane& m, const Options& opt) {
    if (opt.history!=HistoryPolicy::Tempered || (!opt.active && !opt.fixed))
        return 1.;
    // With an unbounded anchor lifetime the nth admission (n = 1,2,...)
    // spends 1/n - 1/(n+1). Total precision after N uses is N/(N+1).
    // This is likelihood tempering, not an exact correlated-noise filter.
    const double n=1.+static_cast<double>(m.uses);
    return 1./(n*(n+1.));
}

static bool available(const Plane& m, int i, int active, int j, const Options& opt) {
    if (opt.history==HistoryPolicy::Once) return !m.uses;
    if (opt.history!=HistoryPolicy::Disjoint) return true;
    // The map matcher supplies a stable scan-local voxel index. Hand-built
    // observations without indices fall back to the cached row number.
    const auto index=static_cast<std::uint64_t>(m.index<0 ? j : m.index);
    const auto group=(index+opt.phase)%(1u+opt.active+opt.fixed);
    return !m.uses && (i<=active ? group==static_cast<unsigned>(i)
                                : group>static_cast<unsigned>(opt.active));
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
            const auto& m=(*data[i])[j];
            if (!available(m,i,active,j,opt)) continue;
            const auto& h = rows[j];
            if (exploit && score(h,s,false,opt.normalize_rotation)<=opt.contribution) continue;
            sum.noalias() += informationWeight(m,opt)*(h*h.transpose());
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
            if (!available((*data[i])[j],i,active,j,opt)) continue;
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
        sum.noalias() += informationWeight((*data[c.frame])[c.index],opt)*(h*h.transpose());
        out.final = spectrum(sum,opt.metric);
        if (out.final.chi<opt.threshold) break;
    }
    return out;
}

NormalEquations accumulate(const std::vector<Pose>& poses, const Data& data,
                           const Selection& selected, const Options& opt) {
    // Use H_9 D with the absolute covariance, equivalently H_9 with D P D^T
    // and the gain mapped back BEFORE freezing absolute Schmidt rows.
    // Factoring the 6-column geometry avoids a point-count sized matrix.
    const int dim = offset(static_cast<int>(poses.size()));
    const Matrix D = linkDifferential(poses);
    NormalEquations eq{Matrix::Zero(dim,dim),Vector::Zero(dim)};
    for (int i=0; i<static_cast<int>(poses.size()); ++i) {
        if (selected.keep[i].empty()) continue;
        Gram g = Gram::Zero();
        Six v = Six::Zero();
        for (int j : selected.keep[i]) {
            const auto& m = (*data[i])[j];
            const Six h = geometry(poses,i,m);
            const double z = m.normal.dot(poses[i].transform(m.d)) + m.b;
            const double w = informationWeight(m,opt);
            g.noalias() += w*(h*h.transpose());
            v += (w*z)*h;
        }
        const Matrix L = lift(poses,i)*D;
        eq.info.noalias() += L.transpose()*g*L;
        eq.grad.noalias() += L.transpose()*v;
    }
    eq.info /= opt.variance;
    eq.grad /= opt.variance;
    return eq;
}
} // namespace lodestar::detail
