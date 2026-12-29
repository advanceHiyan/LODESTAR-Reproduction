#include "lodestar/filter.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace lodestar {
namespace {
Matrix transport(const Vector& d, int frames) {
    Matrix J = Matrix::Identity(d.size(),d.size());
    for (int i=0; i<frames; ++i)
        J.block<3,3>(offset(i),offset(i)) = rightJacobian(d.segment<3>(offset(i)));
    return J;
}

Vector difference(const std::vector<Pose>& prior, const std::vector<Pose>& iter,
                  const State& before, const State& now) {
    Vector d(offset(static_cast<int>(prior.size())));
    for (int i=0; i<static_cast<int>(prior.size()); ++i) {
        d.segment<3>(offset(i)) = logSO3(prior[i].R.transpose()*iter[i].R);
        d.segment<3>(offset(i)+3) = iter[i].p-prior[i].p;
    }
    d.segment<12>(6) << now.v-before.v, now.bg-before.bg, now.ba-before.ba, now.g-before.g;
    return d;
}

void applyStep(State& state, std::vector<Pose>& iter, int active, const Vector& d) {
    for (int i=0; i<=active; ++i) {
        iter[i].R = iter[i].R*expSO3(d.segment<3>(offset(i)));
        iter[i].p += d.segment<3>(offset(i)+3);
    }
    static_cast<Pose&>(state) = iter[0];
    state.v += d.segment<3>(6);
    state.bg += d.segment<3>(9);
    state.ba += d.segment<3>(12);
    state.g += d.segment<3>(15);
}
} // namespace

Report Filter::update(double time, const Matcher& match, bool collect_points) {
    Report out;
    const int n = 1+static_cast<int>(history_.size());
    out.active = active_;
    out.fixed = n-1-active_;
    std::vector<Pose> prior{x_};
    Planes current;
    detail::Data data{&current};
    for (const auto& frame : history_) {
        prior.push_back(frame.pose);
        data.push_back(&frame.data);
    }
    auto iter = prior;
    State now = x_;
    Matrix post;
    // Always linearize the SAME predicted covariance, never consume a scan
    // multiple times just because the iterated update needed more steps.
    // IKFoM update_iterated_dyn_share_modified starts at -1. Reuse valid
    // neighbors until convergence, then verify the step with a fresh match.
    int convergences=0;
    bool rematch=true;
    for (int k=-1; k<opt_.iterations; ++k) {
        if (rematch) {
            current = match(iter.front());
        } else {
            // The map is unchanged inside this update. Fitting the same
            // five neighbors gives the same plane, but the gate can change.
            current.erase(std::remove_if(current.begin(),current.end(),
                [&](const Plane& m){return !m.accepts(iter.front());}),current.end());
        }
        if (current.empty()) return out; // transactional rollback, IMU only
        // (8) is evaluated at each nominal pose. In (7) the local increments
        // are relative, while our stored poses, covariance and steps are
        // absolute. Accumulate converts (9) to this same chart.
        out.selection = detail::select(iter,data,active_,opt_);
        if (std::all_of(out.selection.keep.begin(),out.selection.keep.end(),
                        [](const auto& v){return v.empty();})) return out;
        auto eq = detail::accumulate(iter,data,out.selection,opt_);
        const Vector d = difference(prior,iter,x_,now);
        const Matrix T = transport(d,n);
        const Matrix prior_cov=T*P_*T.transpose();
        const Vector error=T*d;
        auto step = detail::schmidt(prior_cov,error,eq,6*out.fixed);
        out.iterations = k+2;
        out.step_norm = step.delta.cwiseAbs().maxCoeff();
        rematch = out.step_norm<=opt_.tolerance;
        if (rematch) ++convergences;
        if (!convergences && k==opt_.iterations-2) rematch=true;
        const bool commit=convergences>1 || k+1==opt_.iterations;
        if (commit && opt_.audit_history) {
            // Omit rows at the SAME final iterate. Do not rerun matching,
            // change the prior, reselect rows or feed the probes back.
            auto subset=out.selection;
            auto solve=[&]() {
                return detail::schmidt(prior_cov,error,
                    detail::accumulate(iter,data,subset,opt_),6*out.fixed);
            };
            for (int i=active_+1; i<n; ++i) subset.keep[i].clear();
            const auto live=solve();
            for (int i=1; i<=active_; ++i) subset.keep[i].clear();
            const auto single=solve();
            out.active_delta_m=(live.delta-single.delta).segment<3>(3).norm();
            out.fixed_delta_m=(step.delta-live.delta).segment<3>(3).norm();
            out.fixed_trace_drop=(live.covariance-step.covariance).block<3,3>(3,3).trace();
        }
        applyStep(now,iter,active_,step.delta);
        if (commit) {
            const Matrix reset = transport(step.delta,n);
            post = reset*step.covariance*reset.transpose();
            break;
        }
    }
    P_ = .5*(post+post.transpose());
    out.position_trace = P_.block<3,3>(3,3).trace();
    x_ = now;
    for (int i=0; i<active_; ++i) {
        history_[i].pose = iter[i+1];
        history_[i].chi = out.selection.individual[i+1];
    }
    out.updated = true;
    out.matched = static_cast<int>(current.size());
    out.current_used = static_cast<int>(out.selection.keep[0].size());
    for (int i=0; i<n; ++i) {
        const auto& indices = out.selection.keep[i];
        if (i>0) (i<=active_ ? out.active_used : out.fixed_used) += static_cast<int>(indices.size());
        auto& cloud = i==0 ? out.current_points : (i<=active_ ? out.active_points : out.fixed_points);
        if (i && !indices.empty())
            out.oldest_s=std::max(out.oldest_s,time-history_[i-1].time);
        auto& planes = i ? history_[i-1].data : current;
        double& mass = i==0 ? out.current_weight :
                       (i<=active_ ? out.active_weight : out.fixed_weight);
        for (int j : indices) {
            // Counters move with the cached correspondence through promotion
            // and partial sliding. A failed update never reaches this point.
            auto& m=planes[j];
            if (i && m.uses) ++(i<=active_ ? out.active_reused : out.fixed_reused);
            mass+=detail::informationWeight(m,opt_);
            out.max_uses=std::max(out.max_uses,++m.uses);
            if (collect_points) cloud.push_back(iter[i].transform(m.d));
        }
    }
    // Cache pre-pruning correspondences and their original planes. Matching
    // them again after map insertion would let scans match themselves.
    slide(Frame{x_,std::move(current),out.selection.current.chi,time},out);
    return out;
}

void Filter::slide(Frame current, Report& report) {
    // Sources are indexed 0=current, 1..a=active, a+1..a+f=fixed.
    // A single gather maps both axes of the full covariance. The current
    // pose is cloned exactly, including its cross covariance with v,b,g.
    if (opt_.active+opt_.fixed==0) return;
    const int old_n = static_cast<int>(history_.size());
    const int new_active = std::min(active_+1,opt_.active);
    std::vector<int> src;
    for (int i=0; i<new_active; ++i) src.push_back(i);
    if (active_==opt_.active) {
        const int tail = active_;
        report.tail_chi = tail ? history_[tail-1].chi : current.chi;
        const bool accept = opt_.mode==Mode::Schmidt || report.tail_chi<opt_.threshold;
        if (opt_.fixed>0 && accept) {
            src.push_back(tail);
            report.promoted = true;
        } else {
            report.discarded = true;
        }
    }
    for (int i=active_+1; i<=old_n && static_cast<int>(src.size())<new_active+opt_.fixed; ++i)
        src.push_back(i);

    std::vector<Frame> next;
    next.reserve(src.size());
    const int dim = imu_dim+6*static_cast<int>(src.size());
    Matrix map = Matrix::Zero(dim,P_.rows());
    map.topLeftCorner(imu_dim,imu_dim).setIdentity();
    for (int j : src) {
        map.block<6,6>(imu_dim+6*next.size(),offset(j)).setIdentity();
        next.push_back(j ? std::move(history_[j-1]) : std::move(current));
    }
    P_ = (map*P_*map.transpose()).eval();
    history_ = std::move(next);
    active_ = new_active;
}
} // namespace lodestar
