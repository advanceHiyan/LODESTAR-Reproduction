// IMU integration and backward motion compensation adapted from FAST-LIO2
// src/IMU_Processing.hpp in the supplied baseline. See NOTICE.
#include "lodestar/odometry.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <stdexcept>

namespace lodestar {
void Config::validate() {
    if (type<1 || type>4 || lines<1 || lines>1024 || stride<1 ||
        time_unit<0 || time_unit>3 || init_num<1 || !(hz>0 && blind>=0 &&
        voxel>=1e-4 && range>0 && box>3*range))
        throw std::invalid_argument("Invalid sensor, voxel or map parameters");
    if (!extrinsic.p.allFinite() || !extrinsic.R.allFinite() ||
        (extrinsic.R.transpose()*extrinsic.R-Mat::Identity()).norm()>.02 ||
        extrinsic.R.determinant()<.98) throw std::invalid_argument("Invalid extrinsic calibration");
    // Some supplied calibrations are slightly nonorthogonal.
    extrinsic.R=Eigen::Quaterniond(extrinsic.R).normalized().toRotationMatrix();
}
namespace {
Config validated(Config c) { c.validate(); return c; }
struct Knot {
    double t;
    State x;
    Vec omega, acc;
};
Imu interp(const Imu& a,const Imu& b,double t) {
    const double r=std::clamp((t-a.time)/(b.time-a.time),0.,1.);
    return {t,(1.-r)*a.gyro+r*b.gyro,(1.-r)*a.acc+r*b.acc};
}
} // namespace

Odometry::Odometry(Config cfg) : cfg_(validated(cfg)),filter_(cfg_.filter),map_(cfg_) {}

void Odometry::push(Imu sample) {
    if (!sample.gyro.allFinite() || !sample.acc.allFinite() || !std::isfinite(sample.time))
        throw std::runtime_error("Nonfinite IMU input");
    if (!imu_.empty() && sample.time<imu_.back().time)
        throw std::runtime_error("IMU timestamps decreased, start a new session");
    if (!imu_.empty() && sample.time==imu_.back().time) return;
    if (imu_.size()>=200000) throw std::runtime_error("IMU queue overflow, check LiDAR topic/time");
    imu_.push_back(sample);
}
void Odometry::push(Scan scan) {
    if (!std::isfinite(scan.time) || !std::isfinite(scan.end) || scan.time<last_scan_ || scan.end<scan.time)
        throw std::runtime_error("Invalid or decreasing LiDAR time");
    if (scans_.size()>=256) throw std::runtime_error("Scan queue overflow, check IMU topic/time");
    last_scan_=scan.time;
    scans_.push_back(std::move(scan));
}

bool Odometry::initialize(double until) {
    Vec mean_gyr=Vec::Zero(),mean_acc=Vec::Zero();
    int n=0;
    for (const auto& u : imu_) {
        if (u.time>until) break;
        mean_gyr+=u.gyro;
        mean_acc+=u.acc;
        ++n;
    }
    if (n<cfg_.init_num) return false;
    mean_gyr/=n;
    mean_acc/=n;
    if (mean_acc.norm()<1e-5) throw std::runtime_error("No gravity at initialization");
    State initial;
    initial.bg=mean_gyr;
    scale_=9.81/mean_acc.norm();
    initial.g=-mean_acc*scale_;
    filter_.initialize(initial);
    while (imu_.size()>1 && imu_[1].time<=until) imu_.pop_front();
    end_=until;
    initialized_=true;
    return true;
}

Cloud Odometry::compensate(const Scan& scan) {
    std::vector<Knot> knots;
    // Integrate exactly up to the frame boundary. Keep a bracketing IMU
    // pair for interpolation across scans. IMU intervals are never reused.
    double t=end_;
    while (t<scan.end) {
        while (imu_.size()>=2 && imu_[1].time<=t) imu_.pop_front();
        if (imu_.size()<2) throw std::runtime_error("Missing IMU bracket");
        const double next=std::min(imu_[1].time,scan.end);
        const auto mid=interp(imu_[0],imu_[1],.5*(t+next));
        const Vec acc=mid.acc*scale_;
        const auto& x=filter_.state();
        knots.push_back({t,x,mid.gyro-x.bg,x.R*(acc-x.ba)+x.g});
        filter_.predict(next-t,mid.gyro,acc);
        t=next;
    }
    end_=scan.end;
    const State& tail=filter_.state();
    const Pose& ext=cfg_.extrinsic;
    Cloud result;
    result.reserve(scan.points.size());
    for (const auto& point : scan.points) {
        const double stamp=std::clamp(scan.time+point.dt,knots.front().t,end_);
        auto it=std::upper_bound(knots.begin(),knots.end(),stamp,
                                 [](double time,const Knot& k){return time<k.t;});
        const auto& k=*std::prev(it);
        const double dt=stamp-k.t;
        const Vec dp=k.x.p+k.x.v*dt+.5*k.acc*dt*dt-tail.p;
        const Vec d=tail.R.transpose()*(k.x.R*expSO3(k.omega*dt)*ext.transform(point.xyz)+dp);
        // Accumulate voxels in the end-of-scan LiDAR frame like FAST-LIO2.
        result.push_back({ext.R.transpose()*(d-ext.p),point.dt,point.intensity});
    }
    return result;
}

bool Odometry::next(Output& out) {
    using Clock = std::chrono::steady_clock;
    if (scans_.empty() || imu_.empty() || imu_.back().time<scans_.front().end) return false;
    auto start=Clock::now();
    Scan scan=std::move(scans_.front());
    scans_.pop_front();
    out=Output{};
    out.time=scan.end;
    out.raw=static_cast<int>(scan.points.size());
    if (first_scan_) {
        // FAST-LIO2 sync_packages consumes the first group, then the main
        // loop sets its time origin and continues before ImuProcess::Process.
        while (!imu_.empty() && imu_.front().time<=scan.end) imu_.pop_front();
        first_scan_=false;
        out.stage="time_origin";
    } else if (!initialized_) {
        out.stage=initialize(scan.end) ? "initialized" : "initializing";
    } else if (scan.end<=end_) {
        out.stage="stale";
    } else {
        Cloud corrected=compensate(scan);
        Cloud down=downsample(corrected,cfg_.voxel);
        for (auto& p : down) p.xyz=cfg_.extrinsic.transform(p.xyz);
        out.down=static_cast<int>(down.size());
        map_.segment(filter_.state().transform(cfg_.extrinsic.p));
        if (down.empty()) {
            out.stage="imu_only";
        } else if (map_.empty()) {
            if (down.size()>5) map_.build(filter_.state(),down);
            out.stage=map_.empty() ? "imu_only" : "seed";
        } else {
            out.report=filter_.update(scan.end,[&](const Pose& pose) {
                return map_.match(pose,down);
            },cfg_.effective);
            out.stage=out.report.updated ? "updated" : "imu_only";
            if (out.report.updated) map_.insert(filter_.state(),down);
        }
        if (cfg_.publish) {
            if (cfg_.dense) {
                for (auto& p : corrected) p.xyz=cfg_.extrinsic.transform(p.xyz);
                out.registered=std::move(corrected);
            } else out.registered=std::move(down);
            for (auto& p : out.registered) p.xyz=filter_.state().transform(p.xyz);
        }
    }
    out.state=filter_.state();
    out.map_size=map_.size();
    out.ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    return true;
}

Log::Log(const std::string& prefix) {
    if (prefix.empty()) return;
    trajectory_.open(prefix+".tum");
    stats_.open(prefix+".csv");
    if (!trajectory_ || !stats_) throw std::runtime_error("Cannot open output prefix "+prefix);
    trajectory_<<std::fixed<<std::setprecision(9);
    stats_<<"time,stage,raw,down,matched,current_used,active_used,fixed_used,candidates,"
            "chi_current,chi_pruned,chi_final,chi_tail,active,fixed,promote,discard,iterations,"
            "step_inf,map_size,ms,sigma_p1,sigma_p2,sigma_p3,sigma_r1,sigma_r2,sigma_r3,"
            "active_reused,fixed_reused,max_uses,oldest_s,current_weight,active_weight,"
            "fixed_weight,position_trace,active_delta_m,fixed_delta_m,fixed_trace_drop\n";
}
void Log::write(const Output& out) {
    if (!trajectory_.is_open()) return;
    if (out.stage=="updated" || out.stage=="seed" || out.stage=="imu_only") {
        Eigen::Quaterniond q(out.state.R);
        q.normalize();
        trajectory_<<out.time<<' '<<out.state.p.transpose()<<' '<<q.coeffs().transpose()<<'\n';
    }
    const auto& r=out.report;
    const auto& s=r.selection;
    stats_<<std::fixed<<std::setprecision(9)<<out.time<<','<<out.stage<<','<<out.raw<<','<<out.down
          <<','<<r.matched<<','<<r.current_used<<','<<r.active_used<<','<<r.fixed_used<<','<<s.candidates
          <<','<<s.current.chi<<','<<s.pruned.chi<<','<<s.final.chi<<','<<r.tail_chi
          <<','<<r.active<<','<<r.fixed<<','<<r.promoted<<','<<r.discarded<<','<<r.iterations
          <<','<<r.step_norm<<','<<out.map_size<<','<<out.ms;
    for (int k=0; k<3; ++k) stats_<<','<<s.final.p[k];
    for (int k=0; k<3; ++k) stats_<<','<<s.final.r[k];
    stats_<<','<<r.active_reused<<','<<r.fixed_reused<<','<<r.max_uses<<','<<r.oldest_s
          <<std::scientific<<std::setprecision(12)
          <<','<<r.current_weight<<','<<r.active_weight<<','<<r.fixed_weight
          <<','<<r.position_trace<<','<<r.active_delta_m<<','<<r.fixed_delta_m
          <<','<<r.fixed_trace_drop<<'\n';
    trajectory_.flush();
    stats_.flush();
    if (!trajectory_ || !stats_) throw std::runtime_error("Error writing trajectory or diagnostics");
}
} // namespace lodestar
