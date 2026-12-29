// Test-only adapter for the unmodified supplemental baseline/include.
// One replay/estimator per process. IKFoM requires a free-function callback.
// Odometry supplies deskewed IMU-frame points, so calibration has already
// been applied and the six extrinsic columns stay zero, as in the baseline.
#include "lodestar/odometry.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <omp.h>
#include <use-ikfom.hpp>
namespace lodestar {
namespace {
using Estimator=esekfom::esekf<state_ikfom,12,input_ikfom>;
Estimator kf;
const Filter::Matcher* callback;
Planes rows;
int rounds;
State stateFrom(const state_ikfom& in) {
    State s;
    s.R=in.rot.toRotationMatrix(); s.p=in.pos;
    s.v=in.vel; s.bg=in.bg; s.ba=in.ba; s.g=in.grav.get_vect();
    return s;
}
void shared(state_ikfom& s, esekfom::dyn_share_datastruct<double>& z){
    ++rounds;
    const State pose=stateFrom(s);
    if(z.converge) rows=(*callback)(pose);
    else rows.erase(std::remove_if(rows.begin(),rows.end(),[&](const Plane& m){ return !m.accepts(pose); }),rows.end());
    if(rows.empty()){z.valid=false; return;}
    z.h_x=Eigen::MatrixXd::Zero(rows.size(),12);
    z.h.resize(rows.size());
    for(size_t i=0; i<rows.size(); ++i){
        const auto& m=rows[i];
        z.h_x.block<1,3>(i,0)=m.normal.transpose();
        z.h_x.block<1,3>(i,3)=m.d.cross(pose.R.transpose()*m.normal).transpose();
        z.h[i]=-m.normal.dot(pose.transform(m.d))-m.b;
    }
}
}
Filter::Filter(Options opt):opt_(opt) {
    if (opt.mode!=Mode::Single || !(opt.variance>0) || opt.iterations<1)
        throw std::invalid_argument("IKFoM reference requires valid single-frame settings and --mode baseline");
    double limit[23];
    std::fill(limit,limit+23,opt.tolerance);
    kf.init_dyn_share(get_f,df_dx,df_dw,shared,opt.iterations,limit);
}
void Filter::initialize(const State& initial){
    auto s=kf.get_x();
    s.grav=S2(initial.g);
    s.bg=initial.bg;
    kf.change_x(s);
    // Cross-check S2_Mx and the basis-free prior in dynamics.cpp at the
    // actual initialization direction (and at MTK's gravity magnitude).
    Eigen::Matrix<double,3,2> M;
    MTK::vect<2,double> zero=MTK::vect<2,double>::Zero();
    s.grav.S2_Mx(M,zero);
    const Mat G=skew(s.grav.get_vect());
    if ((M*M.transpose()-G*G.transpose()).norm()>1e-9)
        throw std::runtime_error("Inconsistent S2 gravity covariance");
    Estimator::cov C=Estimator::cov::Identity();
    C.diagonal().segment<6>(6).setConstant(.00001);
    C.diagonal().segment<3>(15).setConstant(.0001);
    C.diagonal().segment<3>(18).setConstant(.001);
    C.diagonal().tail<2>().setConstant(.00001);
    kf.change_P(C);
    x_=stateFrom(kf.get_x());
}
void Filter::predict(double dt,const Vec& w,const Vec& a){
    const auto& q=opt_.noise;
    Eigen::Matrix<double,12,12> Q=Eigen::Matrix<double,12,12>::Zero();
    Q.diagonal().segment<3>(0).setConstant(q.gyr);
    Q.diagonal().segment<3>(3).setConstant(q.acc);
    Q.diagonal().segment<3>(6).setConstant(q.bg);
    Q.diagonal().segment<3>(9).setConstant(q.ba);
    input_ikfom imu;
    imu.gyro=w; imu.acc=a;
    kf.predict(dt,Q,imu);
    x_=stateFrom(kf.get_x());
}
Report Filter::update(double,const Matcher& match,bool){
    callback=&match;
    rounds=0;
    double elapsed=0;
    kf.update_iterated_dyn_share_modified(opt_.variance,elapsed);
    callback=nullptr;
    x_=stateFrom(kf.get_x());
    Report r;
    r.updated=!rows.empty();
    r.matched=r.current_used=rows.size();
    r.iterations=rounds;
    return r;
}
}
