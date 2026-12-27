#include "lodestar/filter.hpp"
#include <cmath>
#include <stdexcept>

namespace lodestar {
Mat skew(const Vec& x) {
    Mat m;
    m << 0,-x.z(),x.y(), x.z(),0,-x.x(), -x.y(),x.x(),0;
    return m;
}

Mat expSO3(const Vec& x) {
    const double t = x.norm();
    if (t<1e-8) {
        const Mat k = skew(x);
        return Mat::Identity()+k+.5*k*k;
    }
    return Eigen::AngleAxisd(t,x/t).toRotationMatrix();
}

Vec logSO3(const Mat& r) {
    const Eigen::AngleAxisd a(r);
    return a.angle()*a.axis();
}

Mat rightJacobian(const Vec& x) {
    const Mat k = skew(x);
    const double t = x.norm();
    if (t<1e-5) return Mat::Identity()-.5*k+k*k/6.;
    return Mat::Identity() - ((1-std::cos(t))/(t*t))*k + ((t-std::sin(t))/(t*t*t))*k*k;
}

Mode parseMode(const std::string& s) {
    if (s=="lodestar") return Mode::Full;
    if (s=="baseline") return Mode::Single;
    if (s=="vanilla_sw") return Mode::Sliding;
    if (s=="vanilla_schmidt") return Mode::Schmidt;
    if (s=="da_askf") return Mode::Adaptive;
    if (s=="da_de") return Mode::Prune;
    throw std::invalid_argument("unknown filter mode " + s);
}
Metric parseMetric(const std::string& s) {
    if (s=="position") return Metric::Position;
    if (s=="worst_block") return Metric::WorstBlock;
    if (s=="joint") return Metric::Joint;
    throw std::invalid_argument("unknown condition metric " + s);
}

Filter::Filter(Options options) : opt_(options) {
    const auto& q = opt_.noise;
    if (opt_.active<0 || opt_.fixed<0 || opt_.iterations<1 ||
        !(opt_.variance>0 && opt_.threshold>=1 && opt_.contribution>=0 && opt_.tolerance>0) ||
        !(q.gyr>=0 && q.acc>=0 && q.bg>=0 && q.ba>=0))
        throw std::invalid_argument("Invalid LODESTAR filter parameters");
    const int total = opt_.active+opt_.fixed;
    if (opt_.mode==Mode::Single || opt_.mode==Mode::Prune)
        opt_.active = opt_.fixed = 0;
    if (opt_.mode==Mode::Sliding) { opt_.active=total; opt_.fixed=0; }
    if (opt_.mode==Mode::Schmidt) { opt_.active=0; opt_.fixed=total; }
    initialize(State{});
}

void Filter::initialize(const State& initial) {
    x_ = initial;
    active_ = 0;
    history_.clear();
    P_ = Matrix::Identity(imu_dim,imu_dim);
    // FAST-LIO2 initialization, with a 3-vector for gravity in (1).
    P_.diagonal().segment<3>(9).setConstant(1e-4);
    P_.diagonal().segment<3>(12).setConstant(1e-3);
    P_.diagonal().segment<3>(15).setConstant(1e-5);
}

void Filter::predict(double dt, const Vec& angular_velocity, const Vec& acceleration) {
    if (!std::isfinite(dt) || dt<0 || !angular_velocity.allFinite() || !acceleration.allFinite())
        throw std::invalid_argument("Invalid IMU sample or interval");
    if (dt==0) return;
    // FAST-LIO2's first-order discrete process. Static past states have
    // identity transition and zero process noise, but nonzero cross terms.
    const Vec wdt = (angular_velocity-x_.bg)*dt;
    const Vec a = acceleration-x_.ba;
    const Mat dR = expSO3(wdt), Jr = rightJacobian(wdt);
    Matrix F = Matrix::Identity(imu_dim,imu_dim);
    F.block<3,3>(0,0) = dR.transpose();
    F.block<3,3>(0,9) = -Jr*dt;
    F.block<3,3>(3,6) = Mat::Identity()*dt;
    F.block<3,3>(6,0) = -x_.R*skew(a)*dt;
    F.block<3,3>(6,12) = -x_.R*dt;
    F.block<3,3>(6,15) = Mat::Identity()*dt;

    const int past = static_cast<int>(P_.rows())-imu_dim;
    Matrix A = F*P_.topLeftCorner(imu_dim,imu_dim)*F.transpose();
    const double d2 = dt*dt;
    const auto& q = opt_.noise;
    A.block<3,3>(0,0).noalias() += (d2*q.gyr)*Jr*Jr.transpose();
    A.diagonal().segment<3>(6).array() += d2*q.acc;
    A.diagonal().segment<3>(9).array() += d2*q.bg;
    A.diagonal().segment<3>(12).array() += d2*q.ba;
    P_.topLeftCorner(imu_dim,imu_dim) = .5*(A+A.transpose());
    if (past) {
        P_.topRightCorner(imu_dim,past) = (F*P_.topRightCorner(imu_dim,past)).eval();
        P_.bottomLeftCorner(past,imu_dim) = P_.topRightCorner(imu_dim,past).transpose();
    }
    x_.p += x_.v*dt;
    x_.v += (x_.R*a+x_.g)*dt;
    x_.R = x_.R*dR;
}
} // namespace lodestar
