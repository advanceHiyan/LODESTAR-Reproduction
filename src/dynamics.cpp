#include "lodestar/filter.hpp"
#include <cmath>
#include <stdexcept>

namespace lodestar {
Filter::Filter(Options options) : opt_(options) {
    const auto& q = opt_.noise;
    if (opt_.active<0 || opt_.fixed<0 || opt_.iterations<1 ||
        !(opt_.variance>0 && opt_.threshold>=1 && opt_.contribution>=0 && opt_.tolerance>0) ||
        !(q.gyr>=0 && q.acc>=0 && q.bg>=0 && q.ba>=0))
        throw std::invalid_argument("Invalid LODESTAR filter parameters");
    if (opt_.active > std::numeric_limits<int>::max()-opt_.fixed-1)
        throw std::invalid_argument("Invalid window size");
    const int total = opt_.active+opt_.fixed;
    if (opt_.mode==Mode::Single || opt_.mode==Mode::Prune)
        opt_.active = opt_.fixed = 0;
    if (opt_.mode==Mode::Sliding) { opt_.active=total; opt_.fixed=0; }
    if (opt_.mode==Mode::Schmidt) { opt_.active=0; opt_.fixed=total; }
    if (opt_.phase<0 || opt_.phase>opt_.active+opt_.fixed ||
        (opt_.phase && opt_.history!=HistoryPolicy::Disjoint))
        throw std::invalid_argument("Phase requires a valid disjoint slot");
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
    // IMU_Processing.hpp assigns 1e-5 to the two angular coordinates
    // of MTK::S2. The last three columns here are accelerations (Eq. 1).
    // At zero perturbation S2_Mx = -[g]x B, where B spans the tangent
    // plane. [g]x B B^T [g]x^T = [g]x [g]x^T. No radial uncertainty.
    const Mat G=skew(initial.g);
    P_.block<3,3>(15,15)=1e-5*G*G.transpose();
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
