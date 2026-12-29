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
HistoryPolicy parseHistory(const std::string& s) {
    if (s=="repeat") return HistoryPolicy::Repeat;
    if (s=="once") return HistoryPolicy::Once;
    if (s=="disjoint") return HistoryPolicy::Disjoint;
    if (s=="tempered") return HistoryPolicy::Tempered;
    throw std::invalid_argument("unknown history policy " + s);
}
} // namespace lodestar
