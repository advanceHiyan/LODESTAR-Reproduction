#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace lodestar {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr int imu_dim = 18;  // R,p,v,bg,ba,g (1), fixed calibration
inline int offset(int i) { return i == 0 ? 0 : imu_dim + 6*(i-1); }

Mat skew(const Vec& x);
Mat expSO3(const Vec& x);
Vec logSO3(const Mat& r);
Mat rightJacobian(const Vec& x);

struct Pose {
    Mat R = Mat::Identity();
    Vec p = Vec::Zero();
    Vec transform(const Vec& d) const { return R*d + p; }
};
struct State : Pose {
    Vec v = Vec::Zero(), bg = Vec::Zero(), ba = Vec::Zero();
    Vec g = Vec(0,0,-9.81);
};
struct Noise {
    double gyr = .1, acc = .1, bg = .0001, ba = .0001;
};
struct Plane {
    Vec d;             // deskewed LiDAR return in IMU coordinates, D_j of (8)
    Vec normal;        // unit normal in global frame
    double b;          // -normal.dot(q)
    int index = -1;    // index in the downsampled current scan
    double max_distance = inf; // identical range gate when reusing the five neighbors
    // A row belongs to one source scan, even after its frame changes slots.
    // Only a committed update spends information, never an IEKF iteration.
    std::uint64_t uses = 0;
    bool accepts(const Pose& pose) const {
        return std::abs(normal.dot(pose.transform(d))+b)<max_distance;
    }
};
using Planes = std::vector<Plane>;
struct Frame {
    Pose pose;
    Planes data;
    double chi = inf;
    double time = 0;
};

enum class Mode { Full, Single, Sliding, Schmidt, Adaptive, Prune };
enum class Metric { Position, WorstBlock, Joint };
enum class HistoryPolicy { Repeat, Once, Disjoint, Tempered };
struct Options {
    int active = 2, fixed = 2, iterations = 3;
    double threshold = 1.5, contribution = .8191, variance = .001;
    double tolerance = .001;
    Mode mode = Mode::Full;
    Metric metric = Metric::Position;
    bool normalize_rotation = false;
    Noise noise;
    HistoryPolicy history = HistoryPolicy::Repeat;
    int phase = 0;
    bool audit_history = false;
};
Mode parseMode(const std::string& name);
Metric parseMetric(const std::string& name);
HistoryPolicy parseHistory(const std::string& name);

struct Spectrum {
    Vec p = Vec::Zero(), r = Vec::Zero();  // descending singular values
    Mat Vp = Mat::Identity(), Vr = Mat::Identity();
    double chi = inf;
};
struct Selection {
    Spectrum current, pruned, final;
    std::vector<std::vector<int>> keep; // indices per frame, in [current, active, fixed] order
    std::vector<double> individual;
    int candidates = 0;
};
struct Report {
    bool updated = false, promoted = false, discarded = false;
    int iterations = 0, active = 0, fixed = 0;
    int matched = 0, current_used = 0, active_used = 0, fixed_used = 0;
    double tail_chi = inf, step_norm = 0;
    Selection selection;
    std::vector<Vec> current_points, active_points, fixed_points;
    int active_reused = 0, fixed_reused = 0;
    std::uint64_t max_uses = 0;
    double oldest_s = 0, current_weight = 0, active_weight = 0, fixed_weight = 0;
    double position_trace = 0;
    // Same prior, last linearization, nested subsets. Negative means disabled.
    double active_delta_m = -1, fixed_delta_m = -1, fixed_trace_drop = -1;
};

struct NormalEquations {
    Matrix info;   // H^T C^-1 H
    Vector grad;   // H^T C^-1 z
};
struct Correction {
    Vector delta;
    Matrix covariance;
};

// Exposed for independent finite-difference and dense-reference tests.
namespace detail {
using Data = std::vector<const Planes*>;
std::vector<Pose> coupledPoses(const std::vector<Pose>& prior, const std::vector<Pose>& iter);
// Eq. (9) acts on successive link errors. P and boxplus use absolute poses.
Matrix linkDifferential(const std::vector<Pose>& poses);
double informationWeight(const Plane& row, const Options& opt);
Eigen::RowVectorXd row(const std::vector<Pose>& poses, int index, const Plane& m);
Selection select(const std::vector<Pose>& poses, const Data& data, int active, const Options& opt);
NormalEquations accumulate(const std::vector<Pose>& poses, const Data& data,
                           const Selection& selected, const Options& opt);
Correction schmidt(const Matrix& prior, const Vector& error,
                   const NormalEquations& eq, int fixed_dim);
}

class Filter {
public:
    using Matcher = std::function<Planes(const Pose&)>;

    explicit Filter(Options options = {});
    void initialize(const State& initial);
    void predict(double dt, const Vec& angular_velocity, const Vec& acceleration);
    Report update(double time, const Matcher& match, bool collect_points = false);

    const State& state() const { return x_; }
    const Matrix& covariance() const { return P_; }
    const std::vector<Frame>& history() const { return history_; }
    int activeCount() const { return active_; }
    const Options& options() const { return opt_; }

private:
    void slide(Frame current, Report& report);
    Options opt_;
    State x_;
    Matrix P_;
    std::vector<Frame> history_;
    int active_ = 0;
};
} // namespace lodestar
