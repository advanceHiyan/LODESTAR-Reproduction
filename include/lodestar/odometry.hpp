#pragma once
#include "lodestar/filter.hpp"
#include <deque>
#include <memory>
#include <fstream>

namespace lodestar {
struct Config {
    Options filter;
    Pose extrinsic; // IMU from LiDAR
    int type = 1, lines = 16, stride = 1, time_unit = 3, init_num = 10;
    double hz = 10, blind = .5, voxel = .3, box = 1000, range = 150;
    bool dense = false, publish = false, visualize_tree = false, effective = false;
    void validate();
};

struct Imu { double time; Vec gyro, acc; };
struct Point { Vec xyz; double dt; float intensity; };
using Cloud = std::vector<Point>;
struct Scan { double time = 0, end = 0; Cloud points; };

// Consume the same ROS1 wire messages in the node and the offline player.
Imu decodeImu(const uint8_t* buf, size_t len);
Scan decodeScan(const uint8_t* buf, size_t len, const Config& config);
Cloud downsample(const Cloud& points, double voxel);

class Map {
public:
    explicit Map(const Config& config);
    ~Map();
    bool empty() const;
    int size() const;
    void segment(const Vec& position);
    void build(const Pose& pose, const Cloud& scan);
    Planes match(const Pose& pose, const Cloud& scan);
    void insert(const Pose& pose, const Cloud& scan, const Report& report);
    std::vector<Vec> points();
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct Output {
    double time = 0, ms = 0;
    State state;
    Report report;
    int raw = 0, down = 0, map_size = 0;
    std::string stage;
    Cloud registered;
};

class Odometry {
public:
    explicit Odometry(Config config);
    void push(Imu sample);
    void push(Scan scan);
    bool next(Output& out);
    const Filter& filter() const { return filter_; }
    std::vector<Vec> mapPoints() { return map_.points(); }
    size_t pending() const { return scans_.size(); }
private:
    bool initialize(double until);
    Cloud compensate(const Scan& scan);
    Config cfg_;
    Filter filter_;
    Map map_;
    std::deque<Imu> imu_;
    std::deque<Scan> scans_;
    double end_ = -inf, last_scan_ = -inf;
    double scale_ = 1;
    bool initialized_ = false;
};

class Log {
public:
    explicit Log(const std::string& prefix);
    void write(const Output& out);
private:
    std::ofstream trajectory_, stats_;
};
} // namespace lodestar
