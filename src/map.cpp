// Adapted from the supplied FAST-LIO2 baseline, laserMapping.cpp and
// common_lib.h. Original copyright and redistribution terms in NOTICE.
#include "lodestar/odometry.hpp"
#include "ikd-Tree/ikd_Tree.h"
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace lodestar {
namespace {
using Tree = KD_TREE<MapPoint>;
using Points = Tree::PointVector;
MapPoint point(const Vec& x, float intensity=0) {
    return {float(x.x()),float(x.y()),float(x.z()),intensity};
}
Vec vec(const MapPoint& p) { return Vec(p.x,p.y,p.z); }
using Key = std::array<int,3>;
struct Hash {
    size_t operator()(const Key& v) const {
        return (size_t(v[0])*73856093u) ^ (size_t(v[1])*19349663u) ^ (size_t(v[2])*83492791u);
    }
};
struct Bucket {
    Vec sum=Vec::Zero();
    double intensity=0, dt=0;
    int count=0;
};
} // namespace

Cloud downsample(const Cloud& points, double voxel) {
    // Same centroid rule as VoxelGrid. Keep deterministic first-voxel order.
    std::unordered_map<Key,size_t,Hash> keys;
    std::vector<Bucket> bins;
    keys.reserve(points.size());
    bins.reserve(points.size());
    for (const auto& p : points) {
        Key key;
        for (int k=0; k<3; ++k) key[k]=static_cast<int>(std::floor(p.xyz[k]/voxel));
        const auto loc=keys.emplace(key,bins.size());
        if (loc.second) bins.emplace_back();
        auto& bin=bins[loc.first->second];
        bin.sum+=p.xyz;
        bin.intensity+=p.intensity;
        bin.dt+=p.dt;
        ++bin.count;
    }
    Cloud out;
    out.reserve(bins.size());
    for (const auto& b : bins)
        out.push_back({b.sum/b.count,b.dt/b.count,float(b.intensity/b.count)});
    return out;
}

struct Map::Impl {
    Tree tree;
    Config cfg;
    BoxPointType box{};
    std::vector<Points> neighbors;
    std::vector<uint8_t> matched;
    bool initialized=false;
    explicit Impl(const Config& c) : cfg(c) { tree.set_downsample_param(c.voxel); }
};

Map::Map(const Config& c) : impl_(new Impl(c)) {}
Map::~Map() = default;
bool Map::empty() const { return !impl_->tree.Root_Node || size()==0; }
int Map::size() const { return impl_->tree.validnum(); }

void Map::segment(const Vec& p) {
    const auto& c=impl_->cfg;
    auto& box=impl_->box;
    if (!impl_->initialized) {
        for (int i=0; i<3; ++i) {
            box.vertex_min[i]=p[i]-.5*c.box;
            box.vertex_max[i]=p[i]+.5*c.box;
        }
        impl_->initialized=true;
        return;
    }
    const double margin=1.5*c.range;
    const double move=std::max(.45*(c.box-2*margin),.5*c.range);
    std::vector<BoxPointType> remove;
    for (int i=0; i<3; ++i) {
        auto cut=box;
        if (p[i]-box.vertex_min[i]<=margin) {
            box.vertex_min[i]-=move;
            box.vertex_max[i]-=move;
            cut.vertex_min[i]=box.vertex_max[i];
        } else if (box.vertex_max[i]-p[i]<=margin) {
            box.vertex_min[i]+=move;
            box.vertex_max[i]+=move;
            cut.vertex_max[i]=box.vertex_min[i];
        } else continue;
        remove.push_back(cut);
    }
    if (!remove.empty() && !empty()) impl_->tree.Delete_Point_Boxes(remove);
    Points removed;
    impl_->tree.acquire_removed_points(removed);
}

void Map::build(const Pose& pose, const Cloud& scan) {
    Points init;
    init.reserve(scan.size());
    for (auto& p : scan) init.push_back(point(pose.transform(p.xyz),p.intensity));
    impl_->tree.Build(std::move(init));
}

Planes Map::match(const Pose& pose, const Cloud& scan) {
    // Nearest five, squared distance <= 5, 0.1 m plane tolerance and
    // FAST-LIO2 range-aware residual gate. Redo correspondences each iterate.
    constexpr int K=5;
    auto& near=impl_->neighbors;
    auto& valid=impl_->matched;
    near.resize(scan.size());
    valid.assign(scan.size(),0);
    Planes rows;
    rows.reserve(scan.size());
    std::vector<float> squared;
    for (int i=0; i<static_cast<int>(scan.size()); ++i) {
        const Vec& d=scan[i].xyz;
        const Vec world=pose.transform(d);
        impl_->tree.Nearest_Search(point(world),K,near[i],squared);
        if (near[i].size()<K || squared.back()>5) continue;
        Eigen::Matrix<double,K,3> A;
        for (int j=0; j<K; ++j) A.row(j)=vec(near[i][j]).transpose();
        const Vec normal=A.colPivHouseholderQr().solve(Eigen::Matrix<double,K,1>::Constant(-1.));
        const double norm=normal.norm();
        if (!(norm>1e-10) || !std::isfinite(norm)) continue;
        const Vec unit=normal/norm;
        const double b=1./norm;
        if (((A*unit).array()+b).abs().maxCoeff()>.1) continue;
        const double dist=std::abs(unit.dot(world)+b);
        const double range=(d-impl_->cfg.extrinsic.p).norm();
        if (range<=0 || 1.-.9*dist/std::sqrt(range)<=.9) continue;
        valid[i]=1;
        rows.push_back({d,unit,b,i});
    }
    return rows;
}

void Map::insert(const Pose& pose, const Cloud& scan, const Report& report) {
    Points add, direct;
    const double voxel=impl_->cfg.voxel;
    // Keep previously unseen surfaces for exploration. Matched points rejected
    // by DA-DE cannot re-enter through the mapping path.
    auto skip=impl_->matched;
    for (int i : report.map_indices) skip.at(i)=0;
    for (size_t i=0; i<scan.size(); ++i) {
        if (skip[i]) continue;
        const Vec w=pose.transform(scan[i].xyz);
        const auto p=point(w,scan[i].intensity);
        const auto& near=impl_->neighbors[i];
        if (!near.empty()) {
            const Vec center=((w/voxel).array().floor()+.5)*voxel;
            if (((vec(near[0])-center).cwiseAbs().array()>.5*voxel).all()) {
                direct.push_back(p);
                continue;
            }
            const double dist=(w-center).squaredNorm();
            if (near.size()>=5 && std::any_of(near.begin(),near.end(),[&](const auto& q) {
                    return (vec(q)-center).squaredNorm()<dist;
                })) continue;
        }
        add.push_back(p);
    }
    impl_->tree.Add_Points(add,true);
    impl_->tree.Add_Points(direct,false);
}

std::vector<Vec> Map::points() {
    Points storage;
    impl_->tree.flatten(impl_->tree.Root_Node,storage,NOT_RECORD);
    std::vector<Vec> out;
    out.reserve(storage.size());
    for (auto& p : storage) out.push_back(vec(p));
    return out;
}
} // namespace lodestar
