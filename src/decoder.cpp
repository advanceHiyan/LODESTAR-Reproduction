#include "lodestar/odometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <unordered_map>

namespace lodestar {
namespace {
struct Reader {
    const uint8_t* p;
    size_t remaining;
    const uint8_t* take(size_t n) {
        if (n>remaining) throw std::runtime_error("Truncated ROS1 message");
        auto ptr = p;
        p += n;
        remaining -= n;
        return ptr;
    }
    template<class T> T get() {
        T x;
        std::memcpy(&x,take(sizeof(x)),sizeof(x));
        return x;
    }
    std::string str() {
        const auto n = get<uint32_t>();
        return std::string(reinterpret_cast<const char*>(take(n)),n);
    }
    double header() {
        take(4);
        double t = get<uint32_t>();
        t += 1e-9*get<uint32_t>();
        str();
        return t;
    }
    Vec vec() {
        Vec v;
        for (int i=0; i<3; ++i) v[i] = get<double>();
        return v;
    }
};
struct Field {
    uint32_t off = 0;
    uint8_t type = 0;
    double read(const uint8_t* p, size_t step) const {
        if (type==0) return 0;
        if (off>=step) throw std::runtime_error("PointField offset beyond point_step");
        Reader r{p+off,step-off};
        switch (type) {
            case 1: return r.get<int8_t>();
            case 2: return r.get<uint8_t>();
            case 3: return r.get<int16_t>();
            case 4: return r.get<uint16_t>();
            case 5: return r.get<int32_t>();
            case 6: return r.get<uint32_t>();
            case 7: return r.get<float>();
            case 8: return r.get<double>();
            default: throw std::runtime_error("Unsupported PointField type");
        }
    }
};
bool valid(const Vec& p,const Config& c) {
    return p.allFinite() && p.squaredNorm()>c.blind*c.blind && p.norm()<1e5;
}

void livox(Reader& r, const Config& c, Scan& s) {
    // livox_ros_driver/CustomMsg. Offsets are ns, regardless of PC2 time_unit.
    r.take(8);
    const auto count = r.get<uint32_t>();
    r.take(4);
    if (count!=r.get<uint32_t>() || count>r.remaining/19)
        throw std::runtime_error("Invalid Livox point count");
    s.points.reserve(count/c.stride+1);
    int good = 0;
    Vec prev = Vec::Zero();
    for (uint32_t i=0; i<count; ++i) {
        double t = 1e-9*r.get<uint32_t>();
        Vec d;
        for (int j=0; j<3; ++j) d[j] = r.get<float>();
        const auto intensity = r.get<uint8_t>();
        const int tag = r.get<uint8_t>() & 0x30;
        const int line = r.get<uint8_t>();
        if (!i || line>=c.lines || (tag!=0x10 && tag!=0) || ++good%c.stride) continue;
        if ((d-prev).cwiseAbs().maxCoeff()>1e-7 && valid(d,c))
            s.points.push_back({d,t,static_cast<float>(intensity)});
        prev = d;
    }
}

void pointCloud(Reader& r, const Config& c, Scan& s) {
    const auto h = r.get<uint32_t>(), w = r.get<uint32_t>(), nf = r.get<uint32_t>();
    std::unordered_map<std::string,Field> fields;
    for (uint32_t i=0; i<nf; ++i) {
        const auto name = r.str();
        Field f{r.get<uint32_t>(),r.get<uint8_t>()};
        r.take(4);
        fields[name] = f;
    }
    if (r.get<uint8_t>()!=0) throw std::runtime_error("Big-endian PointCloud2 unsupported");
    const auto step = r.get<uint32_t>(), row = r.get<uint32_t>(), bytes = r.get<uint32_t>();
    if (!step || uint64_t(w)*step>row || uint64_t(h)*row>bytes)
        throw std::runtime_error("Invalid PointCloud2 geometry");
    const auto* buf = r.take(bytes);
    if (!w || !h) return;
    const auto x = fields.at("x"), y = fields.at("y"), z = fields.at("z");
    auto intensity = fields["intensity"];
    if (!intensity.type) intensity = fields["reflectivity"];
    const auto ring = fields["ring"];
    Field stamp;
    for (const auto& key : {"t","time","timestamp","offset_time"}) {
        if (fields.count(key)) { stamp = fields.at(key); break; }
    }
    const double scale[] = {1.,1e-3,1e-6,1e-9};
    const auto at = [&](size_t i) { return buf+(i/w)*row+(i%w)*step; };
    const size_t total = size_t(w)*h;
    const double first = stamp.read(buf,step);
    const bool absolute = stamp.type==8 && first>1e8 && std::abs(first-s.time)<5.;
    double unit = absolute ? 1. : scale[c.time_unit];
    // Some VLP/Pandar converters store floating point relative seconds
    // even when the supplied YAML says ns. Never silently collapse a scan
    // of e.g. 0.1 seconds into 1e-10 seconds (below epoch precision).
    if (!absolute && unit<1. && (stamp.type==7 || stamp.type==8)) {
        double hi=0.;
        for (size_t i=0; i<total; ++i) hi=std::max(hi,stamp.read(at(i),step));
        if (hi>.25/c.hz && hi<2./c.hz) {
            static bool warned=false;
            if (!warned)
                std::cerr<<"PointCloud2 offsets appear to be seconds. Overriding timestamp_unit.\n";
            warned=true;
            unit=1.;
        }
    }
    const bool yaw_time = c.type==1 && ring.type &&
                          (!stamp.type || stamp.read(at(total-1),step)<=0);
    std::vector<double> start(c.lines,inf), previous(c.lines,0.);
    s.points.reserve(total/c.stride+1);
    for (size_t i=0; i<total; ++i) {
        const auto* p = at(i);
        Vec d(x.read(p,step),y.read(p,step),z.read(p,step));
        if (!d.allFinite()) continue;
        double dt = stamp.read(p,step)*unit;
        if (absolute) dt -= first;
        if (yaw_time) {
            const double channel = ring.read(p,step);
            if (!(channel>=0 && channel<c.lines)) continue;
            const int k = static_cast<int>(channel);
            const double yaw = std::atan2(d.y(),d.x())*57.29577951308232;
            if (start[k]==inf) { start[k]=yaw; continue; }
            dt = (start[k]-yaw+(yaw>start[k] ? 360. : 0.))/(361.*c.hz);
            if (dt<previous[k]) dt += 1./c.hz;
            previous[k] = dt;
        }
        if (i%c.stride || !valid(d,c) || !std::isfinite(dt)) continue;
        if (dt<-.01 || dt>3./c.hz)
            throw std::runtime_error("Unexpected point time, check timestamp_unit and scan_rate");
        s.points.push_back({d,std::max(0.,dt),static_cast<float>(intensity.read(p,step))});
    }
    if (absolute) s.time = first;
}
} // namespace

Imu decodeImu(const uint8_t* buf, size_t len) {
    Reader r{buf,len};
    double t = r.header();
    r.take((4+9)*sizeof(double));
    Vec gyro = r.vec();
    r.take(9*sizeof(double));
    return {t,gyro,r.vec()};
}

Scan decodeScan(const uint8_t* buf, size_t len, const Config& config) {
    Reader r{buf,len};
    Scan scan;
    scan.time = r.header();
    if (config.type==4) livox(r,config,scan);
    else pointCloud(r,config,scan);
    double duration = 0;
    for (auto& p : scan.points) duration = std::max(duration,p.dt);
    if (duration>3./config.hz) throw std::runtime_error("Invalid scan duration");
    scan.end = scan.time + (duration>0 ? duration : 1./config.hz);
    if (duration==0)
        for (auto& p : scan.points) p.dt = scan.end-scan.time;
    return scan;
}
} // namespace lodestar
