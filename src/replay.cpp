#include "lodestar/odometry.hpp"
#include <iostream>
#include <stdexcept>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using namespace lodestar;
int main(int argc,char** argv) {
    try {
        if (argc!=2) throw std::runtime_error("Use scripts/replay.py --help");
#ifdef _WIN32
        _setmode(_fileno(stdin),_O_BINARY);
#endif
        std::ios::sync_with_stdio(false);
        std::cin.tie(nullptr);
        Config c;
        auto& o=c.filter;
        std::string version,mode,metric;
        std::cin>>version>>mode>>metric>>o.normalize_rotation>>o.active>>o.fixed
                >>o.threshold>>o.contribution>>o.iterations>>o.variance
                >>o.noise.gyr>>o.noise.acc>>o.noise.bg>>o.noise.ba
                >>c.type>>c.lines>>c.stride>>c.time_unit>>c.init_num>>c.hz
                >>c.blind>>c.voxel>>c.box>>c.range;
        for (int j=0; j<3; ++j) std::cin>>c.extrinsic.p[j];
        for (int i=0; i<3; ++i)
            for (int j=0; j<3; ++j) std::cin>>c.extrinsic.R(i,j);
        if (version=="LOD2") {
            std::string history;
            std::cin>>history>>o.phase>>o.audit_history;
            o.history=parseHistory(history);
        }
        if (!std::cin || (version!="LOD1" && version!="LOD2") || std::cin.get()!='\n')
            throw std::runtime_error("Bad replay configuration");
        o.mode=parseMode(mode);
        o.metric=parseMetric(metric);
        Odometry odometry(c);
        Log log(argv[1]);
        Output out;
        std::vector<uint8_t> buf;
        int frames=0, updates=0, imus=0, fixed=0, full=0, partial=0;
        double elapsed=0;
        while (true) {
            int tag=std::cin.get();
            if (tag==0) break;
            if (tag!=1 && tag!=2) throw std::runtime_error("Truncated replay stream");
            uint32_t n=0;
            std::cin.read(reinterpret_cast<char*>(&n),sizeof(n));
            if (n>256*1024*1024) throw std::runtime_error("Excessive message size");
            buf.resize(n);
            if (!std::cin.read(reinterpret_cast<char*>(buf.data()),n))
                throw std::runtime_error("Truncated message");
            if (tag==1) {
                odometry.push(decodeImu(buf.data(),n));
                ++imus;
            } else odometry.push(decodeScan(buf.data(),n,c));
            while (odometry.next(out)) {
                log.write(out);
                ++frames;
                if (out.report.updated) {
                    ++updates;
                    elapsed+=out.ms;
                    fixed+=out.report.fixed_used>0;
                    full+=out.report.promoted;
                    partial+=out.report.discarded;
                }
            }
        }
        std::cout<<mode<<" imu="<<imus<<" frames="<<frames<<" updated="<<updates
                 <<" pending="<<odometry.pending()<<" promoted="<<full<<" discarded="<<partial
                 <<" with_fixed_points="<<fixed<<" map="<<out.map_size
                 <<" mean_update_frame_ms="<<elapsed/std::max(updates,1)<<'\n';
        if (!updates) throw std::runtime_error("No lidar update. Check topics, timestamps and available scans.");
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<"Replay failed: "<<e.what()<<'\n';
        return 1;
    }
}
