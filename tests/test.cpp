#include "lodestar/odometry.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <cstring>

using namespace lodestar;
namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
void close(const Matrix& a, const Matrix& b, double tol, const char* message) {
    check(a.rows()==b.rows() && a.cols()==b.cols() && (a-b).norm()<tol,message);
}
void psd(const Matrix& p) {
    close(p,p.transpose(),1e-10,"covariance not symmetric");
    check(Eigen::SelfAdjointEigenSolver<Matrix>(p,Eigen::EigenvaluesOnly)
          .eigenvalues().minCoeff()>-1e-9,"negative covariance eigenvalue");
}

Planes axes(int x,int y,int z) {
    Planes out;
    int count[]={x,y,z};
    for (int k=0; k<3; ++k) {
        for (int i=0; i<count[k]; ++i) {
            const Vec n=Vec::Unit(k);
            out.push_back({n*2.,n,-2.,static_cast<int>(out.size())});
        }
    }
    return out;
}

void jacobians() {
    std::vector<Pose> prior(5), iter(5);
    std::vector<Planes> ms(5);
    detail::Data data;
    Selection selections;
    selections.keep.resize(5);
    for (int i=0; i<5; ++i) {
        prior[i]={expSO3(Vec(.22*i,-.04*i,.1)),Vec(i,.3*i,-.1*i)};
        iter[i]={prior[i].R*expSO3(Vec(.02,.01*i,-.01)),prior[i].p+Vec(.1*i,.02,-.03)};
        ms[i]={{Vec(1+i,-.7,3),Vec(.2,1,.8+i).normalized(),.35,0}};
        selections.keep[i].push_back(0);
        data.push_back(&ms[i]);
    }
    auto poses=detail::coupledPoses(prior,iter);
    Matrix H(5,42);
    Vector z(5);
    double err=0;
    for (int i=0; i<5; ++i) {
        const auto& m=ms[i][0];
        auto residual=[&](const auto& at){
            return m.normal.dot(detail::coupledPoses(prior,at)[i].transform(m.d))+m.b;
        };
        H.row(i)=detail::row(poses,i,m);
        z[i]=residual(iter);
        for (int j=0; j<5; ++j) {
            for (int k=0; k<6; ++k) {
                const double eps=1e-6;
                auto plus=iter, minus=iter;
                const Vec e=eps*Vec::Unit(k%3);
                if (k<3) {
                    plus[j].R=iter[j].R*expSO3(e);
                    minus[j].R=iter[j].R*expSO3(-e);
                } else {
                    plus[j].p+=e;
                    minus[j].p-=e;
                }
                double fd=(residual(plus)-residual(minus))/(2*eps);
                err=std::max(err,std::abs(fd-H(i,offset(j)+k)));
            }
        }
    }
    check(err<1e-7,"chain Jacobian");
    check(H.middleCols(6,12).isZero(),"non-pose columns");
    // The prior stores absolute clones. Independent measurement oracle:
    // perturb the actual pose in (8), without passing through (7) or lift.
    const Matrix D=detail::linkDifferential(poses);
    Matrix A=Matrix::Zero(5,42);
    for (int i=0;i<5;++i) {
        const Plane& m=ms[i][0];
        A.block<1,3>(i,offset(i))=m.d.cross(poses[i].R.transpose()*m.normal).transpose();
        A.block<1,3>(i,offset(i)+3)=m.normal.transpose();
    }
    close(H*D,A,1e-11,"Eq.9 and covariance use different error coordinates");
    const auto eq=detail::accumulate(poses,data,selections,.002);
    close(eq.info,A.transpose()*A/.002,1e-8,"compressed information");
    close(eq.grad,A.transpose()*z/.002,1e-8,"compressed gradient");

    // All five poses have a common translation error. The oldest point
    // must move by ONE copy, even when four interval errors are present.
    Vector shared=Vector::Zero(42);
    for(int i=0;i<5;++i) shared.segment<3>(offset(i)+3)=Vec::UnitZ();
    check((D*shared).tail(24).norm()<1e-14,"common shift became relative motion");
    const double nz=ms[4][0].normal.z();
    check(std::abs((H*shared)[4]-5*nz)<1e-12,"missing mixed-chart counterexample");
    check(std::abs((H*D*shared)[4]-nz)<1e-12,"common shift counted repeatedly");

    // Dense independent solve in the relative chart, converted to absolute
    // gain before the Schmidt projection. Include a singular clone prior.
    const Matrix L=Matrix::Random(42,27)*.05;
    const Matrix P=L*L.transpose(), C=.002*Matrix::Identity(5,5);
    const Matrix S=H*(D*P*D.transpose())*H.transpose()+C;
    Matrix K=S.ldlt().solve(H*D*P).transpose();
    check(K.topRows(6).rightCols(2).norm()>1e-5,"fixed points lost their effect");
    K.bottomRows(12).setZero();
    const Matrix I=Matrix::Identity(42,42), M=I-K*A;
    Vector e=Vector::Random(42)*.03;
    e.tail(12).setZero();
    const auto step=detail::schmidt(P,e,eq,12);
    close(step.delta,-K*z-M*e,1e-10,"gain mapped to wrong chart");
    close(step.covariance,M*P*M.transpose()+K*C*K.transpose(),1e-10,"clone posterior");
    std::cout<<"PASS eq.7-9 finite differences max="<<err
             <<", link to absolute, shared translation, dense Schmidt\n";
}

void schmidtReference() {
    // Include an exactly singular prior, nontrivial cross covariance, and
    // heterogeneous noise. Solve the dense measurement-space problem.
    for (int rank : {42,30}) {
        const Matrix L=Matrix::Random(42,rank)*.1;
        const Matrix P=L*L.transpose();
        const Matrix H=Matrix::Random(11,42);
        const Vector weights=Vector::LinSpaced(11,10.,50.);
        const Matrix C=weights.cwiseInverse().asDiagonal();
        const Vector z=Vector::Random(11);
        Vector d=Vector::Random(42)*.1;
        d.tail(12).setZero();
        const NormalEquations eq{H.transpose()*weights.asDiagonal()*H,H.transpose()*weights.asDiagonal()*z};
        auto out=detail::schmidt(P,d,eq,12);
        const Matrix S=H*P*H.transpose()+C;
        Matrix K=S.ldlt().solve(H*P).transpose();
        K.bottomRows(12).setZero();
        Matrix A=Matrix::Identity(42,42)-K*H;
        Matrix ref=A*P*A.transpose()+K*C*K.transpose();
        close(out.delta,-K*z-A*d,1e-10,"Schmidt gain mismatch");
        close(out.covariance,ref,1e-10,"Joseph mismatch");
        check(out.delta.tail(12).isZero(0),"fixed mean changed");
        check(out.covariance.bottomRightCorner(12,12)==P.bottomRightCorner(12,12),"Pff changed");
        check((out.covariance.topRightCorner(30,12)-P.topRightCorner(30,12)).norm()>1e-3,
              "missing cross update");
        psd(out.covariance);
        std::cout<<"PASS eq.4,5,10,11 dense Joseph rank="<<rank<<" error="<<(ref-out.covariance).norm()<<'\n';
    }
}

void selection() {
    Planes a=axes(0,9,9), b=axes(0,9,9), fixed=axes(15,15,15);
    detail::Data data{&a,&b,&fixed};
    Options opt;
    std::vector<Pose> poses(3);
    auto chosen=detail::select(poses,data,1,opt);
    check(std::isinf(chosen.pruned.chi),"singular geometry");
    check(chosen.candidates==15 && chosen.keep[2].size()==9,"shortest fixed prefix or strict boundary");
    check(std::abs(chosen.final.chi-std::sqrt(2.))<1e-12,"singular value ratio");
    for (int j : chosen.keep[2]) check(j<15,"incorrect fixed direction");
    for (auto& m : fixed) { m.normal=-m.normal; m.b=-m.b; }
    check(detail::select(poses,data,1,opt).keep==chosen.keep,"plane sign invariance");
    a=axes(18,9,9);
    check(detail::select(poses,data,1,opt).keep[2].empty(),"over-constrained healthy stack");
    // Paired oblique normals keep the covariance diagonal with distinct axes.
    a=axes(20,12,7);
    for (double sign : {1.,-1.}) {
        Vec n=Vec(1,sign,0).normalized();
        a.push_back({n,n,-1});
    }
    chosen=detail::select(poses,data,1,opt);
    check(chosen.keep[0].size()==39,"contribution pruning");
    opt.metric=Metric::Joint;
    check(std::isinf(detail::select(poses,data,1,opt).current.chi),"zero rotation block");
    std::cout<<"PASS eq.12-16 pruning, sign, rank, fixed points 9/15, chi inf -> "<<std::sqrt(2.)<<'\n';
}

void sliding() {
    Filter f;
    auto balanced=axes(30,30,30);
    auto corridor=axes(0,15,15);
    const Vec u(0,0,9.81);
    auto step=[&](int i,const Planes& ms){
        f.predict(.1,Vec::Zero(),u);
        Report r=f.update(.1*i,[&](const Pose&){return ms;},true);
        check(r.updated,"expected update");
        psd(f.covariance());
        return r;
    };
    step(1,balanced);
    const Matrix first=f.covariance();
    close(first.topRows(6),first.bottomRows(6),1e-13,"clone cross covariance");
    f.predict(.1,Vec::Zero(),u);
    close(f.covariance().block(3,18,3,6),first.block(3,18,3,6)+.1*first.block(6,18,3,6),
          1e-12,"IMU did not propagate cross covariance");
    step(2,balanced);
    check(step(3,corridor).promoted && step(4,corridor).promoted,"full slide");
    check(f.covariance().rows()==42 && f.activeCount()==2,"augmented state dimension");
    const Matrix old=f.covariance();
    const auto past=f.history();
    auto r=step(5,corridor);
    check(r.discarded && !r.promoted && r.fixed_used>0,"partial slide / fixed exploitation");
    check(r.fixed_points.size()==size_t(r.fixed_used) && r.selection.final.chi<1.5,"fixed diagnostics");
    close(f.covariance().bottomRightCorner(12,12),old.bottomRightCorner(12,12),1e-12,"fixed covariance drift");
    for (int i=2; i<4; ++i) check(f.history()[i].time==past[i].time,"lost retained anchor");
    auto before=f.covariance();
    const auto empty=f.update(.6,[](const Pose&){return Planes{};});
    check(!empty.updated && f.covariance()==before,"zero returns updated prior");
    for (int i=6; i<26; ++i) step(i,i%4 ? corridor : balanced);
    check(f.history().size()==4 && f.history()[2].time>past[2].time,"anchor eviction");
    f.initialize(State{});
    check(f.history().empty() && f.covariance().rows()==18,"history reset");
    std::cout<<"PASS propagation, full and partial slide, eviction, no-return, reset\n";
}

void modes() {
    const auto data=axes(10,10,10);
    for (auto mode : {Mode::Single,Mode::Prune,Mode::Sliding,Mode::Schmidt,Mode::Adaptive,Mode::Full}) {
        Options opt;
        opt.mode=mode;
        Filter f(opt);
        Report out;
        for (int i=0; i<7; ++i) {
            f.predict(.1,Vec::Zero(),Vec(0,0,9.81));
            out=f.update(i,[&](const Pose&){return data;});
        }
        const bool single=mode==Mode::Single || mode==Mode::Prune;
        check(f.covariance().rows()==(single ? 18 : 42),"mode dimension");
        if (mode==Mode::Sliding) check(out.active==4 && out.fixed==0,"SW mode");
        if (mode==Mode::Schmidt) check(out.fixed==4 && out.fixed_used==120,"Schmidt mode");
        if (mode==Mode::Adaptive) check(out.fixed_used==60,"adaptive mode");
        if (mode==Mode::Full) check(out.fixed_used==0,"healthy mode");
    }
    std::cout<<"PASS six modes\n";
}

void gravityPrior() {
    State s;
    s.g=Vec(.13,-.42,-.8).normalized()*9.81;
    Filter f;
    f.initialize(s);
    const Vec t=s.g.unitOrthogonal(), u=s.g.normalized().cross(t);
    Eigen::Matrix<double,3,2> J;
    const double eps=1e-5;
    for (int i=0;i<2;++i) {
        const Vec v=eps*(i ? u : t);
        J.col(i)=(expSO3(v)*s.g-expSO3(-v)*s.g)/(2*eps);
    }
    const Mat Pgg=f.covariance().block<3,3>(15,15);
    close(Pgg,1e-5*J*J.transpose(),1e-12,"S2 tangent covariance conversion");
    check((Pgg*s.g).norm()<1e-12,"initial gravity has radial variance");
    f.predict(.01,Vec::Zero(),-s.g);
    close(f.covariance().block<3,3>(6,15),.01*Pgg,1e-13,"gravity-velocity covariance");
    std::cout<<"PASS S2 angular to Cartesian gravity covariance and propagation\n";
}

void fastlioSchedule() {
    Options opt;
    opt.mode=Mode::Single;
    Filter f(opt);
    int searches=0;
    auto balanced=axes(5,4,3);
    auto match=[&](const Pose&){++searches; return balanced;};
    auto report=f.update(0.,match);
    check(report.updated && searches==2 && report.iterations==2,
          "verify convergence with a second match");
    // Repeated IEKF iterations consume this measurement only once.
    check(std::abs(f.covariance()(3,3)-opt.variance/(5+opt.variance))<1e-11,
          "same scan consumed twice");
    f.initialize(State{});
    searches=0;
    for (auto& m:balanced) m.b-=.1;
    report=f.update(.1,match);
    check(report.updated && searches==2 && report.iterations==3,
          "reuse neighbors before convergence");
    Plane plane{Vec::UnitX(),Vec::UnitX(),-1.,0,.1};
    Pose shifted;
    shifted.p.x()=.2;
    check(plane.accepts(Pose{}) && !plane.accepts(shifted),"stale plane gate");

    Config cfg;
    cfg.init_num=10;
    Odometry lio(cfg);
    for(int i=0;i<=40;++i)
        lio.push(Imu{i/200.,Vec(0.,0.,i<=20?.7:.01),Vec(0.,0.,9.81)});
    lio.push(Scan{0.,.1,{}});
    lio.push(Scan{.1,.2,{}});
    Output out;
    check(lio.next(out) && out.stage=="time_origin","first synchronized group");
    check(lio.next(out) && out.stage=="initialized" && std::abs(out.state.bg.z()-.01)<1e-12,
          "discarded group contaminated gyro mean");
    std::cout<<"PASS FAST-LIO2 synchronization, rematching and posterior count\n";
}

struct Wire : std::vector<uint8_t> {
    template<class T> void put(T x) {
        const auto p=reinterpret_cast<const uint8_t*>(&x);
        insert(end(),p,p+sizeof(x));
    }
    void field(const char* name, uint32_t off, uint8_t type) {
        put(uint32_t(std::strlen(name)));
        insert(end(),name,name+std::strlen(name));
        put(off); put(type); put(1u);
    }
    void header() { put(1u); put(1620000000u); put(0u); put(0u); }
};
void decoding() {
    Config c;
    for (int type=1;type<=4;++type) {
        c.type=type;
        Wire b;
        b.header();
        if (type==4) {
            b.put(uint64_t(0)); b.put(3u); b.put(0u); b.put(3u);
            for (int i=0;i<3;++i) {
                b.put(uint32_t(50000000*i));
                b.put(1.f+i); b.put(2.f); b.put(3.f);
                b.put(uint8_t(23)); b.put(uint8_t(16)); b.put(uint8_t(0));
            }
        } else {
            b.put(1u); b.put(2u); b.put(4u);
            b.field("x",0,7); b.field("y",4,7); b.field("z",8,7);
            if (type==1) b.field("time",12,7);
            if (type==2) b.field("t",12,6);
            if (type==3) b.field("timestamp",12,8);
            b.put(uint8_t(0)); b.put(20u); b.put(40u); b.put(40u);
            for (int i=0;i<2;++i) {
                b.put(1.f+i); b.put(2.f); b.put(3.f);
                if (type==1) { b.put(float(i*100000000)); b.put(0u); }
                if (type==2) { b.put(uint32_t(i*100000000)); b.put(0u); }
                if (type==3) b.put(1620000000.+.1*i);
            }
            b.put(uint8_t(1));
        }
        const Scan s=decodeScan(b.data(),b.size(),c);
        check(s.points.size()==2 && std::abs(s.end-1620000000.1)<1e-6,"sensor decoding");
        bool failed=false;
        try { decodeScan(b.data(),b.size()-8,c); }
        catch (const std::exception&) { failed=true; }
        check(failed,"truncated message accepted");
    }
    std::cout<<"PASS four ROS1 LiDAR wire formats, truncation handling\n";
}

void pipeline() {
    Config cfg;
    cfg.voxel=.15;
    cfg.publish=cfg.effective=true;
    cfg.init_num=5;
    Odometry lio(cfg);
    // Six patches at +-3 m. A return-free interval and then a corridor
    // removing the two faces perpendicular to x. No oracle planes are passed.
    Output out;
    int compensation=0, updates=0;
    for (int i=0; i<=300; ++i) {
        lio.push(Imu{i*.005,Vec::Zero(),Vec(0,0,9.81)});
    }
    for (int k=0; k<14; ++k) {
        Scan scan;
        scan.time=k*.1;
        scan.end=scan.time+.1;
        if (k!=12) {
            for (int a=(k>=7 && k<13 ? 1 : 0); a<3; ++a)
                for (int side : {-1,1})
                    for (int i=-7; i<=7; ++i)
                        for (int j=-7; j<=7; ++j) {
                            Vec p;
                            p[a]=side*3.;
                            p[(a+1)%3]=.25*i;
                            p[(a+2)%3]=.25*j;
                            scan.points.push_back({p,.003*(i+7),1.f});
                        }
        }
        lio.push(std::move(scan));
        check(lio.next(out),"sync failed");
        if (k==0) check(out.stage=="time_origin","first synchronized group was used");
        if (k==1) check(out.stage=="initialized","initialization after first group");
        if (k==2) check(out.stage=="seed","missing map seed");
        if (k==12) check(out.stage=="imu_only" && out.registered.empty(),"stale cloud");
        if (out.report.updated) {
            ++updates;
            compensation+=out.report.fixed_used>0;
        }
    }
    check(updates==10 && compensation>=1,"pipeline did not enter compensation");
    check(out.state.p.norm()<1e-7 && out.map_size>1000,"stationary trajectory");
    std::cout<<"PASS stationary room -> corridor -> dropout -> recovery, updates="<<updates
             <<" compensated="<<compensation<<" drift="<<out.state.p.norm()<<" m\n";
}
} // namespace
int main() {
    try {
        jacobians();
        schmidtReference();
        selection();
        sliding();
        modes();
        gravityPrior();
        fastlioSchedule();
        decoding();
        pipeline();
    } catch (const std::exception& e) {
        std::cerr<<"FAIL "<<e.what()<<'\n';
        return 1;
    }
    return 0;
}
