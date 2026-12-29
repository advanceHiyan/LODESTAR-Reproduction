#include "lodestar/odometry.hpp"
#include <ros/ros.h>
#include <topic_tools/shape_shifter.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64MultiArray.h>
#ifdef LODESTAR_TF
#include <tf2_ros/transform_broadcaster.h>
#endif
#include <algorithm>
#include <stdexcept>

namespace lodestar {
namespace {
template<class T> T required(const ros::NodeHandle& nh,const std::string& key) {
    T result;
    if (!nh.getParam(key,result)) throw std::runtime_error("Missing or invalid parameter "+key);
    return result;
}
Config settings(const ros::NodeHandle& nh) {
    Config c;
    if (required<bool>(nh,"basic/extrinsic_cali"))
        throw std::runtime_error("This filter assumes known extrinsics");
    c.type=required<int>(nh,"preprocess/lidar_type");
    c.lines=required<int>(nh,"preprocess/scan_line");
    c.time_unit=required<int>(nh,"preprocess/timestamp_unit");
    c.hz=required<double>(nh,"preprocess/scan_rate");
    c.stride=required<int>(nh,"preprocess/point_filter_num");
    c.voxel=required<double>(nh,"preprocess/voxel_resol");
    c.blind=required<double>(nh,"preprocess/blind_dist");
    c.init_num=required<int>(nh,"preprocess/imu_init_num");
    c.box=required<double>(nh,"mapping/map_box_length");
    c.range=required<double>(nh,"mapping/lidar_range");
    c.publish=required<bool>(nh,"publish/scan_publish_en");
    c.dense=required<bool>(nh,"publish/dense_publish_en");
    c.visualize_tree=required<bool>(nh,"publish/ikd_visualize_en");
    c.effective=nh.param("publish/effective",false);
    auto& o=c.filter;
    o.mode=parseMode(nh.param<std::string>("mode","lodestar"));
    o.history=parseHistory(nh.param<std::string>("history_policy","repeat"));
    o.phase=nh.param("phase",0);
    o.audit_history=nh.param("audit_history",false);
    o.metric=parseMetric(nh.param<std::string>("localizability/metric","position"));
    o.normalize_rotation=nh.param("localizability/normalize_rotation",false);
    o.threshold=nh.param("localizability/cdn_thres",1.5);
    o.contribution=nh.param("localizability/contrib_thres",.8191);
    o.active=nh.param("active",2);
    o.fixed=nh.param("fixed",2);
    o.variance=required<double>(nh,"lio/laser_point_cov");
    o.iterations=required<int>(nh,"lio/max_iteration");
    o.noise.acc=required<double>(nh,"lio/acc_cov");
    o.noise.gyr=required<double>(nh,"lio/gyr_cov");
    o.noise.ba=required<double>(nh,"lio/b_acc_cov");
    o.noise.bg=required<double>(nh,"lio/b_gyr_cov");
    auto t=required<std::vector<double>>(nh,"lio/extrinsic_T");
    auto R=required<std::vector<double>>(nh,"lio/extrinsic_R");
    if (t.size()!=3 || R.size()!=9) throw std::runtime_error("Bad T or R size");
    c.extrinsic.p=Eigen::Map<Vec>(t.data());
    c.extrinsic.R=Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(R.data());
    c.validate();
    return c;
}

void sendCloud(const ros::Publisher& pub,const std_msgs::Header& header,
               const std::vector<Vec>& xyz,const Cloud* registered=nullptr) {
    if (!pub.getNumSubscribers()) return;
    sensor_msgs::PointCloud2 msg;
    msg.header=header;
    msg.height=1;
    sensor_msgs::PointCloud2Modifier m(msg);
    using F=sensor_msgs::PointField;
    m.setPointCloud2Fields(4,"x",1,F::FLOAT32,"y",1,F::FLOAT32,"z",1,F::FLOAT32,"intensity",1,F::FLOAT32);
    const size_t n=registered ? registered->size() : xyz.size();
    m.resize(n);
    if (n) {
        sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z"),s(msg,"intensity");
        for (size_t i=0; i<n; ++i,++x,++y,++z,++s) {
            const Vec& p=registered ? (*registered)[i].xyz : xyz[i];
            *x=p.x(); *y=p.y(); *z=p.z();
            *s=registered ? (*registered)[i].intensity : 0.f;
        }
    }
    pub.publish(msg);
}
} // namespace

class Node {
    ros::NodeHandle nh_{"/lodestar"};
    Config cfg_=settings(nh_);
    Odometry lio_{cfg_};
    Log log_{nh_.param<std::string>("log_name","")};
    std::string frame_=required<std::string>(nh_,"basic/map_frame");
    ros::Subscriber imu_, lidar_;
    ros::Publisher odom_, path_, cloud_, current_, active_, fixed_, tree_, stats_, timing_, sv_;
    nav_msgs::Path trail_;
    std::vector<uint8_t> buffer_;
    size_t count_=0;
#ifdef LODESTAR_TF
    tf2_ros::TransformBroadcaster tf_;
#endif
public:
    Node() {
        imu_=nh_.subscribe(required<std::string>(nh_,"basic/imu_topic"),5000,&Node::imu,this);
        lidar_=nh_.subscribe(required<std::string>(nh_,"basic/lid_topic"),256,&Node::scan,this);
        odom_=nh_.advertise<nav_msgs::Odometry>("/odometry",100);
        path_=nh_.advertise<nav_msgs::Path>("/path",2);
        cloud_=nh_.advertise<sensor_msgs::PointCloud2>("/cloud_registered",2);
        current_=nh_.advertise<sensor_msgs::PointCloud2>("/cloud_registered_effective",2);
        active_=nh_.advertise<sensor_msgs::PointCloud2>("/cloud_sw_effective",2);
        fixed_=nh_.advertise<sensor_msgs::PointCloud2>("/cloud_schmidt_effective",2);
        tree_=nh_.advertise<sensor_msgs::PointCloud2>("/saved_ikdtree",1);
        stats_=nh_.advertise<std_msgs::Float64MultiArray>("diagnostics",100);
        timing_=nh_.advertise<std_msgs::Float32>("/calc_time",100);
        sv_=nh_.advertise<geometry_msgs::Vector3>("/localizability",100);
        ROS_INFO_STREAM("LODESTAR reproduction: "<<lidar_.getTopic()<<" + "<<imu_.getTopic());
    }
private:
    void imu(const sensor_msgs::ImuConstPtr& msg) {
        const auto& w=msg->angular_velocity;
        const auto& a=msg->linear_acceleration;
        lio_.push(Imu{msg->header.stamp.toSec(),Vec(w.x,w.y,w.z),Vec(a.x,a.y,a.z)});
        drain();
    }
    void scan(const topic_tools::ShapeShifter::ConstPtr& msg) {
        const std::string type=cfg_.type==4 ? "livox_ros_driver/CustomMsg" : "sensor_msgs/PointCloud2";
        if (msg->getDataType()!=type) throw std::runtime_error("LiDAR expects "+type+", got "+msg->getDataType());
        buffer_.resize(msg->size());
        ros::serialization::OStream stream(buffer_.data(),buffer_.size());
        msg->write(stream);
        lio_.push(decodeScan(buffer_.data(),buffer_.size(),cfg_));
        drain();
    }
    void drain() {
        Output out;
        while (lio_.next(out)) {
            log_.write(out);
            if (out.stage=="updated" || out.stage=="seed" || out.stage=="imu_only") publish(out);
        }
    }
    void publish(const Output& out) {
        nav_msgs::Odometry msg;
        msg.header.stamp.fromSec(out.time);
        msg.header.frame_id=frame_;
        msg.child_frame_id="body";
        const auto& x=out.state;
        auto& p=msg.pose.pose.position;
        p.x=x.p.x(); p.y=x.p.y(); p.z=x.p.z();
        const auto q=Eigen::Quaterniond(x.R).normalized();
        auto& rot=msg.pose.pose.orientation;
        rot.x=q.x(); rot.y=q.y(); rot.z=q.z(); rot.w=q.w();
        // ROS pose covariance uses translation then fixed-axis rotation.
        Eigen::Matrix<double,6,6> order=Eigen::Matrix<double,6,6>::Zero();
        order.block<3,3>(0,3).setIdentity();
        order.block<3,3>(3,0)=x.R;
        Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> cov(msg.pose.covariance.data());
        cov=order*lio_.filter().covariance().topLeftCorner<6,6>()*order.transpose();
        const Vec v=x.R.transpose()*x.v;
        msg.twist.twist.linear.x=v.x(); msg.twist.twist.linear.y=v.y(); msg.twist.twist.linear.z=v.z();
        odom_.publish(msg);
#ifdef LODESTAR_TF
        geometry_msgs::TransformStamped tf;
        tf.header=msg.header;
        tf.child_frame_id=msg.child_frame_id;
        tf.transform.translation.x=p.x; tf.transform.translation.y=p.y; tf.transform.translation.z=p.z;
        tf.transform.rotation=rot;
        tf_.sendTransform(tf);
#endif
        if (count_++%5==0) {
            geometry_msgs::PoseStamped pose;
            pose.header=trail_.header=msg.header;
            pose.pose=msg.pose.pose;
            trail_.poses.push_back(pose);
            if (trail_.poses.size()>10000) trail_.poses.erase(trail_.poses.begin(),trail_.poses.begin()+1000);
            path_.publish(trail_);
            if (cfg_.visualize_tree && tree_.getNumSubscribers()) sendCloud(tree_,msg.header,lio_.mapPoints());
        }
        const auto& r=out.report;
        if (cfg_.publish) sendCloud(cloud_,msg.header,{},&out.registered);
        if (cfg_.effective) {
            sendCloud(current_,msg.header,r.current_points);
            sendCloud(active_,msg.header,r.active_points);
            sendCloud(fixed_,msg.header,r.fixed_points);
        }
        const auto& s=r.selection;
        std_msgs::Float64MultiArray d;
        d.data={out.time,s.current.chi,s.pruned.chi,s.final.chi,double(r.current_used),
                double(r.active_used),double(r.fixed_used),double(r.promoted),double(r.discarded),
                double(r.updated),double(r.active),double(r.fixed)};
        stats_.publish(d);
        geometry_msgs::Vector3 sv;
        sv.x=s.final.p[0]; sv.y=s.final.p[1]; sv.z=s.final.p[2];
        sv_.publish(sv);
        std_msgs::Float32 ms;
        ms.data=out.ms;
        timing_.publish(ms);
    }
};
} // namespace lodestar

int main(int argc,char** argv) {
    ros::init(argc,argv,"lodestar_node");
    try {
        lodestar::Node node;
        ros::spin();
    } catch (const std::exception& e) {
        ROS_FATAL_STREAM("LODESTAR stopped: "<<e.what());
        return 1;
    }
    return 0;
}
