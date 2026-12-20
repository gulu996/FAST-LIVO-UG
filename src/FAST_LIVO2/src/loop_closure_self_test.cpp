#include "rtk_fixed_lag_backend.h"
#include <sensor_msgs/point_cloud2_iterator.h>
#include <boost/make_shared.hpp>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace fast_livo_backend {
namespace {
using Pose = Eigen::Isometry3d;
void check(bool ok, const char *why) {
  if (!ok) throw std::runtime_error(why);
}

sensor_msgs::PointCloud2Ptr scene(int planes, const Pose &sensor, double scale = 1) {
  auto msg = boost::make_shared<sensor_msgs::PointCloud2>();
  msg->header.frame_id = "body";
  msg->height = 1;
  sensor_msgs::PointCloud2Modifier mod(*msg);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(planes*27*27);
  sensor_msgs::PointCloud2Iterator<float> it(*msg,"x");
  for (int k=0; k<planes; ++k)
    for (int i=-13; i<=13; ++i)
      for (int j=-13; j<=13; ++j) {
        const double x = i*0.4, y = j*0.4;
        Eigen::Vector3d p(x,y,-2);
        if (k==1) p = {x,-5.7,y+2.4};
        if (k==2) p = {6.2,x,y+2.4};
        p = sensor.inverse() * (scale*p);
        for (int axis=0; axis<3; ++axis) it[axis] = p[axis];
        ++it;
      }
  return msg;
}
}  // namespace

struct RtkFixedLagBackendSelfTestAccess {
  static void run() {
    RtkFixedLagBackend b;
    auto &c = b.config_;
    check(c.graph_mode=="fixed_lag" && !c.loop.enable, "unsafe solver default");
    c.save_results = c.save_text_log = c.enable = false;
    c.graph_mode = "global_isam2";
    c.loop.enable = c.livo_continuous_time_noise_en = true;
    c.max_active_states = 2;
    // Synthetic random walk with 2 m / 15 deg standard deviation over 100 s.
    c.livo_translation_sigma_per_sqrt_s_m = 0.2;
    c.livo_rotation_sigma_per_sqrt_s_rad = M_PI/120;
    b.gnss_factor_enabled_ = false;
    b.alignment_.valid = true;
    b.loops_.reset(new LoopClosure(c.loop,""));
    const auto send = [&](int time, const Pose &pose) {
      auto odom = boost::make_shared<nav_msgs::Odometry>();
      odom->header.stamp = ros::Time(time,0);
      odom->pose.pose = b.poseToMessage(gtsam::Pose3(pose.matrix()));
      b.rawOdomCallback(odom);
    };
    const Pose identity = Pose::Identity();
    Pose truth = identity;
    truth.translation() << 0.5, -0.3, 0.1;
    truth.linear() = Eigen::AngleAxisd(0.1,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Pose drift = truth;
    drift.translation().x() += 2;
    drift.rotate(Eigen::AngleAxisd(M_PI/12,Eigen::Vector3d::UnitZ()));
    auto old = scene(3,identity), current = scene(3,truth);
    old->header.stamp = ros::Time(1,0);
    b.cloudCallback(old);  // cloud first
    send(1,identity);
    Pose far = identity;
    far.translation().x() = 20;
    send(51,far);
    send(101,drift);
    current->header.stamp = ros::Time(101,0);
    b.cloudCallback(current);  // odometry first
    b.loops_->stop();
    check(b.isam2_ && !b.smoother_ && !b.backend_halted_ && b.keyframes_.size()==3 &&
          !b.gnss_factor_count_ && !b.uwb_factor_count_ && b.livo_factor_count_==2,
          "global history or pure LIVO bootstrap");
    const auto before = b.graphPose(b.keyframes_.back().key);
    b.applyLoops();
    check(b.loop_factors_==1, "missing loop");
    const auto after = b.graphPose(b.keyframes_.back().key);
    const auto error = [&](const gtsam::Pose3 &pose) {
      return (pose.translation()-truth.translation()).norm();
    };
    std::cout << "2 m drift before=" << error(before) << " after=" << error(after) << std::endl;
    check(error(before)>1.99 && error(after)<0.6 && b.graphCovariance(b.keyframes_.front().key).allFinite(),
          "loop did not correct drift or discarded old key");

    // Feed fresh 3D ranges into the same graph after the nonlocal correction.
    c.uwb_factor_backend_en = true;
    auto ranges = boost::make_shared<uwb_serial_driver::UwbRangeArray>();
    ranges->header.stamp = current->header.stamp;
    ranges->timestamp_source = ranges->DEVICE_TIME_MAPPED_LOCAL;
    ranges->timestamp_uncertainty_ns = 1000000;
    ranges->round_sequence = 1;
    for (int i=0; i<3; ++i) {
      const Eigen::Vector3d anchor = 5 * Eigen::Vector3d::Unit(i);
      c.uwb_anchors[i] = {i,true,anchor,0};
      uwb_serial_driver::UwbRange range;
      range.anchor_id = i;
      range.valid = true;
      range.raw_range_m = (truth.translation()-anchor).norm();
      ranges->ranges.push_back(range);
    }
    b.uwbRangeCallback(ranges);
    check(!b.backend_halted_ && b.uwb_factor_count_==3 && !b.gnss_factor_count_ &&
          b.loop_factors_==1 && b.isam2_->getFactorsUnsafe().size()==7,
          "UWB and loop factors must share the same global graph");

    const std::string path = "/tmp/loop_check_"+std::to_string(getpid())+".csv";
    auto match = [&](const sensor_msgs::PointCloud2Ptr &first,
                     const sensor_msgs::PointCloud2Ptr &last, double travel=40) {
      LoopClosure worker(c.loop,path);
      check(worker.submit({1,1,0,identity,identity,first}) &&
            worker.submit({2,101,travel,drift,identity,last}), "submit");
      worker.stop();
      worker.stop();
      check(!worker.submit({3,150,50,drift,identity,last}), "submission after stop");
      return worker.takeEdges();
    };
    const auto good = match(old,current);
    check(good.size()==1 && (good[0].old_from_current.matrix()-truth.matrix()).norm()<0.03,
          "wrong registration direction or inaccurate ICP");
    check(match(old,current,5).empty(), "travel gate");
    for (double scale : {0.35,1.8,2.5})
      check(match(old,scene(3,truth,scale)).empty(), "false match");
    for (int planes : {1,2}) {
      check(match(scene(planes,identity),scene(planes,truth)).empty(), "degenerate geometry accepted");
      std::ifstream csv(path);
      std::string line;
      for (int i=0;i<3;++i) std::getline(csv,line);
      check(line.find("unobservable")!=std::string::npos, "geometry gate not exercised");
    }
    const auto verify = [&](const sensor_msgs::PointCloud2Ptr &scan, const Pose &pose) {
      LoopClosure worker(c.loop,path);
      worker.submit({1,1,0,identity,identity,old});
      worker.submit({2,101,40,pose,identity,scan});
      worker.stop();
      check(worker.takeEdges().size()==1, "expected a geometric match");
      std::ifstream csv(path);
      std::string line;
      for (int i=0;i<3;++i) std::getline(csv,line);
      std::istringstream row(line);
      std::vector<std::string> cols;
      while (std::getline(row,line,',')) cols.push_back(line);
      return cols;
    };
    Pose tilted = identity;
    tilted.rotate(Eigen::AngleAxisd(0.45,Eigen::Vector3d::UnitY()));
    tilted.rotate(Eigen::AngleAxisd(-0.35,Eigen::Vector3d::UnitX()));
    const auto levelled = verify(scene(3,tilted),tilted);
    check(std::stod(levelled.at(23)) > 0.85, "roll/pitch changed the local descriptor");
    Pose shifted = identity;
    shifted.translation() << 8.0, 4.0, 0.0;
    const auto translated = verify(scene(3,shifted),shifted);
    check(translated.at(24)=="1" && std::stod(translated.at(23)) < c.loop.min_similarity,
          "common-origin descriptor retry was not exercised");

    // A volumetric canopy is a valid Euclidean match but a poor normal source.
    sensor_msgs::PointCloud2Modifier mod(*old);
    const auto walls = old->width;
    mod.resize(walls + 16*16*16);
    sensor_msgs::PointCloud2Iterator<float> it(*old,"x");
    it += walls;
    for (int i=0; i<16*16*16; ++i,++it) {
      it[0] = -4.f + (i%16)*0.5f;
      it[1] = -4.f + ((i/16)%16)*0.5f;
      it[2] = 6.f + (i/256)*0.5f;
    }
    const auto mixed = verify(old,identity);
    check(std::stod(mixed.at(9)) >= c.loop.min_inlier_ratio &&
          std::stod(mixed.at(25)) < c.loop.min_inlier_ratio &&
          std::stod(mixed.at(11)) >= c.loop.min_normal_ratio,
          "Euclidean overlap must be independent of normal votes");
    // A redundant GNSS-backed match must not consume the interval or hide
    // the very next geometrically valid correction above the noise floor.
    LoopClosure anchored(c.loop,"");
    Pose displaced = identity;
    // Each translation component is below sigma but their norm exceeds it.
    displaced.translation().setConstant(0.15);
    anchored.submit({1,1,0,identity,identity,old,true});
    anchored.submit({2,101,40,identity,identity,old,true});
    anchored.submit({3,102,41,displaced,identity,old,true});
    displaced.translation() << 0.6, 0.0, 0.0;
    anchored.submit({4,103,42,displaced,identity,old,true});
    anchored.stop();
    const auto edges = anchored.takeEdges();
    check(edges.size()==1 && edges.front().current_key==4, "redundant supplemental edge consumed interval");
    std::remove(path.c_str());
    for (int i=0; i<20; ++i) {
      LoopClosure worker(c.loop,"");
      auto cloud = scene(1,identity);
      boost::weak_ptr<const sensor_msgs::PointCloud2> weak(cloud);
      worker.submit({1,1,0,identity,identity,cloud});
      cloud.reset();
      worker.stop();
      check(weak.expired(), "scan buffer retained after shutdown");
    }
  }
};
}  // namespace fast_livo_backend

int main() {
  ros::Time::init();
  try {
    fast_livo_backend::RtkFixedLagBackendSelfTestAccess::run();
    std::cout << "loop_closure_self_test PASS\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "loop_closure_self_test FAIL " << e.what() << '\n';
    return 1;
  }
}

