#include "loop_closure.h"
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <thread>

namespace fast_livo_backend {
using namespace std::chrono;
namespace {
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Pose = Eigen::Isometry3d;
using Vec = Eigen::Vector3d;
constexpr int rings = 20, sectors = 60;
constexpr double rad = M_PI / 180;
constexpr size_t queue_limit = 8;

struct Frame {
  uint64_t key;
  double time, travel;
  Pose pose;
  Cloud points;
  using Grid = Eigen::Matrix<float, rings, sectors>;
  Grid grid;
  Eigen::Matrix<float, rings, 1> signature;
  Eigen::Matrix3d level;

  Grid polar(const Pose &origin_from_key) const {
    Grid heights = Grid::Zero();
    for (const auto &q : points) {
      const Vec p = origin_from_key * q.getVector3fMap().cast<double>();
      const int i = int(p.head<2>().norm() / 2.0);
      if (i >= rings) continue;
      const int j = int((std::atan2(p.y(), p.x()) + M_PI) * sectors / (2*M_PI)) % sectors;
      heights(i,j) = std::max(heights(i,j), float(std::clamp(p.z()+3.0, 0.1, 12.0)));
    }
    heights.normalize();
    return heights;
  }

  void describe() {
    // Remove roll and pitch before searching cyclic sector shifts.
    const auto &r = pose.linear();
    level = Eigen::AngleAxisd(-std::atan2(r(1,0), r(0,0)), Vec::UnitZ()) * r;
    grid = polar(Pose(level));
    signature = grid.rowwise().mean();
    signature.normalize();
  }
};

struct Match {
  int candidates = 0, attempts = 0;
  double local_similarity = 0, plane_overlap = 0;
  bool recentered = false;
  uint64_t old_key = 0;
  double similarity = 0, ms = 0, overlap = 0, rmse = 0, ratio = 0;
  double correction = 0, angle = 0;
  Pose relative = Pose::Identity();
  const char *reason = "no_candidate";
};

void downsample(const Cloud::ConstPtr &input, Cloud &out, double voxel) {
  pcl::VoxelGrid<Point> filter;
  filter.setLeafSize(voxel, voxel, voxel);
  filter.setInputCloud(input);
  filter.filter(out);
}

bool prepare(const LoopScan &scan, const LoopOptions &opt, Frame &frame) {
  const auto &msg = *scan.cloud;
  if (msg.header.frame_id != "body" || msg.is_bigendian || msg.height != 1 ||
      !msg.width || msg.point_step < 12 || msg.row_step != uint64_t(msg.point_step)*msg.width ||
      msg.data.size() != msg.row_step) return false;
  for (const auto *name : {"x","y","z"}) {
    const auto field = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto &f) { return f.name == name; });
    if (field == msg.fields.end() || field->datatype != sensor_msgs::PointField::FLOAT32 ||
        field->count != 1 || field->offset > msg.point_step - 4) return false;
  }
  Cloud::Ptr input(new Cloud);
  pcl::fromROSMsg(msg, *input);
  input->erase(std::remove_if(input->begin(), input->end(), [](const Point &p) {
    return !p.getVector3fMap().allFinite() || p.getVector3fMap().squaredNorm() > 1600;
  }), input->end());
  if (input->size() < 50) return false;
  for (auto &p : *input)
    p.getVector3fMap() = (scan.key_from_scan * p.getVector3fMap().cast<double>()).cast<float>();
  Cloud filtered;
  downsample(input, filtered, opt.voxel_m);
  const size_t count = std::min(filtered.size(), size_t(opt.max_points));
  if (count < 50) return false;
  frame.points.reserve(count);
  for (size_t i=0; i<count; ++i) frame.points.push_back(filtered[i*filtered.size()/count]);
  frame.key = scan.key;
  frame.time = scan.time;
  frame.travel = scan.travel;
  frame.pose = scan.world_from_key;
  frame.describe();
  return true;
}

// Point-to-plane ICP, left perturbation in the old keyframe. Only reliable
// planar neighborhoods vote. Final overlap and RMSE use Euclidean distances.
void registerCloud(const Frame &cur, const Cloud::Ptr &target, const Pose &prior,
                   const Pose &descriptor, const LoopOptions &opt, Match &m) {
  if (target->size() < 50) { m.reason = "sparse"; return; }
  pcl::search::KdTree<Point>::Ptr tree(new pcl::search::KdTree<Point>);
  pcl::NormalEstimation<Point,pcl::Normal> ne;
  ne.setInputCloud(target);
  ne.setSearchMethod(tree);
  ne.setKSearch(10);
  pcl::PointCloud<pcl::Normal> normals;
  ne.compute(normals);
  std::vector<int> idx(1);
  std::vector<float> d2(1);
  auto nearest = [&](const Vec &p) {
    return tree->nearestKSearch(Point(p.x(),p.y(),p.z()),1,idx,d2) == 1;
  };
  auto cost = [&](const Pose &pose) {
    double sum = 0;
    for (size_t i=0; i<cur.points.size(); i+=5) {
      const Vec p = pose * cur.points[i].getVector3fMap().cast<double>();
      sum += nearest(p) ? std::min(9.f,d2[0]) : 9.f;
    }
    return sum;
  };
  Pose t = cost(descriptor) < cost(prior) ? descriptor : prior;
  bool converged = false;
  for (int iter=0; iter<35; ++iter) {
    Eigen::Matrix<double,6,6> H = Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,6,1> b = Eigen::Matrix<double,6,1>::Zero();
    const double radius = converged ? opt.inlier_dist_m :
        std::max(opt.inlier_dist_m, iter < 10 ? 3.0 : 1.0);
    double sum = 0;
    size_t hits = 0, votes = 0;
    for (const Point &q : cur.points) {
      const Vec p = t * q.getVector3fMap().cast<double>();
      if (!nearest(p) || d2[0] > radius*radius) continue;
      ++hits;
      sum += d2[0];
      const auto &normal = normals[idx[0]];
      const Vec n = normal.getNormalVector3fMap().cast<double>();
      if (!n.allFinite() || !(normal.curvature < 0.08f)) continue;
      ++votes;
      const double e = n.dot(p - (*target)[idx[0]].getVector3fMap().cast<double>());
      Eigen::Matrix<double,6,1> J;
      J << p.cross(n), n;
      const double w = std::min(1.0, 0.2 / std::max(std::abs(e),1e-9));
      H.noalias() += w * J * J.transpose();
      b.noalias() += (w * e) * J;
    }
    m.relative = t;
    m.overlap = double(hits) / cur.points.size();
    m.rmse = hits ? std::sqrt(sum/hits) : 0;
    m.plane_overlap = double(votes) / cur.points.size();
    if (votes < 40) { m.reason = "insufficient_normals"; return; }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(H.bottomRightCorner<3,3>());
    if (eig.info() != Eigen::Success) { m.reason = "unobservable"; return; }
    m.ratio = eig.eigenvalues()[0] / votes;
    if (!(m.ratio >= opt.min_normal_ratio)) {
      m.reason = "unobservable"; return;
    }
    if (converged) break;
    const auto ldlt = H.ldlt();
    if (ldlt.info()!=Eigen::Success || ldlt.vectorD().minCoeff() < 1e-8) {
      m.reason = "unobservable"; return;
    }
    const Eigen::Matrix<double,6,1> step = ldlt.solve(-b);
    if (!step.allFinite()) { m.reason = "invalid"; return; }
    const double a = step.head<3>().norm();
    if (a > 1e-12) t.prerotate(Eigen::AngleAxisd(a,step.head<3>()/a));
    t.pretranslate(step.tail<3>());
    if (iter >= 10 && iter < 34 && a < 0.001 && step.tail<3>().norm() < 0.005)
      converged = true;
  }
  m.correction = (m.relative.translation()-prior.translation()).norm();
  m.angle = Eigen::AngleAxisd(prior.linear().transpose()*m.relative.linear()).angle()/rad;
  if (!converged) m.reason = "nonconverged";
  else if (m.overlap < opt.min_inlier_ratio) m.reason = "overlap";
  else if (m.rmse > opt.max_fitness_score) m.reason = "fitness";
  else if (m.correction > opt.max_correction_m || m.angle > opt.max_rotation_deg)
    m.reason = "innovation";
  else m.reason = "accepted";
}

Match search(const std::deque<Frame> &frames, const Frame &cur, const LoopOptions &opt,
             size_t last_loop) {
  Match m;
  if (last_loop && frames.size()+1-last_loop < size_t(opt.min_loop_interval_keyframes)) {
    m.reason = "interval"; return m;
  }
  std::vector<std::pair<float,size_t>> ranked;
  for (size_t i=0; i<frames.size(); ++i) {
    const auto &f = frames[i];
    if (cur.time-f.time < opt.min_time_separation_s ||
        cur.travel-f.travel < opt.min_travel_distance_m ||
        (cur.pose.translation()-f.pose.translation()).norm() > opt.search_radius_m) continue;
    ranked.emplace_back((cur.signature-f.signature).squaredNorm(),i);
  }
  if (ranked.empty()) return m;
  m.candidates = ranked.size();
  // ponytail: linear radius scan and five ring keys suffice for thousands
  // of poses. Index the signatures for larger maps.
  const auto end = ranked.begin()+std::min<size_t>(5, ranked.size());
  std::partial_sort(ranked.begin(),end,ranked.end());
  size_t best = ranked.front().second;
  int shift = 0;
  for (auto it=ranked.begin(); it!=end; ++it) {
    const auto &grid = frames[it->second].grid;
    for (int s=0; s<sectors; ++s) {
      double score = 0;
      for (int j=0; j<sectors; ++j)
        score += cur.grid.col(j).dot(grid.col((j+s)%sectors));
      if (score > m.similarity) { m.similarity=score; best=it->second; shift=s; }
    }
  }
  // A translation changes both polar indices. Retry only failed proposals,
  // re-binning the source at the candidate's gravity-levelled origin. The
  // pose prior supplies yaw here, so no second cyclic rotation is applied.
  m.local_similarity = m.similarity;
  if (m.similarity < opt.min_similarity) {
    for (auto it=ranked.begin(); it!=end; ++it) {
      const auto &f = frames[it->second];
      const auto grid = cur.polar(Pose(f.level) * f.pose.inverse() * cur.pose);
      const double score = grid.cwiseProduct(f.grid).sum();
      if (score > m.similarity) {
        m.similarity = score;
        best = it->second;
        m.recentered = true;
      }
    }
  }
  const auto &old = frames[best];
  m.old_key = old.key;
  if (m.similarity < opt.min_similarity) { m.reason="descriptor"; return m; }
  Cloud::Ptr merged(new Cloud), target(new Cloud);
  const size_t half = opt.submap_half_window;
  for (size_t i=best>half ? best-half : 0; i<std::min(frames.size(),best+half+1); ++i) {
    const auto &f = frames[i];
    if (cur.time-f.time < opt.min_time_separation_s ||
        cur.travel-f.travel < opt.min_travel_distance_m) continue;
    const Pose local = old.pose.inverse() * f.pose;
    for (const auto &p : f.points) {
      const Vec q = local * p.getVector3fMap().cast<double>();
      merged->push_back(Point(q.x(),q.y(),q.z()));
    }
  }
  downsample(merged,*target,opt.voxel_m);
  const Pose prior = old.pose.inverse() * cur.pose;
  Pose descriptor = prior;
  if (!m.recentered)
    descriptor.linear() = old.level.transpose() *
        Eigen::AngleAxisd(2*M_PI*shift/sectors, Vec::UnitZ()) * cur.level;
  const auto start = steady_clock::now();
  ++m.attempts;
  registerCloud(cur,target,prior,descriptor,opt,m);
  m.ms = duration<double,std::milli>(steady_clock::now()-start).count();
  return m;
}
}  // namespace

void LoopOptions::validate() const {
  for (double v : {voxel_m,min_time_separation_s,min_travel_distance_m,search_radius_m,
                   min_similarity,inlier_dist_m,max_fitness_score,min_inlier_ratio,
                   min_normal_ratio,max_correction_m,max_rotation_deg,loop_rot_sigma,loop_trans_sigma})
    if (!(std::isfinite(v) && v>0)) throw std::invalid_argument("invalid loop_closure threshold");
  if (voxel_m < 0.05 || max_points < 50 || max_points > 2500 || min_similarity > 1 ||
      min_inlier_ratio > 1 || min_normal_ratio > 1./3 || submap_half_window < 0 ||
      submap_half_window > 20 || min_loop_interval_keyframes < 1)
    throw std::invalid_argument("invalid loop_closure size, ratio or interval");
}

struct LoopClosure::Worker {
  LoopOptions opt;
  std::mutex mutex;
  std::condition_variable ready;
  std::deque<LoopScan> queue;
  std::deque<Frame> frames;
  std::vector<LoopEdge> edges;
  std::atomic<size_t> dropped{0};
  bool stopping = false;
  std::ofstream log;
  std::thread thread;
  size_t last_loop = 0, accepted = 0, memory = 0;

  void run() {
    for (;;) {
      LoopScan scan;
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock,[&]{return stopping || !queue.empty();});
        if (queue.empty()) return;
        scan = std::move(queue.front());
        queue.pop_front();
      }
      Match m;
      try {
        Frame f;
        if (!prepare(scan,opt,f)) m.reason = "invalid_cloud";
        else {
          m = search(frames,f,opt,last_loop);
          // A prior-centred proposal or a match supported chiefly by nonplanes
          // adds correlated evidence. In a GNSS-anchored graph do not spend the
          // loop interval on such a supplement below unit RMS whitened innovation.
          // This is a graph redundancy check after Euclidean ICP validation.
          const bool supplemental = m.recentered || m.plane_overlap < opt.min_inlier_ratio;
          if (scan.has_gnss_factors && supplemental && std::string(m.reason) == "accepted") {
            // Three translation and three rotation components share two sigmas.
            const double whitened = std::hypot(m.correction / opt.loop_trans_sigma,
                                               m.angle * rad / opt.loop_rot_sigma);
            if (whitened / std::sqrt(6.0) < 1.0) m.reason = "redundant";
          }
          memory += sizeof(Frame)+f.points.points.capacity()*sizeof(Point);
          frames.push_back(std::move(f));
          if (std::string(m.reason)=="accepted") {
            std::lock_guard<std::mutex> lock(mutex);
            edges.push_back({m.old_key,scan.key,m.relative});
            last_loop = frames.size();
            ++accepted;
          }
        }
      } catch (const std::exception &) { m.reason = "worker_error"; }
      if (log.is_open()) {
        const Eigen::Quaterniond q(m.relative.linear());
        log << std::setprecision(17) << scan.time << ',' << scan.key << ',' << m.old_key << ','
            << m.candidates << ',' << m.similarity << ',' << m.reason << ',' << accepted << ','
            << m.attempts << ',' << m.ms << ',' << m.overlap << ',' << m.rmse << ',' << m.ratio
            << ',' << m.correction << ',' << m.angle;
        for (int i=0; i<3; ++i) log << ',' << m.relative.translation()[i];
        log << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
            << ',' << memory << ',' << dropped.load() << ',' << m.local_similarity
            << ',' << m.recentered << ',' << m.plane_overlap << '\n';
        log.flush();
      }
    }
  }
};

LoopClosure::LoopClosure(const LoopOptions &opt, const std::string &path) : worker_(new Worker) {
  opt.validate();
  worker_->opt = opt;
  if (!path.empty()) {
    worker_->log.open(path);
    if (!worker_->log) throw std::runtime_error("cannot open "+path);
    worker_->log << "stamp,current_key,old_key,candidates,similarity,decision,accepted_total,"
        "icp_attempts,icp_ms,overlap,rmse_m,normal_ratio,correction_m,rotation_deg,"
        "tx,ty,tz,qx,qy,qz,qw,history_bytes,dropped_total,local_similarity,recentered,plane_overlap\n";
  }
  worker_->thread = std::thread(&Worker::run,worker_.get());
}
LoopClosure::~LoopClosure() { stop(); }
void LoopClosure::stop() {
  auto &w = *worker_;
  {
    std::lock_guard<std::mutex> lock(w.mutex);
    w.stopping = true;
  }
  w.ready.notify_one();
  if (w.thread.joinable()) w.thread.join();
}
bool LoopClosure::submit(LoopScan scan) {
  auto &w = *worker_;
  {
    std::lock_guard<std::mutex> lock(w.mutex);
    if (w.stopping || !scan.cloud || w.queue.size() >= queue_limit) { ++w.dropped; return false; }
    w.queue.push_back(std::move(scan));
  }
  w.ready.notify_one();
  return true;
}
std::vector<LoopEdge> LoopClosure::takeEdges() {
  std::vector<LoopEdge> result;
  std::lock_guard<std::mutex> lock(worker_->mutex);
  result.swap(worker_->edges);
  return result;
}
}  // namespace fast_livo_backend

