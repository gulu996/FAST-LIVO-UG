// Offline scalar graph. The selector owns raw event identity and geometry.
#include <gtsam/base/VectorSpace.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
// Default research gates and fixed-lag settings. The scalar prior anchors
// only the gauge to the first LIO station; UWB never measures absolute station.
constexpr double kLag = 20., kInitialSigma = .001;
constexpr double kNis = 9., kHuber = 2.5, kMaxResidual = 6.;
const double kMissing = std::numeric_limits<double>::quiet_NaN();
using Edge = gtsam::BetweenFactor<double>;
using Noise = gtsam::noiseModel::Isotropic;
using Clock = std::chrono::steady_clock;

struct Row {
  double t, lio, motion_sigma;
  long long start;
  double delta, uwb_sigma;
};

struct Update {
  std::string decision = "NO_PROPOSAL";
  double prefit = kMissing, postfit = kMissing, variance = kMissing;
  double nis = kMissing, weight = kMissing, estimate = 0., ms = 0.;
  size_t nodes = 0, ranges = 0, added = 0;
};

class ScalarGraph {
 public:
  ScalarGraph(double nis = kNis, double huber = kHuber, double residual = kMaxResidual)
      : nis_(nis), huber_(huber), max_residual_(residual) {
    if (!std::isfinite(nis_) || nis_ <= 0. || !std::isfinite(huber_) || huber_ <= 0. ||
        !std::isfinite(max_residual_) || max_residual_ <= 0.)
      throw std::invalid_argument("scalar graph gates must be finite and positive");
  }

  Update append(const Row& r) {
    const auto begin = Clock::now();
    if (!std::isfinite(r.t) || !std::isfinite(r.lio) ||
        !std::isfinite(r.motion_sigma) || r.motion_sigma <= 0. ||
        (index_ && r.t <= previous_time_))
      throw std::invalid_argument("invalid pose, time order, or motion sigma");
    if (r.start < -1 || !std::isfinite(r.delta) || !std::isfinite(r.uwb_sigma) ||
        (r.start == -1 && (r.delta != 0. || r.uwb_sigma != 0.)) ||
        (r.start >= 0 && (static_cast<gtsam::Key>(r.start) >= index_ || r.uwb_sigma <= 0.)))
      throw std::invalid_argument("invalid scalar proposal");

    gtsam::NonlinearFactorGraph factors;
    const double motion = r.lio - previous_lio_;
    if (!index_)
      factors.add(gtsam::PriorFactor<double>(index_, r.lio, Noise::Sigma(1, kInitialSigma)));
    else
      factors.add(Edge(index_ - 1, index_, motion, Noise::Sigma(1, r.motion_sigma)));
    gtsam::Values initial;
    initial.insert(index_, index_ ? previous_estimate_ + motion : r.lio);
    smoother_.update(factors, initial, {{index_, r.t}});

    Update out;
    if (r.start >= 0) {
      const gtsam::Key start = static_cast<gtsam::Key>(r.start);
      if (!smoother_.timestamps().count(start)) {
        out.decision = "OUTSIDE_LAG";
      } else {
        const auto estimate = [&](gtsam::Key key) {
          return smoother_.calculateEstimate<double>(key);
        };
        out.prefit = estimate(index_) - estimate(start) - r.delta;
        // Use the joint of the current iSAM2 Bayes tree, including correlations
        // from the motion chain, past ranges and the marginalization prior.
        const auto joint = smoother_.getISAM2().joint(start, index_);
        const gtsam::Matrix info = joint->hessian(gtsam::Ordering{start, index_}).first;
        if (info.rows() != 2 || info.cols() != 2 || !info.allFinite())
          throw std::runtime_error("invalid joint marginal matrix");
        const auto ldlt = info.ldlt();
        if (ldlt.info() != Eigen::Success || !ldlt.isPositive())
          throw std::runtime_error("invalid joint marginal information");
        const Eigen::Vector2d h(-1., 1.);
        const double state_variance = h.dot(ldlt.solve(h));
        if (!std::isfinite(state_variance) || state_variance <= 0.)
          throw std::runtime_error("invalid projected displacement covariance");
        out.variance = state_variance + r.uwb_sigma * r.uwb_sigma;
        out.nis = out.prefit * out.prefit / out.variance;
        if (std::abs(out.prefit) > max_residual_) {
          out.decision = "RESIDUAL_GATE";
        } else if (out.nis > nis_) {
          out.decision = "NIS_GATE";
        } else {
          const auto huber = gtsam::noiseModel::mEstimator::Huber::Create(huber_);
          const auto robust = gtsam::noiseModel::Robust::Create(huber, Noise::Sigma(1, r.uwb_sigma));
          gtsam::NonlinearFactorGraph uwb;
          uwb.add(Edge(start, index_, r.delta, robust));
          smoother_.update(uwb);
          out.postfit = estimate(index_) - estimate(start) - r.delta;
          out.weight = huber->weight(std::abs(out.prefit) / r.uwb_sigma);
          out.decision = "ACCEPTED";
          ++added_;
        }
      }
    }
    out.estimate = smoother_.calculateEstimate<double>(index_);
    out.nodes = smoother_.timestamps().size();
    // Inspect actual live factors, excluding the summarized marginal prior.
    for (const auto& factor : smoother_.getFactors()) {
      const auto* edge = dynamic_cast<const Edge*>(factor.get());
      if (edge && dynamic_cast<const gtsam::noiseModel::Robust*>(edge->noiseModel().get()))
        ++out.ranges;
    }
    out.added = added_;
    out.ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    previous_estimate_ = out.estimate;
    previous_time_ = r.t;
    previous_lio_ = r.lio;
    ++index_;
    return out;
  }

 private:
  const double nis_, huber_, max_residual_;
  gtsam::IncrementalFixedLagSmoother smoother_{kLag};
  gtsam::Key index_ = 0;
  size_t added_ = 0;
  double previous_time_ = 0., previous_lio_ = 0., previous_estimate_ = 0.;
};

void check(bool pass, const char* message) {
  if (!pass) throw std::runtime_error(message);
}

void selfTest() {
  Edge f(0, 1, .8, Noise::Sigma(1, .1));
  gtsam::Matrix a, b;
  f.evaluateError(2., 3., a, b);
  constexpr double eps = 1e-6;
  const double da = (f.evaluateError(2.+eps, 3.)(0) - f.evaluateError(2.-eps, 3.)(0))/(2.*eps);
  const double db = (f.evaluateError(2., 3.+eps)(0) - f.evaluateError(2., 3.-eps)(0))/(2.*eps);
  check(std::abs(da-a(0,0)) < 1e-8 && std::abs(db-b(0,0)) < 1e-8 &&
        a(0,0) == -1. && b(0,0) == 1., "scalar factor Jacobian");

  ScalarGraph graph;
  graph.append({0., 0., .05, -1, 0., 0.});
  graph.append({1., .5, .05, -1, 0., 0.});
  const auto first = graph.append({2., 1., .05, 0, .8, .1});
  check(first.decision == "ACCEPTED" && std::abs(first.variance - .015) < 1e-9 &&
        std::abs(first.estimate - (1.-.2/3.)) < 1e-8 && first.ranges == 1,
        "two-node NIS, correlation or posterior wrong");
  const auto rejected = graph.append({3., 1.5, .05, 2, 1.5, .1});
  check(rejected.decision == "NIS_GATE" && rejected.ranges == 1 &&
        std::abs(rejected.estimate - first.estimate - .5) < 1e-8, "NIS or LIO fallback");
  const auto overlap = graph.append({4., 2., .05, 1, 1.5, .1});
  // d1+d2+d3+d4 random walk: conditioning on (d1+d2+noise)
  // reduces Var(d2+d3+d4) by Var(d2)^2 / 0.015.
  const double projected = 3*.0025 - (.0025*.0025)/.015 + .01;
  check(overlap.ranges == 2 && std::abs(overlap.variance-projected) < 1e-8,
        "joint correlation after earlier update");
  const auto stale = graph.append({23., 2.2, .05, 0, .1, .1});
  check(stale.decision == "OUTSIDE_LAG" && stale.nodes == 3 && stale.ranges == 0 &&
        stale.added == 2, "lag did not retain then retire factors normally");
  ScalarGraph robust_graph;
  robust_graph.append({0., 0., .05, -1, 0., 0.});
  const auto downweighted = robust_graph.append({1., .3, .05, 0, .18, .04});
  check(downweighted.decision == "ACCEPTED" &&
        std::abs(downweighted.weight - 2.5/3.) < 1e-10, "Huber transition");
  const auto hard_gate = robust_graph.append({2., .6, .05, 1, 7., .1});
  check(hard_gate.decision == "RESIDUAL_GATE" && hard_gate.added == 1, "hard residual gate");
  std::cout << "PASS scalar numerical Jacobians, joint innovation, posterior, NIS, Huber, "
               "hard gate, LIO fallback, factor retention and lag expiry\n";
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--self-test") {
      selfTest();
      return 0;
    }
    const bool configured = argc == 5 && std::string(argv[1]) == "--gates";
    if (argc != 1 && !configured) {
      std::cerr << "Feed whitespace rows: t s_lio sigma_motion start_index delta_uwb sigma_uwb"
                   " (no proposal: -1 0 0); optional --gates NIS HUBER MAX_RESIDUAL_M; or run --self-test\n";
      return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 2;
    }
    ScalarGraph graph(configured ? std::stod(argv[2]) : kNis,
                      configured ? std::stod(argv[3]) : kHuber,
                      configured ? std::stod(argv[4]) : kMaxResidual);
    std::cout << "index,t,s_lio,s_est,correction,decision,prefit_m,postfit_m,"
                 "innovation_variance,nis,huber_weight,active_nodes,active_uwb,added_total,update_ms\n"
              << std::setprecision(17);
    std::string line;
    size_t index = 0;
    while (std::getline(std::cin, line)) {
      Row r;
      std::istringstream fields(line);
      if (!(fields >> r.t >> r.lio >> r.motion_sigma >> r.start >> r.delta >> r.uwb_sigma) ||
          !(fields >> std::ws).eof())
        throw std::invalid_argument("invalid row " + std::to_string(index));
      const auto o = graph.append(r);
      std::cout << index++ << ',' << r.t << ',' << r.lio << ',' << o.estimate << ','
                << o.estimate-r.lio << ',' << o.decision << ',' << o.prefit << ',' << o.postfit
                << ',' << o.variance << ',' << o.nis << ',' << o.weight << ',' << o.nodes << ','
                << o.ranges << ',' << o.added << ',' << o.ms << '\n';
    }
    if (!std::cin.eof() || !index) throw std::invalid_argument("empty or unreadable input");
  } catch (const std::exception& e) {
    std::cerr << "tunnel_scalar_graph: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
