// Headless CAD2SLAM pipeline demo (replication helper, not part of upstream).
//
// For one environment config (e.g. demo.conf) it runs, with the upstream library:
//  1. GraphBuilder: grid graph over the CAD map + correspondence anchors -> augmented graph
//  2. GraphOptimizer: Gauss-Newton optimisation -> optimized graph; compared with the
//     optimized graph bundled by the authors (config/data/<env>_optimized.graph)
//  3. Anchor check: CAD anchor points projected with Projector::cad2slam vs. the
//     corresponding SLAM points (and the residual of a global 2D affine fit as baseline)
//  4. Experiment 1 of the paper (as in apps/launch_experiment_1.cpp): for the stored
//     start/goal pairs, plan a path on the CAD map, project it to the SLAM map, simulate
//     a 360-beam LiDAR in both maps and compute the point-to-point (P2P) error of the
//     projected CAD scans vs. the SLAM scans for thresholds 0.01/0.05/0.1/0.5 m
//  5. Experiment 3: mean running time of a single cad2slam() projection
//
// Usage: cad2slam_demo <env>.conf <runs: all|N> <out_dir> [graph: ours|bundled]
#include "srrg_config/configurable_manager.h"
#include "srrg_solver/solver_core/factor_graph.h"

#include "cad2slam/config_master/config_master.h"
#include "cad2slam/graph_builder/graph_builder.h"
#include "cad2slam/graph_optimizer/graph_optimizer.h"
#include "cad2slam/projector/projector.h"
#include "cad2slam/utils/experiments_runner.h"
#include "cad2slam/variables_and_factors/keyframe_se2.h"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <random>
#include <cstdlib>

using namespace srrg2_core;
using namespace srrg2_solver;
using namespace cad2slam;

static const std::string ROOT = "/home/martin/workspace/src/cad2slam/config/";

static std::map<std::string, float> readInfo(const std::string& path) {
  std::map<std::string, float> m;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    auto p = line.find(':');
    if (p == std::string::npos) continue;
    m[line.substr(0, p)] = std::stof(line.substr(p + 1));
  }
  return m;
}

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "Usage: cad2slam_demo <env>.conf <all|N> <out_dir> [ours|bundled]" << std::endl;
    return 2;
  }
  const std::string conf = argv[1];
  const std::string runs_arg = argv[2];
  const std::string out = std::string(argv[3]) + "/";
  const std::string graph_choice = argc > 4 ? argv[4] : "ours";
  const std::string env = conf.substr(0, conf.find_last_of('.'));
  std::cout << std::fixed << std::setprecision(4);

  ConfigurableManager manager;
  manager.read(ROOT + conf);
  auto config_master = dynamic_cast<ConfigMaster*>(manager.getByName("config_master").get());
  if (const char* rs = std::getenv("CAD2SLAM_RESIZE")) {
    // the stored Experiment-1 start/goal pixels of some environments were recorded with a
    // different target_resize_dim than the one in the published .conf (mic: 1500 vs 1200)
    int d = std::atoi(rs);
    std::cout << "[demo] env=" << env << " target_resize_dim overridden: " << config_master->param_target_resize_dim.value().transpose()
              << " -> " << d << " " << d << std::endl;
    config_master->param_target_resize_dim.setValue(Vector2i(d, d));
  }
  const std::string bundled_optimized = ROOT + config_master->getOptimizedGraphFilename();
  config_master->param_initial_graph_filename.setValue(out + env + "_initial.graph");
  config_master->param_augmented_graph_filename.setValue(out + env + "_augmented.graph");
  config_master->param_optimized_graph_filename.setValue(out + env + "_optimized.graph");

  // 1+2. build and optimise the graph
  auto builder = dynamic_cast<GraphBuilder*>(manager.getByName("graph_builder").get());
  auto t0 = std::chrono::steady_clock::now();
  builder->saveAugmentedGraph();
  auto t1 = std::chrono::steady_clock::now();
  auto optimizer = dynamic_cast<GraphOptimizer*>(manager.getByName("graph_optimizer").get());
  optimizer->param_debug_visualization.setValue(false);
  optimizer->loadGraph();
  auto t2 = std::chrono::steady_clock::now();
  optimizer->optimize();
  auto t3 = std::chrono::steady_clock::now();
  optimizer->saveGraph();
  FactorGraphPtr ours = optimizer->getGraph();
  FactorGraphPtr bundled = FactorGraph::read(bundled_optimized);
  std::cout << "[demo] env=" << env << " graph: " << ours->variables().size() << " variables, "
            << ours->factors().size() << " factors (bundled optimized: " << bundled->variables().size()
            << " variables, " << bundled->factors().size() << " factors)" << std::endl;
  std::cout << "[demo] env=" << env << " build+augment " << std::chrono::duration<double, std::milli>(t1 - t0).count()
            << " ms, optimize " << std::chrono::duration<double, std::milli>(t3 - t2).count() << " ms" << std::endl;

  // compare our optimized keyframe positions with the authors' optimized graph (by graph id)
  double max_diff = 0, sum_diff = 0;
  int matched = 0;
  for (auto it : ours->variables()) {
    auto kf = dynamic_cast<KeyframeSE2*>(it.second);
    if (!kf) continue;
    auto ref_var = bundled->variable(it.first);
    auto ref = ref_var ? dynamic_cast<KeyframeSE2*>(ref_var) : nullptr;
    if (!ref) continue;
    double d = (kf->estimate().translation() - ref->estimate().translation()).norm();
    max_diff = std::max(max_diff, d);
    sum_diff += d;
    ++matched;
  }
  std::cout << "[demo] env=" << env << " optimized vs bundled: " << matched << " keyframes matched, mean |dt| = "
            << (matched ? sum_diff / matched : -1) << " m, max |dt| = " << max_diff << " m" << std::endl;

  auto projector = dynamic_cast<Projector*>(manager.getByName("projector").get());
  projector->setGraph(graph_choice == "bundled" ? bundled : FactorGraph::read(out + env + "_optimized.graph"));
  std::cout << "[demo] env=" << env << " projector uses the " << graph_choice << " optimized graph" << std::endl;

  // 3. anchor check
  auto anchors = config_master->getCorrespondenceAnchors();
  double sum_proj = 0, max_proj = 0;
  Eigen::MatrixXd A(anchors.size(), 3);
  Eigen::MatrixXd B(anchors.size(), 2);
  for (size_t i = 0; i < anchors.size(); ++i) {
    Vector2f c = anchors[i].getCadPoint(), s = anchors[i].getSlamPoint();
    Vector3f p = projector->cad2slam(Vector3f(c.x(), c.y(), 0));
    double e = (p.head<2>() - s).norm();
    sum_proj += e;
    max_proj = std::max(max_proj, e);
    A.row(i) << c.x(), c.y(), 1;
    B.row(i) << s.x(), s.y();
  }
  Eigen::MatrixXd X = A.colPivHouseholderQr().solve(B);
  Eigen::VectorXd res = (A * X - B).rowwise().norm();
  std::cout << "[demo] env=" << env << " anchors: " << anchors.size() << ", CAD2SLAM projection error mean "
            << sum_proj / anchors.size() << " m (max " << max_proj << "); global affine fit residual mean "
            << res.mean() << " m (max " << res.maxCoeff() << ")" << std::endl;

  // 4. experiment 1
  auto runner = dynamic_cast<ExperimentsRunner*>(manager.getByName("experiments_runner").get());
  runner->param_visualize.setValue(false);
  runner->param_save_lidar_cloud.setValue(false);
  // ExperimentsRunner prefixes "./" to this path: make it relative to the config dir (cwd)
  runner->param_experiments_root_path.setValue("../../../../../.." + out + "exp1/" + env);
  auto limits = runner->loadPathLimits(ROOT + "data/experiment_1_runs/" + env + ".txt");
  int n_runs = limits.first.size();
  if (runs_arg != "all") n_runs = std::min(n_runs, std::stoi(runs_arg));
  const std::vector<float> thresholds = {0.01, 0.05, 0.1, 0.5};
  std::map<float, std::vector<float>> p2p, outl;
  int exp_id = 0;
  int skipped = 0;
  for (int r = 0; r < n_runs; ++r) {
    std::pair<std::vector<Vector3f>, std::vector<Vector3f>> poses;
    try {
      poses = runner->generatePath(limits.first[r], limits.second[r]);
      runner->generateLidarReadings(poses.first, poses.second);
    } catch (const std::exception& ex) {
      ++skipped;
      std::cout << "[demo] env=" << env << " run " << r + 1 << " SKIPPED: " << ex.what() << std::endl;
      continue;
    }
    for (float th : thresholds) {
      ++exp_id;
      runner->setExperimentId(exp_id);
      runner->setRunId(r + 1);
      runner->param_p2p_threshold.setValue(th);
      runner->calculateP2P();
      std::stringstream ss;
      ss << out << "exp1/" << env << "_" << std::setw(3) << std::setfill('0') << exp_id << "/info.txt";
      auto info = readInfo(ss.str());
      p2p[th].push_back(info["P2p mean"]);
      outl[th].push_back(info["Outliers mean"]);
      std::cout << "[demo] env=" << env << " run " << r + 1 << " poses " << poses.first.size() << " threshold " << th
                << " m: P2P mean " << info["P2p mean"] << " m, outliers/scan " << info["Outliers mean"] << std::endl;
    }
  }
  std::cout << "[demo] env=" << env << " experiment 1: " << n_runs - skipped << "/" << n_runs
            << " runs evaluated (" << skipped << " skipped)" << std::endl;
  for (float th : thresholds) {
    if (p2p[th].empty()) continue;
    double m = 0, o = 0;
    for (size_t i = 0; i < p2p[th].size(); ++i) { m += p2p[th][i]; o += outl[th][i]; }
    std::cout << "[demo] SUMMARY env=" << env << " runs=" << p2p[th].size() << " threshold=" << th
              << " P2P_mean=" << m / p2p[th].size() << " outliers_per_scan=" << o / outl[th].size() << std::endl;
  }

  // 5. experiment 3 (projection timing) on 1000 random CAD poses
  std::mt19937 gen(0);
  std::uniform_int_distribution<int> pick(0, anchors.size() - 1);
  std::uniform_real_distribution<float> jitter(-1.f, 1.f);
  double total = 0;
  const int N = 1000;
  for (int i = 0; i < N; ++i) {
    Vector2f c = anchors[pick(gen)].getCadPoint();
    Vector3f q(c.x() + jitter(gen), c.y() + jitter(gen), jitter(gen) * 3.14f);
    auto a = std::chrono::steady_clock::now();
    volatile auto s = projector->cad2slam(q);
    (void)s;
    total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
  }
  std::cout << "[demo] env=" << env << " experiment 3: mean cad2slam() time " << total / N << " ms over " << N
            << " poses" << std::endl;
  std::cout << "[demo] DONE env=" << env << std::endl;
  return 0;
}
