---
venue: RAL
year: 2025
repo: martin-bayon__CAD2SLAM
url: https://github.com/martin-bayon/CAD2SLAM
commit: 87528ee
paper: "CAD2SLAM: Adaptive Projection Between CAD Blueprints and SLAM Maps"
languages: C++17 (catkin package on srrg2 libraries)
ros: ROS 1 Noetic (catkin build only, no ROS runtime)
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.sh, docker/demo/cad2slam_demo.cpp, docker/demo/cv_gui_stub.cpp, docker/demo/make_white.cpp, docker/demo/build_demo.sh
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (CAD + SLAM maps, correspondence anchors, initial/augmented/optimized graphs and Experiment-1 start/goal pairs for demo, diag, eiii-0, eiii-3, mic in config/data); 2 SLAM images referenced by the yaml files are missing and were regenerated
demo: per environment, rebuild and optimize the CAD-to-SLAM keyframe graph from the authors' anchors, compare it with the bundled optimized graph, anchor projection error, paper Experiment 1 (planned CAD path -> projected path -> simulated 360-beam LiDAR in both maps -> P2P error at 0.01/0.05/0.1/0.5 m) and Experiment 3 (cad2slam() timing)
run_command: docker build --progress=plain -t osrr/martin-bayon__cad2slam:demo . && docker run --rm --cpus=3 osrr/martin-bayon__cad2slam:demo
result: success
result_detail: "5 envs (demo, diag, eiii-0, eiii-3, mic): rebuilt+optimized graphs identical to the authors' optimized graphs (max diff 0.0000 m); Experiment 1 on all 33 stored runs: P2P 0.058-0.065 m at 0.1 m threshold, 0.118-0.250 m at 0.5 m; cad2slam() 0.02-0.10 ms; paper tables not accessible for comparison"
fixes: srrg2 deps not in README (found on gitlab.com/srrg-software, pinned); hard-coded /home/martin/workspace path kept by placing the catkin workspace there; OpenCV GUI calls (imshow/waitKey(0)) stubbed via LD_PRELOAD; headless driver app instead of the GUI/commented-out launchers; -D__host__= -D__device__= for code outside catkin; experiments_root_path is prefixed with ./ (made relative); missing eiii-0_slam_white.png and mic_slam_white_2.png regenerated (unknown->free); mic stored Experiment-1 endpoints need target_resize_dim 1500 instead of the 1200 in mic.conf (overridden in the demo)
image_size: 3.55 GB
build_minutes: 10
work_minutes: 110
date: "2026-12-07"
---

## Summary

CAD2SLAM projects 2D poses between a CAD blueprint and a robot's SLAM occupancy map. It lays a grid of SE(2)
keyframes over the CAD map, ties it to the SLAM map with manually picked point correspondences ("anchors"),
optimizes the resulting factor graph with the srrg2 solver, and then interpolates poses through the k nearest
optimized keyframes. The repository is a catkin package built on the Sapienza SRRG libraries.
The README does not list or link them; public mirrors are on gitlab.com/srrg-software.

The repository includes the authors' data for 5 environments (plus 2 demo variants): maps, anchors, graphs and
Experiment-1 path endpoints. With the srrg2 stack pinned, everything builds on Ubuntu 20.04 / Noetic. A headless
driver app, linked against the unmodified upstream library, reproduces the authors' optimized graphs **exactly**
(max keyframe difference 0.0000 m in all 5 environments) and runs Experiment 1 and Experiment 3 of the paper.
The paper's full text could not be retrieved without an account: the IEEE page returns an empty body and the
university-repository PDF returns 403. So the P2P numbers below could **not** be compared with the paper's
tables; they are reported as observed.

## Repository

- `src/cad2slam/`: library (graph builder, optimizer, projector, map manager, experiments runner with LiDAR
  simulator and srrg2_navigation_2d path planner); `src/apps/`: 8 launchers. Most are OpenCV GUIs
  (`cv::waitKey(0)`). `launch_experiment_3` has its body commented out.
- All launchers hard-code `root_directory = "/home/martin/workspace/src/cad2slam/config/"`.
- `config/*.conf`: srrg2 configurable files; `config/data/`: the authors' data (about 32 MB).
- Dependencies (catkin), pinned in the Dockerfile:
  - srrg_cmake_modules `9fdadb87f36ef35b74179069691e83bb4008ccfa` (gitlab.com/srrg-software, 2023-12-18)
  - srrg2_core `c747aa854a2d1f7fdad6516474c4a4d3a543ea47` (gitlab, 2022-09-09; newer than the GitHub
    srrg-sapienza mirror 56c1f83 of 2021-03)
  - srrg2_solver `eb34f226733532ab67d5e45e7de21b284599af89` (gitlab, 2022-09-09)
  - srrg2_navigation_2d `b025c624e6cca58e1c0ba786e26cd950ffd65ee8` (gitlab, 2023-08-03; not on GitHub)
  - Only the core sub-packages are built; the *_ros, gui, experiments, extras, star, calib, map_server and msgs
    sub-packages get CATKIN_IGNORE.

## Steps

1. Read the sources. The package needs srrg_cmake_modules, srrg2_core, srrg2_solver and srrg2_navigation_2d.
   srrg_cmake_modules and srrg2_navigation_2d are not on github.com/srrg-sapienza; all four are on
   gitlab.com/srrg-software. I used the GitLab versions as a consistent set.
2. Dockerfile: `ros:noetic-ros-base-focal`, SuiteSparse/CHOLMOD, OpenCV 4, yaml-cpp, QGLViewer-qt5, GLUT,
   catkin_tools; `catkin build -j3 -p1`. The workspace is placed at `/home/martin/workspace` so that the
   hard-coded paths in the apps work. All 5 srrg packages built at the first attempt (403 s);
   cad2slam built without errors or patches.
3. Headless demo `docker/demo/cad2slam_demo.cpp`, built against `libcad2slam_library.so`:
   - first compile failed with `error: '__host__' does not name a type`; srrg's CMake adds
     `-D__host__= -D__device__=`, so I added the same flags to the out-of-catkin build;
   - a range-for over `variables()` needed a by-value binding.
4. First run: the experiment folders were written into the config directory. `ExperimentsRunner` prepends
   `./` to `experiments_root_path`, so I made the path relative (`../../../../../../out/...`).
   Rerun: PASS on `demo` (2 runs).
5. Full run over all environments: `eiii-0` and `mic` aborted with
   `[MapManager::loadImage] Could not open or find the image [.../eiii-0_slam_white.png]` and `mic_slam_white_2.png`.
   The yaml files reference images that are not in the repository. The bundled `demo_slam.png` /
   `demo_slam_white.png` pair differs almost only by unknown grey (125) -> free (255): 1,639,648 of 1,649,081 changed
   pixels. `docker/demo/make_white.cpp` regenerates the two missing images that way at build time.
6. `eiii-0` then ran completely. `mic` aborted in the upstream projector on its first stored path:
   `[neighborhoodCadPoseKeyframe] No keyframes found for the point 69.161156, -35.642185`. The planned CAD path
   passes a region with no keyframe in range. The graph itself is identical to the authors' graph.
   The demo now catches this per run, skips the run, and reports the count.
   Cause: the stored `mic` Experiment-1 endpoints (in resized-image pixels) reach x=1411. With
   `mic.conf`'s `target_resize_dim` [1200,1200], the CAD map is resized to 1200x917, so they fall outside it. I
   tried several resize sizes: only 1500 puts all 12 endpoints on free CAD pixels (1200: 4/12, 1600: 7/12, 1690: 4/12).
   The demo therefore overrides the value to 1500 for `mic` (`CAD2SLAM_RESIZE`; `MIC_RESIZE=upstream` disables it).
   The graph is unaffected (still identical to the bundled one), and all 6 mic runs are then evaluated.

## Result

Default demo (`demo` environment, 2 of the 7 stored runs; about 40 s; load average about 11 on the host):

```
[demo] env=demo graph: 1442 variables, 2761 factors (bundled optimized: 1442 variables, 2761 factors)
[demo] env=demo build+augment 118.3334 ms, optimize 111.1572 ms
[demo] env=demo optimized vs bundled: 1442 keyframes matched, mean |dt| = 0.0000 m, max |dt| = 0.0000 m
[demo] env=demo anchors: 46, CAD2SLAM projection error mean 0.2338 m (max 0.6606); global affine fit residual mean 2.7832 m (max 6.4252)
[demo] SUMMARY env=demo runs=2 threshold=0.0100 P2P_mean=0.0071 outliers_per_scan=359.3115
[demo] SUMMARY env=demo runs=2 threshold=0.0500 P2P_mean=0.0380 outliers_per_scan=325.4415
[demo] SUMMARY env=demo runs=2 threshold=0.1000 P2P_mean=0.0642 outliers_per_scan=237.6345
[demo] SUMMARY env=demo runs=2 threshold=0.5000 P2P_mean=0.1499 outliers_per_scan=17.0668
[demo] env=demo experiment 3: mean cad2slam() time 0.0485 ms over 1000 poses
[demo] RESULT: PASS
```

Full Experiment 1, all stored runs (`RUNS=all`; single-threaded, about 100% of one core; host load average 6-14):

| env | graph vars / factors | optimized == bundled | anchors | anchor proj. err mean (max) [m] | global affine residual mean [m] | runs | P2P@0.01 | P2P@0.05 | P2P@0.1 | P2P@0.5 | outliers/scan @0.1 / @0.5 (of 360) | cad2slam() [ms] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| demo | 1442 / 2761 | yes (max 0.0000 m) | 46 | 0.234 (0.661) | 2.783 | 7 | 0.0072 | 0.0369 | 0.0639 | 0.1607 | 249.9 / 22.1 | 0.034 |
| diag | 2534 / 4798 | yes | 74 | 0.414 (0.953) | 0.797 | 5 | 0.0073 | 0.0314 | 0.0610 | 0.2330 | 312.9 / 171.6 | 0.057 |
| eiii-0 | 715 / 1301 | yes | 118 | 0.086 (0.312) | 0.289 | 9 | 0.0071 | 0.0311 | 0.0583 | 0.1712 | 252.9 / 70.3 | 0.019 |
| eiii-3 | 1888 / 3456 | yes | 64 | 0.139 (0.414) | 0.531 | 6 | 0.0066 | 0.0342 | 0.0653 | 0.2504 | 315.8 / 159.7 | 0.046 |
| mic | 3752 / 13992 | yes | 66 | 0.094 (0.313) | 0.151 | 6 | 0.0064 | 0.0305 | 0.0550 | 0.1181 | 174.1 / 36.0 | 0.099 |

P2P values are in metres: the mean, over all poses of the runs, of the mean nearest-point distance between the
projected CAD scan and the SLAM scan, counting only distances below the threshold (the upstream
`ExperimentsRunner::P2P`). The CAD2SLAM projection beats a single global affine CAD->SLAM fit on the anchor
points in every environment: 1.6x (mic) to 12x (demo) lower mean error. Graph build plus optimization takes
25-510 ms per environment; one pose projection takes about 0.02-0.06 ms. Full run times: about 17 min for
demo+diag+eiii-3 (load average 6-14), 30 min for eiii-0 (load 7-10), 3.7 min for mic (load 6-11).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/martin-bayon__CAD2SLAM.git
cd martin-bayon__CAD2SLAM
docker build --progress=plain -t osrr/martin-bayon__cad2slam:demo .
# default: demo environment, 2 runs, prints [demo] RESULT: PASS|FAIL
docker run --rm --cpus=3 --name osrr_cad2slam osrr/martin-bayon__cad2slam:demo
# all environments and all stored Experiment-1 runs (about 1 h on one core); per-run files in <out>
docker run --rm --cpus=3 -e ENVS="demo diag eiii-0 eiii-3 mic" -e RUNS=all -v <out>:/out osrr/martin-bayon__cad2slam:demo
# use the authors' bundled optimized graph instead of the one rebuilt in the container
docker run --rm --cpus=3 -e GRAPH=bundled osrr/martin-bayon__cad2slam:demo
```

## Limitations / notes

- **No comparison with the paper's tables.** The full text was not retrievable without an account
  (IEEE Xplore: empty page; buleria.unileon.es PDF: HTTP 403). The numbers above are as observed. The strongest
  check is that the rebuilt and re-optimized graphs match the authors' bundled `*_optimized.graph` exactly
  in all 5 environments.
- `eiii-0_slam_white.png` and `mic_slam_white_2.png` are referenced but not published. They were
  regenerated (grey 125 -> 255) from `eiii-0_slam.png` / `mic_slam.png`. The `_2` of the mic file suggests that
  the authors' version had further manual edits, which may affect the eiii-0 and mic P2P values.
- `mic.conf` gives `target_resize_dim` [1200,1200], but the stored mic Experiment-1 endpoints were evidently
  recorded at [1500,1500]. Without the override, the upstream projector aborts on the first mic path.
- The interactive tools (correspondence finder, projector GUI) need X11 and were not exercised. In the
  container, the OpenCV HighGUI calls are stubbed by `libcv_gui_stub.so` (LD_PRELOAD in `run_demo.sh`).
- Upstream gnuplot/ps2pdf/pdfcrop plotting is called with `system()`. gnuplot and ghostscript are installed;
  pdfcrop (texlive) is not, so the cropped PDFs are missing (harmless).
- Experiment 3 timing in the demo uses 1000 poses jittered around the anchor points (upstream samples random
  white CAD pixels in a commented-out launcher).
- The experiment-id folder of the first `initialize()` is named `<env>_0-1` (upstream formatting of id -1); harmless.
- CPU only; GPU not needed. Builds use -j3; containers ran with --cpus=3 (observed about 100% CPU).
