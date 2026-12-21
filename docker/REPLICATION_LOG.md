---
venue: RAL
year: 2021
repo: ZJU-FAST-Lab__TGK-Planner
url: https://github.com/ZJU-FAST-Lab/TGK-Planner
commit: 0df5674
paper: "TGK-Planner: An Efficient Topology Guided Kinodynamic Planner for Autonomous Quadrotors"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/tgk_headless.launch, docker/goal_benchmark.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: synthetic (the repo's random-forest map generator, as in the paper's simulations)
demo: headless simulator + planner; 30 random goals 10-15 m away in a 150-obstacle 40x40 m forest; the drone flies to each; front-end first-trajectory statistics compared with Table I
run_command: docker build -t osrr/zju-fast-lab__tgk-planner:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zju-fast-lab__tgk-planner:demo
result: partial
result_detail: "Table I setting, 2 runs x 30 goals: front-end success 100/100 % (paper 96.01), first-traj time 1.14/0.71 ms (4.76), length 14.05/13.84 m (13.21), duration 5.59/5.49 s (5.49), but control cost 35.7/34.1 m2/s3 (24.97, +37-43 %) and 2.2 segments (4.05); all 60 goals reached, min clearance 0.25/0.17 m; PASS twice. Zhou's baseline, Table II and Fig. 5 not run"
fixes: ROS apt source snapshots.ros.org 403 -> packages.ros.org with current key; -std=c++11 -> c++14 for PCL 1.10 (image copy); PLUGINLIB_DECLARE_CLASS -> PLUGINLIB_EXPORT_CLASS in so3_control; CATKIN_IGNORE cascade_control (DJI SDK), rviz_plugins, waypoint_generator (-march=native), duplicate quadrotor_msgs; uninitialised TrajOptimizer::n_ set to 0 (planner aborted on an Eigen assertion after the first plan); headless launch without RViz; goal publisher and /rosout parser
image_size: 4.45 GB
build_minutes: 3
work_minutes: 75
date: "2026-12-21"
---

# TGK-Planner (RA-L 2021) replication

## Summary

The planner and the bundled quadrotor simulator build on ROS Noetic and run headless in Docker. After fixing
an uninitialised member in the back-end optimizer (the planner aborted on an Eigen size assertion right after
its first plan), a goal script benchmarks the front-end as in Table I: 10-15 m goals in a 150-obstacle
40 x 40 m random forest with 5 m/s and 6 m/s^2 limits. Over two runs of 30 goals each, every goal got a
front-end trajectory (100 % vs 96.01 %), the first trajectory took 0.7-1.1 ms on average (paper 4.76 ms), and
its length and duration are close to Table I. The control cost (acceleration integral) is 37-43 % higher than
the paper's 24.97 m^2/s^3, and the trajectories have about 2.2 segments instead of 4.05. The drone reached all
60 goals without collision. The benchmark harness (goal sampling, map, metric extraction) is my own, the
paper's comparison method (Zhou's) and Table II / Fig. 5 were not run, so the result is **partial**.

## Repository

- Packages: `decision/state_machine` (FSM, trajectory server, launch files), `planning/kino_plan` (kinodynamic
  RRT* front-end, BVP solver, topology-guided sampler), `planning/poly_opt` (closed-form QP back-end),
  `mapping/occ_grid`, `visualization_utils`, `self_msgs_and_srvs`, `uav_simulator/` (FAST Lab simulator).
- No benchmark scripts, no data: the paper's Table I/II and Fig. 5/7 harnesses are not in the repo. The planner
  itself logs per plan a `[KRRT]: [front-end first path]` report with seg nums, time, acc integral, jerk
  integral, duration and length (`planning/kino_plan/src/krrtplanner.cpp:580-587`), which is exactly the column
  set of Table I.
- Upstream usage: `roslaunch state_machine rviz.launch` + `roslaunch state_machine planning.launch`, goals from
  the RViz 3D Nav Goal tool.
- Paper: arXiv 2008.03468.

## Steps

Pass criterion (written before the first run): Table I ("Proposed First Traj.", 10-15 m goals, 150 obstacles,
v/a limits 5 m/s, 6 m/s^2): over 30 random goals, front-end success rate >= 90 % (paper 96.01 %), mean
first-trajectory computing time <= 14.3 ms (3x paper 4.76 ms, different CPU and 3 cores), mean first-trajectory
length within 20 % of 13.21 m, no collision of the simulated flight (min clearance to obstacle points >= 0.1 m).
Control cost, segment number and duration are reported, not gated. The criterion was not changed afterwards.

1. Read README, launch files, `fsm.cpp`, `krrtplanner.cpp`, paper Sec. V. Target: Table I (front-end first
   trajectory). The paper's "Ctrl. Cost (m^2/s^3)" is taken to be the planner's printed "acc integral"
   (integral of |a|^2 dt, same unit); this mapping is my assumption.
2. Dockerfile on `ros:noetic-perception-focal` (the repo was tested on 16.04/18.04; Melodic is EOL, Noetic was
   used). Apt: `snapshots.ros.org` replaced by `packages.ros.org` with the current key; `libarmadillo-dev`.
   Build with `catkin_make -j3`; every container run with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`.
3. Build 1: `chmod: cannot access 'docker/*.py'` (my script not yet written).
4. Build 2: `pcl_config.h:7:4: error: #error PCL requires C++14 or above` (build log 2, line 864): the CMakeLists set
   `-std=c++11`. Fix: in the image's copy, `sed` `-std=c++11`/`-std=c++0x` to `-std=c++14`. Also ignored (image
   only, CATKIN_IGNORE): `cascade_control` (depends on DJI SDK, svo_msgs), `rviz_plugins` (RViz),
   `waypoint_generator` (`-march=native`, unused), and the duplicate package
   `uav_simulator/Utils/multi_map_server/quadrotor_msgs` (two packages named `quadrotor_msgs`).
5. Build 3: `so3_control_nodelet.cpp:217:24: error: expected constructor ...` (build log 3, line 957):
   `PLUGINLIB_DECLARE_CLASS` was removed in Noetic; replaced by `PLUGINLIB_EXPORT_CLASS(SO3ControlNodelet,
   nodelet::Nodelet)` in the image's copy. Build 4 succeeded (about 3 min).
6. Headless launch `docker/tgk_headless.launch`: the nodes and parameters of `simulator.launch` and
   `planning.launch`/`server.launch` without RViz, `odom_visualization` and `pcl_render_node` (the depth
   renderer is not used with `occ_map/use_global_map=true`, the upstream default). Arguments expose obstacle
   numbers, velocity/acceleration limits and `fsm/replan_time` (kept at the upstream 0.02 s).
7. `docker/goal_benchmark.py`: requests the map through `/pub_glb_obs`, samples goals 10-15 m from the drone
   (uniform distance and heading, z in [1, 2] m, inside +-19 m, >= 1 m from any obstacle point), publishes them on
   `/goal`, takes the first front-end outcome reported by `state_machine_node` on `/rosout_agg` (tree first path,
   one-shot, bypass = fail, NOT CONNECTED = fail), waits until the drone is within 0.5 m of the goal and slower
   than 0.3 m/s (40 s timeout), and tracks the minimum distance from the odometry to the obstacle point cloud.
8. Run 1: first goal planned, then `state_machine_node` died with exit code -6 (the assertion text and backtrace quoted below are from the replicator's notes; the debugger output itself was not saved):
   `Eigen::PlainObjectBase::resize ... Assertion ... "Invalid sizes when resizing a matrix or array."`. A gdb
   backtrace points to `TrajOptimizer::tryQPCloseForm` at `planning/poly_opt/src/traj_optimizer.cpp:490`
   (`Eigen::MatrixXd Rpf(3 * m_ - 3 - n_, 6 + n_)`), called from `fsm.cpp:187`. `n_` ("fixed_pos number",
   `planning/poly_opt/include/poly_opt/traj_optimizer.h:57`) is never assigned anywhere, and `fixed_pos_` is
   never filled (only read at `traj_optimizer.cpp:480`), so `n_` should be 0. The upstream CMake sets
   `CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g"` without `-DNDEBUG`, so Eigen asserts are on. Fix (image copy):
   `int n_ = 0;`. Whether the authors' builds happened to get a zero there is not known.
9. Test with 4 goals: PASS. Then run A (seed 1), run B (seed 2) with the Table I setting, and run C with the
   upstream launch defaults (450 cylinders + 100 rings, 7 m/s, 5 m/s^2) as an extra.

## Result

Run A (seed 1), last lines of the demo output:

```
[bench] metric (Table I)               ours      paper
[bench] comp. time (ms)                1.14       4.76
[bench] seg. num                       2.23       4.05
[bench] ctrl cost (m2/s3)             35.68      24.97
[bench] traj. duration (s)             5.59       5.49
[bench] traj. length (m)              14.05      13.21
[bench] succ. rate (%)               100.00      96.01
[bench] goals 30, one-shot 0, reached 30, min clearance 0.25 m, mean optimize time 0.42 ms
[demo] RESULT: PASS (succ 100.0% >= 90; time 1.14 ms <= 14.28; length 14.05 m within 20% of 13.21; min clearance 0.25 m >= 0.1; goals 30/30)
```

| Metric (Table I, "Proposed First Traj.") | Paper | Run A (seed 1) | Run B (seed 2) | Run C (upstream map 450+100, 7 m/s, 5 m/s^2) |
| --- | --- | --- | --- | --- |
| Comp. time (ms), mean | 4.76 | 1.14 (median 0.45) | 0.71 (median 0.56) | 2.06 (median 0.59) |
| Seg. num | 4.05 | 2.23 | 2.27 | 2.24 |
| Ctrl. cost (m^2/s^3), mean | 24.97 | 35.68 (median 27.40) | 34.15 (median 26.94) | 34.05 (median 33.31) |
| Traj. duration (s) | 5.49 | 5.59 | 5.49 | 5.32 |
| Traj. length (m) | 13.21 | 14.05 | 13.84 | 13.41 |
| Succ. rate (%) | 96.01 | 100 (30/30) | 100 (30/30) | 96.67 (29/30, goal 14 "bypass") |
| Goals reached in flight | - | 30/30 | 30/30 | 30/30 |
| Min clearance to obstacle points (m) | - | 0.25 | 0.17 | 0.04 |
| Back-end optimize time (ms), mean | Table II: 2.82 (different metric set) | 0.42 | 0.42 | 0.64 |
| Demo verdict | | PASS | PASS | FAIL (clearance 0.04 < 0.1) |

Sources: `summary.json` of each run, per-goal rows in `goals.csv`, the planner's own output in `roslaunch.log`
(all written to `TGK_OUT`). Means are over successful goals.

Reading: success rate, length and duration agree with Table I. The first-trajectory computing time is 4-7x
lower than the paper's (different CPU: paper i7-4702HQ at 2.2 GHz; also possibly a sparser environment, since the
paper's obstacle shapes are not given). The control cost is clearly higher (mean +37-43 %; the median is close to
the paper's mean, the mean is pulled up by a few long detours, e.g. run A goal 4: 103 m^2/s^3, 24.7 m). The
trajectories have about 2 segments instead of 4: the 150 random cylinders of 0.5-1.0 m radius leave most 10-15 m
goals reachable through one intermediate state. Run C (upstream dense map, not a Table I setting) failed my
clearance check with 0.04 m to the nearest obstacle point; the planner did not report a collision or emergency
stop (`grep -c "ABOUT TO CRASH\|Replan fail"` = 0 in all runs).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__TGK-Planner.git
cd ZJU-FAST-Lab__TGK-Planner
docker build -t osrr/zju-fast-lab__tgk-planner:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zju-fast-lab__tgk-planner:demo
# second run, results kept on the host:
mkdir -m 777 <out>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e SEED=2 -v <out>:/out -e TGK_OUT=/out \
    osrr/zju-fast-lab__tgk-planner:demo
# upstream default map and limits:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e OBS_NUM=450 -e CIRCLE_NUM=100 \
    -e VEL_LIMIT=7.0 -e ACC_LIMIT=5.0 osrr/zju-fast-lab__tgk-planner:demo
```

A run of 30 goals takes about 6 minutes. No GPU and no downloads are needed.

## Limitations / notes

- Own harness: the repo has no benchmark scripts. Goal sampling, the obstacle map (the repo's `random_forest`
  generator with 150 cylinders, radius 0.5-1.0 m, height 2-4 m, no rings) and the success definition are mine.
  The paper says "150 obstacles" in a 40 x 40 m map but not their shapes; Sec. V-A uses 40 x 40 x 3 m. The map is
  re-randomised every run (`random_device` in `random_forest_sensing.cpp`), so runs are not bit-reproducible;
  `SEED` fixes only the goal sampling.
- Planner parameters are those of the upstream `planning.launch` (rho 0.01, replan_time 0.02 s, 5000 tree nodes),
  except the velocity and acceleration limits set to the paper's 5 m/s and 6 m/s^2 (upstream 7 and 5). The paper
  does not give rho or the time budget used for Table I.
- Each goal is planned from hover at the previous goal (the first one from the start pose on the ground,
  z = 0), through the FSM's GENERATE_TRAJ state; the first successful `plan()` call per goal is measured.
  "Comp. time" is the planner's own time to the first goal connection inside `rrtStar()`.
- Mapping of "Ctrl. Cost" to the printed "acc integral" is an assumption based on the unit (m^2/s^3).
- Not run: Zhou's front-end baseline (Table I second row), the back-end comparison (Table II: Zhou's, Richter's,
  Mellinger's, Tordesillas's), Fig. 5 (sampling strategy vs. uniform), Fig. 7 (integrated results), the onboard
  depth-camera mode (CUDA depth renderer; with `use_global_map=true` it is not needed), real flights.
- Changes to upstream code are applied only to the image's copy in the Dockerfile: `-std=c++14`,
  `PLUGINLIB_EXPORT_CLASS`, CATKIN_IGNORE for four packages, and `int n_ = 0;` in
  `traj_optimizer.h:57`. The last one is a real upstream bug (uninitialised member) worth reporting.
- Image 4.45 GB. Builds ran with `catkin_make -j3`; all containers with `--cpus=3`, CPU only.
- Working files (build and run logs, per-run `goals.csv`, `summary.json`, `roslaunch.log`, a small gdb helper
  script) are not included here.

## Reviewer note (2026-12-21)

Checked: the logs of runs A and B print `RESULT: PASS` (success 100 %, first-trajectory time 1.14 / 0.71 ms, length 14.05 / 13.84 m, min clearance 0.25 / 0.17 m, 30/30 goals); run C (dense upstream map, not a Table I setting) prints `RESULT: FAIL` on clearance 0.04 m. The upstream bug is real: `int n_;` at `planning/poly_opt/include/poly_opt/traj_optimizer.h:57` is never assigned anywhere in `poly_opt`, nor is `fixed_pos_` filled, and `n_` sizes the matrices at `traj_optimizer.cpp:490`.

The result stays `partial`: the benchmark harness, the map (random cylinders, re-randomised each run) and the reading of "Ctrl. Cost" as the printed acc integral are our own; control cost comes out 37–43 % above Table I and the segment count about half; computing times are not comparable across CPUs. Zhou's baseline, Table II and Fig. 5 were not run.
