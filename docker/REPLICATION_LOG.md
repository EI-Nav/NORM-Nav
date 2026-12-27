---
venue: ICRA
year: 2026
repo: EI-Nav__NORM-Nav
url: https://github.com/EI-Nav/NORM-Nav
commit: 846d942
paper: "NORM-Nav: Zero-Shot Mobile Robot Navigation with Natural Language Behavioral Constraints"
languages: Python, C++
ros: ROS 2 Humble (Gazebo Classic 11, Nav2)
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/sim.launch.py, docker/tasks.py, docker/world_tools.py, docker/mask_publisher.py, docker/metrics.py, docker/run_task.py, docker/run_demo.py, docker/run_perception.py, docker/get_weights.py, docker/Dockerfile.perception
base_image: ros:humble-ros-base-jammy
gpu_required: "no for the navigation demo; yes for the optional detector run (GroundingDINO + SAM 2, about 1.8 GB)"
data: "none; the authors' world with the public osrf/gazebo_models (their model bundle on Baidu needs an account and was not used)"
demo: "5 navigation tasks in the authors' MEDIUM world, with and without the behavioural constraint, headless; constraint published by hand, object masks projected from the simulator"
run_command: "docker build -t osrr/ei-nav__norm-nav:demo . && docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=36 osrr/ei-nav__norm-nav:demo"
result: partial
result_detail: "15 trials with a hand-written constraint in the authors' MEDIUM world: 8 of 15 succeed (53 %), 0 of 15 without; paper 80-90 % per category. Own criterion (success >= 80 %, BFA >= 84 %, better than without) not met: BFA 96 % is, success is not. Region avoidance 5/6, traversable curtain 2/3, region following 1/3, combined 0/3 (simulated robot drives at twice the commanded speed; 2/3 with corrected wheel sizes, unscored). Stand-ins: LLM output by hand, object masks from the simulator; the real GroundingDINO + SAM 2 tracker works in two trials of one task (car box 0.65 and 0.51 m off). Tasks and evaluator are ours; baselines not released"
fixes: "FAST_LIO submodule and Livox-SDK2 built in the image; Fast DDS instead of Cyclone DDS; lidar plugin set to always_on for headless use and to a quarter of the rays; fusion layer timeout 15 s instead of 5 s, because it uses wall time; own headless launch, mask publisher and evaluator; no upstream file changed"
image_size: 4.5 GB (demo), 11.3 GB (with the detector)
build_minutes: 9
work_minutes: 200
date: "2026-12-26"
---

# EI-Nav/NORM-Nav

## Summary

NORM-Nav turns a sentence such as "walk on the right side of the car" into costmap layers for Nav2. All 14 ROS packages
build unmodified and the authors' chain runs headless: object modeling, constraint compensation, semantic, directional
and velocity layers, fusion, Nav2. In 15 trials with the constraint and 15 without, the constraint clearly changes the
paths, but only 8 of 15 constrained trials (53 %) meet our success rule, against 80-90 % in the paper. Our criterion,
fixed before the first scoring run (success >= 80 %, BFA >= 84 %, better than without), is therefore **not met**. The three
"combined" trials fail only on speed, because the simulated robot drives at twice the commanded speed; with the wheel
sizes corrected in a separate, unscored check 2 of 3 succeed.

Stand-ins: the LLM (needs a paid key) is replaced by a hand-written constraint message, and the detector by masks from
the simulator. The real GroundingDINO + SAM 2 tracker was run in two trials of one task and worked.

## Repository

- Upstream: ROS 2 Humble workspace; parser (Qwen through DashScope), GroundingDINO/SAM 2 tracker, object modeling, costmap
  layers, Nav2 bring-up for simulation and real robot, three Gazebo worlds. Branches main and gh-pages; no issues, pull
  requests or releases on 2026-12-26.
- Not included: evaluation code, start/goal pairs, reference paths, number of trials, baselines (BehAV, InstructNav).
- Gazebo models: everything the three worlds use is in osrf/gazebo_models except `text_model1..3` (house number signs).
- The worlds contain no crosswalk, lawn or curtain, which the paper's tasks need.

## Steps

1. Dockerfile on `ros:humble-ros-base-jammy`. The FAST_LIO submodule is empty in a plain clone and is cloned at the pinned
   commit; Livox-SDK2 is built from the bundled copy; `colcon build` finishes without changes.
2. Cyclone DDS: `Failed to find a free participant index for domain 36` -> `rmw_fastrtps_cpp`.
3. No point cloud without a Gazebo window: the lidar sensor has no `always_on`, so it is only updated while a client
   watches it. Our launch file adds it to the robot description.
4. The simulator ran at 0.1 x real time with 20000 rays per scan. The plugin's own `downsample` is set to 4: about 0.2-0.6 x
   with the whole stack. All times below are simulated time.
5. `costmap_fusion_node.py:249,325,356` measures its 5 s layer timeout with `time.time()`. Below real time the geometric
   layer then drops out (86 warnings in one run), so the timeout is 15 s in a copy of the parameter file.
6. `spawn_entity` reports a timeout although the robot appears; harmless.
7. 30 scoring trials: 5 tasks x 3 start positions x with/without constraint, shipped parameters (alpha 1.0).
8. Unscored checks on single causes (below), each with one change in a mounted copy.
9. Detector image: torch 2.5.1, transformers 4.51.3, Grounded-SAM-2. Two mistakes of ours came first: scipy too new
   for the system scikit-learn, and transformers 4.46.3, which lacks the `threshold` argument the tracker uses (the README
   gives no version).

## Result

Ground truth from Gazebo. A trial succeeds if the goal is reached within 240 s and the constraint is respected (>= 90 % of the
path beside the object on the commanded side, object not entered, commanded speed kept within 25 %).

| Category (tasks) | Source | SR [%] | SPL [%] | FD [m] | BFA [%] |
|---|---|---|---|---|---|
| Region following (F1, n=3) | paper Table III | 90 | 65.77 | 2.14 | 89 |
| | ours, with constraint | 33 | 33.3 | 1.84 | 82.6 |
| | ours, without | 0 | 0 | 2.04 | 65.0 |
| Region avoidance (A1+A2, n=6) | paper | 90 | 58.92 | 2.16 | 87 |
| | ours, with constraint | 83 | 73.7 | 1.10 | 99.8 |
| | ours, without | 0 | 0 | 3.14 | 67.7 |
| Traversable obstacle (T1, n=3) | paper | 80 | 67.26 | 1.35 | 84 |
| | ours, with constraint | 67 | 65.7 | 0.44 | 100 |
| | ours, without | 0 | 0 | 6.71 | 0 |
| Combined (C1, n=3) | paper | 90 | 54.87 | 3.01 | 85 |
| | ours, with constraint | 0 | 0 | 1.25 | 100 |
| | ours, without | 0 | 0 | 1.47 | 92.7 |

FD and BFA are means over trials that reached the goal. SPL and FD depend on tasks and reference paths, which are ours, so
they are not comparable in value. "Without" counts a trial as failed when the (unknown) instruction is not respected; the
goal itself was reached in 11 of 15 of them, and in 14 of 15 with the constraint.

```
[demo] SR with constraint 0.53 (>= 0.80), without 0.00, mean BFA 0.962 (>= 0.84)
[demo] RESULT: FAIL
```

Why the seven constrained trials failed:

- F1, starts 0.5 m and 1.0 m left of the centre: the robot moves to the right but is on the right half for only 17 % and
  71 % of the crosswalk.
- A2, third start: goal reached on the correct side, but 0.17 m of the path cut the lawn.
- T1, third start: Nav2 got stuck beside the doorway and gave up after 90 s.
- C1, all three: both sides correct, limit published (30 % = 0.15 m/s), but the robot drove 0.30-0.32 m/s (next item).

Checks on causes (unscored, one to six trials each):

| Check | Observation |
|---|---|
| Wheel sizes | `NaviBot_sim.xacro:216-219` writes `0.13*2` and `${radius_wheel} * 2` outside `${}`. Measured: command 0.25 -> 0.50 m/s, 0.50 -> 1.00 m/s, 0.5 -> 0.26 rad/s. With 0.26 and 0.12 written as numbers, speed beside the car is 0.15-0.19 m/s and C1 succeeds in 2 of 3 trials (the third stopped 2.8 m short); F1 is still 0 of 2 (83 % and 75 % on the right), T1 from the third start still fails |
| Obstacle layers | `nav2_params_sim.yaml:195-196,237-238` accept heights 0.1-0.3 m, but the map origin is at the IMU, so the laser scan lies near height 0. The local costmap had 0 occupied cells while passing the car; with the real-robot values (-1.0 to 1.0) it had 43 lethal cells. One A1 trial without the constraint no longer pushed 7.9 m into the car, but still did not reach the goal |
| Exponent alpha | At the shipped 1.0 the directional cost equals Eq. 14 with Table II. At other values it differs: `directional_constraint_costmap_node.py:660-690` runs from right to left for every direction, so alpha 3 (the paper's value) weakens "right" and strengthens "left". With alpha 3, F1 gave 1 of 3 with 0 % on the right in the two others (17 % and 71 % at alpha 1) |
| Null traversability | Simulation threshold 50 (`constraint_compensation_params_sim.yaml:58`) is below the free-space value 60 (`geometric_traversability_costmap_params_sim.yaml:49`), so an object without a stated traversability should always become non-traversable; the real-robot file has 80. One F1 trial with null: the robot went around the crosswalk and did not reach the goal in 240 s |

Is the lidar height range meant for a map origin on the ground, and which alpha was used for Table III? The repository does
not say.

Real detector (A1, first start position, own criterion fixed beforehand: box centre within 1.5 m and trial success): GroundingDINO-tiny
+ SAM2.1-small on the simulated camera, prompt "car.", found the car with score 0.82; box centre 0.65 m from the true
centre; trial successful. A repeat from the finished image also passed (0.51 m, 76 frames). Both runs came after two aborted
attempts caused by our package versions (step 9), in which no detection was made.

```
[perception] frames 116, box centre error 0.65 m (<= 1.5), trial success True
[perception] RESULT: PASS
```

The final image was also run with its default settings (first start position only, 5 trials with and 5 without): 4 of 5
with the constraint succeed, 0 of 5 without, C1 again too fast (this is the easiest start position, so it does not
replace the 15 trials):

```
[demo] SR with constraint 0.80 (>= 0.80), without 0.00, mean BFA 1.000 (>= 0.84)
[demo] RESULT: subset of 5 of 15 constrained trials, the criterion needs VARIANTS="0 1 2" (our full run: 8 of 15, FAIL)
```

The simulation of this run is from the final image; only the wording of the last line was changed afterwards, and the
summary was printed again from the recorded trials.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/EI-Nav__NORM-Nav.git
cd EI-Nav__NORM-Nav
docker build -t osrr/ei-nav__norm-nav:demo .
docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=36 osrr/ei-nav__norm-nav:demo
# all 30 trials (about 90 minutes here)
docker run --rm --cpus=3 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=36 -e VARIANTS="0 1 2" osrr/ei-nav__norm-nav:demo
# real detector, NVIDIA GPU
docker build -t osrr/ei-nav__norm-nav:perception -f docker/Dockerfile.perception docker
docker run --rm --gpus all --cpus=3 --memory=24g -e ROS_DOMAIN_ID=36 osrr/ei-nav__norm-nav:perception
```

(Commands and end lines of the first version; this branch prints two end lines, see "Test of this branch".) With all 30 trials the demo prints `RESULT: FAIL` and exits with 1 when the criterion is not met, as here. The default run
(5 + 5 trials, about 15 minutes) only says how many trials it covers.

## Limitations / notes

- LLM parser not run: it needs a paid key. The message is built with the authors' own output class.
- Object masks come from the simulator in all scored trials; crosswalk and lawn are virtual regions, the curtain and its
  wall are our models. No baseline method was run.
- Tasks, reference paths, success rule and evaluator are ours; only 3 trials per task, no confidence interval.
- Shipped simulation parameters differ from the paper: alpha 1.0 (paper 3.0), 0.1 m cells over 20 x 20 m (0.05 m over
  10 x 10 m), Smac 2D + MPPI (A* + TEB). Changed by us: fusion timeout, lidar density, headless launch.
- Shared host with high load, simulation slower than real time: planner and controller timings are not meaningful, and
  repeated trials vary (A1 without the constraint once got stuck and once reached the goal).
- `docker/` is in the upstream `.gitignore`; add the files with `git add -f`.
- At most 3 parallel jobs were used (3 CPUs, 24 GB); the GPU only for the short detector runs.

## Reviewer note (2026-12-27)

- The 30 scored trials were evaluated again from the recorded paths with separate code: distance to the goal, share of the path on the commanded side,
  crossing of the doorway and speeds agree, and so do the 8 successes of 15 with the constraint and 0 of 15 without. The own lawn check also finds the failed A2 trial.
- Speed divided by command, in steady driving: 2.00 in the scored trials and 1.00 with the corrected wheel sizes, so the wheel remark is confirmed.
- "0 of 15 without the constraint" counts an instruction the robot never received. In C1 without the constraint the robot already keeps both sides in 2 of 3
  trials and fails on speed only, so this task shows little about the side constraint.
- The criterion file (21:21) is older than the first scored trial (21:41). The result stays **partial**: criterion missed, own tasks and evaluator, stand-ins
  for the language model and, in the scored trials, for the detector.

## Test of this branch

Same computer as the replication, 2026-12-27, CPU only for the simulation (3 CPUs, 24 GB).

- **Changes against the tested version**: `run_task.py --fixes` and `FIXES=1` in the demo apply `docker/extra_trials.patch` to a
  copy of the authors' robot description and Nav2 parameters. The demo now prints every trial, every criterion and two end lines:
  INSTALLATION (all trials ran to their end and the authors' chain built a box for every object) and COMPARISON (the criterion above,
  unchanged; "not decided" for a subset). The exit code of the default run also needs INSTALLATION; otherwise it is as before.
- **15 trials with the constraint and corrected wheel sizes** (as xacro expressions; the patch also has the obstacle heights of the real-robot
  file, which we found afterwards to have no effect on the local costmap, see below), an extra
  that does not replace the scored 8 of 15. Every trial ran once, same tasks, starts, seeds and success rule. Expectation written
  before: about 10-11 of 15. Result: **12 of 15**, mean BFA 98.6 %.

| Category | Released files (scored) | With `extra_trials.patch` (extra) | Paper |
|---|---|---|---|
| Region following | 1/3 | 3/3 | 90 % |
| Region avoidance | 5/6 | 5/6 | 90 % |
| Traversable obstacle | 2/3 | 2/3 | 80 % |
| Combined | 0/3 | 2/3 | 90 % |

  The three failures are all from the third start position. A2: goal reached, but 2.13 m of the path cut the lawn (0.17 m with the
  released files). T1: the robot passed the doorway, then stopped behind the wall, 4.9 m from the goal. C1: both sides and speeds correct, but it stopped
  1.8 m from the goal. One run per trial cannot exclude chance: with the wheel sizes alone, F1 had
  failed in both trials from starts 2 and 3.
- **Wheel sizes**: `${0.13*2}` and `${radius_wheel*2}` tested in exactly this form. The wheel joints are at y = +-0.13 m, so 0.13 m is half of
  the separation. Speed divided by command in steady straight driving: 2.00 in the 15 scored trials, 1.00 in these 15.
- **Obstacle heights** (corrects the row "Obstacle layers" above): `/scan` has the frame `imu_link`, and `odom` starts at the IMU (all static
  offsets are 0), about 0.19 m above the ground. In three trials with the released file the scan points were between -0.04 and 0.03 m in
  `odom` (5 to 95 %), a share of 0.000 in the accepted 0.1-0.3 m, and no message of the local costmap had an occupied cell. The heights of
  the real-robot file (-1.0 to 1.0) alone do not change this: in two trials the local costmap again stayed empty, although the car was
  0.7 m away. The obstacle layer of Nav2 has a second limit of its own, `min_obstacle_height` with the default 0.0, and the scan is
  slightly below 0. (The 43 cells reported above came from a trial in which the robot pushed the car.) With `min_obstacle_height: -1.0` also in the layer,
  92 of 153 messages had occupied cells while passing the car. But then the curtain is an obstacle for the local planner too: in the one T1 trial
  with this setting (first start, 32 s) the robot did not pass the doorway, which it did in all our other trials with the constraint from this start. So we
  suggest no change. The global costmap gets obstacles through the fused map in all cases.
- **Null traversability**, read from the published `/compensated_behavioral_constraints`: a crosswalk sent with 0 comes out as 2 (non-traversable) in
  all 48 messages, because its mean geometric cost is 60 (free space) and the threshold is 50. In the two trials with null (one of them from the replication), the robot
  drove mostly beside the crosswalk. With the threshold of the real-robot file, 80, the crosswalk becomes 1 (traversable), but so does the car (mean cost
  61-76), and the A1 trial did not reach the goal in 60 s. So 80 is no solution in the simulation. The examples in the parser prompt give 1 for a road,
  so null may be rare there.
- **Exponent alpha**, authors' function called on a box: at 1/4 from the left, middle and 3/4 the cost is 75/50/25 for "right" at alpha 1, as in
  Eq. 14 with Table II. At alpha 3 it is 43/13/2 for "right" and 56/86/97 for "left"; Eq. 14 gives 93/50/43 and 6/50/56.
- **Final test from a fresh clone of the branch**: image built without cache (14 packages, no change), default demo (first start only, about 25 minutes):
  3 of 5 trials with the constraint succeed (4 of 5 in the earlier run of the same trials). C1 is too fast as before; in A2 0.56 m of the path cut the lawn.
  Afterwards only comments and documentation were changed.

```
[demo] INSTALLATION: PASS (10 of 10 trials ran to their end)
[demo] FAIL success rate with constraint 0.60 >= 0.80
[demo] ok   mean BFA 0.993 >= 0.84
[demo] ok   success rate with constraint > without (0.00)
[demo] COMPARISON: not decided, 5 of 15 trials with the constraint and only the easiest start; VARIANTS="0 1 2" runs all (our full run: 8 of 15, FAIL)
```

- **Not repeated here**: the detector run (the GPU was in use by other jobs). Its image and script are unchanged; `run_task.py`, which it calls, only has the
  new option.
