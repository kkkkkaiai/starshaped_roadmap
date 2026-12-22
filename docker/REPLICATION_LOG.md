---
venue: ICRA
year: 2025
repo: kkkkkaiai__starshaped_roadmap
url: https://github.com/kkkkkaiai/starshaped_roadmap
commit: e806001
paper: Robot Navigation in Unknown and Cluttered Workspace with Dynamical System Modulation in Starshaped Roadmap
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/ (evaluate.py, headless.launch, star_ros_eval.patch)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (the two Gazebo worlds of Table I)
demo: "built-in Maze example by default; random start/goal navigation trials of a TurtleBot3 in the Forest and Maze worlds (headless Gazebo), success rate and time/length ratios as in Table I"
run_command: "docker build -t starshaped_roadmap . && docker run --rm starshaped_roadmap"
result: partial
result_detail: "FAIL against Table I (20 pairs per world instead of 30): modulation_nearest_group in our own wiring (the released node does not call it) reaches the goal in 15 % (Forest, paper 90) and 0 % (Maze, paper 83.3); the released node, FOA with roadmap, 35 % (paper 40) and 30 % (paper 80); FOA alone 0 % (paper 20.7); all other runs but one jam against an obstacle; the node's built-in Maze example succeeds 2 of 2"
fixes: "scikit-learn and networkx missing from requirements.txt; Python packages pinned; ROS apt source moved to packages.ros.org; headless launch without rviz; start, goal and controller from the environment through a patch applied to a copy of star_ros.py; own harness fault fixed (reset_world changed the obstacle layout, first evaluation discarded)"
image_size: 4.09 GB
build_minutes: 3
work_minutes: 170
date: "2026-12-22"
---

## Summary

The code builds and runs headless with both worlds of the paper's Table I. The navigation node of the repository works: it solves its built-in example in the Maze (2 of 2, 36.5 s of simulated time including the start of the node). **The success rates of Table I were not reproduced**, except that of the released node in the Forest; the configuration behind "Ours" is not known to us.

The released `star_ros.py` does not run the paper's controller. Its main loop calls FOA on the roadmap (`star_ros.py:833`), the baseline "FOA with RM" of Table I. The modulation controller is in the same file (`modulation_nearest_group`, line 524) but nothing calls it. The rows "modulation controller, our wiring" (`ours` in the outputs) are that function put in the place of the FOA call; how the authors called it for the paper is not in the repository, so this result says what the released code does, not that the paper's numbers are wrong.

| World | Method | Success %, ours (paper) | TTR %, ours (paper) | PLR %, ours (paper) |
| --- | --- | --- | --- | --- |
| Forest | modulation controller, our wiring | 15 (90) | 100 (100) | 100 (100) |
| Forest | FOA with roadmap (released node) | 35 (40) | 106.3 (137.0), 3 pairs | 105.3 (108.6), 3 pairs |
| Forest | FOA | 0 (20.7) | - (99.6) | - (109.9) |
| Maze | modulation controller, our wiring | 0 (83.3) | - (100) | - (100) |
| Maze | FOA with roadmap (released node) | 30 (80) | - (115.8) | - (94.9) |

20 start/goal pairs per world (paper: 30). DSM, the fourth method of the paper, was not run. Only the released node in the Forest is close to the paper.

## Repository

`env/` is a catkin package with the worlds (`rectangle_world` = Forest, `world1` = Maze), their `.pcd` maps, a TurtleBot3 Waffle and an rviz launch file. `ss_rm/` has the node `star_ros.py`, the method (`starshaped_re/`: boundary fit, roadmap, modulation) and three vendored libraries. The start and goal regions of the paper's Fig. 4 are in comments (`star_ros.py:700-710`). There is no evaluation script. The one issue (closed) is about the video.

The author's fork `kkkkkaiai/starworlds`, branch `v3`, has an earlier version of the node (`tests/test_online_star_ros.py:702`) whose loop does call `modulation_nearest_group`; there it included a repulsion term by default (`combine_pulsive=True`), off by default in the release. This is why that function was taken as the paper's controller.

## Steps

### Protocol and pass criterion (written 2026-12-22, before the first build and the first run)

Target: Table I of the paper (simulation, 30 random start/goal pairs per scenario).
Forest = `env/worlds/rectangle_world.world`, Maze = `env/worlds/world1.world`; start and goal regions from the comments in `ss_rm/star_ros.py:702-710`.

- 30 pairs per scenario, uniform in the regions, seed 0, rejected if closer than 0.30 m to an obstacle point of the bundled `.pcd`; same pairs for all methods; yaw 0 as in the released node.
- Methods: `foa_rm` (what the released `star_ros.py` runs), `ours` (released `modulation_nearest_group`, default arguments, `safety_margin` 0.25 of the node), `foa` (FOA straight to the goal, no roadmap). DSM is not included (no script or obstacle model for it in the repository).
- Success = the node's own test (within 0.1 m of the goal) within 120 s of simulated time. A run also ends as "stuck" if the robot stays within 0.15 m for 30 s. A crash of the node is a failure.
- TTR / PLR = mean over pairs solved by both methods of time (path length) divided by that of `ours`.

PASS needs all of:
1. `ours` success rate in the Forest >= 80 % (paper 90 %)
2. `ours` success rate in the Maze >= 73.3 % (paper 83.3 %)
3. `ours` success rate >= `foa_rm` success rate in both scenarios (paper 90 vs 40, 83.3 vs 80)
4. TTR of `foa_rm` > 100 % in both scenarios (paper 137.0 and 115.8)

### Protocol change at 13:15 (criterion unchanged)

The first evaluation (seed 0, stopped after 23 forest pairs) is invalid for every method: the harness called `/gazebo/reset_world`, which moves the obstacles to the `<model>` poses of the world file instead of the `<state>` poses that Gazebo loads and that the `.pcd` maps show. Harness fault, not the authors'.
Rerun with the obstacles restored to their poses at launch. Because machine time was limited that afternoon: 20 pairs per scenario instead of 30, and `foa` only in the Forest (the paper has no value for the Maze). A startup crash is still a failure in the main figure; the run is repeated once and given as a separate figure.

### Build

- `snapshots.ros.org` answers 403: `packages.ros.org` with the current key.
- `ModuleNotFoundError: No module named 'networkx'`; scikit-learn is also missing from `requirements.txt`.
- `star_ros_eval.py` is a patched copy of the node: start, goal and controller from the environment, time limit, JSON output. The default controller is the released one.
- The depth camera of the robot needs a display and is not created; the node does not use it.

### Checks

- Unmodified `star_ros.py`, built-in start and goal, 75 s limit, twice per world: Maze reached in 36.5 s both times (simulated time recorded from outside, start of the node included); Forest jammed near (-1.8, -1.3) both times.
- Obstacle poses read from Gazebo during the corrected evaluation agree with the `<state>` poses of the Forest world file within about 1 cm.

### Exploratory, outside the criterion

The controller with its repulsion term (`ours_pulsive`), first 8 of the same pairs per world: Forest 2 of 8, Maze 1 of 8.

## Result

Corrected evaluation, `--trials 20 --seed 0 --methods ours,foa_rm,foa --forest-only foa`:

```
scenario method   SR %           SR retry  TTR %          PLR %          pairs  contact  ms/step
forest   ours      15.0 ( 90.0)     15.0  100.0 (100.0)  100.0 (100.0)      3       20     3.24
forest   foa_rm    35.0 ( 40.0)     35.0  106.3 (137.0)  105.3 (108.6)      3       17     0.27
forest   foa        0.0 ( 20.7)      0.0    nan ( 99.6)    nan (109.9)      0       14     0.27
maze     ours       0.0 ( 83.3)      0.0    nan (100.0)    nan (100.0)      0       20     2.21
maze     foa_rm    30.0 ( 80.0)     30.0    nan (115.8)    nan ( 94.9)      0       17     0.24
SR retry: runs that crashed at startup repeated once.
In brackets: Table I of the paper. contact: runs with an obstacle moved > 2 cm or a lidar range < 0.15 m.
[demo] ours forest SR >= 80 %: NO
[demo] ours maze SR >= 73.3 %: NO
[demo] ours SR >= foa_rm SR in both: NO
[demo] foa_rm TTR > 100 % in both: NO
[demo] RESULT: FAIL
```

- The criterion failed on all four points. TTR in the Maze could not be computed because `ours` solved no pair.
- 83 of the 84 failures are "stuck": the robot ends 0.15 m or less from an obstacle point of the map, that is, touching it (the base is 0.27 m wide). The other one is a startup crash.
- The column `contact` is not a collision count: a lidar range below 0.15 m also occurs in runs that reach the goal.
- Startup crash (1 of 100 runs, `TypeError ... NoneType`): the node waits for the first scan (`star_ros.py:753`) but not for the first odometry message. Repeating that run did not reach the goal either.
- Controller time per step: 3.2 ms (Forest) and 2.2 ms (Maze) against 3.98 and 4.37 ms in the paper; indicative only, other jobs ran on the machine.

### Default demo of this pull request

The runs above were made with an earlier version of `docker/evaluate.py`, whose default was 3 random pairs per world with `ours` (0 of 6 goals reached). In this pull request the default is the released node (`foa_rm`) with its own start and goal in the Maze; the random pairs are an option (`--trials`). The image was rebuilt and run once in each mode:

```
[eval] maze pair 00 foa_rm  success=1 reason=goal time=34.7 s length=11.17 m min_range=0.14 m shift=0.000 m
[demo] maze, foa_rm: built-in goal reached: yes
[demo] RESULT: PASS
```

Short comparison, `--trials 2 --methods ours,foa_rm` (a check of the script, too few runs for a rate):

```
[eval] forest pair 00 ours    success=0 reason=stuck time=40.3 s length=3.17 m min_range=0.13 m shift=0.008 m
[eval] forest pair 00 foa_rm  success=0 reason=stuck time=51.8 s length=6.89 m min_range=0.12 m shift=0.013 m
[eval] forest pair 01 ours    success=0 reason=stuck time=33.1 s length=0.94 m min_range=0.13 m shift=0.012 m
[eval] forest pair 01 foa_rm  success=1 reason=goal time=36.5 s length=10.72 m min_range=0.13 m shift=0.000 m
[eval] maze pair 00 ours    success=0 reason=stuck time=41.0 s length=3.55 m min_range=0.14 m shift=0.000 m
[eval] maze pair 00 foa_rm  success=1 reason=goal time=41.2 s length=13.05 m min_range=0.13 m shift=0.000 m
[eval] maze pair 01 ours    success=0 reason=stuck time=32.4 s length=0.58 m min_range=0.12 m shift=0.014 m
[eval] maze pair 01 foa_rm  success=0 reason=stuck time=37.8 s length=2.39 m min_range=0.13 m shift=0.012 m

scenario method   SR %           SR retry  TTR %          PLR %          pairs  contact  ms/step
forest   ours       0.0 ( 90.0)      0.0    nan (100.0)    nan (100.0)      0        2     2.06
forest   foa_rm    50.0 ( 40.0)     50.0    nan (137.0)    nan (108.6)      0        2     0.23
maze     ours       0.0 ( 83.3)      0.0    nan (100.0)    nan (100.0)      0        2     2.44
maze     foa_rm    50.0 ( 80.0)     50.0    nan (115.8)    nan ( 94.9)      0        2     0.30
SR retry: runs that crashed at startup repeated once.
ours: modulation_nearest_group as called by docker/star_ros_eval.patch, not by the released node.
In brackets: Table I of the paper. contact: runs with an obstacle moved > 2 cm or a lidar range < 0.15 m.
[demo] ours forest SR >= 80 %: NO
[demo] ours maze SR >= 73.3 %: NO
[demo] ours SR >= foa_rm SR in both: NO
[demo] foa_rm TTR > 100 % in both: NO
[demo] RESULT: FAIL
```

## How to reproduce

The 100 runs, with the setup they were made with:

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/kkkkkaiai__starshaped_roadmap.git
cd kkkkkaiai__starshaped_roadmap
docker build -t starshaped_roadmap .
mkdir -p results && chmod a+w results                    # about 75 minutes
docker run --rm -v "$PWD/results:/results" -e SR_RESULTS=/results starshaped_roadmap \
    --trials 20 --methods ours,foa_rm,foa --forest-only foa
```

The same options work with the files of this pull request. There, `docker run --rm starshaped_roadmap` without options runs the built-in Maze example (about 1 minute). No GPU is needed.

## Limitations / notes

- 20 pairs instead of 30, one run per pair, and the outcome of a pair can change between runs (Maze pair 0 with the released node: stuck in the evaluation, goal reached in the short comparison); a success rate of 15 % on 20 runs has a wide interval, but 90 % is far outside it.
- Our choices: the clearance of 0.30 m for start and goal, start yaw 0 (as in the node), the limits (120 s, stuck after 30 s within 0.15 m), Python 3.8 instead of the paper's 3.10. None of these is given in the paper or repository.
- In the released `modulation_nearest_group` the modulation at the position of the robot (Eq. 14 of the paper) is commented out (`star_ros.py:536`) and a straight line to the local goal is used instead, unless an obstacle is near. One more reason not to read `ours` as the method of the paper.
- Open questions for the authors: which call and parameters gave "Ours" in Table I? Was contact with an obstacle handled (for example by a smaller robot model or a larger margin)? Not confirmed.

## Reviewer note (2026-12-22)

- Checked in the source: `modulation_nearest_group` appears only at its definition (`star_ros.py:524`), and the main loop calls `fast_avoid.avoid` (`:833`), so the released node does not run the controller of the paper.
- The figures for the paper's controller come from our own wiring of that function into the node. They describe the released pieces with that call, not the method of the paper, and should not be quoted as a refutation of Table I. A question to the authors has to come first.
- What is measured on unchanged code: the released node solves its built-in Maze example (2 of 2) and jams in its built-in Forest example (2 of 2), and with random pairs it reaches 35 % (Forest, paper 40 % for the same baseline) and 30 % (Maze, paper 80 %).
- A first evaluation was discarded because our harness moved the obstacles; the second one has 20 pairs instead of 30 because machine time was limited that afternoon. DSM was not run.
