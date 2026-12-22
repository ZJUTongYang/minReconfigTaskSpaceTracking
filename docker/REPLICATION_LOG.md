---
venue: RAL
year: 2022
repo: ZJUTongYang__minReconfigTaskSpaceTracking
url: https://github.com/ZJUTongYang/minReconfigTaskSpaceTracking
commit: d9c135c
paper: Optimal Task-Space Tracking With Minimum Manipulator Reconfiguration
languages: MATLAB
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/ (run_demo.sh, run_case_study.m, standins/, headless/, crosscheck/, LICENSE.ur_description)
base_image: gnuoctave/octave:11.1.0
gpu_required: "no"
data: bundled (the scene and waypoints are in main.m)
demo: "runs the authors' main.m unmodified (UR5, 4 waypoints, sphere and ground) in GNU Octave and checks the minimum number of reconfigurations with the authors' three solver functions and an independent shortest path"
run_command: docker build -t minreconf:demo . && docker run --rm minreconf:demo
result: partial
result_detail: "Case study of main.m: 2 reconfigurations, as in the authors' video (2), confirmed by the authors' DP, greedy and all-greedy functions and an independent shortest path; 301/301 waypoints tracked; the paper's four comparison cases and the real-robot test are not in the repo, and the paper text was not accessible"
fixes: "Robotics System Toolbox functions replaced by small Octave stand-ins, checked against Pinocchio and Coal (3000 configurations, 0 disagreements); Octave 11.1 needed for arrays of handle objects; public ur_description UR5 instead of loadrobot; 180 deg orientation interpolation direction fixed from the authors' video; headless drawing"
image_size: 4.17 GB
build_minutes: 1
work_minutes: 20
date: "2026-12-22"
---

## Summary

The authors' `main.m` runs unmodified in GNU Octave, with stand-ins for the MATLAB Robotics System Toolbox. It finds a tracking solution with **2 reconfigurations**, the minimum the authors' video states for this case study. The authors' dynamic-programming solver, their greedy solver, their enumeration of greedy sequences (only one exists here) and an independent shortest-path search over all IK solutions, written for this replication, all give 2.

The result is `partial`: only this case study is in the repository. The four comparison cases of the paper's Fig. 6, the sampling-based baseline and the real-robot test are not. The paper is paywalled and no open copy was found, so the reference number comes from the authors' video, not from the paper's text or tables.

## Repository

MATLAB, 12 `.m` files, two commits (both of 2022-02-26). `main.m` interpolates 301 end-effector poses, collects all collision-free inverse-kinematics (IK) solutions, labels continuous ones with the same colour, and chooses the colour sequence with the fewest changes. An RRT planner then fills in each reconfiguration. The README asks for MATLAB R2020b and the Robotics System Toolbox. There are no issues, open or closed. The video names another repository (`min_reconfig_taskspace_tracking`); it is not in the author's list of public repositories.

## Steps

1. **Reference numbers.** The paper has no open copy (OpenAlex: closed; the UTS repository marks its file closed access). The README's video (Google Drive, 179 MB) shows a "Case Study" with the scene of `main.m` (four waypoints, sphere, ground plane) and the text "An optimal tracking solution with 2 (minimum) reconfigurations is shown here".
2. **Octave version.** 9.4.0 cannot build arrays of handle objects (`octave_base_value::parent_class_name_list(): wrong type argument 'object'`), which `main.m` needs. 11.1.0 can, so no upstream file had to change.
3. **Stand-ins** (`docker/standins/`): robot model, forward kinematics, collision shapes and checks (GJK), bidirectional RRT, trajectory and transform helpers, `show`. The UR5 comes from the public ur_description URDF.
4. **IK frame.** `analyticUR5IK.m` inverts the pose of the URDF's `ee_link` frame, not `tool0`, which `main.m` names as end effector. Both have the same origin and differ by a constant 120 deg rotation, and `main.m` uses `tool0` only to plot positions, so the result is not affected. For 300 random poses the IK recovers the original joints in 300 cases (worst error 7e-13 rad).
5. **An ambiguous input.** The start and end orientations are exactly 180 deg apart, so the interpolation may turn either way; what `transformtraj` does in MATLAB depends on rounding. IK postures were drawn for both directions, without running any solver, and compared with the video: the wrist is above the path with the tool pointing down, which is `TURN=-1`. This was fixed before the first solver run.
6. **Pass criterion, written before the first solver run and not changed:**
   - C1: `main.m` runs to its end and its solution has exactly 2 reconfigurations.
   - C2: DP, greedy, the minimum over all greedy sequences and an independent waypoint-level shortest path agree.
   - C3: every tracked waypoint reaches its target pose within 1e-6.
7. **First attempts.** The first run was stopped before any result, to speed up the collision stand-in. The second ended with `plan: no path found in 10000 iterations`. The cause was in our stand-in: we had widened the elbow limit to +-360 deg, so the elbow had to go from 4.59 to 1.69 rad through 180 deg, where the folded arm hits itself. In the video the arm straightens instead. The URDF limit (+-180 deg) was restored, and joints outside their limits are moved by 360 deg. This affects only the reconfiguration motion, not the solver.
8. **Cross-check of the stand-ins** (`docker/crosscheck/`): 3000 random configurations; `tool0` pose within 1.5e-11 of Pinocchio; 568 self collisions and 1663 scene collisions, 0 disagreements with Coal.

No GPU is used. Nothing is compiled in the build.

## Result

| Case study (`main.m`) | Authors' video | This replication |
| --- | --- | --- |
| Minimum reconfigurations | 2 | 2 |
| Colours along the path | green, then cyan at the end | 1 (green) -> 6 (red, 21 waypoints) -> 7 (cyan) |
| Execution time | not given | 40.3 s at the code's 0.4 rad/s |

`main.m` has plot colours only for labels 1, 2, 6 and 7, so the labels 1, 6, 7 found here fit the authors' own run.

```
[demo] waypoints: 301, collision-free IK solutions: 977 (min 1, max 7 per waypoint)
[demo] continuous joint-space states (colours): 14, path segments: 19
[demo] colours used by main.m: 1 -> 6 -> 7
[demo] reconfigurations: main.m 2 | DP 2 (4 optimal, 2.5 ms) | greedy 2 (1 optimal, 1.7 ms) | all-greedy min 2 | independent 2
[demo] same optimal set from DP and greedy: 0
[demo] tracked waypoints: 301 of 301, worst position error 8.2e-16 m, worst rotation error 7.9e-15
[demo] final trajectory: 850 samples, 40.3 s at 0.4 rad/s, 2 samples in collision, largest joint step 0.034 rad
[demo] C1 2 reconfigurations as in the authors' video: 1; C2 all solvers agree: 1; C3 tracking: 1
[demo] RESULT: PASS
```

Three complete runs gave the same result; the joint trajectories of the first and last, compared byte by byte, are identical.

**Opposite turn (`TURN=1`), one run:** FAIL. 51 of the 301 waypoints (162 to 212) have no collision-free IK solution, so the path cannot be tracked completely. The authors' solvers give 3 changes, which include entering and leaving that gap; the independent search finds no complete path. The result therefore depends on the choice in step 5.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJUTongYang__minReconfigTaskSpaceTracking.git
cd ZJUTongYang__minReconfigTaskSpaceTracking
docker build -t minreconf:demo .
docker run --rm minreconf:demo
# keep the log, figure and joint trajectory
mkdir -p out && docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/out:/out" -e OUT_DIR=/out minreconf:demo
# stand-ins against Pinocchio and Coal
docker run --rm minreconf:demo docker/crosscheck/crosscheck.sh
```

The demo takes under a minute.

## Limitations / notes

- **Not reproduced:** Cases 1-4 of Fig. 6 (video: 2, 1, 1 and 1 reconfigurations; 42.58, 44.06, 47.14 and 38.05 s), the sampling-based baseline (3 to 14 reconfigurations in the video) and the real-robot test. Their waypoints and code are not in the repository.
- **DP and greedy return different optimal sets here** (4 sequences and 1). Both have the same minimum. The greedy solver changes colour only when forced, while the DP also returns sequences that change earlier in an overlap.
- **Speed:** greedy took 1.5-1.7 ms and DP 2.4-2.5 ms (median of 20 calls, Octave). The direction agrees with the abstract's claim of a faster greedy strategy, but one small problem is weak evidence.
- **Final smoothed trajectory:** in 2 of 850 samples (161 and 162) the forearm cylinder overlaps the sphere by less than 1 mm, at the end of the first tracked section, just before the first reconfiguration. No sample hits the arm itself, and all points before smoothing are free of collision. `jointCubic.m` fits a spline through the path and `main.m` does not check collisions afterwards. The spline also depends on the reconfiguration motion, which comes from our RRT stand-in, so this may differ in MATLAB.
- **Assumed, not verified against MATLAB:** the body numbering of `loadrobot("universalUR5")` (inferred from `setUpCollisionDetection.m`) and that a body is not tested against its parent.

## Reviewer note (2026-12-22)

- The values agree with the saved outputs of the runs. The pass criterion and the posture comparison were written before the first complete run.
- The choice of the turning direction was checked in the images: in the frames of the authors' video the wrist stays above the path, as in the drawings for `TURN=-1`; with `TURN=1` parts of the arm are below the ground plane. The other turn gives 3 reconfigurations, so the result depends on this choice, and only a run in MATLAB can settle what `transformtraj` does there.
- `partial`: one case study, compared with a number stated in a video. Four solvers agree that 2 is the minimum for this input, but three of them are the authors' functions and all use the same discretised IK solutions.
- The comparison cases, the sampling-based baseline and the real robot are not covered, and the paper was not read.
