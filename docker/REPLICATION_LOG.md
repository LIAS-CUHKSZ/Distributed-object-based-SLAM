---
venue: ICRA
year: 2025
repo: LIAS-CUHKSZ__Distributed-object-based-SLAM
url: https://github.com/LIAS-CUHKSZ/Distributed-object-based-SLAM
commit: f785989
paper: Distributed Invariant Kalman Filter for Object-Level Multi-Robot Pose SLAM
languages: MATLAB (live scripts), Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/ (mlx2m.py, prepare.py, demo.sh, evaluate.m, check.py, pdf_curve.py, compare_curve.py, new_noise.m, shims/)
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (simulation and YCB-Video .mat files of the authors); BOP ycbv scene_gt/scene_camera of 3 scenes read by range request for the check only (about 132 MB)
demo: main1.mlx (DInCIKFc on data_6666) against the authors' own curve, and main2.mlx on YCB-Video sequences 7, 22 and 27, in Octave without display
run_command: docker build -t dincikf:demo . && docker run --rm dincikf:demo
result: partial
result_detail: "main1 as released equals the authors' MATLAB curve to 0.00001 m (1801 steps); Table I sim 1: SCI 0.237 and InEKF 1.038 m (paper 0.240 and 1.038), DInCIKFc 0.116 m (paper 0.173; 0.174 with CI weight 0.99999 in place of 0.9994); sim 2 diverges (3.0 m, paper 0.082): released data inconsistent for robots 1 and 2; YCB-Video 0.0129/0.0091/0.0120 m (paper .013/.012/.014), but its measurements are the ground-truth annotations; sequence 39 (not in the paper), with the FoundationPose estimates, equals the authors' stored result (0.142 m); demo prints FAIL (P2, P4 better than the 20-25 % band)"
fixes: "live scripts extracted from .mlx; stand-ins for angle2dcm, dcm2angle, dcm2quat and drawing functions; fminbnd with extra arguments; Windows path separator"
image_size: 4.4 GB
build_minutes: 1
work_minutes: 145
date: "2026-12-23"
---

## Summary

The authors' live scripts run in GNU Octave with their code unchanged. The run of `main1.mlx` as released gives
the authors' own stored curve to 0.00001 m, and in Simulation 1 the averages of the two baselines of Table I come out
within 0.003 m (InEKF 1.038 m in both, SCI 0.237 m, paper 0.240 m). `main2.mlx` on YCB-Video sequence 39, the one released
file with FoundationPose estimates, gives the authors' stored trajectories to 0.00001 m. Three things keep the result at partial:

- **Table I, DInCIKFc.** With the released settings the proposed filter is better than in the paper (0.116 m, paper
  0.173 m). One constant explains it: with the CI weight 0.99999 in place of the released 0.9994 all the values of the
  table come out (0.174 and 0.198 m, paper 0.173 and 0.198 m). We found this value after the first runs. The paper
  describes neither: it takes the weight from the minimum trace.
- **Simulation 2.** The released `cooldata.mat` is not consistent: robots 1 and 2 drive one path and are measured on
  another. All the methods diverge on it (metres, paper 0.08 to 0.33 m), also in the authors' own stored result.
- **Table II.** The object "measurements" in the released YCB-Video data are the ground-truth annotations of the
  data set, not the output of FoundationPose, and the released `main2.mlx` runs the method with the communication
  between robots switched off. The file of sequence 39, which is not in the table, does hold the FoundationPose estimates.

## Repository

Two live scripts (`matlab_scripts/main1.mlx`, `main2.mlx`), the filter functions (part `.m`, part `.mlx`), stored
data sets, result figures (vector PDF) and trajectories (CSV), FoundationPose results as JSON and YAML, Python
helpers for conversion and display, and a CoppeliaSim scene. One branch, 8 commits, no licence file. One issue (open): #1
asks where the data set comes from; a contributor asked back whether YCB or the simulation is meant (2024-12-07), nothing since.

CoppeliaSim was not installed. `office.ttt` is a binary, compressed scene whose scripts could not be read without the program; `simpath/` and `simpath1/`
hold quaternion, position and time per robot, for display. The filter does not use them.

## Steps

### Pass criterion, written before the first run of the filter

- P1: `main1.mlx` as released against the curve in `TestResults/data_6666/data_6666rmse.pdf`: mean absolute difference < 0.02 m.
- P2: Table I, Simulation 1 (`data_6666`): DInCIKFc within 25 % of 0.173 m, and DInCIKFc < DInCIKF < SCI < InEKF.
- P3: Table I, Simulation 2 (`cooldata`, robot 3 with 1 m initial deviation): DInCIKFc within 50 % of 0.082 m, and better than SCI and InEKF.
- P4: Table II (`main2.mlx`, sequences 07, 22, 27): within 20 % of 0.013, 0.012 and 0.014 m.

When it was written, only the authors' stored CSV and PDF results had been read. Success only if all four hold. The criterion was not changed. P1 holds; P2, P3 and P4 fail (P2 and P4 because the
result is better than the paper: 0.116 m against at least 0.130 m, and 0.0091 m against at least 0.0096 m for sequence 22).

### Chronology

1. Extracted 39 live scripts with `docker/mlx2m.py` (code paragraphs unchanged, prose as comments).
2. Read the authors' stored trajectories against the ground truth in the data sets, to find which file belongs to
   which experiment. `ycbvnimu7`: 0.0126 m / 0.0100 rad, as in Table II.
3. First run of `main1`: `error: fminbnd: function called with too many inputs`. Octave does not pass extra arguments;
   added a stand-in (golden section, MATLAB's tolerance). Its result does not matter for the released code (see below).
4. Compared the run with the vector curve of the authors' PDF (`docker/pdf_curve.py`): equal.
5. All methods for Simulation 1 and 2, `main2` for three sequences, then the checks and variants below.
6. Read `scene_gt.json` and `scene_camera.json` of scenes 7, 22 and 27 from the split zip of
   `bop-benchmark/ycbv` (Hugging Face) by range request, and compared them with the stored measurements.
7. Built the image and ran the demo as a non-root user.

Stand-ins (all in `docker/shims/`): `angle2dcm`, `dcm2angle`, `dcm2quat` (Aerospace Toolbox), `fminbnd`, and empty
drawing functions. In the copies of the main scripts only the data set name, the vector `Method`, the initial
deviation and `dataset\` (Windows separator) change.

All runs CPU only, on two cores, with one or two Octave threads.

## Result

### Simulation 1 (`data_6666`), average position error (m) / rotation error (rad)

| | DInCIKFc | DInCIKF | SCI | InEKF |
| --- | --- | --- | --- | --- |
| Paper, average robot | 0.173 / 0.002 | 0.198 / 0.002 | 0.240 / 0.003 | 1.038 / 0.021 |
| Ours, average robot | **0.116 / 0.002** | 0.116 / 0.002 | 0.237 / 0.002 | 1.038 / 0.020 |
| Paper, robots 1 to 5 | .509 .038 .081 .073 .167 | .629 .039 .084 .073 .167 | .766 .033 .175 .099 .210 | 1.702 .922 .812 .991 .991 |
| Ours, robots 1 to 5 | .285 .066 .066 .066 .098 | .320 .048 .049 .066 .097 | .766 .033 .075 .100 .211 | 1.702 .925 .810 .758 .993 |

Curve of the authors' PDF (DInCIKFc): 1801 of 1801 steps, mean 0.3427 m in both, mean absolute difference 0.00000 m,
largest 0.00008 m. The figure shows the norm over the five robots, without the division by N of the formula in the paper.

Two entries of the table look like misprints: SCI robot 3 (.175, ours .075) and InEKF robot 4 (.991, the same as
robot 5; ours .758). With our values the averages are 0.237 and 1.038 (table 0.240 and 1.038); with the printed ones they
would be 0.257 and 1.084.

Local odometry (robot 1 without help): 5.68 m for robot 1, 1.21 m on average.

The row "Average Object" of the table fits the norm over all the object estimates at the last step
(`ATE_ALL.m`), not an average: DInCIKFc ours 0.384 / 0.005 (paper 0.427 / 0.005), SCI 1.02 / 0.015 (1.101 / 0.017),
InEKF rotation 0.134 (0.132; the position, 6.0 against 1.210, does not fit). The mean per object is 0.072 m for DInCIKFc and
0.064 m for DInCIKF.

### Weights: paper and code

The paper takes the weight of the last fusion from min tr(P). `conventionalCI.m` computes it (line 16) and then
overwrites it with `omega=0.9994` (line 22). SCI has the fixed weight 0.999998 (`SCI_Liegroup.m:7`). Objects are
fused after 20 stored neighbour estimates (`Refine_obj_pose.m:20`), the paper says 6. They are fused as independent
(`IndepPoseFusion`), the paper uses fast CI.

| Variant (Simulation 1, one change each) | DInCIKFc (m) | robots 1 to 5 | DInCIKF (m) | NEES/6, median per robot |
| --- | --- | --- | --- | --- |
| Released: weight 0.9994, 20 estimates | 0.116 | .285 .066 .066 .066 .098 | 0.116 | 0.24 to 0.78 |
| Weight 0.99999 | **0.174** | .509 .038 .081 .074 .167 | **0.198** | 0.24 to 0.92 (DInCIKF) |
| Paper, Table I | 0.173 | .509 .038 .081 .073 .167 | 0.198 | |
| Weight 0.999998 | 0.276 | 1.014 .038 .085 .074 .171 | 0.353 | 0.28 to 0.92 (DInCIKF) |
| 6 estimates in place of 20 | 0.111 | .276 .065 .048 .066 .098 | | 0.24 to 0.78 |
| Weight from min tr(P) | 0.066 | .055 .049 .034 .080 .110 | 0.079 | 3 to 106; DInCIKF 0.08 to 0.42 |
| min tr(P), 6 estimates | 0.114 | .104 .085 .049 .137 .193 | | 11 to 159 |
| min tr(P), 6 estimates, objects fused with CI (the paper's description) | 0.066 | .055 .056 .052 .069 .098 | | 0.38 to 1.16 |

- With the weight 0.99999 the objects fit too: 0.429 / 0.005 and 0.598 / 0.008 (paper 0.427 / 0.005 and 0.600 / 0.008).
- The algorithm as the paper describes it is 2.6 times better than the table and consistent (NEES/6 near 1; equal CI
  weights 1/n in place of the fast CI rule for the objects). With min tr(P) but objects fused as independent, the
  filter is far too confident: many estimates of the same neighbour count as independent ones.
- The weight has changed before: in the first upload (2024-08-30) the line is `omega=0.998`, since 2024-12-07 it is
  `omega=0.9994`. So another value at the time of the paper is quite possible. The commit messages do not explain it.
- SCI with the weight 0.9994 gets worse (0.426 m), so the baseline is not at a disadvantage by its weight.
- InEKF gets a relative noise of 0.5 (the data have 0.0001) and P0 = I. With 0.05 it diverges (25 m), and with the true
  noise it stops with NaN. So the larger value helps this baseline, which ignores the correlations.

### New noise

Same paths, objects and standard deviations, new random numbers (`docker/new_noise.m`).

| Method | seeds | position (m), mean ± sd | range | rotation (rad) | objects, mean per object (m) |
| --- | --- | --- | --- | --- | --- |
| DInCIKFc | 10 | 0.086 ± 0.006 | 0.080 to 0.095 | 0.0018 | 0.064 |
| DInCIKF | 10 | 0.092 ± 0.007 | 0.082 to 0.102 | 0.0019 | 0.068 |
| SCI | 4 | 0.223 ± 0.011 | 0.212 to 0.238 | 0.0043 | 0.223 |

DInCIKFc is better than DInCIKF for 9 of 10 seeds, by 6 % on average. The gain of the common objects is there, but
small with the released weight. Each method needs 2 to 3 minutes of CPU time per seed, so we stopped at 10 seeds (4 for SCI)
and not at 20. NEES/6 is below 1 for all three methods (0.08 to 0.76 for DInCIKF): consistent, on the careful side.

### Simulation 2 (`cooldata`, robot 3 with 1 m initial deviation), average position error (m)

| | DInCIKFc | DInCIKF | SCI | InEKF |
| --- | --- | --- | --- | --- |
| Paper | 0.082 | 0.093 | 0.115 | 0.331 |
| Released data | 2.99 | 2.26 | 4.04 | 5.35 |
| Measurements made again from the stored paths (one seed) | 0.074 | 0.160 | 0.215 | 0.255 |

The released data are not consistent. The pose of the robot that follows from its object measurements is 1.22 m
(robot 1) and 1.20 m (robot 2) from its stored path on average, but 0.016 m and 0.002 m from the curve of
`get_tria_point`; for robots 3, 4 and 5 it is 0.002 m from both. The reason is in `Scenes/generate_coppe.mlx`: the
paths of robots 1 and 2 (and with them the IMU data) come from `gen_trajectory_ugv`, but
`gen_measurement_SE3.m` (lines 38, 61, 66) takes the pose of every robot from `get_tria_point`. The authors' own stored
trajectories for this file also diverge (6.3 m on average, `realdataresults/cooldata`). In `data_6666` paths and
measurements agree. The released scripts do not fit together as they are (`gen_measurement_SE3.m` passes an argument `xyzscale` that
`get_tria_point.m` does not take, and `generate_coppe.mlx` does not pass it on), so a later version of scripts and data may exist. With measurements made again from the stored paths the order of the paper comes out, and only
DInCIKFc removes a good part of the deviation of robot 3 (0.31 m on average, the others 0.65 and 1.00 m; InEKF 0.30 m).

### YCB-Video, average position (m) / rotation (rad), DInCIKFc

| Sequence | 07 robot | 07 object | 22 robot | 22 object | 27 robot | 27 object |
| --- | --- | --- | --- | --- | --- | --- |
| Paper | .013 / .010 | .020 / .014 | .012 / .009 | .018 / .011 | .014 / .035 | .015 / .018 |
| `main2` as released | .0129 / .0099 | .0181 / .0139 | .0091 / .0107 | .0160 / .0139 | .0120 / .0093 | .0084 / .0093 |
| Communication and common objects on | .0074 / .0113 | .0121 / .0128 | .0086 / .0099 | .0149 / .0114 | .0067 / .0067 | .0071 / .0076 |
| Measurements from the FoundationPose JSON | .54 / .58 | .18 / .48 | not tested | | stops (NaN) | |
| The same, two well tracked objects only | .064 / .065 | .034 / .046 | not tested | | .120 / .126 | .026 / .053 |

- **The measurements are ground truth.** For all the 14 object tracks of the three data sets, the stored pose equals the BOP
  annotation: rotation difference 0.00000 rad, and a translation offset that is constant in the object frame (standard
  deviation 0.00000 m). The offset (up to 29 mm) is the new model origin of BOP. The FoundationPose results in `jsons/`
  differ from the BOP annotations by 1 to 26 mm (median per object) and, for some objects, by large rotations (symmetric objects such as the
  bowl change their orientation between frames). The step that would write them into the data is commented out in
  `YCBV_helper/loadyamlandsavenew.m` (line 69; line 59 copies the original poses).
  We cannot tell whether the numbers of the paper come from these files. The values for sequence 07 agree with them.
- **No communication.** In `main2.mlx` the first method has `IF_CI=0` and `IF_CONSENSUS=0`: each robot runs alone.
  With both set to 1 the position error falls by 5 to 44 % (the rotation error of sequence 07 grows by 14 %).
- On these data the filter is far too careful (NEES/6 about 0.0001): the process noise of 0.5 dominates.
- The graph in the data is complete (`A=ones(3)`), the paper describes a chain. SCI is not in `main2.mlx`, so that
  row of Table II cannot be made.
- The process noise is 0.5 in the script (0.01 in the paper); with 0.01 the robot error is 0.0138, 0.0100 and 0.0126 m.
- `inEKF_constant_velocity_propagate.m` writes the predicted pose to `X_est` (lines 19, 20) but returns `X_pred`, the old pose:
  the constant velocity is not used. With the prediction in use the error is 0.0132, 0.0131 and 0.0139 m, so it does not
  help here (the velocity is the mean of the first six steps and is not updated).
- Our result for sequence 27 (0.0120 / 0.0093) is the entry of the paper for sequence 22. Are the columns
  mixed up? Our sequence 22 is not the entry for 27, so not confirmed.

### YCB-Video, sequence 39: the file with FoundationPose estimates

`ycbvnimu39.mat` is the only YCB-Video file in `matlab_scripts/dataset` that holds the FoundationPose estimates: all its 15795
object poses are identical to `jsons/39j.json`. The files for sequences 7, 22, 27 and 33 (and the copies `ycbv`, `ycbvnimu`,
`ycbvnimu7f`) hold exact poses. The sequence is not in Table II, but the authors' result for it is stored in the repository.

Criterion, written before the first run: agreement means a mean distance below 0.005 m between our robot trajectories and
`realdataresults/ycbvnimu39/robot1-3.csv`, and a mean difference below 0.01 m to the curve in
`TestResults/ycbvnimu39/ycbvnimu39rmse.pdf`. "Accurate" only if every robot is below 0.05 m. Both conditions of agreement hold.

| Sequence 39, DInCIKFc | robots 1 to 3, position (m) | average position (m) / rotation (rad) |
| --- | --- | --- |
| Authors' stored result | .1907 .1985 .0364 | 0.142 / 0.318 |
| `main2` as released | .1907 .1985 .0364 | 0.142 / 0.318 |
| Communication and common objects on | .2329 .1652 .1112 | 0.170 / 0.333 |
| Three steady objects only, as released | .0129 .0154 .0163 | 0.015 / 0.025 |
| Three steady objects only, communication on | .0080 .0087 .0157 | 0.011 / 0.016 |

- **Agreement:** the trajectories are equal to the rounding of the CSV files (largest distance 0.00001 m, 1044 steps). The
  curve differs by 0.006 m on average when the top of the axis is read as 0.6 m; the axis ends a little higher, and with one
  scale factor (1.0213, fitted) the difference is below 0.000001 m.
- So the authors' stored result was made from this file with the released settings, that is, without communication. The
  same holds for sequences 22 and 27: our trajectories are within 0.0002 m and 0.00001 m of the stored ones (sequence 7: 0.002 m).
- **Accuracy:** with all five objects the error is about ten times that of Table II, and communication does not help. Seen from the true
  camera path, the estimates of the gelatin box and of the banana change their orientation during the sequence; the other three
  objects stay within about 1.5 degrees (median).
- **With these three objects only** the error is at the level of Table II, and communication reduces it by 28 %. This
  test came after the first runs, and we chose the objects with the help of the true camera poses, so it shows only where the error comes from.
- The writing step in `loadyamlandsavenew.m` is also commented out in the older copy `loadyamlandsavenew.asv`, whose output folder is
  sequence 39. So the comment alone does not say what was used for a given file.

### Error convention

The error is right invariant as in the paper, log(X inv(X_est)), tangent order rotation then position. The residual and
the Jacobian of the object update (`inEKF_T_update.mlx`) agree with each other. In the paper the signs of
H in Appendix A and in Section IV-B are both opposite to the derivation (y = Ad(n - delta_i + delta_f)); the code has the right ones.
The noise of the simulated object measurements stands to the left in the robot frame, so the code's R = sigma^2 I is
right for it; equation (4) of the paper puts it in the world frame. `inv_J_left.m` uses `1/6*ad.*ad` where the series has
`1/12*ad*ad`; for the small errors here that has no visible effect.

### Demo output

```
[eval] ycb7 method1 pos 0.0129 0.0146 0.0114  avg 0.0129
[eval] ycb7 method1 rot 0.0109 0.0120 0.0069  avg 0.0099
[eval] ycb22 method1 pos 0.0079 0.0114 0.0080  avg 0.0091
[eval] ycb22 method1 rot 0.0074 0.0191 0.0055  avg 0.0107
[eval] ycb27f method1 pos 0.0075 0.0060 0.0227  avg 0.0120
[eval] ycb27f method1 rot 0.0062 0.0055 0.0162  avg 0.0093
[eval] sim1 method1 pos 0.2848 0.0655 0.0663 0.0661 0.0978  avg 0.1161
[eval] sim1 method1 rot 0.0049 0.0014 0.0013 0.0011 0.0016  avg 0.0021
[compare] steps 1801/1801 mean ours 0.3427 authors 0.3427 mean abs difference 0.00000 max 0.00008
[demo] pass  P1 authors' curve: mean difference 0.00000 m
[demo] fail  P2 Table I, simulation 1: DInCIKFc 0.116 m (paper 0.173)
[demo] pass  P4 Table II, ycb7: 0.0129 m (paper 0.013)
[demo] fail  P4 Table II, ycb22: 0.0091 m (paper 0.012)
[demo] pass  P4 Table II, ycb27f: 0.0120 m (paper 0.014)
[demo] RESULT: FAIL
```

The modes `full` (23 minutes) and `table1` (5 minutes) were run in the image too; they print the values of the tables above, `full` ends with
P1 pass, P2 fail, P3 fail and `RESULT: FAIL`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/LIAS-CUHKSZ__Distributed-object-based-SLAM.git
cd LIAS-CUHKSZ__Distributed-object-based-SLAM
docker build -t dincikf:demo .
docker run --rm dincikf:demo         # quick
docker run --rm dincikf:demo full    # all methods of Table I
docker run --rm dincikf:demo table1  # DInCIKFc and DInCIKF with CI weight 0.99999
```

In the pull request branch, `docker run --rm dincikf:demo seq39` runs sequence 39, as released and with communication. This
mode was added after the image of this log was built.

The clone is about 400 MB. The demo prints FAIL: that is the honest result of the criterion above.

## Limitations / notes

- The variants change one or two lines in a copy of the functions; only the weight 0.99999 is in the image (`docker run ... table1`).
- The code adds Ad(T_j) R_ij Ad(T_j)' to the covariance of a neighbour's estimate (`main1`), the paper only R_ij; with 0.0001 as noise the effect is some millimetres.
- Within one step the robots are updated one after the other, so a later robot uses the already updated estimate of an earlier one.
- NEES is ours (pose error with the right invariant error, divided by 6), since `IEKF_Nees_evaluation.m` is not called.
- SCI is sensitive to rounding: with one thread robot 4 has 0.096 m, with two threads 0.100 m.
- With FoundationPose measurements the object "truth" is the first measurement of robot 1; the robot errors do not depend on it.
- The released data for sequence 22 have 75 steps per robot; the images were thinned out before the split.

## Reviewer note (2026-12-23)

- Result `partial` confirmed. The criterion (08:04) was written before the first filter run and not changed; two of its four points fail because the result is better than the paper.
- `conventionalCI.m`: the weight from min tr(P) is computed and then overwritten with 0.9994, as described.
- **YCB-Video measurements checked without outside data.** The objects do not move, so with exact poses the pose between two objects never changes. In the released files for sequences 07, 22 and 27 it is constant to all printed digits (0.000000 m) over all steps; in the FoundationPose results of the repository (`jsons/`) it varies by centimetres. This confirms that these files hold exact poses, not estimates.
- **Added: the file for sequence 39 (`ycbvnimu39.mat`) does hold the FoundationPose estimates**, identical to `jsons/39j.json`. The authors' chain from FoundationPose to the filter therefore exists. This sequence is not in Table II. It was run later the same day, see the section on sequence 39: equal to the authors' stored result.
- `cooldata.mat`, checked with a separate script: the pose that follows from the object measurements is 1.22 and 1.20 m from the stored path for robots 1 and 2, and 0.002 m for robots 3 to 5. In `data_6666` it is 0.002 to 0.016 m for all robots.
- Whether the numbers of the paper come from the released files is not known. These are remarks about the files, not about the paper's experiments.
