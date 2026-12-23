---
venue: ICRA
year: 2024
repo: SJTU-ViSYS__Ground-Fusion
url: https://github.com/SJTU-ViSYS/Ground-Fusion
commit: 665cecd
paper: "Ground-Fusion: A Low-cost Ground SLAM System Robust to Corner Cases"
languages: C++, C
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/fetch_data.sh, docker/run_demo.sh, docker/make_config.py, docker/bag_info.py, docker/evaluate.py, docker/verdict.py, docker/Dockerfile.patched, docker/patches/wheel_check_extrinsic.patch, docker/patches/wheel_check_norm.patch
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded 4.8 GB from the authors' public SharePoint links (no account): Ground-Challenge office3, motionblur3 and the first 600 MB of static1, M2DGR-plus anomaly; ground truth from the dataset repositories"
demo: plays the bags through vins_node with the released configs, 3 runs each, computes ATE RMSE (own code and evo) and compares it with Tables II to IV
run_command: docker build -t ground-fusion:demo . && docker run --rm -v $PWD/gf_data:/data:ro ground-fusion:demo
result: partial
result_detail: "ATE, 3 runs, released configs: Office3 0.159 m (paper 0.14) and Motionblur3 0.285 m (0.26) agree, initialisation 1.40 s (1.37 and 1.30); Anomaly 1.84 m (0.07) does not, while its baseline without wheel anomaly detection does (0.605, paper 0.62): the detection fires in turns before the slip; with the calibrated wheel-IMU transform in the check 0.074-0.077 m in 5 of 6 runs, 0.228 in one; with the difference of the norms (another reading of the paper) 0.077-0.080 m in 3 of 3 runs, but 0.12 m on the first 10 s of Static1 (paper 0.00); no version of the check gives good results on all four sequences; criterion fixed before the runs: FAIL; OpenLORIS and GNSS tables not run"
fixes: "the dataset links open in a browser but answer 403 to a plain script, so the authors' earlier SharePoint links from the README history used; packages.ros.org in place of snapshots.ros.org; both Sophus generations installed (a621ff and 1.22.10) and C++14 for the vins package; liblinedesc.so (linked with OpenCV 3.3) rebuilt from the shipped sources; Xvfb for the cv::imshow window; output_path of the configs replaced; two optional patches for the wheel anomaly check, not in the default image"
image_size: 5.71 GB
build_minutes: 14
work_minutes: 145
date: "2026-12-23"
---

## Summary

Ground-Fusion fuses RGB-D images, IMU, wheel odometry and GNSS in a sliding window for ground robots. The repository
has no Docker files. The dataset links in the READMEs open in a browser, but answer 403 to a plain script; the authors' earlier SharePoint links,
still in the git history of the dataset READMEs, can be downloaded with a script and without an account. I ran three complete sequences of the paper and
the first 20 s of a fourth with the released configs, three times each.

- **Office3 and Motionblur3 (Table III) agree with the paper**: 0.159 m against 0.14 m, and 0.285 m against 0.26 m.
  The initialisation time (1.40 s) and the error of the first 10 s of Office3 (0.016 m) agree with Table II.
- **Anomaly (Table IV, wheel slip) does not**: 1.84 m against 0.07 m. The baseline without anomaly detection does agree
  (0.605 m against 0.62 m), so in the released code switching the detection on makes the result three times worse.
- **Where it fails, and a patch that was tested.** The check compares the wheel displacement with the displacement of the IMU
  without the calibrated transform between them (lever arm about 0.3 m on this robot), and it fires in ordinary turns before the slip. The transform
  in `m2dgrp.yaml` also differs from what the system's own online calibration finds. With the transform in the check the error is 0.074 to 0.077 m in
  5 of 6 runs and 0.228 m in one; with the online estimate also put in the config it is 0.073 to 0.083 m in three runs. The paper has 0.07 m.
- **Another reading of the paper, also tested.** The text can mean the difference of the two norms instead of the norm of the difference. This one-line change gives
  0.077 to 0.080 m on Anomaly with no false alarm, and it is much less harmful on Motionblur3 (0.52 m), but it misses most of the free wheel spin on Static1 (0.12 m in the first 10 s, paper 0.00).
  None of the three versions of the check gives good results on all four sequences.

The criterion fixed before the first run needed all three sequences, so the demo prints FAIL and the result is partial.

## Repository

- `vins_estimator/` (package `vins`, node `vins_node`): estimator derived from VINS-Fusion, VINS-RGBD, VIW-Fusion and
  GVINS. `camera_models/`, `darknet_ros_msgs/`, `dense_map/` (colour map, built but not run), `global_fusion/` (not used).
- `config/realsense/groundchallenge.yaml` and `m2dgrp.yaml`: one released config per dataset, used here unchanged
  except for `output_path` (an absolute path of the authors' computer).
- Two things in the configs and code differ from the paper: `groundchallenge.yaml` has wheel anomaly detection off
  (`wdetect: 0`, line 11), and the threshold is 0.02 in `estimator.cpp:633` (paper: 0.015). GNSS is off in both files; the README says
  that the system may work better without it on M2DGR-plus.
- With `multiple_thread: 1` every second image is optimised (`estimator.cpp:226`), so poses come at 7.5 Hz.

### Claims in the paper

| Claim | Source | Checked here |
| --- | --- | --- |
| ATE RMSE on OpenLORIS office / home / corridor 0.18 / 0.46 / 0.71 m | Table I | no (9 to 27 GB per scene) |
| Initialisation time and ATE of the first 10 s, 6 sequences | Table II | Office3, Motionblur3, Static1 |
| ATE on 12 Ground-Challenge sequences, best on all | Table III | Office3, Motionblur3 |
| Wheel anomaly detection: Anomaly 0.62 -> 0.07 m, Static 2.35 -> 0.01 m; gyro in place of wheel yaw rate | Table IV | Anomaly; Static1 first 20 s |
| Wheel-aided moving consistency check lowers the ATE by 0.07 m on average over 7 sequences | text | 2 sequences |
| GNSS challenges: Lowspeed 0.63, Switch 1.32, Tree 0.55 m | Table V | no (Lowspeed is not in the dataset list; Switch 9.5 GB, Tree 3.7 GB) |
| Zero velocity update lowers the ATE on Lowspeed by 0.05 m | text | no |

The paper does not name the evaluation tool or the alignment. I used the usual one: rotation and translation, no scale.

## Steps

1. **Criterion, written 2026-12-23 07:56 before the first run of the estimator and not changed since**: for Office3, Motionblur3
   (Table III: 0.14 and 0.26 m) and Anomaly (Table IV: 0.07 m) the mean ATE RMSE of 3 runs with the released config is at most
   1.5 times the paper's value; every run covers at least 95 % of the ground truth; on Anomaly the ATE with detection is less
   than half of the ATE without it. Table II and Static1 are reported only.
2. **Data.** The current links (`1drv.ms`) redirect to onedrive.live.com, which answers 403 to plain `curl`. They open in a browser (checked for anomaly, with a
   Download button; office3 and motionblur3 answered a browser-like request), so users can download by hand. The Ground-Challenge README also
   says (2026-10-22) that its old links do not work, but the SharePoint links from the README history do, with
   `&download=1` and byte ranges. Downloaded: office3 (1.54 GB), motionblur3 (1.17 GB), anomaly (1.51 GB) and the first 600 MB of
   static1 (20.4 s; the index was rebuilt with `rosbag reindex`), 4.8 GB in total. occlusion4 answered 503. Ground truth comes from the two
   dataset repositories (`psudo_gt/`, `gt/`). No playback problem was found in the bags: constant rates, no stamp goes back.
3. **Ground truth.** The columns are `t x y z qw qx qy qz`. Very small quaternion entries lost their exponent when the
   files were written (`-6.86` for `-6.86e-05`; 25 to 85 rows per file). The positions have no jumps, and only they are
   used. The frame is not documented (issue #3 of M2DGR-plus); no offset was applied.
4. **Image.** `ros:noetic-perception-focal` with `packages.ros.org`, since `snapshots.ros.org` answers 403. Ceres 1.14, OpenCV 4.2, PCL 1.10 and libfmt come from
   Ubuntu. The code includes both Sophus generations (`sophus/se3.h` with `libSophus.so`, and `sophus/se3.hpp`), as issue #2 says, so
   a621ff and 1.22.10 are installed side by side. Sophus 1.22 needs C++14, the package asked for C++11. The shipped `liblinedesc.so` is linked with
   OpenCV 3.3 (issue #11) and is rebuilt from the shipped sources. The default GCC 9 works; the README's GCC 8 is not needed.
5. **First start** failed twice for reasons outside the method: roscore could not write its home folder (`ROS_HOME` is now
   in the output folder), and `cv::imshow` stopped the node without a display (`show_track: 1`). The demo starts Xvfb, so the config stays as released.
6. **Main runs** at half speed, 3 per setting. Every second image has a pose in every run (384 poses for 767 images on
   Office3), so no image was lost. Runs at full speed give the same errors (below).
7. **Static1** with the released config (detection off) drifts by up to 1.2 m. With `wdetect=1`, which the paper's method includes, it stays
   still (released code and patched code alike). `rosbag` shows one IMU stamp 4 s before the rest, so the initialisation time is counted from the first image.
8. **Second reading of the wheel check** (later on the same day): expectation and limits written before the first run, then three runs for each of five settings,
   and controls of the other two versions at the same playback rate. See "Second reading" below.
9. **Anomaly**: diagnosis below, with extra output added to a copy of `estimator.cpp` outside the repository.

## Result

ATE RMSE in m, own evaluator (evo agrees within 0.004 m in the main runs, except on the diverging Anomaly runs, where its nearest-stamp
pairing gives up to 0.11 m more). Three runs each: mean (min to max).

| Sequence | Setting | Ours | Paper | Source |
| --- | --- | --- | --- | --- |
| Office3 | released config | **0.159** (0.155 to 0.164) | 0.14 | Table III |
| Motionblur3 | released config | **0.285** (0.284 to 0.286) | 0.26 | Table III |
| Anomaly | released config (detection on) | **1.835** (1.775 to 1.955) | 0.07 | Table IV |
| Anomaly | detection off (paper's "Baseline") | 0.605 (0.602 to 0.608) | 0.62 | Table IV |
| Anomaly | detection with our patch, config unchanged | 0.100 (0.074 to 0.228, 6 runs) | 0.07 | Table IV |
| Anomaly | wheel odometry alone | 0.624 | 0.78 | Table IV, Odom |
| Anomaly | wheel speed + gyro | 0.631 | 0.77 | Table IV, IMU-Odom |

Coverage of the ground truth: 98.1 % (Office3), 97.7 % (Motionblur3), 97.0 % (Anomaly); the missing part is the initialisation.

First 10 s (Table II), three runs each:

| Sequence | Setting | Init time, ours / paper (s) | ATE, ours / paper (m) |
| --- | --- | --- | --- |
| Office3 | released | 1.40 / 1.37 | 0.016 / 0.02 |
| Motionblur3 | released | 1.40 / 1.30 | 0.120 / 0.09 |
| Static1 | released (detection off) | 1.40 / 1.42 | 0.212 (0.135 to 0.358) / 0.00 |
| Static1 | `wdetect=1` | 1.40 / 1.42 | 0.012 / 0.00 |

The methods chosen agree with the paper for Office3 (visual) and Motionblur3 (wheel-aided); for Static1 the node reports the
visual method, the paper the stationary one. The time is mostly the 10-frame window at 7.5 Hz, so it is nearly the same everywhere.

Sensors and modules switched off, playback at full speed:

| Setting | Office3 | Motionblur3 | Anomaly |
| --- | --- | --- | --- |
| released config | 0.160 | 0.284 | 1.835 (half speed) |
| no wheel odometry (`wheel=0`) | 0.630 (0.245 to 0.984) | diverges (over 1600 m) | 0.061 (0.061 to 0.062) |
| consistency check after instead of before the optimisation (`use_mcc=0`) | 0.157 | 0.264 | - |
| wheel yaw rate instead of gyro (`w_replace=0`) | 0.160 | 0.490 | - |
| anomaly detection on (`wdetect=1`), released code | 0.157 | 8.59 (5.85 to 14.03) | 1.835 |
| anomaly detection on, with our patch | 0.158 | 6.01 (5.96 to 6.07) | 0.100 (6 runs) |
| anomaly detection on, difference of the norms (half speed) | 0.161 | 0.517 (0.509 to 0.530) | 0.079 |
| wheel speed + gyro only, no estimator | 0.141 | 0.237 | 0.631 |

- **Detection also breaks Motionblur3**: with `wdetect=1` the error is 6 to 14 m, with or without our patch, and 0.52 m with the difference of the norms, still worse than 0.285 m without detection. This may be why `groundchallenge.yaml` has it off;
  then the paper's rows for Static and for Motionblur3 need different settings with this code.
- Wheel odometry is what keeps the system stable in motion blur, as the paper says (VINS-RGBD: 32.31 m there).
- The gyro in place of the wheel yaw rate helps clearly on Motionblur3 (0.490 to 0.284 m), in line with Table IV on other sequences.
- The wheel-aided consistency check gives no gain on these two sequences; the paper reports 0.07 m on average over seven.
- Plain integration of wheel speed and gyro is as good as or better than the full system on Office3 and Motionblur3. The paper's ESKF row
  has 0.15 and 0.44 m there, so on Motionblur3 this simple baseline is much stronger than the one in the paper.

### Why detection fails on Anomaly

- The slip starts about 19 s into the sequence: the robot moves until about 28 s while the wheels stand still. From about 32 s the wheel speed agrees with the ground truth again. With the released code the
  estimate already diverges between 5 and 14 s, with speeds up to 6 m/s against a true speed below 0.4 m/s.
- `estimator.cpp:629` compares `dP_imu` (displacement of the IMU) with `dP_wheel` (displacement of the wheel frame, turned by a
  fixed 90 degrees in lines 832-834). The fixed turn is right for a camera that looks straight ahead (compare issue #15), but the distance between the two
  frames is not in the formula. In a turn the IMU also moves sideways: with detection off and before the slip its sideways speed is 0.43 m times
  the yaw rate (fit over 2 to 18 s, correlation 0.92).
- As a result 20 of the 119 frames between 2 and 18 s exceed 0.02 with detection off, all of them false alarms. At each alarm all wheel factors of the window are left out,
  the velocity estimate grows, and the check keeps firing.
- `body_T_wheel` in `m2dgrp.yaml` has a yaw of 20.6 degrees and puts the wheel frame 0.04 m behind the IMU. The online calibration of the same system ends at about 4 degrees and 0.32 m.
  The calibration only advances while wheel factors are used, so early alarms also stop it.

Variants of the check on Anomaly, three runs each (all with the 0.02 threshold unless stated):

| Check | ATE (m) |
| --- | --- |
| released | 1.775, 1.776, 1.955 |
| released, threshold 0.03 | 0.551, 0.553, 0.560 |
| released, `body_T_wheel` from the online calibration in the config | 1.455 to 1.702 |
| lever arm only added | 1.788, 1.841, 1.791 |
| rotation and lever arm (`docker/patches/wheel_check_extrinsic.patch`), full speed | 0.074, 0.074, 0.074 |
| the same patch, half speed | 0.228, 0.077, 0.075 |
| the same patch, `body_T_wheel` from the online calibration in the config, half speed | 0.073 to 0.083 |
| no wheel odometry at all | 0.061, 0.061, 0.062 |

- The run with 0.228 m has a jump of up to 3 m for one second just after the initialisation, then follows the ground truth. The likely reason is an early alarm caused by the
  20.6 degrees, since it did not occur with the calibrated transform; three runs are too few to be sure.
- The three full-speed runs of the patch used a build with the same formula plus debug output; the half-speed runs used the patch file itself. In 75 of the runs above, checked together, no image was lost.
- I tried these variants after seeing the released result, so they explain the difference and are not part of the criterion. The calibrated transform comes from a run on the same sequence (detection off).
- No wheel odometry at all is as good as the best variant, so on this sequence detection can at most reach what the camera and IMU give alone.
- Is `m2dgrp.yaml` or this check different from the version used for the paper? Not known.

### Second reading: the difference of the norms

The paper says: "If the difference of their resulting poses' norm surpasses the threshold 0.015, we see it as a wheel abnormality", and Eq. (4) defines the wheel "pose's norm".
The released line is `double dis = (dP_wheel - dP_imu).norm();`. The variant N is `double dis = std::abs(dP_wheel.norm() - dP_imu.norm());`, nothing else changed
(`docker/patches/wheel_check_norm.patch`; N 0.015 also changes the threshold in line 633).

**Written before the first run of N**: Anomaly 0.06 to 0.20 m without early alarms; with 0.015 the same or worse, perhaps with diverging runs; Motionblur3 above 1 m;
Office3 0.15 to 0.17 m; Static1 0.02 m or less. N replaces our patch only if all of these hold: Anomaly mean at most 0.100 m and no run above 0.228 m;
Office3 at most 0.17 m; Static1 (first 10 s) at most 0.02 m; Motionblur3 at most 6.6 m. It "helps" on Motionblur3 only at 0.39 m or less.

ATE in m, mean (min to max) of three runs at half speed; the patch on Anomaly has six runs (three at full speed). `wdetect=1` is set by us except on Anomaly.

| Sequence | Detection off | Released check | Patch: rotation and lever arm | N, 0.02 | N, 0.015 | Paper |
| --- | --- | --- | --- | --- | --- | --- |
| Anomaly | 0.605 | 1.835 (1.775 to 1.955) | 0.100 (0.074 to 0.228) | **0.079** (0.077 to 0.080) | 0.548 (0.083 to 1.465) | 0.07 |
| Motionblur3 | **0.285** | 6.884 (6.099 to 7.609) | 6.481 (5.894 to 7.612) | 0.517 (0.509 to 0.530) | - | 0.26 |
| Office3 | 0.159 | 0.157 (full speed) | 0.158 (full speed) | 0.161 (0.158 to 0.167) | - | 0.14 |
| Static1, first 10 s | 0.212 | **0.012 (all runs)** | **0.012 (all runs)** | 0.120 (0.106 to 0.130) | - | 0.00 |

How often each version fires, counted in the node logs as images that are optimised without any wheel factor (one number per run):

| Anomaly | Before the slip (132 images, 1.4 to 19 s) | 19 to 42 s (173) | After (33) |
| --- | --- | --- | --- |
| released | 77, 77, 78 | 67, 64, 65 | 0 |
| released, threshold 0.03 | 0, 0, 0 | 11, 11, 11 | 0 |
| patch, half speed | 7, 18, 17 | 46, 46, 46 | 0 |
| patch, full speed | 18, 17, 17 | 46, 46, 46 | 0 |
| patch, online calibration in the config | 1, 1, 1 | 46, 45, 45 | 0 |
| N, 0.02 | 0, 0, 0 | 46, 46, 46 | 0 |
| N, 0.015 | 20, 51, 18 | 50, 52, 50 | 0 |

| Whole sequence | Images | Released | Patch | N, 0.02 |
| --- | --- | --- | --- | --- |
| Motionblur3 | 290 | 272, 227, 215 | 182, 161, 182 | 76, 75, 74 |
| Office3 | 384 | 3, 3, 3 | 3, 3, 3 | 1, 1, 1 |
| Static1 (20 s) | 143 | 2, 2, 2 | 122, 122, 122 | 14, 15, 15 |

- **Anomaly**: N at 0.02 never fires before the slip and then fires as often as the patch, so its good result does not come from switching the wheels off all the time.
  Still, no wheel odometry at all gives 0.061 m here.
- **The paper's threshold of 0.015 is not robust with N**: early alarms in all runs, and one of three runs ends at 1.465 m.
- **Static1 fails the limit.** The robot stands still and the wheels spin freely, at up to about 1.5 m/s (they do not read zero, as we had assumed in our prediction), which is a wheel anomaly of its own.
  N fires on about 10 % of the images and the position drifts. With the released check (2 alarms) and with the patch (122 alarms) the system recognises that it is stationary on 142 of 143 images; with N on 125 in all three runs, the same number as with detection off.
- **Motionblur3**: N does far less harm than the other two, better than we predicted, but detection off is still the best (0.285 m). No version helps there.
- By the rule above, N does not replace our patch. Both are in `docker/patches`; which one is better depends on the sequence.
- **Fig. 4(a) of the paper** shows the anomaly value over time on this sequence: below 0.015 until about 19 s, then peaks up to about 0.036. In our log of one run with detection off, the released line
  reaches 0.026 before the slip, N 0.020 and the patch 0.025; at the slip all three reach 0.041 or 0.042. Between 34 and 41 s the figure has peaks above 0.02, as the released line has and N does not. So the figure
  agrees fully with none of the three, and the code used for the paper may differ from the released one in some other way. This is only our reading of the figure.

Demo output (half speed):

```
[demo] results in /out, rate 0.5, 3 runs
[demo] office3       released     full      runs=3 ate mean=0.159 min=0.155 max=0.164 coverage min=0.981 paper=0.14 ok
[demo] office3       released     first10s  runs=3 ate mean=0.016 min=0.016 max=0.016 coverage min=0.895
[demo] motionblur3   released     full      runs=3 ate mean=0.285 min=0.284 max=0.286 coverage min=0.977 paper=0.26 ok
[demo] motionblur3   released     first10s  runs=3 ate mean=0.120 min=0.120 max=0.120 coverage min=0.905
[demo] anomaly       released     full      runs=3 ate mean=1.835 min=1.775 max=1.954 coverage min=0.970 paper=0.07 NOT within 1.5x or coverage < 0.95
[demo] anomaly       released     first10s  runs=3 ate mean=0.498 min=0.469 max=0.539 coverage min=0.860
[demo] anomaly       no_detect    full      runs=3 ate mean=0.605 min=0.602 max=0.608 coverage min=0.970
[demo] anomaly       no_detect    first10s  runs=3 ate mean=0.057 min=0.055 max=0.059 coverage min=0.860
[demo] static1_head  released     full      runs=3 ate mean=0.149 min=0.094 max=0.252 coverage min=0.947
[demo] static1_head  released     first10s  runs=3 ate mean=0.212 min=0.135 max=0.358 coverage min=0.902
[demo] anomaly: ATE with / without detection = 3.03 (paper 0.11) NOT < 0.5
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SJTU-ViSYS__Ground-Fusion.git
cd SJTU-ViSYS__Ground-Fusion
docker build --progress=plain -t ground-fusion:demo .
mkdir -p gf_data
docker run --rm -u "$(id -u)" -e ROS_HOME=/tmp -v "$PWD/gf_data:/data" ground-fusion:demo \
    /catkin_ws/src/Ground-Fusion/docker/fetch_data.sh /data                       # 4.8 GB, resumes
docker run --rm -v "$PWD/gf_data:/data:ro" ground-fusion:demo   # 25 min
# other settings, for example no wheel odometry at full speed:
docker run --rm -e SEQS=office3 -e RATE=1 -e VARIANTS="no_wheel:wheel=0" \
    -v "$PWD/gf_data:/data:ro" ground-fusion:demo
# with the calibrated transform in the wheel check (for the other reading add --build-arg PATCH=wheel_check_norm.patch):
docker build -f docker/Dockerfile.patched -t ground-fusion:patched .
docker run --rm -e SEQS=anomaly -v "$PWD/gf_data:/data:ro" ground-fusion:patched
```

## Limitations / notes

- Three of the paper's sequences in full, plus 20 s of Static1. OpenLORIS (Table I), GNSS (Table V), the zero velocity update and the dense map were not run.
- The baselines are switches in the same build, not VINS-Mono, VINS-RGBD, VIW-Fusion or TartanVO themselves.
- Playback at half speed in the main runs because the host was busy; CPU only, limited to three cores.
- The patches are optional and not in the default image. None of them gives good results on all four sequences (see "Second reading").
- `vins_node` aborts on Ctrl-C ("terminate called without an active exception": a running thread is destroyed). The trajectory is already written.
- The download links are old SharePoint shares of the authors and may be closed at any time.

## Reviewer note (2026-12-23)

- Result `partial` confirmed: three sequences of Tables III and IV, two of which agree with the paper; Tables I and V were not run.
- The ATE of all 67 complete runs on Office3, Motionblur3 and Anomaly was computed again with a separate script (linear interpolation, rotation and translation, no scale): equal within 0.004 m wherever the estimate stays bounded. The criterion is from 07:56, before the first run at 08:20.
- Confirmed in `estimator.cpp`: line 629 takes the norm of the difference between the wheel and IMU displacements (threshold in line 633), and neither the lever arm nor the calibrated rotation is used. The sign of the lever arm in our patch is right (v_imu = v_wheel - w x t).
- **Another possible explanation** (tested in the estimator after this note, see "Second reading"). The paper says "the difference of their resulting poses' norm", which can also mean the difference of the two norms. A sideways motion of the IMU in a turn hardly changes the norm. On the logged data of one run with detection off (119 frames between 2 and 18 s, before the slip), the released check exceeds 0.02 in 20 frames, the check with our patch in 9, and the difference of norms in none (10 frames at the paper's threshold of 0.015). During the slip (19 to 42 s) the difference of norms exceeds 0.02 in 12 of 172 frames, so it still detects it.
- With no wheel odometry the error on Anomaly is 0.061 m: this sequence alone cannot show that a check is good, only that it does no harm.
