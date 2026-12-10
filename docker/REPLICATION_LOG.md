---
venue: RAL
year: 2023
repo: chenfeiyi__PBACalib
url: https://github.com/chenfeiyi/PBACalib
commit: de13a54
paper: "PBACalib: Targetless Extrinsic Calibration for High-Resolution LiDAR-Camera System Based on Plane-Constrained Bundle Adjustment"
languages: MATLAB, C++
ros: ROS 1 Melodic (data-collection tools only)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_calib.m, docker/fetch_data.sh, docker/data_files.txt, docker/octave_shims/*.m (13), docker/Dockerfile.ros, docker/ros_check.sh
base_image: gnuoctave/octave:9.4.0 (demo); ros:melodic-ros-base-bionic (ROS tools)
gpu_required: "no"
data: downloaded authors' Google Drive sample (real/scene2 + simu/noise-0.01, noise-0.02; ~620 MB, gdown per file)
demo: upstream MATLAB pipeline (COLMAP model read, plane-constrained camera BA, plane-based init, plane-constrained BA of LiDAR-camera extrinsic) run in GNU Octave on real scene2 and Gazebo noise-0.02 with GT
run_command: docker build -t osrr/chenfeiyi__pbacalib:demo . && docker run --rm --name osrr_pbacalib -v <datadir>:/data osrr/chenfeiyi__pbacalib:demo
result: success
result_detail: "real scene2: 12/12 cams, 66 pair obs, transfer err median 1.06->0.85 px, t=(-0.0015,0.0655,-0.0245) m (0.47 deg / 1.8 cm from README's scene2 extrinsic); simu noise-0.02: 0.069 deg / 2.0 mm vs GT; ROS ws 5/5 executables built"
fixes: "Octave shims for pcread/ransac/createns/knnsearch/rangesearch/rotm2quat/eul2rotm/max(..,'all')/expm(NaN); Octave-compatible f_load_data (MATLAB string arithmetic); optimisers run with is_display=false (string \"+\" in disp); vectorised f_calcPlaneCovariance and f_findPlaneWithpx (speed only); statistics pinned to 1.7.3 (forge latest needs Octave 11); pip --break-system-packages on Ubuntu 24.04; ROS: Noetic fails (OpenCV4 removed imgcodecs_c.h) -> Melodic"
image_size: 4.33 GB (demo), 2.34 GB (ros)
build_minutes: 5
work_minutes: 130
date: "2026-12-05"
---

## Summary

PBACalib calibrates a high-resolution (Livox) LiDAR against a camera without a target: COLMAP SfM gives camera poses and sparse points on one textured plane, the plane is also fitted in each LiDAR scan, and a plane-constrained bundle adjustment refines the camera poses and the LiDAR-to-camera extrinsic together. The method is written entirely in MATLAB. I ran the upstream MATLAB functions unmodified in GNU Octave 9.4. MATLAB-toolbox functions are replaced by small shims in `docker/octave_shims/`, and a headless driver (`docker/run_calib.m`) follows `main_cali_real.m` step by step.

Both sample sets from the authors' Google Drive calibrate successfully:
- **Real data, scene2:** extrinsic within 0.47 deg / 1.8 cm of the matrix the README lists for that scene. The plane-induced transfer error drops from 1.06 to 0.85 px (median). The intensity projection lines up visually with the painted bicycle marking.
- **Simulated data, noise-0.02:** 0.069 deg rotation error and 2.0 mm translation error against the ground truth `TGt` from `main_cali_simu.m`.

The ROS 1 data-collection workspace builds on Melodic; all 5 executables build and run their help output.

## Repository

- `matlab/`: `main_cali_real.m` (real data, hard-coded path, K and TInit), `main_cali_simu.m` (Monte-Carlo test over sub-sampled simulated sequences, data not published), `LM_solver/` (hand-written Levenberg-Marquardt with analytic Jacobians), `utils/`, `colmap/` (COLMAP txt reader), `visualize/`.
- `ros_ws/src/livox_cam_tools`: catkin package to record images, accumulated Livox scans and extract bags (cv_bridge, pcl_ros, OpenCV 3 C API).
- `shell/`: COLMAP SfM wrappers. Not needed, because the sample data already contains `models/*.txt`.
- Data on Google Drive: `real/scene2` (12 frames, 1280x720 images, ~600k-point ascii PCDs with intensity, COLMAP model) and `simu/noise-0.0{1,2,3}` (12 Gazebo frames each).

## Steps

1. Read the README and code. MATLAB-only items found:
   - `pcread`/`ransac` (Computer Vision Toolbox), `createns`/`knnsearch`/`rangesearch` (Statistics), `rotm2quat`/`eul2rotm` (Robotics)
   - MATLAB `string` arithmetic (`data_path+"models"`, `disp("iter: "+num2str(..))` inside the LM solvers)
   - `split`/`string` in `f_load_data`, and `max(x,[],'all')` in the solvers

   Nothing depends on toolbox internals, so Octave looked feasible.
2. Data: `gdown --json` listed the Drive folder (130 files). I downloaded file by file; one `project.ini` failed (not needed). The 84 needed file IDs are in `docker/data_files.txt`, and `docker/fetch_data.sh` re-downloads them when `/data` is empty.
3. Octave image: forge `statistics` failed ("needs octave >= 11.1.0"), so I pinned release 1.7.3 from GitHub. `pip install gdown` failed on Ubuntu 24.04 (PEP 668), fixed with `--break-system-packages`.
4. Shims (all in `docker/octave_shims`, put first on the path; no upstream file edited):
   - `pcread` (ascii PCD, returns `.Location`/`.Intensity`)
   - `ransac` (MSAC with 1000 trials and 99% confidence, refit on inliers, like MATLAB)
   - `createns` (identity) and `knnsearch`/`rangesearch` (blocked brute force; the statistics-1.7.3 `knnsearch` needed more than 3 minutes per 600k-point query)
   - `rotm2quat`, `eul2rotm`
   - `max(..,'all')`
   - an Octave-compatible copy of `f_load_data`

   The driver calls the optimisers with `is_display=false`, because their progress `disp` uses string `+`.
5. First runs:
   - `max_recursion_depth exceeded`: the max shim called itself. Fixed with `builtin`.
   - The real run then got 19 observations, 2 cameras uncovered, and a bad initial translation. It ended in `DGEBAL: parameter number 3 is invalid` from `expm` on NaN (singular LM normal matrix).
   - Debugging showed the round trip `f_lee2rotm(f_rotm2lee(R))` returned R' (the final T was the init rotation transposed). The cause was my `rotm2quat` shim, which returned the conjugate quaternion. After fixing it, a unit test confirms `rotm2quat(Rz(0.7)) = [cos .35 0 0 sin .35]` and an exact round trip.
   - After the fix, the init for real scene2 is t=(-0.006, 0.071, -0.024), close to the README's values, with 66/66 pair observations and 12/12 cameras.
6. Speed:
   - The upstream `f_findPlaneWithpx` grows an array inside a loop over about 10^6 `rangesearch` indices (quadratic, more than 25 minutes per dataset in Octave). It is replaced by an equivalent version that does a single concatenation.
   - `f_calcPlaneCovariance` is vectorised: it matches the upstream loop to a relative difference of 2.8e-15 on test data and is 10x faster.
   - An `expm` shim returns NaN for non-finite input (MATLAB behaviour), so a rejected LM step cannot abort Octave.
7. ROS:
   - `ros:noetic` failed: `opencv2/imgcodecs/imgcodecs_c.h: #error This header with legacy C API declarations has been removed` and `CV_IMWRITE_JPEG_QUALITY was not declared`.
   - Switching to `ros:melodic-ros-base-bionic` (OpenCV 3.2, PCL 1.8) builds cleanly with plain `catkin_make`.
8. Full default run (`all`): real PASS in 516 s, simu PASS in 2154 s (single core; the LM computes about 42k per-point Jacobians per iteration in interpreted code).

## Result

Real scene2 (`docker run ... osrr/chenfeiyi__pbacalib:demo`):
```
scale=0.402180 conf=3.39e-05 lambda_min=0.00888
The intial transformation from lidar to camera is:
   0.0282  -0.9996   0.0082  -0.0061
   0.0199  -0.0077  -0.9998   0.0709
   0.9994   0.0283   0.0196  -0.0241
LiDAR-plane / image-pair observations: 66
The final transformation from lidar to camera is:
   0.0269  -0.9996   0.0082  -0.0015
   0.0200  -0.0076  -0.9998   0.0655
   0.9994   0.0271   0.0198  -0.0245
plane-induced transfer error (px), init T1 : mean 1.383  median 1.064  rms 1.758  (n=8655)
plane-induced transfer error (px), final T3: mean 1.114  median 0.848  rms 1.438  (n=8655)
LiDAR plane fit residual (RMS, inliers <1cm): 0.0042 m
posterior std of extrinsic [rot(rad) x3, trans(m) x3]: [0.000247 0.000544 0.000594 0.00165 0.00328 0.00427]
cameras covered by LiDAR-plane observations: 12 of 12
elapsed: 515.7 s
[demo] RESULT: PASS
```
README's scene2 extrinsic: R rows (0.0324 -0.9994 0.0130), (0.0215 -0.0123 -0.9997), (0.9992 0.0327 0.0211), t=(-0.0152, 0.0695, -0.0132). Our result differs from it by 0.47 deg and 1.8 cm.

Simulation noise-0.02 (GT `TGt` and perturbed `TInit` taken from `main_cali_simu.m`):
```
scale=0.361061 conf=0.000753 lambda_min=0.13
The final transformation from lidar to camera is:
   0.1567  -0.9876  -0.0010   0.2789
  -0.0782  -0.0113  -0.9969   0.2099
   0.9845   0.1563  -0.0790  -0.1301
plane-induced transfer error (px), init T1 : mean 0.958  median 0.729  rms 1.228  (n=42167)
plane-induced transfer error (px), final T3: mean 0.837  median 0.602  rms 1.115  (n=42167)
LiDAR plane fit residual (RMS, inliers <1cm): 0.0055 m
vs ground truth: init  rot err 0.0653 deg, trans err 0.0019 m
vs ground truth: final rot err 0.0687 deg, trans err 0.0020 m
[demo] summary: real:PASS simu:PASS
[demo] RESULT: PASS
```
ROS (`docker run --rm --name osrr_pbacalib_ros osrr/chenfeiyi__pbacalib:ros`): `[ros] RESULT: PASS (5/5 executables)`, plus the cmdline help of `liv_map_cam_recorder` and `bag_extractor`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/chenfeiyi__PBACalib.git
cd chenfeiyi__PBACalib
docker build -t osrr/chenfeiyi__pbacalib:demo --progress=plain .
# data is fetched into the mounted dir on first run (~620 MB); projections go to <datadir>/out/
docker run --rm --name osrr_pbacalib -v <datadir>:/data osrr/chenfeiyi__pbacalib:demo          # real + simu (~45 min)
docker run --rm --name osrr_pbacalib -v <datadir>:/data osrr/chenfeiyi__pbacalib:demo real                 # ~9 min
docker run --rm --name osrr_pbacalib -v <datadir>:/data osrr/chenfeiyi__pbacalib:demo simu noise-0.01
docker build -f docker/Dockerfile.ros -t osrr/chenfeiyi__pbacalib:ros --progress=plain .
docker run --rm --name osrr_pbacalib_ros osrr/chenfeiyi__pbacalib:ros
```

## Limitations / notes

- I could not retrieve the paper's own numbers: the project page returns 404 and I did not have the PDF. The comparison is therefore against the README's scene2 extrinsic (real data) and the Gazebo ground truth in `main_cali_simu.m`. The ground truth is given to only 4 decimals, so errors at the mm level are at that precision floor. On simu the refinement did not improve on the already very accurate plane-based init (0.065 to 0.069 deg, 1.9 to 2.0 mm) but did lower the transfer residual.
- `main_cali_simu.m` itself (50 random subsets x 4..10 poses from `/media/cfy/hdd1/PBACalib/sub_simu1`) cannot run, because those sub-sampled sequences are not published. The driver runs one full 12-pose sequence with the same GT and the same perturbed TInit.
- The SfM step (COLMAP, `shell/`) is not run; the published `models/*.txt` are used. Image undistortion (`undist_imgs.m`) is skipped because `img_un/` is provided.
- RANSAC is random (seeded in the driver), so results vary slightly between Octave and MATLAB.
- The shims are behaviour-level re-implementations: MATLAB `ransac` is MSAC with refit; `rotm2quat` was checked against the analytic quaternion. Two upstream functions are shadowed by numerically equivalent faster copies, checked by a unit test (2.8e-15 relative difference) for the covariance.
- It is slow in Octave: about 9 minutes for real and 36 minutes for simu, all CPU and single-threaded. No GPU is used.
