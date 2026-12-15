---
venue: IROS
year: 2021
repo: wh200720041__floam
url: https://github.com/wh200720041/floam
commit: 76e9b02
paper: "F-LOAM : Fast LiDAR Odometry and Mapping"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/fetch_kitti.py, docker/kitti_player.py, docker/floam_kitti.launch, docker/eval_kitti.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded from the public KITTI raw-data S3 mirror (no login) with HTTP range requests, Velodyne scans only: odometry seq 04 = 2011_09_30_drive_0016 (271 scans, 0.52 GB) and the first 600 scans of seq 05 = 2011_09_30_drive_0018 (1.2 GB), plus data_odometry_poses.zip (1.3 MB) and raw calibration; the authors' seq 05 rosbag zip (11.2 GB, Google Drive) not used"
demo: F-LOAM laser processing + odometry nodes fed scan by scan (lock-step player, no drops) on KITTI seq 04, poses evaluated with the KITTI odometry metric (100-800 m segments)
run_command: docker build -t osrr/wh200720041__floam:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v $PWD/kitti:/data osrr/wh200720041__floam:demo
result: partial
result_detail: "KITTI seq 04 (271 scans, 394 m): 0 scans dropped, translational error 0.77 %, rotational 0.41 deg/100m, odom 49-50 ms/scan on 3 CPUs; seq 05 first 600 scans (418 m): t_err 0.72 %, r_err 0.38 deg/100m (README: 0.93 % on full seq 05); [demo] RESULT: PASS"
fixes: none needed in upstream code (builds as is with Ceres 1.14); headless launch without rviz/hector/rosbag; lock-step KITTI player instead of the 11.2 GB authors' rosbag; KITTI data fetched by HTTP range extraction from the public raw mirror; Python KITTI devkit metric with Tr = R_rect_00 [R|T]
image_size: 4.34 GB
build_minutes: 2
work_minutes: 75
date: "2026-12-15"
---

## Summary

F-LOAM (curvature edge/plane features, Ceres scan-to-local-map optimisation, non-iterative distortion
compensation) builds unchanged on ROS Noetic / Ubuntu 20.04 with the distro Ceres 1.14 and PCL 1.10. The
demo runs the two upstream odometry nodes with the upstream KITTI parameters (64 lines, scan period 0.1 s,
min/max range 3/90 m) on KITTI odometry sequence 04, fed scan by scan, and evaluates the trajectory with
the KITTI odometry metric: 0.77 % translational error, 0.41 deg/100 m. On the first 600 scans of sequence
05 (the paper's README sequence) the error is 0.72 % (README reports 0.93 % for the full 2.2 km sequence).
Average odometry time 41-50 ms/scan on 3 CPU cores (README: 59 ms on an i7-8700).

## Repository

- Catkin package `floam`: `floam_laser_processing_node` (`/velodyne_points` -> `/laser_cloud_edge`,
  `/laser_cloud_surf`), `floam_odom_estimation_node` (-> `/odom`), `floam_laser_mapping_node` (-> `/map`).
- Launch files play `~/Downloads/2011_09_30_0018.bag` (KITTI seq 05 rosbag from the authors' Google Drive)
  and start rviz and hector_trajectory_server. No tests, no Docker files.
- Commit 76e9b02 ("update support for ceres 2.1+"): `#if CERES_VERSION...` switch between
  `LocalParameterization` and `Manifold`, so it compiles with Ceres 1.14 too.

## Steps

1. Read README/CMakeLists/launch files. The README test bags are on Google Drive: the seq 05 zip is
   11.2 GB (HEAD request still answers), over the 2 GB budget. KITTI odometry downloads require
   registration (not done). The public KITTI raw-data S3 mirror (`s3.eu-central-1.amazonaws.com/avg-kitti`)
   is open without login and the odometry sequences map 1:1 onto raw drives (devkit table), and the
   odometry GT poses (`data_odometry_poses.zip`) are on the same mirror.
2. Wrote `docker/fetch_kitti.py`: stdlib `zipfile` over a seekable HTTP-range file object, extracting only
   `velodyne_points/data/*.bin` and timestamps from the raw `*_sync.zip` (images never downloaded), plus GT
   poses and calibration. The mirror is throttled to about 0.5-1 MB/s: seq 04 (271 scans, 521 MB) took
   ~15 min, 600 scans of seq 05 (1.2 GB) ~40 min.
3. `Dockerfile`: `ros:noetic-perception-focal` + `libceres-dev`, `catkin_make -j3`; non-root user `floam`.
   First build succeeded (catkin build 39 s, only PCL "io features disabled" warnings). All runs used
   `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=4` (ROS 1, so the domain id is unused; the
   ROS master is private to the container).
4. `docker/kitti_player.py` publishes each scan as PointCloud2 (x, y, z, intensity; frame `velodyne`,
   10 Hz stamps) and waits for the `/odom` message with the same stamp before the next scan, so no scan can
   be dropped whatever the CPU load; writes poses in KITTI format. `docker/floam_kitti.launch` has the
   upstream parameters and no GUI nodes; `mapping:=true` adds the mapping node.
5. `docker/eval_kitti.py`: Python port of the devkit metric (segments of 100..800 m every 10 frames).
   Sanity check: with `Tr = R_rect_00 [R|T]` the seq 04 error is 0.77 %; without the velo->cam conversion
   it is 141 %, so the frame conversion is right.
6. Smoke test with 100 scans (0.55 %), then full seq 04, then seq 05 (600 scans). Rebuilt after a comment
   edit and re-ran seq 04: identical numbers (deterministic).

## Result

KITTI seq 04 (default `docker run`):
```
[demo] 271 scans, 0 without odometry, 19.9 s wall; poses -> /out/floam_poses.txt
[demo] F-LOAM timing: average odom estimation time 49.034517 ms
[eval] frames=271 path_length=393.6 m end_point_error=6.04 m (1.54% of path)
[eval]   100 m:   21 segments  t_err=0.59 %  r_err=0.4248 deg/100m
[eval]   200 m:   15 segments  t_err=0.85 %  r_err=0.4046 deg/100m
[eval]   300 m:    7 segments  t_err=1.17 %  r_err=0.3947 deg/100m
[eval] KITTI translational error 0.77 %, rotational error 0.4129 deg/100m (43 segments)
[demo] RESULT: PASS (KITTI seq 04, translational error 0.77 % < 2.0 %, 0 scans without odometry)
```
KITTI seq 05, first 600 scans (`-e SEQ=05 -e MAX_FRAMES=600`):
```
[demo] 600 scans, 0 without odometry, 37.5 s wall; poses -> /out/floam_poses.txt
[demo] F-LOAM timing: average odom estimation time 40.992690 ms
[eval] frames=600 path_length=418.3 m end_point_error=2.94 m (0.70% of path)
[eval]   100 m:   46 segments  t_err=0.70 %  r_err=0.4508 deg/100m
[eval]   200 m:   29 segments  t_err=0.71 %  r_err=0.3031 deg/100m
[eval]   300 m:   16 segments  t_err=0.78 %  r_err=0.2978 deg/100m
[eval]   400 m:    3 segments  t_err=0.75 %  r_err=0.3259 deg/100m
[eval] KITTI translational error 0.72 %, rotational error 0.3752 deg/100m (94 segments)
[demo] RESULT: PASS (KITTI seq 05, translational error 0.72 % < 2.0 %, 0 scans without odometry)
```

| | this run | README / paper |
|---|---|---|
| seq 05 t_err | 0.72 % (first 600 scans, 418 m) | 0.93 % (full seq, 2.2 km) |
| seq 04 t_err | 0.77 % | not reported in README |
| odom time | 41-50 ms/scan (3 cores of this host) | 59 ms (i7-8700) |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/wh200720041__floam.git
cd wh200720041__floam
docker build --progress=plain -t osrr/wh200720041__floam:demo .
mkdir -p <data> && chmod 777 <data>      # the container runs as uid 1000
docker run --rm --name osrr_floam --cpus=3 -v <data>:/data osrr/wh200720041__floam:demo
docker run --rm --name osrr_floam --cpus=3 -v <data>:/data -e SEQ=05 -e MAX_FRAMES=600 osrr/wh200720041__floam:demo
# keep poses/logs: -v <out>:/out -e FLOAM_OUT=/out ; PASS threshold: -e MAX_TERR=2.0
```
The first run downloads the scans into `<data>/<seq>/` (slow mirror: ~15 min for seq 04); later runs reuse them.

## Limitations / notes

- Full sequences 00/02/05 from the paper table were not run: their raw zips are 11-22 GB and the KITTI
  mirror is throttled; seq 05 was evaluated on its first 600 scans only, so the 0.72 % is not directly
  the paper's full-sequence number (same order, slightly lower, as expected on a shorter segment).
- Seq 04 is not in the README table; it was chosen because it is the only short odometry sequence.
- The raw "sync" Velodyne scans are the same data as KITTI odometry `velodyne/` (odometry seq = raw drive
  frame range). Calibration uses `R_rect_00 [R|T]` from the raw calib files, which is how the odometry `Tr`
  is defined.
- Lock-step playback measures accuracy, not real-time behaviour: with the upstream `rosbag play` at 10 Hz a
  slow machine could drop scans. Timing is reported from the node's own log.
- Mapping node (`mapping:=true`) and the upstream rviz launch files were not exercised (no display); the
  image does not include rviz or hector_trajectory_server.
- CPU only; no GPU or neural network involved.

## Reviewer note (2026-12-15)
Downgraded from success to partial. The unmodified code gives plausible KITTI accuracy: seq 04 0.77 %, and the first 600 scans of seq 05 0.72 %, vs 0.93 % for the full seq 05 in the README. But no full paper sequence was run, so nothing was compared like-for-like (00/02/05 zips are 11-22 GB). The scan-by-scan player waits for each /odom, so it measures accuracy, not real-time behaviour. The ~50 ms/scan timing is not comparable to the paper's speed claims. Data come from the public KITTI S3 mirror with no login.
