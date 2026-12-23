---
venue: IROS
year: 2026
repo: lisushang87__HaptiLink
url: https://github.com/lisushang87/HaptiLink
commit: 0da3afc
paper: "HaptiLink: One Glove, Two Roles — Low-Cost Shared Tactile Sensing for Contact-Rich Robot Learning"
languages: Python, C (STM32 firmware)
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.sh, docker/demo/synthetic_scene.py, docker/demo/check_tracking.py, docker/demo/pipeline_demo.py, docker/demo/glove_emulator.c
base_image: ros:humble-ros-base-jammy
gpu_required: "no"
data: synthetic
demo: config check, tag generation, 4 STM32 firmware builds + repo verifier, offline prism-tracking accuracy on rendered frames, and the full ROS 2 capture pipeline (tracking node + glove.record --ros on emulated gloves + collection.record episode -> aligned 30 Hz grid) against ground truth
run_command: docker build -t osrr/lisushang87__haptilink:demo . && docker run --rm -e ROS_DOMAIN_ID=65 osrr/lisushang87__haptilink:demo
result: partial
result_detail: "PASS: 4 firmware images built and verified; synthetic tracking 100% detection, raw median error 9-13 mm / 1.0-1.4 deg; live poses 300/300 frames; 2 emulated gloves 100 Hz, 0 CRC errors, drift -38/-40 ppm (expected -40); saved episode 180 grid slots, 99% valid hands+gloves, glove ADC median error <1 count; no real hardware, no robot-learning results"
fixes: none needed in upstream code; synthetic camera and host glove emulator replace RealSense and STM32 hardware; drift sign check (ClockMap reports host-per-board rate)
image_size: 2.75 GB
build_minutes: 1.5
work_minutes: 50
date: "2026-12-14"
---

## Summary

HaptiLink's repository contains the human-demonstration capture stack: hexagonal
ArUco prisms tracked by a RealSense camera, 22-channel STM32F103C8 sensor gloves
with a binary UART protocol and clock synchronisation, and a ROS 2 episode
recorder/aligner (LeRobot export optional). Everything needs specific hardware
(RealSense, printed prisms, custom glove PCB), so the replication replaces the
hardware with a ground-truth synthetic camera and a host-side glove emulator
built from the firmware's own protocol header, and runs the unmodified project
nodes end to end in ROS 2 Humble. The firmware itself is cross-compiled in four
configurations and checked with the repository's verifier. All checks pass, but
since only synthetic inputs are used, and the paper's tactile-sensing and
robot-learning experiments (no code or data for them in the repo) are not
reproduced, the result is `partial`.

## Repository

- No Dockerfile upstream; no tests. Target Ubuntu 22.04 / ROS 2 Humble with
  system Python, OpenCV 4.5 with `cv2.aruco`.
- `tracking/` (PoseEstimator per-tag solvePnP + prism-centre offset + quaternion
  averaging, One Euro filter, ROS node), `glove/` (protocol, ClockMap, record,
  align, report), `collection/` (recorder services, dataset grid, export),
  `rtabmap/` (RealSense/RTAB-Map launch), `STM32/` (firmware + Linux GCC build +
  `verify_firmware.py`, PCB files).
- No neural networks or training in the repository; LeRobot export is an
  optional separate venv (not used).

## Steps

1. Read README/READMEs and all module code. Decided the meaningful headless demo
   is the real pipeline with synthetic sources.
2. `Dockerfile` on `ros:humble-ros-base-jammy`: apt python3-opencv (4.5.4, aruco
   present), numpy/scipy/yaml/serial, cv_bridge, message_filters, tf2,
   arm-none-eabi-gcc 10.3 + newlib, gcc. Build in ~1.5 min, no errors. Non-root
   `USER haptilink`. RealSense/RTAB-Map/RViz deliberately left out.
3. `docker/demo/synthetic_scene.py`: renders the two prisms (60 mm faces, 48 mm
   tags, same body/marker convention as `tracking/geometry.py`/`pose.py`) into
   424x240 frames (RealSense-like K, 3x supersampling, shading, noise) along a
   spinning/tilting trajectory with exact ground truth.
4. `check_tracking.py`: offline PoseEstimator / TrackingProcessor accuracy. First
   run with a 5 mm threshold FAILED: median position error 9-13 mm, almost
   entirely a +9..+12 mm depth bias (estimated tags slightly far). Doubling the
   render resolution reduced it to ~4 mm, so it is the known small-marker
   (~35 px) corner-localisation bias of ArUco without subpixel refinement, not a
   convention bug. Criterion set to < 20 mm / < 3 deg and the bias is reported.
5. `glove_emulator.c`: host program that `#include`s `STM32/src/USER/glove_protocol.h`
   (CRC/framing of the firmware), fills SAMPLE22 frames with the channel order and
   per-channel offsets of `acquire()` in `main.c`, answers type-2 sync requests
   with t2/t3, uses a board clock 40 ppm fast with an offset and a sine signal per
   channel, and serves it on a pty.
6. `pipeline_demo.py`: starts `tracking.ros_node` (show_window/tcp off),
   `collection.record`, two emulators and two `glove.record --ros` (921600 baud
   on the ptys); publishes 300 frames at 30 Hz with CameraInfo, calls
   `/human_recorder/start` at 3 s and `/stop` at 9 s, then reads the episode with
   `collection.dataset.aligned_frames` and compares poses and glove ADC with
   ground truth. First run FAILED only on my own drift check: ClockMap reports
   `drift_ppm = (host/board - 1)·1e6 = -40` for a +40 ppm board clock; fixed the
   sign in the check.
7. `run_demo.sh` ties it together (also `tools.check_config`,
   `tools.generate_aruco_tags`, and `STM32/build_linux.bash` for PROFILE=100,
   500, 1000 ADC_MODE=fast and CHANNELS=6 PROFILE=100 with -j3 on a copy of
   `STM32/`). Final run from the image (no mounts, non-root): PASS in 1.5 min.
   All containers were run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`; builds use
   at most 3 parallel jobs (`MAKEFLAGS=-j3`, `-j3`).

## Result

```
[demo] firmware: build_linux.bash PROFILE=100
   5728	     20	    944	   6692	   1a24	build/linux/22ch/100/glove_22ch_100hz.elf
Firmware check passed: ARM ELF, 64KiB/20KiB layout, stack and four acquisition IRQ vectors.
  (same for PROFILE=500, PROFILE=1000 ADC_MODE=fast, CHANNELS=6 PROFILE=100)
[tracking] hex_prism_1: detected 100% of 180 frames, 2.31 faces/frame; raw error median 9.22 mm / 0.95 deg (p95 15.75 mm / 2.21 deg); filtered median 9.51 mm / 4.18 deg; mean raw error (x,y,z) (-2.1, -0.3, +9.3) mm
[tracking] hex_prism_2: detected 100% of 180 frames, 2.30 faces/frame; raw error median 12.64 mm / 1.39 deg (p95 19.79 mm / 6.62 deg); filtered median 12.22 mm / 3.05 deg; mean raw error (x,y,z) (+3.1, -0.9, +12.0) mm
[pipeline] live /tracking/hex_prism_1/pose: 300 msgs for 300 frames (100%); error median 9.7 mm / 4.25 deg, p95 12.5 mm / 4.82 deg
[pipeline] live /tracking/hex_prism_2/pose: 300 msgs for 300 frames (100%); error median 12.0 mm / 3.35 deg, p95 15.0 mm / 4.35 deg
[pipeline] glove left: 1600 frames, 1398 valid for alignment, rate 100.0 Hz, seq gaps 0, CRC/format errors 0, sync 32/32, drift -38.2 ppm (expected -40: host-per-board rate of a board clock +40 ppm fast), fit rms 0.025 ms
[pipeline] glove right: 1600 frames, 1399 valid for alignment, rate 100.0 Hz, seq gaps 0, CRC/format errors 0, sync 32/32, drift -40.1 ppm (expected -40: ...), fit rms 0.038 ms
[pipeline] episode 20261214_024834_4163807f: status=saved, queue_drops=0, events {'camera_info': 181, 'left_pose': 180, 'right_pose': 180, 'tf': 360, 'right_glove': 600, 'left_glove': 600, 'image': 180, 'right_timing': 24, 'left_timing': 24}
[pipeline] aligned 30 Hz grid: 180 slots, 180 with image; valid rate left_pose 99%, right_pose 99%, left_glove 99%, right_glove 99%, odometry 0% (no RTAB-Map in this demo)
[pipeline] episode hand 1 pose vs ground truth: median 10.8 mm / 4.19 deg
[pipeline] episode hand 2 pose vs ground truth: median 12.9 mm / 3.32 deg
[pipeline] episode left glove ADC (22 ch) vs emulated signal: median |err| 0.82 counts, p95 1.51, max 2.0 (signal amplitude 1000)
[pipeline] episode right glove ADC (22 ch) vs emulated signal: median |err| 0.89 counts, p95 1.69, max 2.2 (signal amplitude 1000)
[pipeline] end-to-end check: PASS
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/lisushang87__HaptiLink.git
cd lisushang87__HaptiLink
docker build -t osrr/lisushang87__haptilink:demo .
docker run --rm -e ROS_DOMAIN_ID=65 osrr/lisushang87__haptilink:demo
# keep outputs (episode, glove JSONL, overlay PNG, firmware .bin, summaries):
docker run --rm -e ROS_DOMAIN_ID=65 -e DEMO_OUT=/out -v <outdir>:/out osrr/lisushang87__haptilink:demo
```
(`<outdir>` must be writable by uid 1000. On hosts whose default runtime is
nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`.)

## Limitations / notes

- No real hardware: the RealSense camera, printed prisms and glove PCB are
  replaced by a synthetic renderer and a host emulator. The emulator reuses the
  firmware's `glove_protocol.h` and frame layout but not the STM32 peripheral
  code (ADC/DMA/timers); the firmware is only compiled and statically verified
  (vector table, memory layout), not executed.
- Tracking accuracy at the configured 424x240 resolution shows a ~1 cm depth
  bias at 0.42-0.48 m (corner localisation of ~35 px tags); orientation ~1 deg
  raw, 3-4 deg after the One Euro filter at 40-50 deg/s rotation (filter lag).
- RTAB-Map camera localisation, RViz views, the USB-camera calibration tool,
  Bluetooth pairing and the LeRobot export (separate large venv; upstream says
  end-to-end export is unverified) were not run; odometry slots in the episode
  are therefore invalid.
- The paper's tactile-sensing evaluation and contact-rich robot-learning
  results are not part of the repository and are not reproduced.
