"""Headless end-to-end run of the HaptiLink capture pipeline with synthetic sources.

Real hardware is replaced by
  * a synthetic RGB camera (synthetic_scene.py) publishing Image + CameraInfo on
    the RealSense topics of rtabmap/config.yaml, with ground-truth prism poses;
  * two glove emulators (glove_emulator, built from the firmware's own
    glove_protocol.h) on pseudo-terminals, with a drifting board clock.
The unmodified project nodes then run as in the README:
  python3 -m tracking.ros_node       (prism tracking -> /tracking/hex_prism_N/pose, TF)
  python3 -m glove.record --ros      (serial frames + clock sync -> /glove/<hand>/sample)
  python3 -m collection.record       (episode services /human_recorder/start|stop)
and the saved episode is read back with collection.dataset.aligned_frames,
which is what collection.review/export use. Poses and glove ADC values on the
30 Hz grid are compared with the ground truth.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from collection.common import stamp_ns  # noqa: E402
from collection.dataset import aligned_frames  # noqa: E402
from glove.report import summary as glove_summary  # noqa: E402
from tracking.config import load_config  # noqa: E402
from tracking.utils import quaternion_to_rotation_matrix  # noqa: E402
from synthetic_scene import (CAMERA_MATRIX, FPS, HEIGHT, WIDTH, SyntheticCamera,  # noqa: E402
                             rotation_error_deg, trajectory)

# Must match docker/demo/glove_emulator.c
DRIFT_PPM, OFFSET_US, SIGNAL_HZ = 40.0, 123456789.0, 1.0
PHASES = {'left': 0.0, 'right': 1.0}
FRAME_ID = 'camera_color_optical_frame'


def glove_truth(ros_ns, wall_offset, phase):
    mono = ros_ns / 1e9 - wall_offset
    board_us = mono * 1e6 * (1 + DRIFT_PPM * 1e-6) + OFFSET_US
    return np.array([2048 + 1000 * math.sin(2 * math.pi * SIGNAL_HZ * board_us * 1e-6 + 0.25 * k + phase)
                     for k in range(22)])


def stats(values):
    if not len(values):
        return None
    a = np.asarray(values, dtype=float)
    return dict(median=float(np.median(a)), p95=float(np.percentile(a, 95)), max=float(a.max()), n=int(a.size))


class Driver(Node):
    def __init__(self):
        super().__init__('synthetic_camera_driver')
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, '/camera/camera/color/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera/color/camera_info', 10)
        self.poses = {}
        for name in ('hex_prism_1', 'hex_prism_2'):
            self.create_subscription(PoseStamped, f'/tracking/{name}/pose',
                                     lambda msg, n=name: self.poses.setdefault(n, []).append(msg), 10)
        self.start_client = self.create_client(Trigger, '/human_recorder/start')
        self.stop_client = self.create_client(Trigger, '/human_recorder/stop')

    def publish(self, frame):
        image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image.header.stamp = self.get_clock().now().to_msg()
        image.header.frame_id = FRAME_ID
        info = CameraInfo()
        info.header = image.header
        info.width, info.height = WIDTH, HEIGHT
        info.distortion_model = 'plumb_bob'
        info.k = CAMERA_MATRIX.flatten().tolist()
        info.d = [0.0] * 5
        info.r = np.eye(3).flatten().tolist()
        p = np.zeros((3, 4))
        p[:, :3] = CAMERA_MATRIX
        info.p = p.flatten().tolist()
        self.image_pub.publish(image)
        self.info_pub.publish(info)
        return stamp_ns(dict(sec=image.header.stamp.sec, nanosec=image.header.stamp.nanosec))

    def call(self, client, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {client.srv_name} not available')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()


def spawn(cmd, log_path, env):
    log = open(log_path, 'w')  # closed when the process is reaped (kept for its lifetime)
    return subprocess.Popen(cmd, cwd=str(REPO), stdout=log, stderr=subprocess.STDOUT, env=env), log


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=Path(os.environ.get('DEMO_OUT', '.')))
    parser.add_argument('--emulator', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=10.0, help='camera stream length')
    args = parser.parse_args()
    out = args.output.resolve()
    env = dict(os.environ, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1')
    py = [sys.executable, '-B', '-m']
    cfg = load_config()
    n_frames = int(args.seconds * FPS)
    print(f'[pipeline] rendering {n_frames} synthetic frames ({WIDTH}x{HEIGHT} @ {FPS:g} Hz)', flush=True)
    camera = SyntheticCamera(cfg, seed=2)
    frames = [camera.render(trajectory(i)) for i in range(n_frames)]

    procs = []
    try:
        procs.append(spawn(py + ['tracking.ros_node', '--ros-args', '-p', 'show_window:=false',
                                 '-p', 'tcp_enabled:=false'], out / 'tracking_node.log', env))
        procs.append(spawn(py + ['collection.record', '--ros-args', '-p', f'output_root:={out / "recordings"}',
                                 '-p', 'task:=synthetic two-hand demonstration'], out / 'recorder.log', env))
        glove_seconds = args.seconds + 6
        for hand, phase in PHASES.items():
            port = out / f'tty_glove_{hand}'
            procs.append(spawn([str(args.emulator), str(glove_seconds + 3), str(port), str(phase)],
                               out / f'emulator_{hand}.log', env))
        for hand in PHASES:
            port = out / f'tty_glove_{hand}'
            for _ in range(100):
                if port.exists():
                    break
                time.sleep(0.05)
            procs.append(spawn(py + ['glove.record', '--port', str(port), '--hand', hand, '--baud', '921600',
                                     '--duration', str(glove_seconds), '--ros',
                                     '--output', str(out / f'glove_{hand}.jsonl')],
                               out / f'glove_record_{hand}.log', env))

        rclpy.init()
        node = Driver()
        deadline = time.monotonic() + 30
        while node.count_subscribers('/camera/camera/color/image_raw') < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f"[pipeline] image subscribers: {node.count_subscribers('/camera/camera/color/image_raw')} "
              "(tracking node + recorder)", flush=True)
        time.sleep(1.0)  # glove clock warm-up starts with the recorders above
        stamps = {}
        start_at, stop_at = 3.0, args.seconds - 1.0
        episode = None
        begin = time.monotonic()
        for index, frame in enumerate(frames):
            target = begin + index / FPS
            while time.monotonic() < target:
                rclpy.spin_once(node, timeout_sec=max(0.0, target - time.monotonic()))
            stamps[node.publish(frame)] = index
            elapsed = time.monotonic() - begin
            if episode is None and elapsed >= start_at:
                result = node.call(node.start_client)
                episode = Path(result.message) if result.success else None
                print(f'[pipeline] /human_recorder/start -> success={result.success} {result.message}', flush=True)
                begin += time.monotonic() - begin - elapsed  # keep frame pacing after the blocking call
            elif episode is not None and stop_at is not None and elapsed >= stop_at:
                result = node.call(node.stop_client)
                print(f'[pipeline] /human_recorder/stop -> success={result.success}', flush=True)
                stop_at = None
                begin += time.monotonic() - begin - elapsed
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        live = node.poses
        node.destroy_node()
        rclpy.shutdown()
    finally:
        for proc, _ in procs[:2]:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for proc, log in procs:
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            log.close()

    ok = True
    report = dict(frames_published=len(stamps))
    # 1. Live ROS pose topics vs ground truth at the image stamp.
    for name in ('hex_prism_1', 'hex_prism_2'):
        pos, rot = [], []
        for msg in live.get(name, []):
            index = stamps.get(stamp_ns(dict(sec=msg.header.stamp.sec, nanosec=msg.header.stamp.nanosec)))
            if index is None:
                continue
            center, rotation = trajectory(index)[name]
            p, q = msg.pose.position, msg.pose.orientation
            pos.append(1000 * np.linalg.norm(np.array([p.x, p.y, p.z]) - center))
            rot.append(rotation_error_deg(quaternion_to_rotation_matrix([q.w, q.x, q.y, q.z]), rotation))
        rate = len(pos) / max(1, len(stamps))
        report[f'live_{name}'] = dict(messages=len(pos), per_frame=rate, position_error_mm=stats(pos),
                                      rotation_error_deg=stats(rot))
        print(f'[pipeline] live /tracking/{name}/pose: {len(pos)} msgs for {len(stamps)} frames ({rate:.0%}); '
              f'error median {np.median(pos):.1f} mm / {np.median(rot):.2f} deg, p95 '
              f'{np.percentile(pos, 95):.1f} mm / {np.percentile(rot, 95):.2f} deg', flush=True)
        ok &= rate >= 0.8 and np.median(pos) < 20 and np.median(rot) < 5

    # 2. Glove recorder diagnostics (glove.report).
    for hand in PHASES:
        with (out / f'glove_{hand}.jsonl').open() as f:
            rows = [json.loads(line) for line in f if line.strip()]
        g = glove_summary(rows)
        report[f'glove_{hand}'] = g
        clock = g['last_clock'] or {}
        print(f"[pipeline] glove {hand}: {g['samples']} frames, {g['valid_for_alignment']} valid for alignment, "
              f"rate {g['rate_hz']:.1f} Hz, seq gaps {g['sequence_gaps']}, CRC/format errors {g['parser_bad_frames']}, "
              f"sync {g['sync_responses']}/{g['sync_requests']}, drift {clock.get('drift_ppm', float('nan')):+.1f} ppm "
              f"(expected {-DRIFT_PPM:+.0f}: host-per-board rate of a board clock {DRIFT_PPM:+.0f} ppm fast), fit rms {1e3 * (clock.get('fit_rms_s') or 0):.3f} ms", flush=True)
        ok &= (g['samples'] > 0 and g['parser_bad_frames'] == 0 and abs(g['rate_hz'] - 100) < 2
               and abs(clock.get('drift_ppm', 1e9) + DRIFT_PPM) < 10)

    # 3. Saved episode -> fixed 30 Hz grid used by review/export.
    if episode is None or not episode.exists():
        print('[pipeline] no episode saved', flush=True)
        return 1
    meta = json.loads((episode / 'metadata.json').read_text())
    with (episode / 'events.jsonl').open() as f:
        events = [json.loads(line) for line in f if line.strip()]
    counts = {}
    for e in events:
        counts[e['kind']] = counts.get(e['kind'], 0) + 1
    image_stamp = {e['path']: stamp_ns(e['header']['stamp']) for e in events if e['kind'] == 'image'}
    print(f"[pipeline] episode {episode.name}: status={meta['status']}, queue_drops={meta['queue_drops']}, "
          f"events {counts}", flush=True)
    wall_offset = time.time() - time.monotonic()
    grid = list(aligned_frames(episode))
    present = [f for f in grid if f is not None]
    valid = np.array([f['valid'] for f in present]) if present else np.zeros((0, 5))
    pose_err = {0: [], 1: []}
    rot_err = {0: [], 1: []}
    glove_err = {'left': [], 'right': []}
    origin = min(image_stamp.values())
    for i, f in enumerate(grid):
        if f is None:
            continue
        index = stamps.get(image_stamp[f['image']])
        t_grid = origin + round(i * 1e9 / FPS)
        state = f['state'].astype(float)
        for h, name in enumerate(('hex_prism_1', 'hex_prism_2')):
            if f['valid'][h] and index is not None:
                center, rotation = trajectory(index)[name]
                v = state[7 * h:7 * h + 7]
                pose_err[h].append(1000 * np.linalg.norm(v[:3] - center))
                rot_err[h].append(rotation_error_deg(quaternion_to_rotation_matrix([v[6], v[3], v[4], v[5]]), rotation))
        for h, hand in enumerate(('left', 'right')):
            if f['valid'][2 + h]:
                adc = state[14 + 22 * h:36 + 22 * h]
                glove_err[hand].extend(np.abs(adc - glove_truth(t_grid, wall_offset, PHASES[hand])).tolist())
    valid_rate = valid.mean(axis=0) if len(valid) else np.zeros(5)
    report['episode'] = dict(status=meta['status'], counts=counts, grid_frames=len(grid), with_image=len(present),
                             valid_rate=dict(zip(['left_pose', 'right_pose', 'left_glove', 'right_glove', 'odometry'],
                                                 map(float, valid_rate))),
                             pose_error_mm=[stats(pose_err[0]), stats(pose_err[1])],
                             rotation_error_deg=[stats(rot_err[0]), stats(rot_err[1])],
                             glove_abs_error_counts=[stats(glove_err['left']), stats(glove_err['right'])])
    print(f'[pipeline] aligned 30 Hz grid: {len(grid)} slots, {len(present)} with image; valid rate '
          f'left_pose {valid_rate[0]:.0%}, right_pose {valid_rate[1]:.0%}, left_glove {valid_rate[2]:.0%}, '
          f'right_glove {valid_rate[3]:.0%}, odometry {valid_rate[4]:.0%} (no RTAB-Map in this demo)', flush=True)
    for h in (0, 1):
        print(f'[pipeline] episode hand {h + 1} pose vs ground truth: median {np.median(pose_err[h]):.1f} mm / '
              f'{np.median(rot_err[h]):.2f} deg', flush=True)
    for hand in PHASES:
        e = glove_err[hand]
        print(f'[pipeline] episode {hand} glove ADC (22 ch) vs emulated signal: median |err| {np.median(e):.2f} '
              f'counts, p95 {np.percentile(e, 95):.2f}, max {np.max(e):.1f} (signal amplitude 1000)', flush=True)
    ok &= (meta['status'] == 'saved' and not meta['queue_drops'] and not meta['write_errors']
           and len(present) >= 0.9 * len(grid) and min(valid_rate[:4]) >= 0.9
           and max(np.median(pose_err[0]), np.median(pose_err[1])) < 20
           and max(np.median(glove_err['left']), np.median(glove_err['right'])) < 10)
    (out / 'pipeline_summary.json').write_text(json.dumps(report, indent=2, default=str))
    print(f"[pipeline] end-to-end check: {'PASS' if ok else 'FAIL'}", flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
