"""Offline accuracy of the prism tracker on synthetic frames with ground truth.

Runs tracking.pose.PoseEstimator (raw, per frame) and
tracking.processor.TrackingProcessor (One Euro filtered, as in the ROS node)
on rendered frames and compares both prisms with the ground-truth poses.
Writes an overlay image (processor.draw) and a JSON summary to $DEMO_OUT.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from tracking.config import load_config  # noqa: E402
from tracking.processor import TrackingProcessor  # noqa: E402
from synthetic_scene import (CAMERA_MATRIX, DIST_COEFFS, FPS, SyntheticCamera,  # noqa: E402
                             rotation_error_deg, trajectory)


def stats(values):
    if not values:
        return None
    a = np.asarray(values)
    return dict(median=float(np.median(a)), p95=float(np.percentile(a, 95)), max=float(a.max()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=180)
    parser.add_argument('--output', type=Path, default=Path(os.environ.get('DEMO_OUT', '.')))
    args = parser.parse_args()
    cfg = load_config()
    cfg['display']['show_info'] = True
    camera = SyntheticCamera(cfg, seed=1)
    processor = TrackingProcessor(cfg, CAMERA_MATRIX, DIST_COEFFS)
    raw = {n: dict(pos=[], rot=[], hits=0, faces=[], vec=[]) for n in processor.geometry.groups}
    filt = {n: dict(pos=[], rot=[]) for n in processor.geometry.groups}
    for index in range(args.frames):
        truth = trajectory(index)
        frame = camera.render(truth)
        filtered = processor.process(frame, index / FPS)
        for name, ids in processor.geometry.groups.items():
            center, rotation = truth[name]
            estimate = processor.estimator.estimate(processor.markers, ids)
            if estimate is not None:
                raw[name]['hits'] += 1
                raw[name]['faces'].append(sum(mid in processor.markers for mid in ids))
                raw[name]['vec'].append(1000 * (estimate[0] - center))
                raw[name]['pos'].append(1000 * np.linalg.norm(estimate[0] - center))
                raw[name]['rot'].append(rotation_error_deg(estimate[1], rotation))
            if name in filtered:
                filt[name]['pos'].append(1000 * np.linalg.norm(filtered[name][0] - center))
                filt[name]['rot'].append(rotation_error_deg(filtered[name][1], rotation))
        if index == 30:
            overlay = frame.copy()
            processor.draw(overlay)
            cv2.imwrite(str(args.output / 'tracking_frame.png'), frame)
            cv2.imwrite(str(args.output / 'tracking_overlay.png'), overlay)
    summary = {}
    ok = True
    for name in raw:
        detection = raw[name]['hits'] / args.frames
        summary[name] = dict(detection_rate=detection,
                             mean_faces_used=float(np.mean(raw[name]['faces'])) if raw[name]['faces'] else 0,
                             raw_position_error_mm=stats(raw[name]['pos']),
                             raw_mean_error_xyz_mm=np.mean(raw[name]['vec'], axis=0).tolist(),
                             raw_rotation_error_deg=stats(raw[name]['rot']),
                             filtered_position_error_mm=stats(filt[name]['pos']),
                             filtered_rotation_error_deg=stats(filt[name]['rot']))
        s = summary[name]
        print(f"[tracking] {name}: detected {detection:.0%} of {args.frames} frames, "
              f"{s['mean_faces_used']:.2f} faces/frame; raw error median "
              f"{s['raw_position_error_mm']['median']:.2f} mm / {s['raw_rotation_error_deg']['median']:.2f} deg "
              f"(p95 {s['raw_position_error_mm']['p95']:.2f} mm / {s['raw_rotation_error_deg']['p95']:.2f} deg); "
              f"filtered median {s['filtered_position_error_mm']['median']:.2f} mm / "
              f"{s['filtered_rotation_error_deg']['median']:.2f} deg; mean raw error (x,y,z) "
              f"({', '.join(f'{v:+.1f}' for v in s['raw_mean_error_xyz_mm'])}) mm")
        ok &= (detection >= 0.95 and s['raw_position_error_mm']['median'] < 20.0
               and s['raw_rotation_error_deg']['median'] < 3.0)
    (args.output / 'tracking_summary.json').write_text(json.dumps(summary, indent=2))
    print(f"[tracking] offline check: {'PASS' if ok else 'FAIL'} "
          "(criteria: detection >= 95%, raw median error < 20 mm and < 3 deg)")
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
