#!/usr/bin/env python3
import os
import csv
import json
import time
import math
from datetime import datetime
from collections import defaultdict
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped

BODIES = ['Front', 'Head_marker', 'Left_hand', 'Right_hand']


class WP1InstrumentBench(Node):
    def __init__(self, duration_s=60.0, tag='static_g1_off'):
        super().__init__('wp1_instrument_bench')
        self.duration_s = float(duration_s)
        self.tag = tag
        self.start_mono = None
        self.done = False

        # In-memory buffer: name -> list of (rx_mono, stamp_ns, x, y, z, qx, qy, qz, qw)
        self.samples = {b: [] for b in BODIES}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        for name in BODIES:
            topic = f'/optitrack/{name}/pose'
            self.create_subscription(
                PoseStamped,
                topic,
                lambda msg, n=name: self._cb(n, msg),
                qos,
            )

        self.create_timer(0.2, self._check_progress)
        self.get_logger().info(
            f'Recording {self.duration_s:.1f}s benchmark ({self.tag}) across {BODIES}... Keep robot still.'
        )

    def _cb(self, name, msg):
        if self.done:
            return
        now_m = time.monotonic()
        if self.start_mono is None:
            self.start_mono = now_m
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        p = msg.pose.position
        q = msg.pose.orientation
        self.samples[name].append((now_m, stamp_ns, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def _check_progress(self):
        if self.start_mono is None or self.done:
            return
        elapsed = time.monotonic() - self.start_mono
        if elapsed >= self.duration_s:
            self.done = True
            self._save_and_report()
            rclpy.shutdown()

    def _save_and_report(self):
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        out_dir = '/mnt/c/Users/Mollia Lab/Downloads/wp1_data'
        os.makedirs(out_dir, exist_ok=True)
        csv_path = os.path.join(out_dir, f'wp1_{self.tag}_{ts}.csv')
        json_path = os.path.join(out_dir, f'wp1_{self.tag}_{ts}_summary.json')

        # Save raw CSV for offline figure generation
        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['body', 'rx_mono_s', 'stamp_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
            for name in BODIES:
                for row in self.samples[name]:
                    w.writerow([name, *row])

        summary = {'tag': self.tag, 'duration_s': self.duration_s, 'bodies': {}, 'baselines_mm': {}}
        by_stamp = defaultdict(dict)

        print('\n================ WP1 OPTICAL INSTRUMENT BENCHMARK ================')
        for name in BODIES:
            rows = self.samples[name]
            if len(rows) < 5:
                print(f'[{name}] Insufficient samples ({len(rows)})')
                continue

            arr = np.array(rows, dtype=np.float64)
            t_mono = arr[:, 0]
            dts_ms = np.diff(t_mono) * 1000.0
            hz = (len(rows) - 1) / max(t_mono[-1] - t_mono[0], 1e-9)

            pos = arr[:, 2:5]
            pos_mean = pos.mean(axis=0)
            pos_err_mm = (pos - pos_mean) * 1000.0
            pos_std_mm = pos_err_mm.std(axis=0)
            pos_rms_3d_mm = float(np.sqrt(np.mean(np.sum(pos_err_mm ** 2, axis=1))))

            qs = arr[:, 5:9].copy()
            norms = np.linalg.norm(qs, axis=1, keepdims=True)
            qs = qs / np.clip(norms, 1e-12, None)
            # Hemisphere alignment to avoid q / -q sign flips
            signs = np.where((qs @ qs[0]) < 0.0, -1.0, 1.0)[:, None]
            qs *= signs
            q_mean = qs.mean(axis=0)
            q_mean /= np.linalg.norm(q_mean)
            dots = np.clip(np.abs(qs @ q_mean), 0.0, 1.0)
            ang_deg = np.degrees(2.0 * np.arccos(dots))
            ang_rms_deg = float(np.sqrt(np.mean(ang_deg ** 2)))

            for r in rows:
                by_stamp[int(r[1])][name] = np.array(r[2:5], dtype=np.float64)

            stats = {
                'n': len(rows),
                'rate_hz': round(float(hz), 2),
                'dt_mean_ms': round(float(dts_ms.mean()), 3),
                'dt_std_ms': round(float(dts_ms.std()), 3),
                'dt_p95_ms': round(float(np.percentile(dts_ms, 95)), 3),
                'dt_p99_ms': round(float(np.percentile(dts_ms, 99)), 3),
                'dt_max_ms': round(float(dts_ms.max()), 3),
                'pos_rms_3d_mm': round(pos_rms_3d_mm, 4),
                'pos_std_xyz_mm': [round(float(v), 4) for v in pos_std_mm],
                'rot_rms_deg': round(ang_rms_deg, 4),
                'mean_z_m': round(float(pos_mean[2]), 4),
            }
            summary['bodies'][name] = stats
            print(
                f'[{name:11s}] n={stats["n"]:5d} | {stats["rate_hz"]:6.2f} Hz '
                f'| dt={stats["dt_mean_ms"]:.2f}±{stats["dt_std_ms"]:.2f} ms '
                f'(p99={stats["dt_p99_ms"]:.2f}, max={stats["dt_max_ms"]:.2f}) '
                f'| pos RMS={stats["pos_rms_3d_mm"]:.3f} mm | rot RMS={stats["rot_rms_deg"]:.3f} deg'
            )

        # Synchronized inter-body baseline rigidity checks
        pairs = [
            ('Front', 'Head_marker'),
            ('Front', 'Left_hand'),
            ('Front', 'Right_hand'),
            ('Left_hand', 'Right_hand'),
        ]
        print('--- Synchronized Inter-Body Baselines ---')
        for a, b in pairs:
            dists = [
                np.linalg.norm(frame[a] - frame[b]) * 1000.0
                for frame in by_stamp.values()
                if a in frame and b in frame
            ]
            if len(dists) >= 5:
                d = np.array(dists)
                summary['baselines_mm'][f'{a}_to_{b}'] = {
                    'n': len(dists),
                    'mean_mm': round(float(d.mean()), 3),
                    'std_mm': round(float(d.std()), 4),
                    'p99_dev_mm': round(float(np.percentile(np.abs(d - d.mean()), 99)), 4),
                }
                print(
                    f'  {a} <-> {b}: mean={d.mean():.2f} mm | std={d.std():.4f} mm '
                    f'| p99 dev={np.percentile(np.abs(d - d.mean()), 99):.4f} mm (n={len(dists)})'
                )

        with open(json_path, 'w') as f:
            json.dump(summary, f, indent=2)

        print(f'\nSaved raw CSV : {csv_path}')
        print(f'Saved summary : {json_path}')
        print('==================================================================\n')


def main():
    import sys
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    tag = sys.argv[2] if len(sys.argv) > 2 else 'static_g1_off'
    rclpy.init()
    node = WP1InstrumentBench(duration_s=dur, tag=tag)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
