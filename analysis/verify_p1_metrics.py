import sys
import numpy as np
import pandas as pd

BODIES = ("Front", "Head_marker", "Left_hand", "Right_hand")


def analyze_csv(csv_path: str):
    df = pd.read_csv(csv_path)
    print(f"=== WP1 Verification Report: {csv_path} ===")
    for b in BODIES:
        sub = df[df["body"] == b].sort_values("rx_mono_s").reset_index(drop=True)
        t = sub["rx_mono_s"].values
        dt_ms = np.diff(t) * 1000.0
        pos = sub[["x", "y", "z"]].values
        steps_mm = np.linalg.norm(np.diff(pos, axis=0), axis=1) * 1000.0
        err_mm = np.linalg.norm(pos - pos.mean(axis=0), axis=1) * 1000.0
        rms_mm = float(np.sqrt(np.mean(err_mm ** 2)))
        q = sub[["qx", "qy", "qz", "qw"]].values
        q_al = np.where(np.sum(q * q[0], axis=1)[:, None] < 0.0, -q, q)
        q_mean = q_al.mean(axis=0)
        q_mean /= np.linalg.norm(q_mean)
        dot = np.clip(np.abs(np.sum(q_al * q_mean, axis=1)), 0.0, 1.0)
        ang_deg = np.degrees(2.0 * np.arccos(dot))
        rot_rms = float(np.sqrt(np.mean(ang_deg ** 2)))
        rate_hz = (len(t) - 1) / (t[-1] - t[0])
        stalls = int(np.sum(dt_ms > 15.0))
        frozen_pct = 100.0 * float(np.mean(steps_mm == 0.0))
        jumps_100 = int(np.sum(steps_mm > 100.0))
        print(
            f"{b:12s} | n={len(sub):4d} | {rate_hz:6.2f} Hz | "
            f"dt_p99={np.percentile(dt_ms, 99):5.2f} ms (stalls={stalls}) | "
            f"3D_RMS={rms_mm:6.4f} mm | Rot_RMS={rot_rms:6.4f} deg | "
            f"frozen={frozen_pct:5.2f}% | jumps>100mm={jumps_100}"
        )
    lh = df[df["body"] == "Left_hand"][["stamp_ns", "x", "y", "z"]]
    rh = df[df["body"] == "Right_hand"][["stamp_ns", "x", "y", "z"]]
    m = pd.merge(lh, rh, on="stamp_ns", suffixes=("_l", "_r"))
    d_lr = np.linalg.norm(m[["x_l", "y_l", "z_l"]].values - m[["x_r", "y_r", "z_r"]].values, axis=1) * 1000.0
    print(f"Left<->Right | n={len(m)} | mean={d_lr.mean():.2f} mm | min={d_lr.min():.2f} mm | collisions(<80mm)={int(np.sum(d_lr < 80.0))}")


if __name__ == "__main__":
    analyze_csv(sys.argv[1])
