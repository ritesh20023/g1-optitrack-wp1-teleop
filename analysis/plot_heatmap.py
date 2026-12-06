import glob, os, sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.interpolate import griddata


def build_arena_heatmap(data_dir: str, out_prefix: str = "capture_volume_precision"):
    records = []
    for path in sorted(glob.glob(os.path.join(data_dir, "*.csv"))):
        df = pd.read_csv(path, skiprows=6)
        x = pd.to_numeric(df.iloc[:, 2], errors="coerce").dropna().values
        y = pd.to_numeric(df.iloc[:, 3], errors="coerce").dropna().values
        z = pd.to_numeric(df.iloc[:, 4], errors="coerce").dropna().values
        err = pd.to_numeric(df.iloc[:, -1], errors="coerce").dropna().values * 1000.0
        pos = np.column_stack([x[: len(err)], y[: len(err)], z[: len(err)]])
        jitter_mm = float(np.std(np.linalg.norm(pos - pos.mean(axis=0), axis=1)) * 1000.0)
        records.append({
            "zone": os.path.basename(path),
            "x": float(pos[:, 0].mean()), "height": float(pos[:, 1].mean()),
            "z": float(pos[:, 2].mean()), "err_mm": float(err.mean()),
            "jitter_mm": jitter_mm, "frames": int(len(pos)),
        })
    da = pd.DataFrame(records)
    da["r_floor"] = np.hypot(da["x"], da["z"])
    print(f"Core (r<=1.5m) mean error: {da[da.r_floor <= 1.5].err_mm.mean():.3f} mm")
    print(f"Perimeter mean error:      {da[da.r_floor > 1.5].err_mm.mean():.3f} mm")
    gx, gz = np.mgrid[da.x.min() : da.x.max() : 150j, da.z.min() : da.z.max() : 150j]
    grid_err = griddata((da.x, da.z), da.err_mm, (gx, gz), method="cubic")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5.2))
    ax1.scatter(da.x, da.height, c=da.err_mm, s=90, cmap="viridis_r")
    ax1.set(title="Elevation vs. Marker Error", xlabel="X (m)", ylabel="Height (m)")
    im = ax2.contourf(gx, gz, grid_err, levels=20, cmap="viridis_r")
    ax2.scatter(da.x, da.z, c="white", edgecolor="black", s=55)
    ax2.set(title="Interpolated Floor Precision Heatmap", xlabel="X (m)", ylabel="Z (m)")
    fig.colorbar(im, ax=ax2, label="Mean Marker Error (mm)")
    plt.tight_layout()
    plt.savefig(f"{out_prefix}.pdf", bbox_inches="tight")
    plt.savefig(f"{out_prefix}.jpg", dpi=200, bbox_inches="tight")


if __name__ == "__main__":
    build_arena_heatmap(sys.argv[1] if len(sys.argv) > 1 else "data/arena_10zone", sys.argv[2] if len(sys.argv) > 2 else "capture_volume_precision")
