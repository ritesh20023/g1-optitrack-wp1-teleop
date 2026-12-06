import numpy as np
from scipy.signal import correlate, savgol_filter


def estimate_latency_ms(t_opt, p_opt, t_fk, p_fk, fs=1000.0):
    t0, t1 = max(t_opt[0], t_fk[0]), min(t_opt[-1], t_fk[-1])
    t_grid = np.arange(t0, t1, 1.0 / fs)
    dt = 1.0 / fs
    po = savgol_filter(np.column_stack([np.interp(t_grid, t_opt, p_opt[:, i]) for i in range(3)]), 21, 3, axis=0)
    pf = savgol_filter(np.column_stack([np.interp(t_grid, t_fk, p_fk[:, i]) for i in range(3)]), 21, 3, axis=0)
    v_opt = np.linalg.norm(np.gradient(po, dt, axis=0), axis=1)
    v_fk = np.linalg.norm(np.gradient(pf, dt, axis=0), axis=1)
    v_opt = (v_opt - v_opt.mean()) / (v_opt.std() + 1e-9)
    v_fk = (v_fk - v_fk.mean()) / (v_fk.std() + 1e-9)
    corr = correlate(v_opt, v_fk, mode="full") / float(len(v_opt))
    lags = np.arange(-len(v_opt) + 1, len(v_opt))
    idx = int(np.argmax(corr))
    delta = 0.0
    if 0 < idx < len(corr) - 1:
        y0, y1, y2 = corr[idx - 1], corr[idx], corr[idx + 1]
        denom = y0 - 2.0 * y1 + y2
        if abs(denom) > 1e-12:
            delta = 0.5 * (y0 - y2) / denom
    lag_ms = float((lags[idx] + delta) * (1000.0 / fs))
    peak_r = float(corr[idx])
    print(f"Estimated optical latency: {lag_ms:.2f} ms (normalized peak r = {peak_r:.3f})")
    return lag_ms, peak_r
