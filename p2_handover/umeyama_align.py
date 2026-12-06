import numpy as np
from scipy.spatial.transform import Rotation


def umeyama_rigid_align(P_world: np.ndarray, P_base: np.ndarray):
    assert P_world.shape == P_base.shape and P_world.shape[1] == 3
    mu_w, mu_b = P_world.mean(axis=0), P_base.mean(axis=0)
    H = ((P_world - mu_w).T @ (P_base - mu_b)) / float(len(P_world))
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = mu_b - R @ mu_w
    err_mm = np.linalg.norm((R @ P_world.T).T + t - P_base, axis=1) * 1000.0
    rmse_mm = float(np.sqrt(np.mean(err_mm ** 2)))
    quat = Rotation.from_matrix(R).as_quat()
    print(f"Umeyama RMSE: {rmse_mm:.2f} mm | p95: {np.percentile(err_mm, 95):.2f} mm | SVD cond: {S[0]/max(S[2], 1e-12):.1f}")
    print(f"ros2 run tf2_ros static_transform_publisher --x {t[0]:.5f} --y {t[1]:.5f} --z {t[2]:.5f} --qx {quat[0]:.6f} --qy {quat[1]:.6f} --qz {quat[2]:.6f} --qw {quat[3]:.6f} --frame-id g1_base --child-frame-id optitrack_world")
    return R, t, quat, rmse_mm
