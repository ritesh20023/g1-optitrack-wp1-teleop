import numpy as np


class DualWristSafetyGate:
    def __init__(self, jump_m=0.10, coll_m=0.08, smooth_m=0.025, K=10, ramp_frames=24):
        self.jump_m, self.coll_m, self.smooth_m = jump_m, coll_m, smooth_m
        self.K, self.ramp_frames = K, ramp_frames
        self.valid = {"L": None, "R": None}
        self.cand_prev = {"L": None, "R": None}
        self.cand_cnt = {"L": 0, "R": 0}
        self.ramp_rem = {"L": 0, "R": 0}
        self.ramp_start = {"L": None, "R": None}

    def update(self, p_left: np.ndarray, p_right: np.ndarray):
        if self.valid["L"] is None:
            self.valid["L"], self.valid["R"] = p_left.copy(), p_right.copy()
            return self.valid["L"].copy(), self.valid["R"].copy()
        coll = np.linalg.norm(p_left - p_right) < self.coll_m
        return self._step("L", p_left, self.valid["R"], coll), self._step("R", p_right, self.valid["L"], coll)

    def _step(self, side: str, p_in: np.ndarray, other_valid: np.ndarray, coll: bool):
        if self.ramp_rem[side] > 0:
            bad = self.cand_prev[side] is not None and np.linalg.norm(p_in - self.cand_prev[side]) > self.jump_m
            if coll or bad:
                self.ramp_rem[side] = self.cand_cnt[side] = 0
                self.cand_prev[side] = None
                return self.valid[side].copy()
            alpha = 1.0 - (self.ramp_rem[side] - 1) / float(self.ramp_frames)
            self.valid[side] = (1.0 - alpha) * self.ramp_start[side] + alpha * p_in
            self.cand_prev[side] = p_in.copy()
            self.ramp_rem[side] -= 1
            return self.valid[side].copy()
        if not coll and np.linalg.norm(p_in - self.valid[side]) <= self.jump_m:
            self.valid[side] = p_in.copy()
            self.cand_cnt[side] = 0
            self.cand_prev[side] = None
            return self.valid[side].copy()
        if not coll and np.linalg.norm(p_in - other_valid) >= self.coll_m:
            if self.cand_prev[side] is not None and np.linalg.norm(p_in - self.cand_prev[side]) < self.smooth_m:
                self.cand_cnt[side] += 1
            else:
                self.cand_cnt[side] = 1
            self.cand_prev[side] = p_in.copy()
            if self.cand_cnt[side] >= self.K:
                self.ramp_start[side] = self.valid[side].copy()
                self.ramp_rem[side] = self.ramp_frames
                self.cand_cnt[side] = 0
        else:
            self.cand_cnt[side] = 0
            self.cand_prev[side] = None
        return self.valid[side].copy()
