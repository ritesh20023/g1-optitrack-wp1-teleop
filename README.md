# Unitree G1 Optical Ground-Truth & Teleoperation Instrumentation (WP1)

**Antal Bejczy Center for Intelligent Robotics (iROB) — Óbuda University, Budapest**

Real-time **120 Hz OptiTrack Motive 2.2 → ROS 2 Humble** instrumentation pipeline, empirical characterization suite, and turnkey Phase P2 live-robot handover stack for the **Unitree G1** humanoid teleoperation platform.

> **Full Engineering Report (53 pages):** [`report/Final_Report_Ritesh.pdf`](report/Final_Report_Ritesh.pdf)  
> **Benchside Quick-Start Runbook:** [`g1_optitrack_runbook.md`](g1_optitrack_runbook.md)

---

## 1. System Overview & Rigid-Body Mapping

| Motive ID | Rigid-Body Asset | Markers | Location | ROS 2 Topic (`geometry_msgs/PoseStamped`) |
| :---: | :--- | :---: | :--- | :--- |
| `1015` | `Front` | 4 | Torso chest plate | `/optitrack/Front/pose` |
| `1016` | `Head_marker` | 4 | Crown mount | `/optitrack/Head_marker/pose` |
| `1017` | `Left_hand` | 3 | Left wrist (asymmetric) | `/optitrack/Left_hand/pose` |
| `1018` | `Right_hand` | 3 | Right wrist (asymmetric) | `/optitrack/Right_hand/pose` |

<p align="center">
  <img src="figures/g1_marker_instrumentation.jpg" alt="Instrumented Unitree G1" width="38%"/>
  <img src="figures/rviz2_g1_live_tf.jpg" alt="Live RViz2 TF Overlay" width="56%"/>
</p>

---

## 2. Verified Phase P1 Benchmarks

| Metric | Target | Verified Result (P1) | Status |
| :--- | :--- | :--- | :---: |
| Optical Calibration Residual | <= 1.00 mm | **0.90 mm** (8-camera arena, 250 us) | PASS |
| Streaming Rate & Loss | 120.0 Hz, 0 drops | **119.86–120.09 Hz**, **0 drops** (7,243 frames) | PASS |
| Transport Jitter (p99) | < 15.0 ms | **9.01–12.45 ms** (**0 stalls** in dynamic run) | PASS |
| Static 3D Positional Noise | < 0.50 mm RMS | **0.0129–0.0602 mm** RMS | PASS |
| Static Orientation Noise | < 0.50 deg RMS | **0.0111–0.1714 deg** geodesic RMS | PASS |
| Torso–Head Baseline Rigidity | < 1.00 mm SD | **353.75 +/- 0.032 mm** (static), **+/- 0.707 mm** (dynamic) | PASS |
| Arena Core Precision (r <= 1.5 m) | ~1.0 mm | **0.966 +/- 0.098 mm** (vs. **1.130 mm** perimeter) | PASS |
| Live `/lowstate` Sync (Phase P2) | < 5 mm, < 25 ms | Turnkey scripts staged in [`p2_handover/`](p2_handover/) | READY |

---

## 3. Repository Layout

```text
g1-optitrack-wp1-teleop/
├── README.md
├── g1_optitrack_runbook.md          # Benchside cold-start & fault-triage manual
├── LICENSE
├── requirements.txt
├── bridge/                          # run_natnet.sh + ROS 2 bridge & RAM logger
├── analysis/                        # verify_p1_metrics.py & plot_heatmap.py
├── p2_handover/                     # umeyama_align.py, latency_xcorr.py, wp1_safety_gate.py
├── config/                          # cyclonedds_g1.xml, qos_best_effort.yaml, bashrc_aliases.sh
├── data/                            # Archived static_clean, dynamic_disturbed & 10-zone CSVs
├── figures/                         # Hardware photos, RViz2 capture & empirical P1 plots
└── report/
    ├── Final_Report_Ritesh.pdf      # Final compiled 53-page WP1 technical report
    └── chapters/                    # Modular LaTeX sources
```

---

## 4. Offline Reproduction & Phase P2 Handover

Full derivations and acceptance gates are documented in **Chapter 7** of [`report/Final_Report_Ritesh.pdf`](report/Final_Report_Ritesh.pdf).

```bash
pip3 install -r requirements.txt
python3 analysis/verify_p1_metrics.py data/static_clean/wp1_static_clean_20261127_144412.csv
python3 analysis/verify_p1_metrics.py data/dynamic_disturbed/wp1_dynamic_disturbed_20261127_145234.csv
python3 analysis/plot_heatmap.py data/arena_10zone/
```

## Author & Supervision
* **Author:** Ritesh Raj — Robotics Research Trainee (iROB, Sept–Nov 2026)
* **Supervisor:** Prof. Dr. Péter Galambos — Antal Bejczy Center for Intelligent Robotics (iROB), Óbuda University
