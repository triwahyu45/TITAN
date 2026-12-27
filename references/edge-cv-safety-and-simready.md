# Edge CV, Industrial Safety Standards, Policy-Repair Harness & SimReady (Verified Ref)

Compact synthesis of verified Track 5 CV sources plus clean-room patterns from industrial robotics lifecycle suites, simulation policy-repair harnesses, and NVIDIA SimReady Central (`2026-12-27`).

## 1. Camera Geometry, IPM, Classical CV & 6-DoF Fiducials
- **Calibration Contract:** persist `(camera_model, K, D, image_size, focus_mode, T_parent_camera, holdout_rms)`. Never mix **Brown-Conrady pinhole** `(k1,k2,p1,p2,k3)` with **Kannala-Brandt fisheye** `(k1..k4)`. Update `K` after any resize/crop; judge calibration on **tilted/edge holdout views**, not training RMS.
- **IPM Pitch Sensitivity:** `X = h·cot(α)`, **`|dX/dα| = h·csc²(α)`** (e.g., `h=0.3 m, α=10° → X=1.70 m`, **1° pitch error = 17.4 cm error**!). Reject near-horizon rays (`|nᵀr|` small) and cache static remap/IPM maps.
- **Color & Thresholds:** HSV wrap distance `d_H = min(|H-H0|, 180-|H-H0|)` (uint8 `H∈[0,179]`; dual `inRange` for red); use **CIELAB `(a*,b*)`** when lighting shifts. Adaptive `T = μ_N - C` + morph opening/closing.
- **AprilTag / ArUco + `SOLVEPNP_IPPE_SQUARE`:** canonical corner order from tag orientation, physical `tagSize` matching library corner definition (not paper/quiet zone). Use `solvePnPGeneric` to inspect **both** planar candidates; emit `ambiguous`/`invalid`/`stale` when far/nearly affine.

## 2. Edge Deep Learning, Quantization, ByteTrack & Threading
- **Models:** **YOLO11n / YOLOv8n** (general multi-task) · **YOLOX-Nano** (`~0.91M` params, ultra-edge) · **YOLOv10n** or **RT-DETR** (NMS-free, deterministic latency in crowded scenes).
- **Affine INT8 Formula (Jacob 2018):** `r = S(q - Z)`, `q = clamp(round(r/S) + Z, q_min, q_max)`.
- **Edge Precision Ladder:** benchmark **FP16** first (0 calibration, `~0.5×` RAM) → **INT8 PTQ** (`~300` real-domain frames via NNCF / TRT `IInt8EntropyCalibrator2` / ORT QDQ) → **QAT** if mAP drops past tolerance. Never double-quantize models fed to TensorRT EP. Measure **`p50/p95/p99` latency** on target device (not avg FPS).
- **Tracking:** **ByteTrack** 2-stage (Stage 1 high-score + Stage 2 low-score boxes via Kalman + Hungarian) recovers blur/occlusion; keep low-score detections flowing into Stage 2! Upgrade to **BoT-SORT** only when fast camera motion causes persistent ID switches.
- **Zero-Stale Multithreaded Pipeline:** `Capture (t_cap stamp) → Drop-Oldest Ring Buffer (depth 1–2, NEVER unbounded FIFO) → Inference (async enqueueV3 / CUDA stream) → Control (tf2 6-arg time-travel t_cap → t_ctrl)`.

## 3. Clean-Room Patterns from Production Robotics Suites
### A. Builder → Confirmation Reviewer Pair + Standards Gate *(concept inspired by industrial lifecycle suites)*
For any robot delivery, cell deployment, or safety-critical software, separate **authoring** from **independent review**:
- **Risk & Safety Chain:** `Hazard/Risk Assessment (ISO 12100)` → `PLr / SIL target (ISO 13849-1 / IEC 62061)` → `Cell/Cobot/AMR Compliance (ISO 10218-2:2025, ANSI R15.06, ISO/TS 15066 PFL/SSM, ISO 3691-4)` → `Interlock/E-Stop & LOTO (OSHA 1910.147)` → `Cybersecurity (IEC 62443)`.
- **Verification Chain:** `ISO 9283` repeatability/accuracy test → `FAT` (factory) / `SAT` (site) acceptance → `ROS 2 Behavior Tree / Nav2 / DDS` contract check → traceability linking upstream risk IDs to downstream tests.

### B. Step-Structured Policy Repair Harness *(concept inspired by simulation agent harnesses)*
When writing autonomous manipulation or mobile-robot code policies:
1. Define explicit **`TaskContract`** (preconditions, invariants, success predicate, timeout, safe abort).
2. Break the policy into named **step-structured checkpoints** (e.g., `Approach`, `Grasp`, `Holding`, `Transfer`, `Place`, `Release`).
3. Log structured pass/fail **step assertions** on every trial (e.g., `Holding` detects a `4 mm` gripper gap immediately instead of failing silently at `Place`).
4. Run **multi-seed / perturbed trials** (`layouts × seeds`), trace the earliest failing step back to Python/C++ code, apply the **smallest surgical fix**, and re-verify ALL previous passing layouts (anti-regression).

### C. NVIDIA SimReady Central (OpenUSD Assets)
- **Free, ungated 2,000+ OpenUSD assets** for robotics & AI factory digital twins (arms, grippers, racks, warehouse equipment, cooling) with pre-authored **collision geometry, mass, friction, and capability metadata** — reuse in Isaac Sim / OpenUSD workflows instead of modeling props/enclosures from scratch (cross-check with `FORGE` for CAD-to-sim / `KURA` for lightweight web 3D props).
- Additional verified asset hubs: [NVIDIA Isaac Sim 6.3.0 USD Assets Overview](https://docs.isaacsim.omniverse.nvidia.com/6.3.0/assets/usd_assets_overview.html) (standard robots/props/environments) and [Sloyd Free 3D Robot Models](https://www.sloyd.ai/free-3d-models/tag/robot) (lightweight visual robot meshes for preview/web — verify license & add real collision/inertia before physics sim!).

## 4. Verified Primary Sources
- CV Geometry & Tags: [Zhang 2000 DOI](https://doi.org/10.1109/34.888718) · [MSR-TR-98-71 PDF](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/tr98-71.pdf) · [AprilTag 2011](https://doi.org/10.1109/ICRA.2011.5979561) · [AprilTag 2](https://doi.org/10.1109/IROS.2016.7759617) · [AprilTag 3 PDF](https://april.eecs.umich.edu/media/media/media/pdfs/krogius2019iros.pdf) · [AprilTag GitHub](https://github.com/AprilRobotics/apriltag)
- Edge DL & Tracking: [YOLO11](https://docs.ultralytics.com/models/yolo11) · [YOLOv8](https://docs.ultralytics.com/models/yolov8) · [YOLOv10](https://arxiv.org/abs/2405.14458) · [RT-DETR](https://arxiv.org/abs/2304.08069) · [YOLOX](https://arxiv.org/abs/2107.08430) · [Jacob 2018 INT8](https://arxiv.org/abs/1712.05877) · [ORT Quant](https://onnxruntime.ai/docs/performance/model-optimizations/quantization.html) · [ORT FP16](https://onnxruntime.ai/docs/performance/model-optimizations/float16.html) · [ORT EPs](https://onnxruntime.ai/docs/execution-providers/) · [NNCF](https://github.com/openvinotoolkit/nncf) · [TensorRT](https://docs.nvidia.com/deeplearning/tensorrt/latest/index.html) · [ByteTrack](https://arxiv.org/abs/2110.06864) · [SORT](https://arxiv.org/abs/1602.00763) · [BoT-SORT](https://arxiv.org/abs/2206.14651) · [UruBots FIRA 2024 End-to-End CNN](https://arxiv.org/abs/2406.08745) (5-layer CNN, >5k samples) · [UruBots FIRA 2025 Pro CNN](https://arxiv.org/abs/2506.07348) (>10k samples, steering+throttle, `<30 s` @ `~0.4 m/s` w/ obstacle avoidance)
- Suites & Assets: [jherrodthomas/robotics-skills-suite (MIT)](https://github.com/jherrodthomas/robotics-skills-suite) · [arpitg1304/robotics-agent-skills (Apache-2.0)](https://github.com/arpitg1304/robotics-agent-skills) · [NVIDIA SimReady Central (HF Blog)](https://huggingface.co/blog/nvidia/simready-central-assets-robotics-ai-factories) · [FutureSkills Robotics Competency (ID)](https://asn.futureskills.id/en/our-story/skill-yang-perlu-dikuasai-robotics-engineer) · [FIRA Autonomous Cars Challenge](https://www.firaworldcup.org/categories/challenge/autonomous-cars/) · [Awesome-LLM4AD (LLM/VLM/VLA/World Models)](https://github.com/Thinklab-SJTU/Awesome-LLM4AD)
