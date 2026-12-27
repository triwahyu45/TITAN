# Edge CV, Industrial Safety Standards, Policy-Repair Harness & SimReady (Verified Ref)

Compact synthesis of verified Track 5 CV sources plus clean-room patterns from industrial robotics lifecycle suites, simulation policy-repair harnesses, and NVIDIA SimReady Central (`2026-12-27`).

## 1. Camera Geometry, IPM, Classical CV & 6-DoF Fiducials
- **Calibration Contract:** persist `(camera_model, K, D, image_size, focus_mode, T_parent_camera, holdout_rms)`. Never mix **Brown-Conrady pinhole** `(k1,k2,p1,p2,k3)` with **Kannala-Brandt fisheye** `(k1..k4)`. Update `K` after any resize/crop; judge calibration on **tilted/edge holdout views**, not training RMS.
- **IPM Pitch Sensitivity:** `X = h·cot(α)`, **`|dX/dα| = h·csc²(α)`** (e.g., `h=0.3 m, α=10° → X=1.70 m`, **17.4 cm** from the first-order estimate `|dX/dα|·π/180`. Exact changes for −1° and +1° are **+19.3 cm** (cot 9°) and **−15.8 cm** (cot 11°), respectively. Run `ipm_exact_pitch_delta`). Reject near-horizon rays (`|nᵀr|` small) and cache static remap/IPM maps.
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

## 4. Standards and Audit Evidence

### ISO 9283:1998 performance tests
- **AP / RP:** pose accuracy quantifies the offset between command and mean attained pose. Pose repeatability describes the spread of repeated arrivals (the figure commonly quoted in datasheets). For positional RP, take distances `l_i` to the attained-position centroid, then compute `RP_l = mean(l) + 3·S_l` with sample standard deviation (denominator `n−1`). Report angular components separately.
- **vAP:** pose accuracy variation over three orthogonal approach directions. **AD / RD:** distance accuracy and repeatability between programmed poses. **t / OV:** stabilization time and positional overshoot. **dAP / dRP:** drift in accuracy and repeatability during 8 h continuous cycling.
- **AT / RT:** path accuracy and repeatability. **CR / CO:** corner round-off and overshoot. **AV / RV / FV:** path velocity accuracy, repeatability and fluctuation. Also cover pose exchangeability, path accuracy during reorientation, minimum posing time and weaving deviations where relevant.
- Place **P1** at the test plane center and **P2–P5** about 10% of the plane diagonal inward from its corners. Record rated load (100%), 100/50/10% rated speeds as specified per test, ambient **20 ± 2 °C**, and warm-up conditions. Use a cold start for the drift test.
- Table 5 sets **30 cycles** for pose, multi-directional, distance and exchangeability metrics, **10** for path and path velocity, **3** for stabilization, overshoot, corners, minimum posing time and weaving, and **8 h** for drift.
- Use ISO/TR 13309 to plan metrology and document expanded uncertainty (e.g. `k=2` for approximately 95% coverage where appropriate). ISO 9283 §6.4 limits total measurement uncertainty to **25% of the characteristic under test**. For acceptance, budget that limit against the claimed magnitude.
- Sources: [ISO 9283 text](https://previewnorm.com/iso/ISO%209283-1998%20PDF.pdf) · [ISO/TR 13309](https://www.iso.org/standard/21679.html).

### IEC 62443 and collaborative safety
- **3-2 ZCR 3.1–3.3:** partition the system under consideration into zones and conduits based on risk, segregate IACS from business IT, and segregate safety-related assets (e.g. safety PLCs). If safety assets must share a zone, designate the entire zone as safety-related.
- **ZCR 3.4–3.6:** recommend separate zones for temporary devices (e.g. service laptops), wireless devices (e.g. AMRs), and connections via external networks (e.g. remote access through VPN), respectively. Document grouping criteria, boundaries, data flows and any exceptions in the risk assessment and security requirements.
- **3-3:** map target `SL-T` per zone/conduit against system capability `SL-C` and assess implemented protection `SL-A`. **FR1–FR7:** identification and authentication, use control, system integrity, data confidentiality, restricted data flow, timely response to events, resource availability.
- **ISO/TS 15066:2016 → ISO 10218:2025:** see Part 1 §5.10 for collaborative application capabilities and apply Part 2 requirements for collaborative applications and integration. The 2025 series incorporates relevant provisions from the technical specification.
- **Builder audit:** jherrodthomas Python builders for `iso13849-plr`, `iec62061-sil` and `iso15066` were cited in the MoA audit as 558–1132 B scaffolds. The audited upstream snapshot `970f7b4` has 560 B placeholder scripts for PLr and SIL, and a 1134 B workbook generator for ISO/TS 15066. Workbook output is scaffolding for review, with safety conclusions grounded in the standards.
- Sources: [IEC 62443 zoning](https://www.iteh.us/catalog/standards/sist/35787fed-1474-4bf5-b8c7-24d7c21915cd/sist-en-iec-62443-3-2-2020) · [IEC 62443-3-3](https://webstore.iec.ch/en/publication/7033) · [ISO 10218-1:2025 preview](https://webstore.ansi.org/preview-pages/ISO/preview_ISO%2B10218-1-2025.pdf) · [ISO 10218-2:2025 preview](https://webstore.ansi.org/preview-pages/ISO/preview_ISO%2B10218-2-2025.pdf).

## 5. Evaluation Contracts and Competition Tasks

### arpitg1304 robotics-agent-skills
- Before coding, agree on eight `task.yaml` fields: instruction, goal relations and tolerances, independent verifier, outcomes, trial budget, initial conditions and reset, development/held-out trials, and safety termination conditions.
- Keep **success / failure / unknown** and report unknowns explicitly with all trial counts. Freeze acceptance criteria before development. Compare paired seeds, log branches reached and audit coverage of failure paths. `rah run policy.py` iterates on development seeds and `rah verify policy.py` evaluates the frozen policy on held-out seeds.
- Triage the earliest failing step in named frames: **Perception** (wrong pose/transform), **Motion** (valid goal, failed approach or execution), **Contact** (pose reached, grasp/contact failed). Save the timestamped frame transform, observations, command and verifier evidence.
- Report Wilson 95% intervals with counts using `wilson_ci`: **9/10 ≈ 60–98%**, **5/5 ≈ 57–100%**. State the denominator and unknown-outcome treatment. In ROS 2 bringup, use stable udev device names, systemd supervision, and an independent watchdog that drives outputs to a safe state on stale heartbeat.
- Sources: [Task contracts](https://github.com/arpitg1304/robotics-agent-skills/tree/main/skills/task-contracts) · [Trial evaluation](https://github.com/arpitg1304/robotics-agent-skills/tree/main/skills/trial-evaluation) · [RAH](https://github.com/arpitg1304/robotics-agent-skills).

### FIRA Autonomous Cars
- **Race:** follow marked lanes at speed on the closed track. **Urban:** honor signs and AprilTag `36h11` cues, stop before the line at relevant crossings for **≥3 s**, and handle static and dynamic obstacles. Check the event edition for parking and tunnel tasks (headlights ON on entry and OFF on exit where required). Preliminary scores reset to zero for finals in the cited rulebook. [FIRA rules PDF](https://www.firabrasil.com/_files/ugd/fb1f15_821397c4e3514dbb85baf3a3984b00a0.pdf)

### Autonomous-driving model taxonomy
- **Awesome-LLM4AD** indexes planning, perception, QA and generation. Choose evaluation by paradigm: nuScenes and Waymo for logged sensor data, NAVSIM for pseudo-simulation planning, Bench2Drive and CARLA for interactive driving, and AlpaSim for closed-loop evaluation with simulated sensors.
- 2026 audit topics include Flow-GRPO, WAM/VLA (UniPLM, OccWAM, SafeDriveVLA), DriveSurgeon, and datasets CASCADE, IEDD and STRIDE-QA. Use original paper protocols for results comparisons. [Awesome-LLM4AD](https://github.com/Thinklab-SJTU/Awesome-LLM4AD)

## 6. SimReady Foundation Schema and Validation
- **Requirements → Capabilities → Features → Profiles:** atomic rule IDs build capability groups (CAP-prefixed IDs such as `CAP033`). Features use `<name>[.<runtime>].<version>` for behavior contracts. A named/versioned profile selects applicable capabilities and features, including optional entries.
- Author `metersPerUnit` and `upAxis` at stage level, `CollisionAPI` on colliders and `RigidBodyAPI`/`MassAPI` where the profile requires dynamic bodies. Use `UsdSemanticsLabelsAPI` (OpenUSD `UsdSemantics.LabelsAPI`) for semantic label requirements. Required rules depend on the profile and asset role.
- Run `simready-validate` against the target profile, retain its JSON report, and check runtime behavior against the intended engine. Vertiv, LG and ForgeCAD are ecosystem contributors. Query `GET /search` via the [SimReady Central API](https://nvidia-simready-central.hf.space/docs) and use the versioned artifact and its license.
- Sources: [SimReady Foundation](https://github.com/NVIDIA/simready-foundation) · [NVIDIA asset discovery](https://huggingface.co/blog/nvidia/simready-central-assets-robotics-ai-factories).

## 7. Primary Sources
- CV Geometry & Tags: [Zhang 2000 DOI](https://doi.org/10.1109/34.888718) · [MSR-TR-98-71 PDF](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/tr98-71.pdf) · [AprilTag 2011](https://doi.org/10.1109/ICRA.2011.5979561) · [AprilTag 2](https://doi.org/10.1109/IROS.2016.7759617) · [AprilTag 3 PDF](https://april.eecs.umich.edu/media/media/media/pdfs/krogius2019iros.pdf) · [AprilTag GitHub](https://github.com/AprilRobotics/apriltag)
- Edge DL & Tracking: [YOLO11](https://docs.ultralytics.com/models/yolo11) · [YOLOv8](https://docs.ultralytics.com/models/yolov8) · [YOLOv10](https://arxiv.org/abs/2405.14458) · [RT-DETR](https://arxiv.org/abs/2304.08069) · [YOLOX](https://arxiv.org/abs/2107.08430) · [Jacob 2018 INT8](https://arxiv.org/abs/1712.05877) · [ORT Quant](https://onnxruntime.ai/docs/performance/model-optimizations/quantization.html) · [ORT FP16](https://onnxruntime.ai/docs/performance/model-optimizations/float16.html) · [ORT EPs](https://onnxruntime.ai/docs/execution-providers/) · [NNCF](https://github.com/openvinotoolkit/nncf) · [TensorRT](https://docs.nvidia.com/deeplearning/tensorrt/latest/index.html) · [ByteTrack](https://arxiv.org/abs/2110.06864) · [SORT](https://arxiv.org/abs/1602.00763) · [BoT-SORT](https://arxiv.org/abs/2206.14651) · [UruBots FIRA 2024 End-to-End CNN](https://arxiv.org/abs/2406.08745) (5-layer CNN, >5k samples) · [UruBots FIRA 2025 Pro CNN](https://arxiv.org/abs/2506.07348) (>10k samples, steering+throttle, `<30 s` @ `~0.4 m/s` w/ obstacle avoidance)
- Suites & Assets: [jherrodthomas/robotics-skills-suite (MIT)](https://github.com/jherrodthomas/robotics-skills-suite) · [arpitg1304/robotics-agent-skills (Apache-2.0)](https://github.com/arpitg1304/robotics-agent-skills) · [NVIDIA SimReady Central (HF Blog)](https://huggingface.co/blog/nvidia/simready-central-assets-robotics-ai-factories) · [FutureSkills Robotics Competency (ID)](https://asn.futureskills.id/en/our-story/skill-yang-perlu-dikuasai-robotics-engineer) · [FIRA Autonomous Cars Challenge](https://www.firaworldcup.org/categories/challenge/autonomous-cars/) · [Awesome-LLM4AD (LLM/VLM/VLA/World Models)](https://github.com/Thinklab-SJTU/Awesome-LLM4AD)
