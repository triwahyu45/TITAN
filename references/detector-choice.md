# Edge Object Detectors (License & NUC Benchmark), Pinned ROS 2 & Firmware CI

## 1. Detector License & Selection Matrix (NUC / Edge)

| Model Family | License | Commercial Closed-Source Safe? | Edge Deployment Notes |
| :--- | :--- | :--- | :--- |
| **RF-DETR** (Nano / Small / Base / Large) | **Apache-2.0** | **Yes** | Transformer detector without NMS overhead; export ONNX/TensorRT/OpenVINO and benchmark actual FPS on target NUC before choosing size |
| **YOLOv8 / YOLO11** (Ultralytics) | **AGPL-3.0** | **No** (requires AGPL compliance or paid enterprise license) | Mature ecosystem, fast INT8/FP16 OpenVINO & TensorRT exports; ideal for open-source/academic robotics competitions |

- **Benchmark Rule**: Never trust vendor FPS charts blindly — measure actual end-to-end latency (`capture + preprocess + infer + postprocess`) over 200 frames on the target NUC/Jetson hardware.

---

## 2. Pinned ROS 2 + Ubuntu Distro Matrix

| ROS 2 Distro | Target OS | Support Window | Recommended Use |
| :--- | :--- | :--- | :--- |
| **ROS 2 Humble Hawksbill** | Ubuntu **22.04 LTS** | LTS (until May 2027) | Legacy competition stacks, Jetson JetPack 5/6, battle-tested Nav2 |
| **ROS 2 Jazzy Jalisco** | Ubuntu **24.04 LTS** | LTS (until May 2029) | New NUC/MiniPC deployments, modern Gazebo Harmonic |

---

## 3. Minimal Firmware CI (`platformio ci` + Wokwi)
```yaml
name: firmware-ci
on: [push, pull_request]
jobs:
  build:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-python@v5
        with: { python-version: "3.11" }
      - run: pip install platformio
      - run: pio run -e esp32dev
      # Optional: run `wokwi-cli --timeout 15000` when WOKWI_CLI_TOKEN secret is configured
```
