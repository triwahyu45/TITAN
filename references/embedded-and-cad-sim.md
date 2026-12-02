# Embedded, Kinematics & CAD-to-Simulation

## 1. ESP32 / STM32 PlatformIO & Serial Verification
- **Build & Flash**: `pio run -t upload` with explicit `upload_port` and `monitor_speed = 115200`.
- **Serial Verification**: Capture boot banner and sensor/actuator telemetry over serial immediately after flash; never assume flash succeeded without reading serial output.
- **OLED Displays (128×64 SSD1306/SH1106)**: Convert frames to 1-bit packed byte arrays (`XBM` / horizontal byte-aligned) and cap I2C clock at `400kHz–800kHz` for smooth frame rates.

## 2. Kinematics & CAD-to-Simulation (`FreeCAD` + `MuJoCo`)
- **Omni / Swerve Kinematics**: Verify wheel angle sign conventions (`atan2(vy, vx)`), chassis-to-wheel velocity matrix symmetry, and motor saturation clamping (`max_rpm`) in unit tests before hardware deployment.
- **CAD-to-Sim Loop**: Author parametric parts in FreeCAD (`FORGE`) → export clean watertight STEP/STL meshes → normalize inertia/collision geometry in MuJoCo (`MJCF`) and verify joint limits visually.

## 3. Wokwi CLI & `wokwi-cli mcp` Headless Firmware Simulation
Simulate ESP32, STM32, Arduino, and RP2040 firmware without physical hardware (requires `$WOKWI_CLI_TOKEN` from Wokwi CI Dashboard — never hardcode tokens):
- **CLI-First (0 idle MCP token overhead)**: Run automated headless firmware simulation, serial console assertions, memory-leak checks, and display UI tests directly via `wokwi-cli` (works with `wokwi.toml` + `diagram.json` after `pio run`).
- **On-Demand Interactive MCP (`wokwi-cli mcp`)**: Enable only during live interactive virtual-hardware debugging (buttons, sensors, serial monitoring, display inspection):
  ```json
  {
    "mcpServers": {
      "wokwi": {
        "command": "wokwi-cli",
        "args": ["mcp"],
        "env": { "WOKWI_CLI_TOKEN": "$WOKWI_CLI_TOKEN" }
      }
    }
  }
  ```
- **Verification Gate**: Compile with `pio run`, execute the Wokwi simulation scenario, inspect serial logs/assertions (and display captures if OLED/LCD is wired), and confirm zero watchdog resets or heap leaks before flashing real boards.

## 4. Browser-Based Virtual MCU + Three.js 3D Digital Twin
For rapid kinematics, flex-sensor, or SCARA/arm prototyping before physical hardware is assembled (bridges **`TITAN`** ↔ **`PRISM`**):
- Pair a lightweight **Virtual MCU UI** (virtual ADC sliders / sensor inputs + live serial telemetry panel) with a **Three.js GLTF/procedural kinematic viewer** (`OrbitControls` + articulated `THREE.Group` joint hierarchy) inside a single local HTML app.
- Drive joint angles from the exact same forward/inverse kinematics math and ADC-to-angle calibration curves used in the target ESP32/STM32 firmware, then verify workspace bounds and joint limits visually before flashing.
