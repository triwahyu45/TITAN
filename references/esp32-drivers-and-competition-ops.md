# ESP32 / Arduino C++ Competition Drivers & Field Ops

Battle-tested ESP32 C++ driver patterns for omni/transporter robots, IMUs, PCA9685 motor buses, Bluepad32 gamepads, and bare-metal RMT WS2812 LEDs.

---

## 1. Bare-Register MPU6050/6500/9250/Clone IMU Driver

- **Clone-Safe `WHO_AM_I` Check**: Accept `0x68`, `0x70`, `0x71`, `0x72`, `0x73` so clone IMU modules initialize reliably without silent failure.
- **Fast Low-Latency Config**:
  - 14-byte I2C burst read starting at `0x3B` (accel + temp + gyro).
  - `DLPF = 0x02` (`~98 Hz` / `8 ms` delay), `SMPLRT_DIV = 0x04` (`~200 Hz`), `±500 dps` (`65.5 LSB/dps`), `±4g` (`8192 LSB/g`).
  - Complementary filter (`alpha = 0.96`) for roll/pitch; gyro Z EMA low-pass (`0.85 * filt + 0.15 * raw`) + `0.25 dps` deadzone + `wrap180()`.
  - Persist calibrated gyro offsets in ESP32 NVS (`Preferences`) so match reboots skip waiting for stationary calibration.

---

## 2. PCA9685 + ZK-5AD (`TA6586`) / TB6612 Motor Driver Gotchas

- **ZK-5AD (`TA6586`) Pin Logic**: Unlike TB6612, ZK-5AD has no separate speed-only PWM pin. Send PWM duty directly to `IN1` (forward) or `IN2` (reverse) while holding `ENA` (`PWM` pin) **HIGH**.
  - **Short-Brake**: `IN1=HIGH, IN2=HIGH, ENA=HIGH` (if `ENA=LOW`, motor coasts instead of braking).
- **Non-Linear Low-RPM Motor Deadband (`20–25%`)**:
  - Cheap geared motors exhibit higher actual RPM than linear feedforward at `<50%` PWM; closed-loop RPM PID with `KI > 0` winds up and stalls inside the deadband.
  - Prefer open-loop joystick PWM or a heading-hold **snap floor (`>= 35%`)** strictly above the motor deadband, paired with slew-rate limiting (`~800 RPM/s`) and encoder fault checks enabled only on pins with reliable pull-ups.

---

## 3. Dual-Boot Competition vs WiFi Web-Config Mode (`Preferences`)

- Store `boot.mode` (`0 = Competition / Bluepad32`, `1 = WiFi WebServer + mDNS Config`) in NVS `Preferences` so WiFi radio never interferes with Bluetooth gamepad latency during matches, while PID gains, servo bounds, and anti-tip pitch/roll limits remain live-tunable over HTTP in the pit.
- **Arena Gamepad Safety**: Whitelist the exact controller MAC (`<CONTROLLER_BT_MAC>`) in `Bluepad32`, add pitch/roll anti-tip lifter throttling, and use delta-angle tracking on right-stick absolute heading to avoid `±180°` wrap jumps.

---

## 4. Zero-Jitter Bare-Metal ESP32 RMT Driver for WS2812

- Use ESP32 hardware `RMT` (`clk_div = 4` → `20 MHz` / `50 ns` ticks: `T0H=350ns/T0L=800ns`, `T1H=700ns/T1L=600ns`, `reset=300us`).
- Call `rmt_wait_tx_done(channel, portMAX_DELAY)` before refilling the buffer, then transmit asynchronously (`rmt_write_items(..., false)`) so LED updates never disable interrupts or starve motor/Bluepad32 loops.

---

## 5. 4-Wheel Omni Field-Oriented Control (FOC) & 20 Hz WebSocket Telemetry

- **Field-Centric Rotation Matrix**: Convert joystick `(globalX, globalY)` into robot-frame `(localX, localY)` using integrated yaw `theta = robotAngle * PI / 180.0`:
  - `localX = globalX * cos(theta) + globalY * sin(theta)`
  - `localY = -globalX * sin(theta) + globalY * cos(theta)`
  - Apply `abs(gyroZ) < 0.5` deadzone + rising-edge button gyro reset (`newPress = buttons & ~oldBtnState`), then mix 4 omni wheels (`v1..v4 = ±localY ± localX ± rx`).
- **Non-Blocking 20 Hz WebSocket Telemetry (`WebSockets_Generic`)**:
  - Note `WebSockets_Generic` requires `const` parameter references in `webSocketEvent(const uint8_t& num, const WStype_t& type, uint8_t* payload, const size_t& length)`.
  - Broadcast compact JSON (`{"ang":..., "v1":..., "v2":..., "v3":..., "v4":...}`) every `50 ms` via `millis()` alongside `BP32.update()` and `webSocket.loop()`.
- **PS4 Bluetooth Disconnect Failsafe**: Always bind `PS4.attachOnDisconnect(onDisConnect)` to immediately zero all motor PWM channels (`ledcSetup(ch, 5000, 8)`) so lost-link robots never run away.

---

## 6. ESP32 Core v3.x WPA2-Enterprise (PEAP / MSCHAPv2 / Eduroam)

1. **Clear Stale NVS First (Prevents EAP Crash)**: Call `WiFi.disconnect(true, true)` + `WiFi.mode(WIFI_STA)` before configuring EAP.
2. **Core v3.x API**: Use `esp_eap_client_set_identity(...)`, `esp_eap_client_set_username(...)`, `esp_eap_client_set_password(...)`, then `esp_wifi_sta_enterprise_enable()` and `WiFi.begin(ssid)`.
3. **Do NOT Call `set_ttls_phase2_method`**: Omitting it lets ESP32 Core v3.x negotiate PEAP/MSCHAPv2 cleanly. Add a 30 s connection timeout -> `ESP.restart()` recovery watchdog.

---

## 7. Dual Identical-Address (`0x3C`) OLEDs via Dual I2C (`800 kHz`) & Dual-Core FreeRTOS

- **Zero-Mux Dual `0x3C` Bus**: Bind OLED #1 to default `Wire` and OLED #2 to `TwoWire I2C_Dua(1)` (`I2C_Dua.begin(SDA_2, SCL_2)`), both clocked at `800000` Hz (works for both `SSD1306` and `SH1106`).
- **Symbol Isolation for Multi-Animation Headers**: Wrap identical PROGMEM bitmap headers in C++ namespaces (`namespace Video1 { #include "VideoFrame.h" }`) to avoid duplicate symbol linker errors.
- **Lockstep Master Clock + TWDT Pitfall**: Pin `TaskOLED1` to Core 0 and `TaskOLED2` to Core 1, both watching a `volatile int globalFrame` incremented in `loop()` via `millis()`. **Hard Rule**: Never comment out `vTaskDelay(1)` inside tight `for(;;)` tasks or ESP32's Task Watchdog Timer (TWDT) will trigger a panic reboot.

---

## 8. Offline-First IoT Metering, NVS Ledger & ADC Battery Sensing

Battle-tested pattern for prepaid/field IoT nodes (ESP32 / XIAO ESP32-C3) that must stay accurate across WiFi outages and power cuts:
- **Hall-Effect Flow / Pulse ISR**: Increment a `volatile unsigned long pulseCount` inside an `IRAM_ATTR` interrupt (`FALLING`/`RISING`), convert pulses via calibrated `PULSES_PER_LITER` inside a fixed `millis()` window (`200 ms`), and reset safely inside a critical section (`noInterrupts()`/`interrupts()`).
- **Crash-Safe NVS Reconciliation (`Preferences`)**: Persist cumulative meter total (`totalVolumeM3`), local quota (`saldoInternal`), and unsynced delta (`pemakaianOffline`) to NVS so power loss never resets billing/telemetry; automatically reconcile `pemakaianOffline` when HTTPS REST API reconnects.
- **Hardware Safety Interlocks**: Gate actuator valves with a physical tamper limit switch + zero-quota cutoff; read battery/supply voltage via `analogReadResolution(12)` + `analogSetAttenuation(ADC_11db)` using a 10-sample average × voltage-divider ratio (`(raw / 4095.0f) * 3.3f * DIVIDER_RATIO`).

---

## 9. ESP32-CAM (AI-Thinker) Brownout-Safe Capture & TLS Photo Upload

- **Disable Brownout False-Resets During TX+Flash Spikes**: Call `WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0)` (with `<soc/soc.h>` & `<soc/rtc_cntl_reg.h>`) at `setup()` start when powering AI-Thinker over marginal 5V rails while WiFi TX + Flash LED (`GPIO 4`) fire simultaneously.
- **AI-Thinker Pinout**: `PWDN=32, XCLK=0, SIOD=26, SIOC=27, Y9..Y2=[35,34,39,36,21,19,18,5], VSYNC=25, HREF=23, PCLK=22`.
- **Zero-PSRAM-Leak Rule**: Every `camera_fb_t* fb = esp_camera_fb_get()` MUST be paired with `esp_camera_fb_return(fb)` on every branch (success or error), and stream JPEG bytes in chunks over `WiFiClientSecure` rather than allocating a second full-frame `String` copy in RAM.
