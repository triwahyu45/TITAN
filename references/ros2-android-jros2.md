# ROS 2 on Android Without Installing ROS 2 (`jros2`)

Run native ROS 2 nodes directly on an Android phone/tablet using **`ihmcrobotics/jros2`** (Apache-2.0) — turn any spare phone into a low-cost robot HMI, IMU, GPS, audio, or camera node with no local ROS 2 installation.

---

## 1. Gradle & Manifest Setup

**`settings.gradle.kts`** — add IHMC Maven repo:
```kotlin
dependencyResolutionManagement {
    repositories {
        google()
        mavenCentral()
        maven { url = uri("https://robotlabfiles.ihmc.us/repository/") }
    }
}
```

**`app/build.gradle.kts`** — Java 17, core library desugaring, minSdk 26 (`arm64-v8a` / `x86_64`), packaging excludes (verify latest version on Maven/GitHub releases):
```kotlin
android {
    compileSdk = 35
    defaultConfig { minSdk = 26 }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
        isCoreLibraryDesugaringEnabled = true
    }
    packaging {
        resources {
            excludes += "/META-INF/LICENSE.md"
            excludes += "/META-INF/NOTICE.md"
        }
    }
}

dependencies {
    coreLibraryDesugaring("com.android.tools:desugar_jdk_libs:2.1.4")
    implementation("us.ihmc:jros2-android:1.2.1") // check latest release
}
```

*(For custom `.msg` / `.srv` / `.action` types, add the companion Gradle plugin `us.ihmc.jros2.generator`.)*

**`AndroidManifest.xml`** permissions:
```xml
<uses-permission android:name="android.permission.INTERNET" />
<uses-permission android:name="android.permission.ACCESS_NETWORK_STATE" />
<uses-permission android:name="android.permission.CHANGE_WIFI_MULTICAST_STATE" />
```

---

## 2. Minimal Publisher / Subscriber & Phone IMU Node

- **Publisher pattern:** create `new ROS2Node("android_node")` in `onCreate()`, declare `new ROS2Topic<>("/android/hello", std_msgs.String_.class)`, call `node.createPublisher(topic)`, and publish from a background thread (stop when `node.isClosed()`).
- **Subscriber pattern:** `node.createSubscriptionSampler(topic, msg -> runOnUiThread(() -> textView.setText(msg.getData())))` — ROS callbacks run off the UI thread.
- **Phone IMU (`TYPE_ROTATION_VECTOR` → `geometry_msgs.PoseStamped`):**
  - Register `SensorManager.SENSOR_DELAY_GAME` in `onCreate()` and unregister in `onDestroy()`.
  - Watch the optional 4th element on older devices: `SensorManager.getQuaternionFromVector(q, event.values)` avoids missing `w` when `event.values.length == 3` (`q` is `[w, x, y, z]`).
  - Always set `header.frameId` and `header.stamp` (`sec` / `nanosec`).
  - Note: publishing `TYPE_ROTATION_VECTOR` fills orientation; if you need linear accel/angular velocity, publish `sensor_msgs.Imu`.

---

## 3. Verified Android Gotchas & Quick Test

1. **Lifecycle leak:** always call `node.close()` (and `sensorManager.unregisterListener(this)`) inside `onDestroy()` — stale nodes keep DDS sockets alive.
2. **Wi-Fi multicast drop (most common failure):** many Android Wi-Fi drivers drop multicast discovery packets. Acquire a `WifiManager.MulticastLock` if needed, put phone and ROS 2 host on the **same subnet** (or **USB tethering** for wired reliability), or configure explicit static peers (`ROS_STATIC_PEERS`).
3. **UI thread rule:** always wrap UI updates from subscription callbacks inside `runOnUiThread(...)`.
4. **Verify from the ROS 2 host:**
   ```bash
   ros2 topic list
   ros2 topic echo /android/hello
   ```

**Source:** [Open Robotics Discourse #54606](https://discourse.openrobotics.org/t/getting-ros-2-running-on-android-it-s-easier-than-you-think/54606) · [`ihmcrobotics/jros2` (Apache-2.0)](https://github.com/ihmcrobotics/jros2)
