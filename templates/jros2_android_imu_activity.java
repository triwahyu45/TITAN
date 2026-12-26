package com.example.ros2app;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.net.wifi.WifiManager;
import android.os.Bundle;
import android.widget.TextView;
import androidx.appcompat.app.AppCompatActivity;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;

/**
 * Starter Activity: native ROS 2 on Android via jros2 (no ROS 2 install needed).
 * Setup (Gradle, desugaring, permissions, ROS_STATIC_PEERS):
 *   see references/ros2-android-jros2.md
 */
public class MainActivity extends AppCompatActivity implements SensorEventListener {
    private ROS2Node ros2Node;
    private ROS2Publisher<std_msgs.String_> helloPublisher;
    private ROS2Publisher<geometry_msgs.PoseStamped> posePublisher;
    private Thread heartbeatThread;

    private SensorManager sensorManager;
    private Sensor rotationSensor;
    private final float[] quaternionWxyz = new float[4];
    private WifiManager.MulticastLock multicastLock;
    private TextView statusView;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        statusView = new TextView(this);
        statusView.setText("Starting jros2 node...");
        setContentView(statusView);

        // Some Android Wi-Fi drivers drop DDS multicast discovery packets without a lock.
        WifiManager wifi = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
        if (wifi != null) {
            multicastLock = wifi.createMulticastLock("jros2_dds");
            multicastLock.setReferenceCounted(false);
            multicastLock.acquire();
        }

        ros2Node = new ROS2Node("android_node");

        // 1. Minimal string publisher (/android/hello @ 1 Hz)
        ROS2Topic<std_msgs.String_> helloTopic = new ROS2Topic<>("/android/hello", std_msgs.String_.class);
        helloPublisher = ros2Node.createPublisher(helloTopic);
        heartbeatThread = new Thread(() -> {
            std_msgs.String_ msg = new std_msgs.String_();
            while (!Thread.currentThread().isInterrupted() && !ros2Node.isClosed()) {
                msg.setData("Hello from Android at " + System.currentTimeMillis());
                helloPublisher.publish(msg);
                try {
                    Thread.sleep(1000L);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        });
        heartbeatThread.start();

        // 2. Minimal subscriber (/chatter) -> hop back to main thread for UI updates
        ROS2Topic<std_msgs.String_> chatterTopic = new ROS2Topic<>("/chatter", std_msgs.String_.class);
        ros2Node.createSubscriptionSampler(chatterTopic, incoming ->
                runOnUiThread(() -> statusView.setText(incoming.getData())));

        // 3. Phone IMU orientation publisher (/phone/pose)
        ROS2Topic<geometry_msgs.PoseStamped> poseTopic = new ROS2Topic<>("/phone/pose", geometry_msgs.PoseStamped.class);
        posePublisher = ros2Node.createPublisher(poseTopic);
        sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        if (sensorManager != null) {
            rotationSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
            if (rotationSensor != null) {
                sensorManager.registerListener(this, rotationSensor, SensorManager.SENSOR_DELAY_GAME);
            }
        }
    }

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (event.sensor.getType() != Sensor.TYPE_ROTATION_VECTOR || ros2Node == null || ros2Node.isClosed()) {
            return;
        }
        // Always convert via Android helper so older 3-value vectors still produce valid [w, x, y, z].
        SensorManager.getQuaternionFromVector(quaternionWxyz, event.values);

        geometry_msgs.PoseStamped pose = new geometry_msgs.PoseStamped();
        pose.getHeader().setFrameId("phone");
        long nowMs = System.currentTimeMillis();
        pose.getHeader().getStamp().setSec((int) (nowMs / 1000L));
        pose.getHeader().getStamp().setNanosec((int) ((nowMs % 1000L) * 1_000_000L));

        pose.getPose().getOrientation().setW(quaternionWxyz[0]);
        pose.getPose().getOrientation().setX(quaternionWxyz[1]);
        pose.getPose().getOrientation().setY(quaternionWxyz[2]);
        pose.getPose().getOrientation().setZ(quaternionWxyz[3]);
        posePublisher.publish(pose);
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
        // Optional: handle sensor accuracy changes
    }

    @Override
    protected void onDestroy() {
        if (heartbeatThread != null) {
            heartbeatThread.interrupt();
        }
        if (sensorManager != null) {
            sensorManager.unregisterListener(this);
        }
        if (ros2Node != null) {
            ros2Node.close();
        }
        if (multicastLock != null && multicastLock.isHeld()) {
            multicastLock.release();
        }
        super.onDestroy();
    }
}
