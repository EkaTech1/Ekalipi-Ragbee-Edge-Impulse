#include "new_gesture_algo_main.h"

LOG_MODULE_REGISTER(new_gesture_algo_main);

volatile bool new_wakeGestureDetected = false;

void new_main_loop()
{
    // ===================== SLEEP =====================
    if (shouldEnterSleep()) {
        LOG_INF("Entering sleep mode...");

        new_wakeGestureDetected = false;

        while (true) {
            k_msleep(10);

            updateSmoothedGyro();

            // ONLY check simple wake gesture (no full state machine)
            float gyroY = readSmoothedGyroY();

            if (gyroY <= -Y_threshold) {
                new_wakeGestureDetected = true;
            }

            if (new_wakeGestureDetected) {
                updateActivity();
                LOG_WRN("Wake gesture detected!");
                break;
            }
        }

        return;
    }

    // ===================== NORMAL FLOW =====================
    Starting_Message();

    static unsigned long last3DSampleTime = 0;
    static unsigned long recording_start_time = 0;

    const unsigned long sampleInterval = 20;

    if (Device_Connect_Status == true && !Starting_Message_Flag)
    {
        if (use3DGestures)
        {
            // ===================== 3D MODE =====================
            unsigned long now = k_uptime_get();

            if (recording_start_time == 0) {
                recording_start_time = now;
            }

            if (now - last3DSampleTime >= sampleInterval)
            {
                // IMU read
                sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_ACCEL_XYZ);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_X, &accel_x_out);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_Y, &accel_y_out);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_Z, &accel_z_out);

                sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_X, &gyro_x_out);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);
                sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);

                float ax = sensor_value_to_double(&accel_x_out);
                float ay = sensor_value_to_double(&accel_y_out);
                float az = sensor_value_to_double(&accel_z_out);
                float gx = sensor_value_to_double(&gyro_x_out);
                float gy = sensor_value_to_double(&gyro_y_out);
                float gz = sensor_value_to_double(&gyro_z_out);

                record3DImuSample(ax, ay, az, gx, gy, gz);

                last3DSampleTime = now;
            }

            k_msleep(2);
        }
        else
        {
            // ===================== GESTURE MODE =====================
            if (Gesture_Input[0] == 'G' && Gesture_Input[1] == 'C')
            {
                processGestures();   // ✅ ONLY THIS NOW
            }
            else if (Gesture_Input[0] == 'M' && Gesture_Input[1] == 'C')
            {
                updateActivity();
                Rugbee_Mouse();
            }
        }
    }
}