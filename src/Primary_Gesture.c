#include "Primary_Gesture.h"

LOG_MODULE_REGISTER(Primary_Gesture);

struct sensor_value accel_x_out, accel_y_out, accel_z_out;
struct sensor_value gyro_x_out, gyro_y_out, gyro_z_out;

//Primary Gesture Logic

// UP - (-Y)
// DOWN - (Y)
//RIGHT - (-Z)
//LEFT - (Z)

// Ensure threshold passed to stability is positive.
// FIXED: Accept timer and value by reference so each gesture has its own state.
// Previously shared static variables caused false triggers across all gestures.
// minDuration reduced 100→60ms: faster recognition for quick decisive gestures.
// drift tolerance widened 30%→50%: accommodates age-related tremor variation.
bool validateGestureStability(float gyroValue, float threshold, unsigned long *startTime, float *lastValue, int minDuration)
{
    if (fabsf(gyroValue) >= threshold) {

        if (*startTime == 0) {
            *startTime = k_uptime_get();
            *lastValue = gyroValue;
        }
        else if ((k_uptime_get() - *startTime) >= minDuration) {

            if (fabsf(gyroValue - *lastValue) < (threshold * 0.5f)) {
                return true;
            }
        }

    } else {
        *startTime = 0;
    }

    return false;
}

void printGestureValues() {
    
    sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_X, &gyro_x_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);
    
    float gyroX = sensor_value_to_double(&gyro_x_out);
    float gyroY = sensor_value_to_double(&gyro_y_out);
    float gyroZ = sensor_value_to_double(&gyro_z_out);
    
    LOG_INF("\nEknath Gyroscope X: %.2f\n", (double)gyroX);
    LOG_INF("Eknath Gyroscope Y:  %.2f\n", (double)gyroY);
    LOG_INF("Eknath Gyroscope Z:  %.2f\n", (double)gyroZ);
    return;
}

void Rugbee_Gesture()
{
  // Event-driven model: delegate entirely to the non-blocking state machine.
  // updateGestureStateMachine() reads smoothed gyro values, checks thresholds,
  // drives state transitions, and sends BLE messages â€” all without blocking.
  updateGestureStateMachine();
}

