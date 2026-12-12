#include "LSM6DS3_Sensor.h"

LOG_MODULE_REGISTER(LSM6DS3_Sensor);
// #include "LSM6DS3.h"
// #include "Wire.h"

// LSM6DS3 myIMU(I2C_MODE, 0x6A);

// Add smoothing variables
float smoothedGyroX = 0.0f;
float smoothedGyroY = 0.0f;
float smoothedGyroZ = 0.0f;
const float GYRO_ALPHA = 0.7f; // Smoothing factor : higher = tracks peaks more closely

// MOVE calibration variables to BEFORE the functions that use them
float gyroXOffset = 0.0f;
float gyroYOffset = 0.0f;
float gyroZOffset = 0.0f;

void calibrateIMU(int samples, int maxTimeMs) {  // fewer samples + shorter timeout to avoid blocking startup
  LOG_INF("[IMU] Calibrating... Keep device still");

  float sumX = 0, sumY = 0, sumZ = 0;
  int collected = 0;
  unsigned long start = k_uptime_get();

  while (collected < samples && (k_uptime_get() - start) < maxTimeMs) {
    // Safely read sensor values; break out if reads hang or take too long
    sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_X, &gyro_x_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);

    /* offsets are in dps like in arduino instead of in rad/s in Zephyr */
    sumX += (float)sensor_value_to_double(&gyro_x_out) * 57.2958f;
    sumY += (float)sensor_value_to_double(&gyro_y_out) * 57.2958f;
    sumZ += (float)sensor_value_to_double(&gyro_z_out) * 57.2958f;
    collected++;
    k_msleep(10);
  }

  if (collected == 0) {
    // Fallback: leave offsets at previous values and warn
    LOG_INF("[IMU] Calibration timed out (no samples). Using previous offsets.");
    return;
  }

  gyroXOffset = sumX / collected;
  gyroYOffset = sumY / collected;
  gyroZOffset = sumZ / collected;

  LOG_INF("[IMU] Calibrated - Offsets: X: %.2f, Y: %.2f, Z: %.2f", (double)gyroXOffset, (double)gyroYOffset, (double)gyroZOffset);

}

// // MOVE the measureIMUNoise function HERE where myIMU is available
// float measureIMUNoise(int samples = 50) {
//   float sumVariance = 0.0f;
//   float lastX = myIMU.readFloatGyroX();
  
//   for (int i = 0; i < samples; i++) {
//     float currentX = myIMU.readFloatGyroX();
//     float diff = abs(currentX - lastX);
//     sumVariance += diff;
//     lastX = currentX;
//     delay(10);
//   }
  
//   return sumVariance / samples;
// }

void updateSmoothedGyro(void)
{
    // Single fetch — all three axes from same sample
    sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);

    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_X, &gyro_x_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);

    float rawX = (float)sensor_value_to_double(&gyro_x_out) * 57.2958f;
    float rawY = (float)sensor_value_to_double(&gyro_y_out) * 57.2958f;
    float rawZ = (float)sensor_value_to_double(&gyro_z_out) * 57.2958f;

    // Debug print BEFORE offset
    printk("[RAW] Gyro X = %s%d.%02d  Y = %s%d.%02d  Z = %s%d.%02d\n",
           rawX < 0 ? "-" : "", (int)fabsf(rawX), (int)(fabsf(rawX)*100)%100,
           rawY < 0 ? "-" : "", (int)fabsf(rawY), (int)(fabsf(rawY)*100)%100,
           rawZ < 0 ? "-" : "", (int)fabsf(rawZ), (int)(fabsf(rawZ)*100)%100);

    rawX -= gyroXOffset;
    rawY -= gyroYOffset;
    rawZ -= gyroZOffset;

    smoothedGyroX = (GYRO_ALPHA * rawX) + ((1.0f - GYRO_ALPHA) * smoothedGyroX);
    smoothedGyroY = (GYRO_ALPHA * rawY) + ((1.0f - GYRO_ALPHA) * smoothedGyroY);
    smoothedGyroZ = (GYRO_ALPHA * rawZ) + ((1.0f - GYRO_ALPHA) * smoothedGyroZ);
}

// These become trivial getters — no fetch, no math
float readSmoothedGyroX(void) { return smoothedGyroX; }
float readSmoothedGyroY(void) { return smoothedGyroY; }
float readSmoothedGyroZ(void) { return smoothedGyroZ; }

// float readSmoothedGyroY(void)
// {
//     /* Fetch a new sample from the sensor */
//     sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
//     sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);

//     float raw = (float)sensor_value_to_double(&gyro_y_out);

//     float absRaw = raw < 0.0f ? -raw : raw;
//     LOG_INF("[RAW] Gyro Y = %s%d.%02d\n",
//        raw < 0.0f ? "-" : "",
//        (int)absRaw,
//        (int)(absRaw * 100.0f) % 100);

//     /* Remove offset */
//     raw -= gyroYOffset;

//     /* Low-pass smoothing */
//     smoothedGyroY = (GYRO_ALPHA * raw) +
//                     ((1.0f - GYRO_ALPHA) * smoothedGyroY);

//     return smoothedGyroY;
// }

// float readSmoothedGyroZ(void)
// {
//     /* Fetch a new sample from the sensor */
//     sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
//     sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);

//     float raw = (float)sensor_value_to_double(&gyro_z_out);

//     float absRaw = raw < 0.0f ? -raw : raw;
//     LOG_INF("[RAW] Gyro Z = %s%d.%02d\n",
//        raw < 0.0f ? "-" : "",
//        (int)absRaw,
//        (int)(absRaw * 100.0f) % 100);

//     /* Remove offset */
//     raw -= gyroZOffset;

//     /* Low-pass smoothing */
//     smoothedGyroZ = (GYRO_ALPHA * raw) +
//                     ((1.0f - GYRO_ALPHA) * smoothedGyroZ);

//     return smoothedGyroZ;
// }



// void LSM6DS3_Setup() {
//   if (myIMU.begin() != 0) {
//     LOG_INF("Device error");
//   } else {
//     LOG_INF("Device OK!");
//     delay(1000); // Let sensor stabilize
//     calibrateIMU(); // Calibrate on startup
    
//     // Initialize smoothed values with calibrated readings
//     smoothedGyroX = myIMU.readFloatGyroX() - gyroXOffset;
//     smoothedGyroY = myIMU.readFloatGyroY() - gyroYOffset;
//     smoothedGyroZ = myIMU.readFloatGyroZ() - gyroZOffset;
//   }
// }
