#ifndef _LSM6DS3_SENSOR_H_
#define _LSM6DS3_SENSOR_H_
    #include "includes.h"

    #define CALIBRATION_SAMPLES_NUM 30 // Number of samples to be considered for IMU calibration
    #define MAX_TIME_MS 800

    extern float smoothedGyroX;
    extern float smoothedGyroY;
    extern float smoothedGyroZ;

    extern void calibrateIMU(int samples, int maxTimeMs);
    extern void updateSmoothedGyro(void);
    extern float readSmoothedGyroX();
    extern float readSmoothedGyroY();
    extern float readSmoothedGyroZ();

#endif /* _LSM6DS3_SENSOR_H_ */