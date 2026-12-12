#ifndef _PRIMARY_GESTURY_H_
#define _PRIMARY_GESTURY_H_

    #include "includes.h"

    extern struct sensor_value accel_x_out, accel_y_out, accel_z_out;
    extern struct sensor_value gyro_x_out, gyro_y_out, gyro_z_out;

    extern void Rugbee_Gesture();
    extern void printGestureValues();
    // extern void Debounce_After_Gesture(void);

    extern bool validateGestureStability(float gyroValue, float threshold, unsigned long *startTime, float *lastValue, int minDuration);

#endif /* _PRIMARY_GESTURY_H_ */