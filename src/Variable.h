#ifndef _VARIABLE_H_
#define _VARIABLE_H_

    #include "includes.h"

    extern int current_mode;
    extern int Delay_For_Gesture_Audio_Toast;

    extern char phone_mode_gesture_mask[256];
    extern char gesture_mode_gesture_mask[256];
    extern char mouse_mode_gesture_mask[256];
    extern char roman_lowercase_mask[256];
    extern char roman_uppercase_mask[256];
    extern char numeric_lowercase_mask[256];
    extern char numeric_uppercase_mask[256];
    extern char testing_mode_gesture_mask[256];

    extern float X_threshold;  // Adjust threshold for sensitivity
    extern float Y_threshold;  // Adjust threshold for sensitivity
    extern float Z_threshold;  // Adjust threshold for sensitivity
    extern bool send3DLiveData; // Control whether to send LIVE data during recording (default: OFF to prevent flooding)
    extern bool use3DGestures; // Set true for 3D, false for straight-line, or toggle via BLE/app
    extern int Delay_For_Identify_The_Gesture;
    extern float batteryPercentage;

    extern bool isGestureEnabled(int gestureIndex);
    extern void end3DGestureRecording();
    extern void record3DImuSample(float ax, float ay, float az, float gx, float gy, float gz);
    extern void start3DGestureRecording();
    extern void adjustThresholds(float noiseLevel);

#endif /* _VARIABLE_H_ */