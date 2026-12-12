
#ifndef GESTURE_STATE_MACHINE_H
#define GESTURE_STATE_MACHINE_H

  #include "includes.h"
  
    // ===== GESTURE STATE MACHINE =====
    // One enum value per unique reachable gesture path (Primary through Quaternary).
    // Replaces 78 individual boolean gesture flags for the event-driven model.
    enum GestureState {
        GESTURE_IDLE = 0,
        GESTURE_DEBOUNCE,
        // Primary
        GESTURE_P_UP,
        GESTURE_P_DOWN,
        GESTURE_P_LEFT,
        GESTURE_P_RIGHT,
        GESTURE_P_TILT_LEFT,    // Neutral-wait period also handled in this state
        GESTURE_P_TILT_RIGHT,   // Neutral-wait period also handled in this state
        // Secondary
        GESTURE_P_UP_S_LEFT,
        GESTURE_P_UP_S_RIGHT,
        GESTURE_P_UP_S_DOWN,
        GESTURE_P_DOWN_S_LEFT,
        GESTURE_P_DOWN_S_RIGHT,
        GESTURE_P_DOWN_S_UP,
        GESTURE_P_LEFT_S_UP,
        GESTURE_P_LEFT_S_DOWN,
        GESTURE_P_LEFT_S_RIGHT,
        GESTURE_P_RIGHT_S_UP,
        GESTURE_P_RIGHT_S_DOWN,
        GESTURE_P_RIGHT_S_LEFT,
        GESTURE_P_TILT_LEFT_S_TILT_LEFT,
        GESTURE_P_TILT_LEFT_S_TILT_RIGHT,
        GESTURE_P_TILT_RIGHT_S_TILT_RIGHT,
        GESTURE_P_TILT_RIGHT_S_TILT_LEFT,
        // Tertiary
        GESTURE_P_UP_S_LEFT_T_UP,
        GESTURE_P_UP_S_LEFT_T_DOWN,
        GESTURE_P_UP_S_RIGHT_T_UP,
        GESTURE_P_UP_S_RIGHT_T_DOWN,
        GESTURE_P_DOWN_S_LEFT_T_UP,
        GESTURE_P_DOWN_S_LEFT_T_DOWN,
        GESTURE_P_DOWN_S_RIGHT_T_UP,
        GESTURE_P_DOWN_S_RIGHT_T_DOWN,
        GESTURE_P_LEFT_S_UP_T_LEFT,
        GESTURE_P_LEFT_S_UP_T_RIGHT,
        GESTURE_P_LEFT_S_DOWN_T_LEFT,
        GESTURE_P_LEFT_S_DOWN_T_RIGHT,
        GESTURE_P_RIGHT_S_UP_T_LEFT,
        GESTURE_P_RIGHT_S_UP_T_RIGHT,
        GESTURE_P_RIGHT_S_DOWN_T_LEFT,
        GESTURE_P_RIGHT_S_DOWN_T_RIGHT,
        GESTURE_P_UP_S_DOWN_T_UP,
        GESTURE_P_DOWN_S_UP_T_DOWN,
        GESTURE_P_LEFT_S_RIGHT_T_LEFT,
        GESTURE_P_RIGHT_S_LEFT_T_RIGHT,
        // Quaternary (Up/Down family: Q axis = Z)
        GESTURE_P_UP_S_LEFT_T_UP_Q_LEFT,
        GESTURE_P_UP_S_LEFT_T_UP_Q_RIGHT,
        GESTURE_P_UP_S_LEFT_T_DOWN_Q_LEFT,
        GESTURE_P_UP_S_LEFT_T_DOWN_Q_RIGHT,    // G29
        GESTURE_P_UP_S_RIGHT_T_UP_Q_LEFT,
        GESTURE_P_UP_S_RIGHT_T_UP_Q_RIGHT,
        GESTURE_P_UP_S_RIGHT_T_DOWN_Q_LEFT,    // G30
        GESTURE_P_UP_S_RIGHT_T_DOWN_Q_RIGHT,
        GESTURE_P_DOWN_S_LEFT_T_UP_Q_LEFT,
        GESTURE_P_DOWN_S_LEFT_T_UP_Q_RIGHT,    // G31
        GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_LEFT,
        GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_RIGHT,
        GESTURE_P_DOWN_S_RIGHT_T_UP_Q_LEFT,    // G32
        GESTURE_P_DOWN_S_RIGHT_T_UP_Q_RIGHT,
        GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_LEFT,
        GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_RIGHT,
        // Quaternary (Left/Right family: Q axis = Y)
        GESTURE_P_LEFT_S_UP_T_LEFT_Q_UP,       // G46
        GESTURE_P_LEFT_S_UP_T_LEFT_Q_DOWN,
        GESTURE_P_LEFT_S_UP_T_RIGHT_Q_UP,
        GESTURE_P_LEFT_S_UP_T_RIGHT_Q_DOWN,    // G33
        GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_UP,
        GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_DOWN,   // G48
        GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_UP,
        GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_DOWN,
        GESTURE_P_RIGHT_S_UP_T_LEFT_Q_UP,
        GESTURE_P_RIGHT_S_UP_T_LEFT_Q_DOWN,    // G35
        GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_UP,     // G45
        GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_DOWN,
        GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_UP,    // G36
        GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_DOWN,
        GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_UP,
        GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_DOWN,
        // Non-blocking BLE response wait after mode-change gestures (G05, G06, G48)
        GESTURE_MODE_CHANGE_PENDING
    };

    #define MOTION_DETECT_THRESHOLD 35.0f

    extern uint16_t GESTURE_CONFIRM_WINDOW_MS; // Window after primary trigger to wait for secondary gesture
    extern uint16_t GESTURE_COMBO_WINDOW_MS; // Per-step window for secondary/tertiary/quaternary states
    extern uint16_t GESTURE_TILT_WINDOW_MS; // Confirmation window for Tilt gestures (hold + return-to-neutral)
    extern uint16_t GESTURE_DEBOUNCE_MS; // Post-gesture lockout; absorbs wrist rebound after compound chains


  // State machine is included after this file; forward-declare so Rugbee_Gesture() can call it.
  extern void updateGestureStateMachine();

  extern enum GestureState gestureState;



#endif // GESTURE_STATE_MACHINE_H