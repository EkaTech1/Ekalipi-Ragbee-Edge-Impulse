#ifndef _NEW_PRIMARY_GESTURE_H_
#define _NEW_PRIMARY_GESTURE_H_

    #include "includes.h"

    typedef enum {
        NEW_GESTURE_IDLE,
        NEW_GESTURE_UP_1,
        NEW_GESTURE_UP_DOWN,
        NEW_GESTURE_RIGHT_START,   // replaces NEW_GESTURE_RIGHT_1
        NEW_GESTURE_RIGHT_LEFT,
        NEW_GESTURE_TILT_1,
        NEW_GESTURE_LEFT_1,
        NEW_GESTURE_LEFT_DOWN,
        NEW_GESTURE_LEFT_DOWN_LEFT,
        NEW_GESTURE_R_D_2,
        NEW_GESTURE_R_D_3,
    } new_GestureState;

    extern new_GestureState new_gestureState;

    extern void processGestures(void);

#endif /* _NEW_PRIMARY_GESTURE_H_ */ 