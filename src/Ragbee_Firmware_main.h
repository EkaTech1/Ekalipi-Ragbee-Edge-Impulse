#ifndef _RAGBEE_FIRMWARE_MAIN_H_
#define _RAGBEE_FIRMWARE_MAIN_H_

    #include "includes.h"
    extern bool isSleeping;
    extern unsigned long stateEntryTime;

    extern unsigned long Gesture_Time_millis;
    extern void main_loop();
    extern void Measure_Angle();

#endif /* _RAGBEE_FIRMWARE_MAIN_H_ */