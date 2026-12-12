#ifndef _POWER_MODE_H_
#define _POWER_MODE_H_

    #include "includes.h"

    extern void Battery_percentage(void);
    extern void Battery_percentage_periodic(void);
    extern float readVBAT(void);
    extern uint8_t mvToPercent(float mvolts);
    extern bool isUsbConnected(void);

#endif /* _POWER_MODE_H_ */