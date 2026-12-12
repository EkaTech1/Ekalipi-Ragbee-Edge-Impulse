#ifndef _RAGBEE_BLE_MESSAGE_RECEIVED_H_
#define _RAGBEE_BLE_MESSAGE_RECEIVED_H_
    #include "includes.h"

    extern char Gesture_Val[20];
    extern void Gesture_Message(char* Gesture_Number);
    extern void processReceivedMessage(char *Mobile_Input_char);
    extern void Ble_Received(char *Mobile_Input_char, uint16_t Mobile_Input_char_len);

#endif /* _RAGBEE_BLE_MESSAGE_RECEIVED_H_ */