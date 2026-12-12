#ifndef _GESTURE_STATUS_H_
#define _GESTURE_STATUS_H_

    #include "includes.h"

    #define MOVE_STEP 100

    extern char Gesture_Input[2];

    extern bool Gesture_User_Flag;

    extern uint8_t Last_BLE_Disconnect_Reason;


    extern bool Primary_Up;
    extern bool Primary_Down;
    extern bool Primary_Left;
    extern bool Primary_Right;
    extern bool Primary_Tilt_Left;
    extern bool Primary_Tilt_Right;

    //************************************************Secondary gesture********************************************************

    extern bool Primary_Up_Secondary_Left;
    extern bool Primary_Up_Secondary_Right;
    extern bool Primary_Down_Secondary_Left;
    extern bool Primary_Down_Secondary_Right;
    extern bool Primary_Left_Secondary_Up;
    extern bool Primary_Left_Secondary_Down;
    extern bool Primary_Right_Secondary_Up;
    extern bool Primary_Right_Secondary_Down;
    extern bool  Primary_Tilt_Left_Secondary_Tilt_Left;
    extern bool  Primary_Tilt_Left_Secondary_Tilt_Right;
    extern bool  Primary_Tilt_Right_Secondary_Tilt_Left;
    extern bool  Primary_Tilt_Right_Secondary_Tilt_Right;

    extern bool  Primary_Up_Secondary_Down;
    extern bool  Primary_Down_Secondary_Up;
    extern bool  Primary_Left_Secondary_Right;
    extern bool  Primary_Right_Secondary_Left;

    extern bool complex_gesture_part_matched_this_cycle; // New flag

    //************************************************ tertiary gesture*************************************************************

    extern bool Primary_Up_Secondary_Left_tertiary_Up; //Added
    extern bool Primary_Up_Secondary_Left_tertiary_Down; // Added
    extern bool Primary_Up_Secondary_Right_tertiary_Up; // Added
    extern bool Primary_Up_Secondary_Left_Tertiary_Up;                                    //   39
    extern bool Primary_Up_Secondary_Left_Tertiary_Down;                                  //   21
    extern bool Primary_Down_Secondary_Left_Tertiary_Down;                                //   37
    extern bool Primary_Down_Secondary_Left_Tertiary_Up;                                  //   23
    extern bool Primary_Up_Secondary_Right_Tertiary_Up;                                   //  40
    extern bool Primary_Up_Secondary_Right_Tertiary_Down;                                 //  22
    extern bool Primary_Down_Secondary_Right_Tertiary_Down;                               //  24
    extern bool Primary_Down_Secondary_Right_Tertiary_Up;                                 //  38
    extern bool Primary_Left_Secondary_Up_Tertiary_Left;                                   //   43
    extern bool Primary_Left_Secondary_Up_Tertiary_Right;                                  //   27
    extern bool Primary_Right_Secondary_Up_Tertiary_Left;                                  //   25
    extern bool Primary_Right_Secondary_Up_Tertiary_Right;                                 //   41
    extern bool Primary_Left_Secondary_Down_Tertiary_Left;                                 //  44
    extern bool Primary_Left_Secondary_Down_Tertiary_Right;                                //  28
    extern bool Primary_Right_Secondary_Down_Tertiary_Left;                               //  26
    extern bool Primary_Right_Secondary_Down_Tertiary_Right;                              //  42

    extern bool Primary_Up_Secondary_Right_tertiary_Down;
    extern bool Primary_Down_Secondary_Left_tertiary_Up;

    extern bool Primary_Up_Secondary_Down_Tertiary_Up;
    extern bool Primary_Down_Secondary_Up_Tertiary_Down;
    extern bool Primary_Left_Secondary_Right_Tertiary_Left;
    extern bool Primary_Right_Secondary_Left_Tertiary_Right;

    //******************************************************Quaternary_Gesture***************************************************
    extern bool Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Left;
    extern bool Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Right;
    extern bool Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Left;
    extern bool Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Right;

    extern bool Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Left;
    extern bool Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Right;
    extern bool Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Left;
    extern bool Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Right;


    extern bool Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Left;
    extern bool Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Right;
    extern bool Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Left;
    extern bool Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Right;

    extern bool Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Left;
    extern bool Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Right;
    extern bool Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Left;
    extern bool Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Right;

    extern bool Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Up;
    extern bool Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Down;
    extern bool Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Up;
    extern bool Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Down;

    extern bool Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Up;
    extern bool Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Down;
    extern bool Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Up;
    extern bool Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Down;

    extern bool Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Up;
    extern bool Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Down;
    extern bool Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Up;
    extern bool Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Down;

    extern bool Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Up;
    extern bool Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Down;
    extern bool Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Up;
    extern bool Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Down;

    extern void Reset_All_Gesture_Flags();
    extern void Mobile_Screen_Scroll_Up();
    extern void Change_To_Gesture_Mode();
    extern void Change_To_Mouse_Mode();
    extern void Change_To_Phone_Mode();
    extern void Change_To_Roman_uppercase_Keyboard_mode();
    extern void Change_To_Roman_lowercase_keyboard_Mode();
    extern void Change_To_numeric_lowercase_Keyboard_mode();
    extern void Change_To_numeric_uppercase_Keyboard_mode();
    extern void Change_To_Testing_mode();

    extern void Mobile_Screen_Right_Movement();
    extern void Mobile_Screen_Left_Movement();
    extern void Mobile_Screen_Scroll_Down();
    extern void Mobile_Screen_Back_Movement();

    
    // State machine runtime variables
    extern unsigned long stateEntryTime;    // millis() when current state was entered
    extern bool  tiltNeutralReached; // For tilt states: has gyroX returned below 30% of threshold?
    extern unsigned long tiltNeutralTime;    // millis() when tilt neutral zone was first reached
    extern bool  pendingModeChange; // True while waiting for BLE mask response
    extern unsigned long modeChangeSentTime;    // millis() when mode-change BLE command was sent
    extern bool  modeChangeResponseReceived;

#endif /* _GESTURE_STATUS_H_ */