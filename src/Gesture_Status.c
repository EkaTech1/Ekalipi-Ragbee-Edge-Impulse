#include "Gesture_Status.h"

LOG_MODULE_REGISTER(Gesture_Status);

bool Gesture_User_Flag = true;

// extern BLEHidAdafruit blehid;


// State machine runtime variables
unsigned long stateEntryTime       = 0;    // millis() when current state was entered
bool  tiltNeutralReached           = false; // For tilt states: has gyroX returned below 30% of threshold?
unsigned long tiltNeutralTime      = 0;    // millis() when tilt neutral zone was first reached
bool  pendingModeChange            = false; // True while waiting for BLE mask response
unsigned long modeChangeSentTime   = 0;    // millis() when mode-change BLE command was sent
// Set by processReceivedMessage() when a hex mask arrives while pendingModeChange is true.
// Consumed (cleared) by GESTURE_MODE_CHANGE_PENDING in the state machine.
// This flag is needed because BLE_loop() consumes all bleuart data before updateGestureStateMachine()
// runs, so the state machine can never read bleuart.available() directly and see fresh data.
bool  modeChangeResponseReceived   = false;

// Primary_Top, Primary_Bottom, Primary_Left, Primary_Right, Primary_Tilt_Left, and Primary_Tilt_Right are boolean variables used to keep track of the primary gestures detected in different directions.

bool Primary_Up = false;
bool Primary_Down = false;
bool Primary_Left = false;
bool Primary_Right = false;
bool Primary_Tilt_Left = false;
bool Primary_Tilt_Right = false;

//************************************************Secondary gesture********************************************************

bool Primary_Up_Secondary_Left = false;
bool Primary_Up_Secondary_Right = false;
bool Primary_Down_Secondary_Left = false;
bool Primary_Down_Secondary_Right = false;
bool Primary_Left_Secondary_Up = false;
bool Primary_Left_Secondary_Down = false;
bool Primary_Right_Secondary_Up = false;
bool Primary_Right_Secondary_Down = false;
bool  Primary_Tilt_Left_Secondary_Tilt_Left = false ;
bool  Primary_Tilt_Left_Secondary_Tilt_Right = false ;
bool  Primary_Tilt_Right_Secondary_Tilt_Left = false ;
bool  Primary_Tilt_Right_Secondary_Tilt_Right = false ;

bool  Primary_Up_Secondary_Down = false ;
bool  Primary_Down_Secondary_Up = false ;
bool  Primary_Left_Secondary_Right = false ;
bool  Primary_Right_Secondary_Left = false ;

extern bool complex_gesture_part_matched_this_cycle; // New flag

//************************************************ tertiary gesture*************************************************************

bool Primary_Up_Secondary_Left_tertiary_Up = false; //Added
bool Primary_Up_Secondary_Left_tertiary_Down = false; // Added
bool Primary_Up_Secondary_Right_tertiary_Up = false; // Added
bool Primary_Up_Secondary_Left_Tertiary_Up = false;                                    //   39
bool Primary_Up_Secondary_Left_Tertiary_Down = false;                                  //   21
bool Primary_Down_Secondary_Left_Tertiary_Down = false;                                //   37
bool Primary_Down_Secondary_Left_Tertiary_Up = false;                                  //   23
bool Primary_Up_Secondary_Right_Tertiary_Up = false;                                   //  40
bool Primary_Up_Secondary_Right_Tertiary_Down = false;                                 //  22
bool Primary_Down_Secondary_Right_Tertiary_Down = false;                               //  24
bool Primary_Down_Secondary_Right_Tertiary_Up = false;                                 //  38
bool Primary_Left_Secondary_Up_Tertiary_Left = false;                                   //   43
bool Primary_Left_Secondary_Up_Tertiary_Right = false;                                  //   27
bool Primary_Right_Secondary_Up_Tertiary_Left = false;                                  //   25
bool Primary_Right_Secondary_Up_Tertiary_Right = false;                                 //   41
bool Primary_Left_Secondary_Down_Tertiary_Left = false;                                 //  44
bool Primary_Left_Secondary_Down_Tertiary_Right = false;                                //  28
bool Primary_Right_Secondary_Down_Tertiary_Left = false;                               //  26
bool Primary_Right_Secondary_Down_Tertiary_Right = false;                              //  42

bool Primary_Up_Secondary_Right_tertiary_Down = false;
bool Primary_Down_Secondary_Left_tertiary_Up = false;

bool Primary_Up_Secondary_Down_Tertiary_Up = false;
bool Primary_Down_Secondary_Up_Tertiary_Down = false;
bool Primary_Left_Secondary_Right_Tertiary_Left = false;
bool Primary_Right_Secondary_Left_Tertiary_Right = false;

//******************************************************Quaternary_Gesture***************************************************
bool Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Left = false;
bool Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Right = false;
bool Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Left = false;
bool Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Right = false;

bool Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Left = false;
bool Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Right = false;
bool Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Left = false;
bool Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Right = false;


bool Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Left = false;
bool Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Right = false;
bool Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Left = false;
bool Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Right = false;

bool Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Left = false;
bool Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Right = false;
bool Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Left = false;
bool Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Right = false;

bool Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Up = false;
bool Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Down = false;
bool Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Up = false;
bool Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Down = false;

bool Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Up = false;
bool Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Down = false;
bool Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Up = false;
bool Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Down = false;

bool Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Up = false;
bool Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Down = false;
bool Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Up = false;
bool Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Down = false;

bool Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Up = false;
bool Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Down = false;
bool Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Up = false;
bool Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Down = false;


// //////////////////////////////////////////////////////////////

// //int current_mode = 00;
bool Gesture_mode_mouse_activity = false;
// //**********************************************************************

// String Old_Connection_Name = "";
uint8_t Last_BLE_Disconnect_Reason = 0x00;
char Gesture_Input[2] = {0, 0};
// char Store_Gesture_Input[2] = {0, 0};
// //unsigned long Starting_Message_millis = 0;


// //////////////////////////////////////////////////////////////*******************************************************FUNCTIONS***************************************************************



void Change_To_Gesture_Mode()
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = true;
  LOG_INF("Change_To_Gesture_Mode");
  current_mode = 98;
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
  
}

void Change_To_Phone_Mode()
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = true;
  LOG_INF("Change_To_Phone_Mode");
  current_mode = 97;
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
  // NOTE: Do NOT send HGMCA here.
  // When called from sm_confirm_mode_change(), the state machine sends the
  // correct bleModeCmd ("HGMCA") itself right after this function returns,
  // so sending it here would cause a duplicate request.
  // When called on initial connection or from the GMCA BLE command handler,
  // the mask request is managed by the caller.
  LOG_INF("[DEBUG] Change_To_Phone_Mode() called — current_mode set to 97");
}

void Change_To_Testing_mode()
{
  Gesture_User_Flag = true;
//  Gesture_mode_mouse_activity = true;
  LOG_INF("Change_To_Testing mode");
  current_mode = 92;
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
}

void Change_To_Roman_lowercase_keyboard_Mode()
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = false;
  LOG_INF("[MODE] Roman Lowercase (96)");
  current_mode = 96; 
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
}

void Change_To_Roman_uppercase_Keyboard_mode()
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = false;
  LOG_INF("[MODE] Roman Uppercase (95)");
  current_mode = 95; 
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
}

void Change_To_numeric_lowercase_Keyboard_mode()   
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = false;
  LOG_INF("[MODE] Numeric Lowercase (94)");
  current_mode = 94; 
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
}

void Change_To_numeric_uppercase_Keyboard_mode()
{
  Gesture_User_Flag = true;
  Gesture_mode_mouse_activity = false;
  LOG_INF("[MODE] Numeric Uppercase (93)");
  current_mode = 93; 
  Gesture_Input[0] = 'G';
  Gesture_Input[1] = 'C';
}

void Change_To_Mouse_Mode()
{
  LOG_INF("[MODE] Mouse Mode (99)");
  Gesture_mode_mouse_activity = true;
  current_mode = 99;
  Gesture_Input[0] = 'M';
  Gesture_Input[1] = 'C';
  
//  Mouse_Screen_Orgin_Point();
}

// //BLEHidAdafruit blehid;
// //blehid.begin();

void Mobile_Screen_Back_Movement()
{
  // HID keypress intentionally removed.
  // The app receives G12 over BLE UART and calls ACTION_NAVIGATE_BACK.
  // A simultaneous HID Escape (0x29) was intercepted by the Rugbee app
  // itself (it had HID focus) so it never reached the system back stack.
  // BLE UART G12 alone is the correct and sufficient signal.
  LOG_INF("[GESTURE] G12 back action via BLE UART");
}

void Mobile_Screen_Right_Movement()
{
  // blehid.mouseScroll(-100);
  //blehid.mousePan(100);
  LOG_INF("Need to integrate Zephyr equivalent api");
}

void Mobile_Screen_Left_Movement()
{
  // blehid.mouseScroll(100);
  LOG_INF("Need to integrate Zephyr equivalent api");
}

void Mobile_Screen_Scroll_Up() 
{
  for (int i = 0; i < 10; i++) {
    // blehid.mouseScroll(5); // Positive value scrolls up
    LOG_INF("\nNeed to find zephyr NCS 3.1.0 alternative for this...\n");
    k_msleep(10); // Delay to ensure smooth scrolling
  }
}

void Mobile_Screen_Scroll_Down() 
{ 
  // for (int i = 0; i < 10; i++) {           // Repeat for stronger effect
  //   blehid.mouseScroll(-5);                // Increase scroll value
  //   delay(10);                             // Small delay for smoothness
  // }
    LOG_INF("\nNeed to find zephyr NCS 3.1.0 alternative for this...\n");
}

// ===================== GESTURE FLAG RESET FUNCTIONS =====================
// Call these after gesture completion or timeout to prevent lockups.
void Reset_All_Gesture_Flags() {
  // Primary
  Primary_Up = false;
  Primary_Down = false;
  Primary_Left = false;
  Primary_Right = false;
  Primary_Tilt_Left = false;
  Primary_Tilt_Right = false;
  // Secondary
  Primary_Up_Secondary_Left = false;
  Primary_Up_Secondary_Right = false;
  Primary_Down_Secondary_Left = false;
  Primary_Down_Secondary_Right = false;
  Primary_Left_Secondary_Up = false;
  Primary_Left_Secondary_Down = false;
  Primary_Right_Secondary_Up = false;
  Primary_Right_Secondary_Down = false;
  Primary_Tilt_Left_Secondary_Tilt_Left = false;
  Primary_Tilt_Left_Secondary_Tilt_Right = false;
  Primary_Tilt_Right_Secondary_Tilt_Left = false;
  Primary_Tilt_Right_Secondary_Tilt_Right = false;
  Primary_Up_Secondary_Down = false;
  Primary_Down_Secondary_Up = false;
  Primary_Left_Secondary_Right = false;
  Primary_Right_Secondary_Left = false;
  // Tertiary
  Primary_Up_Secondary_Left_tertiary_Up = false;
  Primary_Up_Secondary_Left_tertiary_Down = false;
  Primary_Up_Secondary_Right_tertiary_Up = false;
  Primary_Up_Secondary_Left_Tertiary_Up = false;
  Primary_Up_Secondary_Left_Tertiary_Down = false;
  Primary_Down_Secondary_Left_Tertiary_Down = false;
  Primary_Down_Secondary_Left_Tertiary_Up = false;
  Primary_Up_Secondary_Right_Tertiary_Up = false;
  Primary_Up_Secondary_Right_Tertiary_Down = false;
  Primary_Down_Secondary_Right_Tertiary_Down = false;
  Primary_Down_Secondary_Right_Tertiary_Up = false;
  Primary_Left_Secondary_Up_Tertiary_Left = false;
  Primary_Left_Secondary_Up_Tertiary_Right = false;
  Primary_Right_Secondary_Up_Tertiary_Left = false;
  Primary_Right_Secondary_Up_Tertiary_Right = false;
  Primary_Left_Secondary_Down_Tertiary_Left = false;
  Primary_Left_Secondary_Down_Tertiary_Right = false;
  Primary_Right_Secondary_Down_Tertiary_Left = false;
  Primary_Right_Secondary_Down_Tertiary_Right = false;
  Primary_Up_Secondary_Right_tertiary_Down = false;
  Primary_Down_Secondary_Left_tertiary_Up = false;
  Primary_Up_Secondary_Down_Tertiary_Up = false;
  Primary_Down_Secondary_Up_Tertiary_Down = false;
  Primary_Left_Secondary_Right_Tertiary_Left = false;
  Primary_Right_Secondary_Left_Tertiary_Right = false;
  // Quaternary
  Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Left = false;
  Primary_Up_Secondary_Left_Tertiary_Up_Quaternary_Right = false;
  Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Left = false;
  Primary_Up_Secondary_Left_Tertiary_Down_Quaternary_Right = false;
  Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Left = false;
  Primary_Up_Secondary_Right_Tertiary_Up_Quaternary_Right = false;
  Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Left = false;
  Primary_Up_Secondary_Right_Tertiary_Down_Quaternary_Right = false;
  Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Left = false;
  Primary_Down_Secondary_Left_Tertiary_Up_Quaternary_Right = false;
  Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Left = false;
  Primary_Down_Secondary_Left_Tertiary_Down_Quaternary_Right = false;
  Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Left = false;
  Primary_Down_Secondary_Right_Tertiary_Up_Quaternary_Right = false;
  Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Left = false;
  Primary_Down_Secondary_Right_Tertiary_Down_Quaternary_Right = false;
  Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Up = false;
  Primary_Left_Secondary_Up_Tertiary_Left_Quaternary_Down = false;
  Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Up = false;
  Primary_Left_Secondary_Up_Tertiary_Right_Quaternary_Down = false;
  Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Up = false;
  Primary_Left_Secondary_Down_Tertiary_Left_Quaternary_Down = false;
  Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Up = false;
  Primary_Left_Secondary_Down_Tertiary_Right_Quaternary_Down = false;
  Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Up = false;
  Primary_Right_Secondary_Up_Tertiary_Left_Quaternary_Down = false;
  Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Up = false;
  Primary_Right_Secondary_Up_Tertiary_Right_Quaternary_Down = false;
  Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Up = false;
  Primary_Right_Secondary_Down_Tertiary_Left_Quaternary_Down = false;
  Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Up = false;
  Primary_Right_Secondary_Down_Tertiary_Right_Quaternary_Down = false;
}

// void Reset_Gesture_Input() {
//   Gesture_Input[0] = 'G';
//   Gesture_Input[1] = 'C';
// }
// // ======================================================================
// // Usage: Call Reset_All_Gesture_Flags() and Reset_Gesture_Input() after gesture completion or timeout in your gesture detection logic.
