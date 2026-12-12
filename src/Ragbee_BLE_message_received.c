#include "Ragbee_BLE_message_received.h"

LOG_MODULE_REGISTER(Ragbee_BLE_Message_Received);

// #ifndef RAGBEE_BLE_MESSAGE_RECEIVED_H
// #define RAGBEE_BLE_MESSAGE_RECEIVED_H

// #include "Ragbee_BLE.h"
// #include "Ragbee_info.h"

// extern bool Starting_Message_Flag;
// extern BLEUart bleuart;

char Gesture_Val[20] = {};
void Gesture_Message(char* Gesture_Number)
{
  Gesture_Val[0] = Gesture_Number[0];
  Gesture_Val[1] = Gesture_Number[1];
  Gesture_Val[2] = Gesture_Number[2];
  LOG_WRN("Sending Gesture Value %s\n", Gesture_Val);
}

float Y_threshold1 = 0.0;
int Delay_For_Identify_The_Gesture1 = 0;
float Y_threshold2 = 0.0;
int Delay_For_Identify_The_Gesture2 = 0;


// // Forward declaration for 3D gesture mode toggle and IMU send (implemented in Variable.h or main firmware)
// extern bool use3DGestures;
// extern bool send3DLiveData;
// extern void send3DIMUBufferOverBLE();

void processReceivedMessage(char *Mobile_Input_char)
{
    // // Robustness: split concatenated commands
    // const char *prefixes[] = {
    //     "APP_DISCONNECT","AGE_GROUP:","READY_FOR_GESTURE","START_GESTURE_TABLE",
    //     "END_GESTURE_TABLE","GID:","MASK:","RN","PN","DG",
    //     "SET_3D_MODE_ON","SET_3D_MODE_OFF","SEND_3D_IMU_DATA",
    //     "ENABLE_3D_LIVE_DATA","DISABLE_3D_LIVE_DATA","ANGLE1:","ANGLE2:",
    //     "DURATION1:","DURATION2:","IN","GMS","GMP","GMCA","GMRU",
    //     "GMRL","GMNL","GMNU","GMT"
    // };

    // char *scan = Mobile_Input_char;

    // while (scan && *scan) {

    //     int bestPos = -1;

    //     for (size_t pi = 0; pi < ARRAY_SIZE(prefixes); ++pi) {

    //         char *f = strstr(scan + 1, prefixes[pi]);

    //         if (f) {

    //             int pos = (int)(f - scan);

    //             if (bestPos == -1 || pos < bestPos) {
    //                 bestPos = pos;
    //             }
    //         }
    //     }

    //     if (bestPos > 0) {

    //         char saved = scan[bestPos];

    //         scan[bestPos] = '\0';

    //         processReceivedMessage(scan);

    //         scan[bestPos] = saved;

    //         scan = scan + bestPos;

    //         continue;
    //     }

    //     break;
    // }
    // // Thread-safe tokenizer
    char *saveptr;

    char *line = strtok_r(Mobile_Input_char,
                          "\n\r",
                          &saveptr);

    while (line != NULL) {

        // Trim leading whitespace
        while (*line == ' ' || *line == '\t') {
            line++;
        }

        int linelen = strlen(line);

        // Trim trailing whitespace
        while (linelen > 0 &&
               (line[linelen - 1] == ' ' ||
                line[linelen - 1] == '\t')) {

            line[--linelen] = '\0';
        }

        if (linelen == 0) {

            line = strtok_r(NULL,
                            "\n\r",
                            &saveptr);

            continue;
        }

        LOG_INF("Received: %s", line);

        // READY_FOR_GESTURE
        if (strcmp(line, "READY_FOR_GESTURE") == 0) {

            Starting_Message_Flag = false;

            updateActivity();

            LOG_INF("GESTURE_READY");

            send_data_over_ble("GESTURE_READY");
        }

        // AGE_GROUP
        else if (strncmp(line, "AGE_GROUP:", 10) == 0) {

            const char *group = line + 10;

            if (strcmp(group, "UNDER30") == 0) {

                GESTURE_CONFIRM_WINDOW_MS = 500;
                GESTURE_COMBO_WINDOW_MS   = 650;
                GESTURE_TILT_WINDOW_MS    = 900;
                GESTURE_DEBOUNCE_MS       = 600;

            } else if (strcmp(group, "OVER50") == 0) {

                GESTURE_CONFIRM_WINDOW_MS = 600;
                GESTURE_COMBO_WINDOW_MS   = 950;
                GESTURE_TILT_WINDOW_MS    = 1800;
                GESTURE_DEBOUNCE_MS       = 750;

            } else {

                GESTURE_CONFIRM_WINDOW_MS = 500;
                GESTURE_COMBO_WINDOW_MS   = 700;
                GESTURE_TILT_WINDOW_MS    = 1500;
                GESTURE_DEBOUNCE_MS       = 650;
            }

            LOG_INF("Age group timing applied: %s",
                     group);

            send_data_over_ble("AGE_GROUP_ACK");
        }

        // MODE COMMANDS
        else if (strcmp(line, "GMS") == 0) {

            Change_To_Gesture_Mode();

            send_data_over_ble("Gesture Mode Activated");

        } else if (strcmp(line, "GMP") == 0) {

            Change_To_Mouse_Mode();

            send_data_over_ble("Mouse Mode Activated");

        } else if (strcmp(line, "GMCA") == 0) {

            LOG_INF("Calling Change_To_Phone_Mode()");

            Change_To_Phone_Mode();

            send_data_over_ble("HGMCA\n");

            send_data_over_ble("Phone Mode Activated");

        } else if (strcmp(line, "GMRU") == 0) {

            Change_To_Roman_uppercase_Keyboard_mode();

            send_data_over_ble("Roman Uppercase Keyboard Mode Activated");

        } else if (strcmp(line, "GMRL") == 0) {

            Change_To_Roman_lowercase_keyboard_Mode();

            send_data_over_ble("Roman Lowercase Keyboard Mode Activated");

        } else if (strcmp(line, "GMNL") == 0) {

            Change_To_numeric_lowercase_Keyboard_mode();

            send_data_over_ble("Numeric Lowercase Keyboard Mode Activated");

        } else if (strcmp(line, "GMNU") == 0) {

            Change_To_numeric_uppercase_Keyboard_mode();

            send_data_over_ble("Numeric Uppercase Keyboard Mode Activated");

        } else if (strcmp(line, "GMT") == 0) {

            Change_To_Testing_mode();

            send_data_over_ble("Testing Mode Activated");
        }

        // APP_DISCONNECT
        else if (strcmp(line, "APP_DISCONNECT") == 0) {

            LOG_INF("APP_DISCONNECT received");
        }

        // IN
        else if (strcmp(line, "IN") == 0) {

            send_Rugbee_Info();

            send_data_over_ble("Rugbee Info Sent");
        }

        // 3D COMMANDS
        else if (strcmp(line, "SET_3D_MODE_ON") == 0) {

            use3DGestures = true;

            start3DGestureRecording();

            LOG_INF("3D Gesture Mode ENABLED");

        } else if (strcmp(line, "SET_3D_MODE_OFF") == 0) {

            if (use3DGestures) {
                end3DGestureRecording();
            }

            use3DGestures = false;

            LOG_INF("3D Gesture Mode DISABLED");

            send_data_over_ble("3D_MODE_OFF\n");

        } else if (strcmp(line, "SEND_3D_IMU_DATA") == 0) {

            LOG_INF("Sending 3D IMU Buffer");

            end3DGestureRecording();

        } else if (strcmp(line, "ENABLE_3D_LIVE_DATA") == 0) {

            send3DLiveData = true;

            LOG_INF("LIVE data streaming ENABLED");

            send_data_over_ble("3D_LIVE_ON\n");

        } else if (strcmp(line, "DISABLE_3D_LIVE_DATA") == 0) {

            send3DLiveData = false;

            LOG_INF("LIVE data streaming DISABLED");

            send_data_over_ble("3D_LIVE_OFF\n");
        }

        // CUSTOM VALUES
        else if (strncmp(line, "ANGLE1:", 7) == 0) {

            Y_threshold1 = atof(line + 7);

            LOG_INF("Custom Angle1 Received: %f",
                     (double)Y_threshold1);

        } else if (strncmp(line, "DURATION1:", 10) == 0) {

            Delay_For_Identify_The_Gesture1 =
                atoi(line + 10);

            LOG_INF("Custom Duration1 Received: %d",
                     Delay_For_Identify_The_Gesture1);

        } else if (strncmp(line, "ANGLE2:", 7) == 0) {

            Y_threshold2 = atof(line + 7);

            LOG_INF("Custom Angle2 Received: %f",
                     (double)Y_threshold2);

        } else if (strncmp(line, "DURATION2:", 10) == 0) {

            Delay_For_Identify_The_Gesture2 =
                atoi(line + 10);

            LOG_INF("Custom Duration2 Received: %d",
                     Delay_For_Identify_The_Gesture2);
        }

        // MASK:<mode>:<hex>
        else if (strncmp(line, "MASK:", 5) == 0) {

            int tagged_mode = 0;

            char hexpart[32] = {0};

            if (sscanf(line + 5,
                       "%d:%31s",
                       &tagged_mode,
                       hexpart) == 2 &&
                strlen(hexpart) > 0) {

                char binary_String[256] = {0};

                hexToBinary(hexpart, binary_String, sizeof(binary_String));

                switch (tagged_mode) {

                    case 97:
                        strcpy(phone_mode_gesture_mask,
                               binary_String);

                        LOG_INF("Phone Mode Mask stored");
                        break;

                    case 98:
                        strcpy(gesture_mode_gesture_mask,
                               binary_String);
                        break;

                    case 99:
                        strcpy(mouse_mode_gesture_mask,
                               binary_String);
                        break;

                    case 96:
                        strcpy(roman_lowercase_mask,
                               binary_String);
                        break;

                    case 95:
                        strcpy(roman_uppercase_mask,
                               binary_String);
                        break;

                    case 94:
                        strcpy(numeric_lowercase_mask,
                               binary_String);
                        break;

                    case 93:
                        strcpy(numeric_uppercase_mask,
                               binary_String);
                        break;

                    case 92:
                        strcpy(testing_mode_gesture_mask,
                               binary_String);
                        break;

                    default:
                        LOG_INF("Unknown MASK mode %d",
                                 tagged_mode);
                        break;
                }

                LOG_INF("Mask stored for mode %d",
                         tagged_mode);

                LOG_INF("Binary: %s",
                         binary_String);

                if (pendingModeChange) {
                    modeChangeResponseReceived = true;
                }

                LOG_INF("[BLE] Sending MASK_ACK for mode %d", tagged_mode);
                send_data_over_ble("MASK_ACK");

                if (Starting_Message_Flag) {
                    Starting_Message_Flag = false;
                    updateActivity();
                    LOG_INF("[BLE] App ready (via MASK) — gestures active");
                    send_data_over_ble("GESTURE_READY");
                }

            } else {

                LOG_INF("MASK parse error: %s",
                         line);
            }
        }

        // LEGACY HEX MASK
        else {

            int len2 = strlen(line);

            bool isHexMask =
                (len2 >= 4 && len2 <= 24);

            for (int hi = 0;
                 hi < len2 && isHexMask;
                 hi++) {

                char hc = line[hi];

                if (!((hc >= '0' && hc <= '9') ||
                      (hc >= 'a' && hc <= 'f') ||
                      (hc >= 'A' && hc <= 'F'))) {

                    isHexMask = false;
                }
            }

            if (isHexMask) {
                // Validate hex string: must contain only 0-9, a-f, A-F
                bool validHex = true;
                for (int i = 0; i < len2 && validHex; i++) {
                    char hc = line[i];
                    if (!((hc >= '0' && hc <= '9') || (hc >= 'a' && hc <= 'f') || (hc >= 'A' && hc <= 'F')))
                        validHex = false;
                }
                if (validHex) {

                    char binary_String[256] = {0};

                    hexToBinary(line, binary_String, sizeof(binary_String));

                    LOG_INF("Hex mask received: %s",
                            line);

                    LOG_INF("Binary: %s",
                            binary_String);

                    switch (current_mode) {

                        case 97:
                            strcpy(phone_mode_gesture_mask,
                                binary_String);
                            break;

                        case 98:
                            strcpy(gesture_mode_gesture_mask,
                                binary_String);
                            break;

                        case 99:
                            strcpy(mouse_mode_gesture_mask,
                                binary_String);
                            break;

                        case 96:
                            strcpy(roman_lowercase_mask,
                                binary_String);
                            break;

                        case 95:
                            strcpy(roman_uppercase_mask,
                                binary_String);
                            break;

                        case 94:
                            strcpy(numeric_lowercase_mask,
                                binary_String);
                            break;

                        case 93:
                            strcpy(numeric_uppercase_mask,
                                binary_String);
                            break;

                        case 92:
                            strcpy(testing_mode_gesture_mask,
                                binary_String);
                            break;

                        default:
                            strcpy(phone_mode_gesture_mask,
                                binary_String);
                            break;
                    }

                    if (pendingModeChange) {
                        modeChangeResponseReceived = true;
                    }

                    LOG_INF("[BLE] Sending MASK_ACK (legacy)");
                    send_data_over_ble("MASK_ACK");

                    if (Starting_Message_Flag) {

                        Starting_Message_Flag = false;

                        updateActivity();

                        LOG_INF("GESTURE_READY");

                        send_data_over_ble("GESTURE_READY");
                    }

                } else {
                    LOG_WRN("[WARN] Ignored invalid hex mask: %s", line);
                }
            } else {

                LOG_INF("Unknown or unsupported command: %s",
                         line);
            }
        }

        line = strtok_r(NULL, "\n\r", &saveptr);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Helper: returns true if 'line' starts with a known BLE command prefix.
// Used by the unterminated-line flush guard in Ble_Received() to avoid
// dispatching a partial (still-arriving) packet as a complete command.
// ─────────────────────────────────────────────────────────────────────────────
static bool looksLikeCompleteCommand(const char* line) {
  return
    strncmp(line, "MASK:",         5)  == 0 ||
    strncmp(line, "AGE_GROUP:",   10)  == 0 ||
    strcmp (line, "READY_FOR_GESTURE") == 0 ||
    strcmp (line, "APP_DISCONNECT")    == 0 ||
    strcmp (line, "IN")                == 0 ||
    strcmp (line, "GMS")               == 0 ||
    strcmp (line, "GMP")               == 0 ||
    strcmp (line, "GMT")               == 0 ||
    strncmp(line, "GMCA",  4)      == 0 ||
    strncmp(line, "GMRL",  4)      == 0 ||
    strncmp(line, "GMRU",  4)      == 0 ||
    strncmp(line, "GMNL",  4)      == 0 ||
    strncmp(line, "GMNU",  4)      == 0 ||
    strncmp(line, "RN",    2)      == 0 ||
    strncmp(line, "PN",    2)      == 0 ||
    strncmp(line, "DG",    2)      == 0 ||
    strncmp(line, "SET_3D_MODE_ON",    14) == 0 ||
    strncmp(line, "SET_3D_MODE_OFF",   15) == 0 ||
    strncmp(line, "SEND_3D_IMU_DATA",  16) == 0 ||
    strncmp(line, "ENABLE_3D_LIVE_DATA",  19) == 0 ||
    strncmp(line, "DISABLE_3D_LIVE_DATA", 20) == 0 ||
    strncmp(line, "ANGLE1:",    7)  == 0 ||
    strncmp(line, "ANGLE2:",    7)  == 0 ||
    strncmp(line, "DURATION1:", 10) == 0 ||
    strncmp(line, "DURATION2:", 10) == 0;
}

void Ble_Received(char *Mobile_Input_char,
                  uint16_t Mobile_Input_char_len)
{
    Mobile_Input_char[Mobile_Input_char_len] = '\0';
    
    LOG_INF("[DEBUG] Raw BLE buffer: %s", Mobile_Input_char);

    // Persistent accumulation buffer for fragmented BLE packets
    static char bleLineBuf[1024];
    static size_t bleLineBufLen = 0;

    // Safety clamp
    if (Mobile_Input_char_len >= sizeof(bleLineBuf)) {
        LOG_WRN("Incoming BLE packet too large");
        return;
    }

    // Append incoming BLE packet to accumulation buffer
    if ((bleLineBufLen + Mobile_Input_char_len) >=
        (sizeof(bleLineBuf) - 1)) {

        LOG_INF("BLE accumulation buffer overflow");

        bleLineBufLen = 0;
        bleLineBuf[0] = '\0';

        return;
    }

    // Reset stale accumulation if incoming packet looks like a fresh command
    if (looksLikeCompleteCommand(Mobile_Input_char)) {
        bleLineBufLen = 0;
        bleLineBuf[0] = '\0';
    }

    memcpy(&bleLineBuf[bleLineBufLen],
           Mobile_Input_char,
           Mobile_Input_char_len);

    bleLineBufLen += Mobile_Input_char_len;

    bleLineBuf[bleLineBufLen] = '\0';

    LOG_INF("Accumulated BLE Buffer: %s",
             bleLineBuf);

    // Process complete newline-terminated records
    size_t startIdx = 0;

    for (size_t i = 0; i < bleLineBufLen; i++) {

        if (bleLineBuf[i] == '\n') {

            bleLineBuf[i] = '\0';

            char *line = &bleLineBuf[startIdx];

            // Trim trailing CR
            size_t line_len = strlen(line);

            while (line_len > 0 &&
                   (line[line_len - 1] == '\r' ||
                    line[line_len - 1] == '\n')) {

                line[--line_len] = '\0';
            }

            if (line_len > 0) {

                LOG_INF("Processing BLE line: %s",
                         line);

                // RN
                if (strncmp(line, "RN", 2) == 0) {

                    strncpy(deviceName,
                            line + 2,
                            MAX_NAME_LENGTH - 1);

                    deviceName[MAX_NAME_LENGTH - 1] = '\0';

                    bt_set_name(deviceName);

                    LOG_INF("Device renamed to: %s",
                             deviceName);

                    ble_adv_stop();

                    sys_reboot(SYS_REBOOT_COLD);
                }

                // PN
                else if (strncmp(line, "PN", 2) == 0) {

                    strncpy(phoneName,
                            line + 2,
                            MAX_NAME_LENGTH - 1);

                    phoneName[MAX_NAME_LENGTH - 1] = '\0';

                    LOG_INF("Phone name updated: %s",
                             phoneName);
                }

                // DG
                else if (strncmp(line, "DG", 2) == 0) {

                    int newValue = atoi(line + 2);

                    if (newValue > 0 &&
                        newValue != Delay_For_Identify_The_Gesture) {

                        Delay_For_Identify_The_Gesture =
                            newValue;

                        LOG_INF("Updated Delay_For_Identify_The_Gesture: %d",
                                 Delay_For_Identify_The_Gesture);
                    }
                }

                // Multiple concatenated GID records
                else if (strstr(line, "GID:") != NULL) {

                    char *search = line;
                    char *gid_pos;

                    while ((gid_pos =
                            strstr(search, "GID:")) != NULL) {

                        char *next_gid =
                            strstr(gid_pos + 4,
                                   "GID:");

                        char gestureBuf[128] = {0};

                        if (next_gid != NULL) {

                            size_t seg_len =
                                (size_t)(next_gid - gid_pos);

                            strncpy(gestureBuf,
                                    gid_pos,
                                    MIN(seg_len,
                                    sizeof(gestureBuf) - 1));

                        } else {

                            strncpy(gestureBuf,
                                    gid_pos,
                                    sizeof(gestureBuf) - 1);
                        }

                        gestureBuf[sizeof(gestureBuf) - 1] = '\0';

                        processReceivedMessage(gestureBuf);

                        if (next_gid == NULL) {
                            break;
                        }

                        search = next_gid;
                    }
                }

                // Everything else
                else {

                    processReceivedMessage(line);
                }
                k_msleep(16);
            }

            startIdx = i + 1;
        }
    }

    // Move remaining partial packet to front
    if (startIdx > 0) {

        size_t remaining =
            bleLineBufLen - startIdx;

        if (remaining > 0) {

            memmove(bleLineBuf,
                    &bleLineBuf[startIdx],
                    remaining);
        }

        bleLineBufLen = remaining;

        bleLineBuf[bleLineBufLen] = '\0';
    }

    // Handle unterminated but complete commands
    if (bleLineBufLen > 0 &&
        looksLikeCompleteCommand(bleLineBuf)) {

        LOG_INF("Flushing unterminated BLE command: %s",
                 bleLineBuf);

        // RN
        if (strncmp(bleLineBuf, "RN", 2) == 0) {

            strncpy(deviceName,
                    bleLineBuf + 2,
                    MAX_NAME_LENGTH - 1);

            deviceName[MAX_NAME_LENGTH - 1] = '\0';

            bt_set_name(deviceName);

            LOG_INF("Device renamed to: %s",
                     deviceName);

            ble_adv_stop();

            sys_reboot(SYS_REBOOT_COLD);
        }

        // PN
        else if (strncmp(bleLineBuf, "PN", 2) == 0) {

            strncpy(phoneName,
                    bleLineBuf + 2,
                    MAX_NAME_LENGTH - 1);

            phoneName[MAX_NAME_LENGTH - 1] = '\0';

            LOG_INF("Phone name updated: %s",
                     phoneName);
        }

        // DG
        else if (strncmp(bleLineBuf, "DG", 2) == 0) {

            int newValue = atoi(bleLineBuf + 2);

            if (newValue > 0 &&
                newValue != Delay_For_Identify_The_Gesture) {

                Delay_For_Identify_The_Gesture =
                    newValue;

                LOG_INF("Updated Delay_For_Identify_The_Gesture: %d",
                         Delay_For_Identify_The_Gesture);
            }
        }

        // Everything else
        else {

            processReceivedMessage(bleLineBuf);
        }

        // Clear accumulation buffer
        bleLineBufLen = 0;
        bleLineBuf[0] = '\0';
    }

    LOG_INF("Updated Values!");
}