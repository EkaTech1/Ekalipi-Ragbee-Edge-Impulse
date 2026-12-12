#include "Ragbee_initial_position.h"

LOG_MODULE_REGISTER(Ragbee_Initial_Position);

int Send_message_k_msleep = 2; // initial quiet period in seconds after connect
unsigned long Starting_Message_millis = 0;
bool Starting_Message_Flag = true;

enum StartupStage {
  SS_WAIT_INITIAL = 0, // Waiting for initial Send_message_k_msleep after connect
  SS_BATTERY,          // Call Battery_percentage() once
  SS_WAIT_POST_BATT,   // 500ms non-blocking pause after battery update
  SS_SEND_G97,         // Send "G97" + enter Phone Mode
  SS_WAIT_POST_G97,    // 300ms non-blocking pause
  SS_SEND_DISCONNECT,  // Send Last_BLE_Disconnect_Reason
  SS_WAIT_POST_DISC,   // 300ms non-blocking pause
  SS_SEND_PHONENAME,   // Send phoneName
  SS_WAIT_POST_NAME,   // 300ms non-blocking pause
  SS_SEND_HGMCA,       // Send "HGMCA" to request mask from app
  SS_WAIT_RESPONSE,    // Wait up to 500ms for app's mask/READY reply (non-blocking)
  SS_RETRY_OR_DONE     // Decide whether to retry sequence or give up
};

static enum StartupStage smStartupStage = SS_WAIT_INITIAL;
static int64_t smStartupStageTime = 0;
static int Starting_Message_RetryCount = 0;
static const int Starting_Message_MaxRetries = 1;

/* Legacy capture buffers kept for compatibility */
volatile bool waiting_for_hgmru_response = false;
volatile bool hgmru_response_ready = false;
char hgmru_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE] = {0};

volatile bool waiting_for_hgmca_response = false;
char hgmca_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE] = {0};
volatile bool hgmca_response_ready = false;

volatile bool waiting_for_hgmp_response = false;
volatile bool hgmp_response_ready = false;
char hgmp_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];

volatile bool waiting_for_hgmrl_response = false;
volatile bool hgmrl_response_ready = false;
char hgmrl_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE] = {0};

volatile bool waiting_for_hgms_response = false;
volatile bool hgms_response_ready = false;
char hgms_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE] = {0};

/**
 * Convert a hex string (e.g. "A3") to a binary string (e.g. "10100011").
 * @param hex_in   Null-terminated input hex string.
 * @param bin_out  Output buffer for binary string.
 * @param bin_out_size  Size of output buffer.
 */
void hexToBinary(const char *hex_in, char *bin_out, size_t bin_out_size)
{
    static const char *nibble_to_bin[16] = {
        "0000", "0001", "0010", "0011",
        "0100", "0101", "0110", "0111",
        "1000", "1001", "1010", "1011",
        "1100", "1101", "1110", "1111"
    };

    bin_out[0] = '\0';
    size_t out_pos = 0;

    for (size_t i = 0; hex_in[i] != '\0'; i++) {
        char c = hex_in[i];
        int nibble;

        if (c >= '0' && c <= '9') {
            nibble = c - '0';
        } else if (c >= 'A' && c <= 'F') {
            nibble = c - 'A' + 10;
        } else if (c >= 'a' && c <= 'f') {
            nibble = c - 'a' + 10;
        } else {
            continue; /* skip non-hex characters */
        }

        const char *bits = nibble_to_bin[nibble];
        if (out_pos + 4 < bin_out_size) {
            memcpy(&bin_out[out_pos], bits, 4);
            out_pos += 4;
            bin_out[out_pos] = '\0';
        }
    }
}

void Initialization_Starting_Message(void)
{
    Starting_Message_millis = k_uptime_get();
    Starting_Message_Flag   = true;
    Starting_Message_RetryCount = 0;
    smStartupStage          = SS_WAIT_INITIAL;
    smStartupStageTime      = k_uptime_get();
    LOG_INF("[INIT] Startup handshake initialized");
}

void Starting_Message(void)
{
    if (!Starting_Message_Flag || !Device_Connect_Status) {
        return;
    }

    int64_t now = k_uptime_get();

    switch (smStartupStage) {
    case SS_WAIT_INITIAL:
        if ((now - Starting_Message_millis) < (int64_t)(Send_message_k_msleep * 1000)) {
            return;
        }
        if (Starting_Message_RetryCount >= Starting_Message_MaxRetries) {
            Starting_Message_Flag = false;
            Starting_Message_RetryCount = 0;
            LOG_INF("[INFO] Handshake fallback: GESTURE_READY auto-enabled");
            send_data_over_ble((uint8_t *)"GESTURE_READY");
            return;
        }
        Starting_Message_RetryCount++;
        smStartupStage     = SS_BATTERY;
        smStartupStageTime = now;
        break;

    case SS_BATTERY:
        Battery_percentage();
        smStartupStage     = SS_WAIT_POST_BATT;
        smStartupStageTime = now;
        break;

    case SS_WAIT_POST_BATT:
        if ((now - smStartupStageTime) < 500) {
            return;
        }
        smStartupStage     = SS_SEND_G97;
        smStartupStageTime = now;
        break;

    case SS_SEND_G97:
        LOG_INF("***Sending GMCA*** Message Sent = G97 (Phone Mode)");
        send_data_over_ble((uint8_t *)"G97");
        Change_To_Phone_Mode();
        current_mode = 97;
        smStartupStage     = SS_WAIT_POST_G97;
        smStartupStageTime = now;
        break;

    case SS_WAIT_POST_G97:
        if ((now - smStartupStageTime) < 300) {
            return;
        }
        smStartupStage     = SS_SEND_DISCONNECT;
        smStartupStageTime = now;
        break;

    case SS_SEND_DISCONNECT: {
        char reason_str[16];
        snprintf(reason_str, sizeof(reason_str), "%02x", Last_BLE_Disconnect_Reason);
        LOG_INF("Last Disconnect Reason: %s", reason_str);
        send_data_over_ble((uint8_t *)reason_str);
        smStartupStage     = SS_WAIT_POST_DISC;
        smStartupStageTime = now;
        break;
    }

    case SS_WAIT_POST_DISC:
        if ((now - smStartupStageTime) < 300) {
            return;
        }
        smStartupStage     = SS_SEND_PHONENAME;
        smStartupStageTime = now;
        break;

    case SS_SEND_PHONENAME:
        LOG_INF("Phone Nickname: %s", phoneName);
        send_data_over_ble((uint8_t *)phoneName);
        smStartupStage     = SS_WAIT_POST_NAME;
        smStartupStageTime = now;
        break;

    case SS_WAIT_POST_NAME:
        if ((now - smStartupStageTime) < 300) {
            return;
        }
        smStartupStage     = SS_SEND_HGMCA;
        smStartupStageTime = now;
        break;

    case SS_SEND_HGMCA:
        LOG_INF("Sending HGMCA mask request...");
        send_data_over_ble((uint8_t *)"HGMCA");
        smStartupStage     = SS_WAIT_RESPONSE;
        smStartupStageTime = now;
        break;

    case SS_WAIT_RESPONSE:
        /* BLE thread receives MASK: or READY_FOR_GESTURE and clears Starting_Message_Flag */
        if ((now - smStartupStageTime) >= 500) {
            smStartupStage     = SS_RETRY_OR_DONE;
            smStartupStageTime = now;
        }
        return;

    case SS_RETRY_OR_DONE:
        Starting_Message_millis = now;
        smStartupStage          = SS_WAIT_INITIAL;
        smStartupStageTime      = now;
        break;

    default:
        smStartupStage = SS_WAIT_INITIAL;
        break;
    }
}
// ...existing code...