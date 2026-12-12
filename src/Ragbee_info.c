// #ifndef RAGBEE_INFO_H
// #define RAGBEE_INFO_H

#include "Ragbee_info.h"

LOG_MODULE_REGISTER(Ragbee_info);

// #define BUFFER_SIZE 50

char Firmwave_Update_Day[]   = "27";  
char Firmwave_Update_Month[] = "May";  
int Firmwave_Update_Year     = 2026;

#define Rugbee_Firmware_Version "02.05.10"

// // Declare bleuart before using it
// extern BLEUart bleuart;

void send_Rugbee_Info()
{
    LOG_INF("Sending Rugbee Info...");

    char firmwareDateLine[64];
    char firmwareTimeLine[64];
    char firmwareVersionLine[64];

    // Firmware date
    snprintf(firmwareDateLine,
             sizeof(firmwareDateLine),
             "FD%s %s, %d\n",
             Firmwave_Update_Month,
             Firmwave_Update_Day,
             Firmwave_Update_Year);

    LOG_INF("%s", firmwareDateLine);

    send_data_over_ble(firmwareDateLine);

    k_msleep(50);

    // Firmware time
    snprintf(firmwareTimeLine,
             sizeof(firmwareTimeLine),
             "TF%s\n",
             __TIME__);

    LOG_INF("Sending time");

    LOG_INF("%s", firmwareTimeLine);

    send_data_over_ble(firmwareTimeLine);

    k_msleep(50);

    // Firmware version
    snprintf(firmwareVersionLine,
             sizeof(firmwareVersionLine),
             "VR%s\n",
             Rugbee_Firmware_Version);

    LOG_INF("%s", firmwareVersionLine);

    send_data_over_ble(firmwareVersionLine);

    k_msleep(50);

    Battery_percentage();
}

// Send a short gesture code over BLE UART, ensuring a trailing newline
#include <zephyr/kernel.h>
#include <string.h>

void sendBLEGesture(const char *code)
{
    char line[64];

    if (code == NULL) {
        LOG_INF("code is NULL");
        return;
    }

    size_t len = strlen(code);

    // Add '\n' only if not already present
    if (len > 0 && code[len - 1] != '\n') {
        snprintf(line, sizeof(line), "%s\n", code);
        send_data_over_ble(line);
    } else {
        send_data_over_ble((char *)code);
    }

    // Small yield so BLE stack can flush
    k_msleep(10);
}

// #endif  // RAGBEE_INFO_H















// /*#define BUFFER_SIZE 30

// String Firmwave_Update_Day   = "014";  // 0.
// String Firmwave_Update_Month = "Jan";  // Jan, Feb, Mar, Apr, May, Jun, Jul, Aug, Sep, Oct, Nov, Dec
// int Firmwave_Update_Year     = 2025;

// #define FIRMWARE_VERSION_SIZE 10  // Define a valid size
// #define Rugbee_Firmware_Version "02.01.01"

// void Rugbee_Info() {
//     // Check and send battery percentage
//     // Battery_Percentage();
//     delay(3000); // Allow time for battery status transmission (if necessary)

//     // Format firmware update information
//     char firmwareInfoData[BUFFER_SIZE];
//     snprintf(firmwareInfoData, BUFFER_SIZE, "FD%s %s, %d", 
//              Firmwave_Update_Month.c_str(), Firmwave_Update_Day.c_str(), Firmwave_Update_Year);

//     char firmwareInfoTime[BUFFER_SIZE];
//     snprintf(firmwareInfoTime, BUFFER_SIZE, "TF%s", __TIME__);

//     // Send firmware update data
//     bleuart.write(firmwareInfoData);
//     delay(3000); // Allow time for data to process
//     Ble_Received(); // Process BLE response (if needed)

//     // Send firmware update time
//     bleuart.write(firmwareInfoTime);
//     delay(3000);
//     Ble_Received();

//     // Prepare firmware version string
//     char firmwareVersion[FIRMWARE_VERSION_SIZE] = "VR";
//     strncat(firmwareVersion, Rugbee_Firmware_Version, FIRMWARE_VERSION_SIZE - strlen(firmwareVersion) - 1);

//     // Send firmware version
//     bleuart.write(firmwareVersion);
//     delay(3000);

//     // Send phone nickname
//     send_data_over_ble(Phone_Nick_name);
//     delay(3000);

//     // Send "Rugbee Ready" signal
//     bleuart.write("Rugbee_Ready");
// };*/
