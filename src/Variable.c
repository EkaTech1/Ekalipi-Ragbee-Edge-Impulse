#include "Variable.h"


LOG_MODULE_REGISTER(Variable);

// // --- 3D Gesture System Variables ---
// #include <bluefruit.h>
// // Forward declarations to resolve compilation errors
void send3DGestureOverBLE();
// void setLedColor(int r, int g, int b); // Forward declaration for LED control
// extern BLEUart bleuart;
bool use3DGestures = false; // Set true for 3D, false for straight-line, or toggle via BLE/app
bool send3DLiveData = false; // Control whether to send LIVE data during recording (default: OFF to prevent flooding)

#define MAX_3D_SAMPLES 256
struct ImuSample {
  unsigned long timestamp;
  float accel[3];
  float gyro[3];
};
struct ImuSample imu3DBuffer[MAX_3D_SAMPLES];
int imu3DCount = 0;

void start3DGestureRecording() {
  imu3DCount = 0;
  LOG_INF("[3D] Buffer cleared, recording started");
  
  // Visual feedback: Set LED to CYAN (blue+green) to indicate 3D recording active
  setLedColor(0, 255, 255); // Cyan = 3D recording in progress
  
  // Notify user via BLE
  send_data_over_ble("3D_REC_START\n");
}

void record3DImuSample(float ax, float ay, float az, float gx, float gy, float gz) {
  if (imu3DCount < MAX_3D_SAMPLES) {
    imu3DBuffer[imu3DCount].timestamp = k_uptime_get();
    imu3DBuffer[imu3DCount].accel[0] = ax;
    imu3DBuffer[imu3DCount].accel[1] = ay;
    imu3DBuffer[imu3DCount].accel[2] = az;
    imu3DBuffer[imu3DCount].gyro[0] = gx;
    imu3DBuffer[imu3DCount].gyro[1] = gy;
    imu3DBuffer[imu3DCount].gyro[2] = gz;
    imu3DCount++;
    if (imu3DCount % 10 == 0) {
      LOG_INF("[3D] Samples: %d samples\n",imu3DCount);
    }
  } else {
    LOG_INF("[3D] WARNING: Buffer full, sample dropped");
  }
}

void end3DGestureRecording() {
  LOG_INF("[3D] Recording ended, samples: %d\n",imu3DCount);
  
  // Visual feedback: Flash LED green 3 times to indicate recording complete
  for (int i = 0; i < 3; i++) {
    setLedColor(0, 255, 0); // Green
    k_msleep(150);
    setLedColor(0, 0, 0);   // Off
    k_msleep(150);
  }
  
  // Notify user via BLE
  char msg[50];
  snprintf(msg, sizeof(msg), "3D_REC_STOP:%d\n", imu3DCount);
  LOG_INF("Transmit the msg over NUS\n: %s",msg);
//   bleuart.write(msg);
  
  // Process or send imu3DBuffer[0..imu3DCount-1] over BLE
  send3DGestureOverBLE();
}

// void send3DGestureOverBLE() {
    
//     LOG_INF("[3D] Sending %d samples via BLE\n",imu3DCount);
  
// //   // Send START marker first
// //   bleuart.write("START3D\n");
// //   delay(10);
  
// //   for (int i = 0; i < imu3DCount; i++) {
// //     String msg = String(imu3DBuffer[i].timestamp) + "," +
// //                  String(imu3DBuffer[i].accel[0]) + "," + String(imu3DBuffer[i].accel[1]) + "," + String(imu3DBuffer[i].accel[2]) + "," +
// //                  String(imu3DBuffer[i].gyro[0]) + "," + String(imu3DBuffer[i].gyro[1]) + "," + String(imu3DBuffer[i].gyro[2]);
// //     if (i < 3 || i >= imu3DCount - 3) {
// //       LOG_INF("[IMU SEND] Sample ");
// //       LOG_INF(i);
// //       LOG_INF(": ");
// //       LOG_INF(msg);
// //     }
// //     bleuart.write(msg.c_str());
// //     bleuart.write("\n");
// //     delay(2); // avoid BLE buffer overflow
// //   }
// //   LOG_INF("[IMU SEND] END3D");
// //   bleuart.write("END3D\n");
// //   LOG_INF("[3D_GESTURE] BLE transmission complete");
//     return;
// }
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <stdio.h>

void send3DGestureOverBLE(void)
{
    LOG_INF("[3D] Sending %d samples via BLE", imu3DCount);

    // Send START marker first
    send_data_over_ble("START3D\n");

    k_msleep(10);

    char msg[128];

    for (int i = 0; i < imu3DCount; i++) {

        snprintf(msg,
                 sizeof(msg),
                 "%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                 (unsigned long)imu3DBuffer[i].timestamp,
                 (double)imu3DBuffer[i].accel[0],
                 (double)imu3DBuffer[i].accel[1],
                 (double)imu3DBuffer[i].accel[2],
                 (double)imu3DBuffer[i].gyro[0],
                 (double)imu3DBuffer[i].gyro[1],
                 (double)imu3DBuffer[i].gyro[2]);

        if (i < 3 || i >= (imu3DCount - 3)) {

            LOG_INF("[3D] Sample %d: %s", i, msg);
        }

        send_data_over_ble(msg);

        // avoid BLE buffer overflow
        k_msleep(2);
    }

    LOG_INF("[3D] Transmission complete");

    send_data_over_ble("END3D\n");
}

// // Wrapper for BLE command handler compatibility
// void send3DIMUBufferOverBLE() {
//   send3DGestureOverBLE();
// }

int Delay_For_Identify_The_Gesture = 4;
int Delay_For_Gesture_Audio_Toast = 4;
float batteryPercentage = 0;

float X_threshold = 80.0;  // Adjust threshold for sensitivity
float Y_threshold = 135.0;  // Adjust threshold for sensitivity
float Z_threshold = 120.0;  // Adjust threshold for sensitivity

// float X_threshold = 100.0f;  // Adjust threshold for sensitivity
// float Y_threshold = 100.0f;  // Adjust threshold for sensitivity
// float Z_threshold = 150.0f;  // Adjust threshold for sensitivity

// Stores the binary gesture mask for phone mode (received from BLE)
char phone_mode_gesture_mask[256] = "";
char gesture_mode_gesture_mask[256] = "";
char mouse_mode_gesture_mask[256] = "";
char roman_lowercase_mask[256] = "";
char roman_uppercase_mask[256] = "";
char numeric_lowercase_mask[256] = "";
char numeric_uppercase_mask[256] = "";
char testing_mode_gesture_mask[256] = "";

// Add current_mode declaration here instead of extern
int current_mode = 97; // Default to phone mode

bool isGestureEnabled(int gestureIndex) {

  // Validate input parameters
  if (gestureIndex < 0) {
      LOG_ERR("[ERROR] Invalid gesture index: %d\n", gestureIndex);
      return true; // Default to enabled for invalid index
  }

  const char *mask = "";

  // Get the appropriate mask based on current mode
  switch (current_mode) {
      case 97: mask = phone_mode_gesture_mask; break;
      case 98: mask = gesture_mode_gesture_mask; break;
      case 99: mask = mouse_mode_gesture_mask; break;
      case 96: mask = roman_lowercase_mask; break;
      case 95: mask = roman_uppercase_mask; break;
      case 94: mask = numeric_lowercase_mask; break;
      case 93: mask = numeric_uppercase_mask; break;
      case 92: mask = testing_mode_gesture_mask; break;
      default:
          LOG_ERR("[ERROR] Unknown mode: %d\n", current_mode);
          return true; // Default to enabled for unknown mode
  }

  // Check if mask is empty or not initialized
  if (strlen(mask) == 0) {
      LOG_WRN("[DEBUG] No gesture mask found for mode: %d\n", current_mode);
      // Mask not yet received for this mode — will retry when mask arrives
      return true; // Default to enabled if no mask available
  }
  
  LOG_INF("[DEBUG] isGestureEnabled: mode=%d, index=%d, mask=%s", current_mode, gestureIndex, mask);

  // Check bounds
  if (gestureIndex >= (int)strlen(mask)) {
      LOG_INF("[DEBUG] Gesture index - %d\n", gestureIndex);
      LOG_INF(" out of bounds (mask length: %d)\n", (int)strlen(mask));
      return true; // Default to enabled for out-of-bounds
  }

  // Check if the gesture is enabled
  bool enabled = (mask[gestureIndex] == '1');

  LOG_INF("[DEBUG] Mode: %d\t", current_mode);
  LOG_INF(", Gesture - %d\n", gestureIndex);
  printk(enabled ? "ENABLED" : "DISABLED");

  return enabled;
}

// // HEX TO BINARY STRING CONVERSION LOGIC 
// String hexToBinary(String hexString) {
//   String binaryString = "";
  
//   // Reserve space to avoid repeated memory allocations
//   binaryString.reserve(hexString.length() * 4);

//   for (int i = 0; i < hexString.length(); i++) {
//     char c = hexString[i];
//     switch (c) {
//       case '0': binaryString += "0000"; break;
//       case '1': binaryString += "0001"; break;
//       case '2': binaryString += "0010"; break;
//       case '3': binaryString += "0011"; break;
//       case '4': binaryString += "0100"; break;
//       case '5': binaryString += "0101"; break;
//       case '6': binaryString += "0110"; break;
//       case '7': binaryString += "0111"; break;
//       case '8': binaryString += "1000"; break;
//       case '9': binaryString += "1001"; break;
//       case 'A': case 'a': binaryString += "1010"; break;
//       case 'B': case 'b': binaryString += "1011"; break;
//       case 'C': case 'c': binaryString += "1100"; break;
//       case 'D': case 'd': binaryString += "1101"; break;
//       case 'E': case 'e': binaryString += "1110"; break;
//       case 'F': case 'f': binaryString += "1111"; break;
//       default:
//         LOG_INF("[ERROR] Invalid hex character: ");
//         LOG_INF(c);
//         binaryString += "0000"; // Use 0000 instead of ???? for safety
//         break;
//     }
//   }

//   LOG_INF("[DEBUG] Hex: ");
//   LOG_INF(hexString);
//   LOG_INF(" -> Binary: ");
//   LOG_INF(binaryString);
  
//   return binaryString;
// }

// // Helper function to reset all gesture masks (useful for debugging)
// void resetAllGestureMasks() {
//   phone_mode_gesture_mask = "";
//   gesture_mode_gesture_mask = "";
//   mouse_mode_gesture_mask = "";
//   roman_lowercase_mask = "";
//   roman_uppercase_mask = "";
//   numeric_lowercase_mask = "";
//   numeric_uppercase_mask = "";
//   testing_mode_gesture_mask = "";
//   LOG_INF("[DEBUG] All gesture masks reset");
// }

// // Helper function to print current gesture mask status
// void printGestureMaskStatus() {
//   LOG_INF("[DEBUG] Gesture Mask Status:");
//   LOG_INF("Current Mode: "); LOG_INF(current_mode);
//   LOG_INF("Phone Mode Mask: "); LOG_INF(phone_mode_gesture_mask);
//   LOG_INF("Gesture Mode Mask: "); LOG_INF(gesture_mode_gesture_mask);
//   LOG_INF("Mouse Mode Mask: "); LOG_INF(mouse_mode_gesture_mask);
// }

// Add dynamic threshold adjustment
void adjustThresholds(float noiseLevel) {
  // Automatically adjust thresholds based on observed IMU noise
  float safetyMargin = 2.0f;
  X_threshold = fmax(50.0f, noiseLevel * safetyMargin);
  Y_threshold = fmax(50.0f, noiseLevel * safetyMargin);
  Z_threshold = fmax(50.0f, noiseLevel * safetyMargin);
  
  LOG_INF("[THRESHOLD] Auto-adjusted to X: %.2f, Y: : %.2f, Z:: %.2f", (double)X_threshold, (double)Y_threshold, (double)Z_threshold);

}

// REMOVE or COMMENT OUT this function from Variable.h since myIMU isn't available here
/*
float measureIMUNoise(int samples = 50) {
  float sumVariance = 0.0f;
  float lastX = myIMU.readFloatGyroX();
  
  for (int i = 0; i < samples; i++) {
    float currentX = myIMU.readFloatGyroX();
    float diff = abs(currentX - lastX);
    sumVariance += diff;
    lastX = currentX;
    delay(10);
  }
  
  return sumVariance / samples;
}
*/
