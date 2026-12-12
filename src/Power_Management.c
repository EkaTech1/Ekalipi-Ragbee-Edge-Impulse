#include "Power_Management.h"

LOG_MODULE_REGISTER(Power_Management);

// #ifndef POWER_MANAGEMENT_H
// #define POWER_MANAGEMENT_H

// #include <Arduino.h>
// #include <bluefruit.h>

#define SLEEP_TIMEOUT_MS 30000  // Enter sleep after 30 seconds of inactivity
// #define IMU_INT_PIN 16         // Set this to your actual INT pin for LSM6DS3

// Set to 1 ONLY for bench testing (allows sleep even while BLE is connected).
// MUST be 0 in production: sleeping while connected drops all BLE events (gestures,
// mode commands, mask updates) because bleuart is not serviced inside __WFI().
// FIX (2026-05-16): was 1, which caused the device to freeze/hang mid-session
// when the 60s inactivity timer fired while the app was still connected.
#ifndef TEST_ALLOW_SLEEP_WHILE_CONNECTED
#define TEST_ALLOW_SLEEP_WHILE_CONNECTED 0
#endif

unsigned long lastActivityTime = 0;
volatile bool motionDetected = false;

// // Interrupt Service Routine for motion detection
// // Note: Only sets flag, does NOT reset activity timer
// // Timer is only reset when actual gestures are detected in software
// void imuInterruptHandler() {
//   motionDetected = true;
//   // Do NOT reset lastActivityTime here - only reset on actual gesture detection
// }

// void setupSleepMode() {
//   // Attach interrupt for motion detection
//   pinMode(IMU_INT_PIN, INPUT_PULLUP);
//   attachInterrupt(digitalPinToInterrupt(IMU_INT_PIN), imuInterruptHandler, FALLING);
//   // Configure nRF52 sleep settings
//   sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
//   LOG_INF("Sleep mode configured");
// }

// void enterSleepMode() {
//   LOG_INF("Entering sleep mode...");
//   Serial.flush();
//   setLedColor(0, 0, 0); // Turn off LED when entering sleep
//   __WFI();  // Wait For Interrupt (System ON sleep)
// }

bool shouldEnterSleep() {

  // Keep gesture engine always active while app is connected by default.
  // For quick testing we allow sleeping while connected when TEST_ALLOW_SLEEP_WHILE_CONNECTED is 1.
  if (Device_Connect_Status && !TEST_ALLOW_SLEEP_WHILE_CONNECTED) {
    LOG_INF("Inside shouldEnterSleep() if device is connected");
    return false;
  }

  unsigned long currentTime = k_uptime_get();
  if ((currentTime - lastActivityTime) < SLEEP_TIMEOUT_MS) {
    // LOG_INF("[DEBUG] Not sleeping: recent activity (%ld - %ld) ms since last activity)\n",currentTime, lastActivityTime );
    return false;
  }
  if (Starting_Message_Flag) {
    // LOG_INF("[DEBUG] Not sleeping: Starting_Message_Flag is true\n");
    return false;
  }
  LOG_INF("[DEBUG] shouldEnterSleep() = true\n");
  return true;
}

void updateActivity() {
    lastActivityTime = k_uptime_get();
    LOG_INF("\n...Updating activity...\n");
    motionDetected = false;
}

// #endif // POWER_MANAGEMENT_H