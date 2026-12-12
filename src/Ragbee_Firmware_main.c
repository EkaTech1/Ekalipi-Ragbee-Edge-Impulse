#include "Ragbee_Firmware_main.h"

LOG_MODULE_REGISTER(Ragbee_Firmware_main);

// BLEHidAdafruit blehid;
unsigned long Gesture_Time_millis = 0;
volatile bool wakeGestureDetected = false;

// External declarations for 3D gesture system
extern int imu3DCount;
#define MAX_3D_SAMPLES 256

// Global sleep flag for gesture gating
bool isSleeping = false;

void Measure_Angle() {
  // TODO: Replace with your actual angle measurement logic
  LOG_INF("Measure_Angle() called (dummy implementation)\n");
}

// void setup() {
//   Serial.begin(115200);
//   internal_file_setup();
//   BLE_setup();
//   LSM6DS3_Setup();
//   LED_Setup();
//   setupSleepMode(); // Power management
//   updateActivity(); // Initialize activity timer to start 30s countdown
//   LOG_INF("[DEBUG] Setup complete, activity timer started");
// }

typedef enum 
{ 
  SLEEP_SM_AWAKE, 
  SLEEP_SM_SLEEPING, 
  SLEEP_SM_WAKING 
}SleepState;

static SleepState sleepSM = SLEEP_SM_AWAKE;
static unsigned long sleepWakeWindowStart = 0;

void handleSleep() {
  extern volatile bool motionDetected;

  switch (sleepSM) {

    // ── AWAKE: check inactivity timeout ──────────────────────────────────────
    case SLEEP_SM_AWAKE:
      if (!shouldEnterSleep()) return;
      // Transition to sleep
      isSleeping = true;
      setLedColor(0, 0, 0);
      send_data_over_ble("SLEEP_ENTER");
      LOG_INF("[SLEEP] Entering sleep — waiting for wake gesture");
      sleepSM = SLEEP_SM_SLEEPING;
      break;

    // ── SLEEPING: yield CPU, watch for motion, run state machine ─────────────
    case SLEEP_SM_SLEEPING:
      // FIX: If BLE reconnects while we are sleeping, wake immediately.
      // The user picked up the device and connected the app — no wake gesture needed.
      if (Device_Connect_Status) {
        isSleeping = false;
        updateActivity();   // restart inactivity timer from now
        sleepSM = SLEEP_SM_AWAKE;
        LOG_INF("[SLEEP] BLE reconnected — waking automatically");
        send_data_over_ble("SLEEP_WAKE");
        // LED_loop();
        return;
      }
      // Low-power yield: lets BLE stack and SoftDevice service their tasks.
      // __WFI() here is safe because we return immediately after; the next
      // loop() tick re-enters BLE_loop() which services bleuart normally.
      __WFI();

      // Gyro-based wake fallback (in case HW IMU interrupt is not wired)
      if (!motionDetected) {
        float wx = readSmoothedGyroX();
        float wy = readSmoothedGyroY();
        float wz = readSmoothedGyroZ();
        if ((fabsf(wx) + fabsf(wy) + fabsf(wz)) >= MOTION_DETECT_THRESHOLD) {
          motionDetected = true;
        }
      }
      if (!motionDetected) return;   // nothing to evaluate this tick
      motionDetected = false;

      // Motion detected — open a 2s window to confirm the wake gesture
      gestureState       = GESTURE_IDLE;
      stateEntryTime     = k_uptime_get();
      sleepWakeWindowStart = k_uptime_get();
      sleepSM = SLEEP_SM_WAKING;
      break;

    // ── WAKING: run state machine tick-by-tick until gesture or timeout ───────
    case SLEEP_SM_WAKING: {
      extern bool Primary_Up_Secondary_Down_Tertiary_Up;
      updateGestureStateMachine();

      bool timedOut = (k_uptime_get() - sleepWakeWindowStart) >= 2000;
      bool wakeConfirmed = (gestureState == GESTURE_DEBOUNCE && Primary_Up_Secondary_Down_Tertiary_Up);

      if (wakeConfirmed) {
        // Successful wake
        gestureState = GESTURE_IDLE;
        isSleeping   = false;
        send_data_over_ble("SLEEP_WAKE");
        updateActivity();
        LOG_INF("[SLEEP] Wake gesture confirmed — resuming");
        // NOTE: Battery_percentage() intentionally NOT called here to avoid
        // its 1-second blocking delay() on the wake path. LED_loop() will
        // update the battery indicator on the next normal loop tick.
        // LED_loop();
        sleepSM = SLEEP_SM_AWAKE;
      } else if (timedOut) {
        // No wake gesture in window — go back to sleeping
        gestureState = GESTURE_IDLE;
        sleepSM = SLEEP_SM_SLEEPING;
      }
      break;
    }
  }
}


void main_loop() {
  handleSleep();
  // BLE_loop();
  Starting_Message();
  // LED_loop();

  static unsigned long last3DSampleTime = 0;
  static unsigned long recording_start_time = 0;
  static bool wasConnected = false;
  static unsigned long lastConnectedLog = 0;
  static unsigned long connectedSeconds = 0;
  const unsigned long sampleInterval = 20; // ms (50Hz)
  // const unsigned long recording_duration = 5000; // 5 seconds

  if (!Device_Connect_Status && wasConnected) {
    LOG_INF("Device is not connected "); // move to next line after carriage-return status updates
    wasConnected = false;
    lastConnectedLog = 0;
    connectedSeconds = 0;
  }

  if (Device_Connect_Status == true && !Starting_Message_Flag) {
    if (!wasConnected) {
      wasConnected = true;
      lastConnectedLog = k_uptime_get();
      connectedSeconds = 0;
      LOG_INF("[INFO] Connected\n");
    }
    unsigned long nowConn = k_uptime_get();
    if (nowConn - lastConnectedLog >= 10000) {
      connectedSeconds += 10;
      lastConnectedLog = nowConn;
      LOG_INF("[INFO] Connected %lus", connectedSeconds);
    }

    LOG_INF(" I am connected\n");
    if (use3DGestures) {
      unsigned long now = k_uptime_get();

      // Initialize recording start time on first loop
      if (recording_start_time == 0) {
        recording_start_time = now;
        LOG_INF("[3D] ⏺ Recording timer started\n");
      }

      // Sample at 50Hz
      if (now - last3DSampleTime >= sampleInterval) {


        sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_ACCEL_XYZ);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_X, &accel_x_out);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_Y, &accel_y_out);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_Z, &accel_z_out);

        sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_GYRO_XYZ);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_X, &gyro_x_out);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Y, &gyro_y_out);
        sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_GYRO_Z, &gyro_z_out);

        float ax = sensor_value_to_double(&accel_x_out);
        float ay = sensor_value_to_double(&accel_y_out);
        float az = sensor_value_to_double(&accel_z_out);
        float gx = sensor_value_to_double(&gyro_x_out);
        float gy = sensor_value_to_double(&gyro_y_out);
        float gz = sensor_value_to_double(&gyro_z_out);

        record3DImuSample(ax, ay, az, gx, gy, gz);

        // Pulse LED during recording to show activity (optional visual feedback)
        static bool ledState = false;
        if (imu3DCount % 25 == 0) { // Pulse every ~0.5s (25 samples at 50Hz)
          ledState = !ledState;
          setLedColor(0, ledState ? 255 : 128, ledState ? 255 : 128); // Pulse cyan
        }

        // Only send LIVE data if explicitly enabled (to prevent BLE flooding)
        if (send3DLiveData) {
          char buf[80];
          snprintf(buf, sizeof(buf), "LIVE,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                   (long int)now, (double)ax, (double)ay, (double)az, (double)gx, (double)gy, (double)gz);
          // bleuart.print(buf);
          LOG_WRN("\n...Sending data on NUS...\n");
        }

        last3DSampleTime = now;
      }

      // Check if buffer is full (auto-stop to prevent overflow)
      if (imu3DCount >= MAX_3D_SAMPLES) {
        LOG_INF("[3D] ⚠ Buffer full - auto-stopping recording");
        end3DGestureRecording();
        use3DGestures = false;
        recording_start_time = 0;
        send_data_over_ble("3D_BUFFER_FULL\n");
        LOG_WRN("\n...Sending data on NUS...\n");
      }

      k_msleep(2);
    } else {
      LOG_INF("use3DGestures is FALSE");
      // Reset recording timer when not in 3D mode
      recording_start_time = 0;

      if (Gesture_Input[0] == 'G' && Gesture_Input[1] == 'C')
      {
        LOG_INF("Triggering Rugbee_Gesture()");
        // Rugbee_Gesture() delegates to updateGestureStateMachine() — non-blocking.
        Rugbee_Gesture();
        // No delay needed: debounce is handled inside the state machine.
                // FIX (Bug 4): reset inactivity timer whenever the gesture engine is active.
        // Previously updateActivity() was only called inside sm_confirm() (confirmed
        // gestures) so the 60s sleep timer fired even during active gesture sessions.
        if (gestureState != GESTURE_IDLE) updateActivity();

      }
      else if (Gesture_Input[0] == 'M' && Gesture_Input[1] == 'C')
      {
        updateActivity(); // Mark activity in mouse mode (active use)
        Rugbee_Mouse();
      }
      // DEBUG: printGestureValues(); // Uncomment to enable continuous gyro logging
    }
    
  }
}