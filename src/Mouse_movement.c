#include "Mouse_movement.h"

LOG_MODULE_REGISTER(Mouse_Movement);

// // Mouse_movement.h  -- replace your existing Rugbee_Mouse implementation

// #ifndef MOUSE_MOVEMENT_H
// #define MOUSE_MOVEMENT_H

// tune these values
#define MOUSE_DEADZONE       0.08f   // ignore small noise under this (0.08 works with your ~0.15 readings)
#define MOUSE_SENSITIVITY    40.0f   // multiplier to map tilt to pixels per report (tune 20..80)
#define MOUSE_MAX_STEP       25      // clamp per-report movement (1..127)
#define MOUSE_REPORT_DELAY   20      // ms between movement reports (lower = smoother, more reports)

static float smoothedX = 0.0f;
static float smoothedY = 0.0f;
static const float SMOOTH_ALPHA = 0.25f; // 0..1, higher = faster response

void Rugbee_Mouse()
{
    
    sensor_sample_fetch_chan(lsm6dsl_dev, SENSOR_CHAN_ACCEL_XYZ);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_X, &accel_x_out);
    sensor_channel_get(lsm6dsl_dev, SENSOR_CHAN_ACCEL_Y, &accel_y_out);
    
    float x = sensor_value_to_double(&accel_x_out);
    float y = sensor_value_to_double(&accel_y_out);
    
    LOG_INF("[MOUSE] AccelX: %.2f\n", (double)x);
    LOG_INF("[MOUSE] AccelY: %.2f\n", (double)y);

    // Mouse movement (keep as is) - will use MOVE_STEP = 100 from Gesture_Status.h
    if ((double)y > 0.2) {
    LOG_INF("[MOUSE] RIGHT...\n");
    // blehid.mouseMove(MOVE_STEP, 0);    // Right
  }
  if ((double)y < -0.2) {
    LOG_INF("[MOUSE] LEFT...\n");
    // blehid.mouseMove(-MOVE_STEP, 0);  // Left
  }
  if ((double)x > 0.2) {
    LOG_INF("[MOUSE] UP...\n");
    // blehid.mouseMove(0, -MOVE_STEP);   // Up
  }
  if ((double)x < -0.2) {
    LOG_INF("[MOUSE] DOWN...\n");
    // blehid.mouseMove(0, MOVE_STEP);   // Down
  }

  // Mouse click using gesture flags
  if (Primary_Up_Secondary_Right) {
    // blehid.mouseButtonPress(1);   // Left click down
    // delay(50);
    // blehid.mouseButtonRelease();  // Left click up
    LOG_INF("[MOUSE] Left Click by Gesture!\n");
    Primary_Up_Secondary_Right = false; // Reset flag
  }

  if (Primary_Up_Secondary_Left) {
    // blehid.mouseButtonPress(2);   // Right click down
    // delay(50);
    // blehid.mouseButtonRelease();  // Right click up
    LOG_INF("[MOUSE] Right Click by Gesture!\n");
    Primary_Up_Secondary_Left = false; // Reset flag
  }

  k_msleep(100);  // Adjust for sensitivity
  return;
}

// #endif // MOUSE_MOVEMENT_H
