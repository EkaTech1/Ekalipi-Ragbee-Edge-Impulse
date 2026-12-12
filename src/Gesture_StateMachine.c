// Gesture_StateMachine.c
// Non-blocking, event-driven gesture state machine.
// Replaces all blocking while() loops in Primary/Secondary/Tertiary/Quaternary_Gesture.h.
//
// Call updateGestureStateMachine() once per main_loop() tick.
// It reads smoothed gyro values, manages state transitions, and sends BLE gesture messages —
// all without blocking the main loop for more than ~1 ms per call.
//
// Timing is controlled by three developer-configurable constants in Variable.h:
//   GESTURE_CONFIRM_WINDOW_MS   (default 300)
//   GESTURE_TILT_WINDOW_MS      (default 1000)
//   GESTURE_DEBOUNCE_MS         (default 500)

#include "Gesture_StateMachine.h"

// ── Fix 1: Required in every .c file that uses LOG_INF/LOG_WRN/LOG_ERR ──────
#define LOG_MODULE_NAME gesture_sm
LOG_MODULE_REGISTER(LOG_MODULE_NAME, LOG_LEVEL_DBG);


uint16_t GESTURE_CONFIRM_WINDOW_MS =  500; // Window after primary trigger to wait for secondary gesture
uint16_t GESTURE_COMBO_WINDOW_MS   =  700; // Per-step window for secondary/tertiary/quaternary states
uint16_t GESTURE_TILT_WINDOW_MS    = 1500; // Confirmation window for Tilt gestures (hold + return-to-neutral)
uint16_t GESTURE_DEBOUNCE_MS       =  650; // Post-gesture lockout; absorbs wrist rebound after compound chains

// ── Fix 3: Extern declarations for variables defined in other files ──────────
extern bool   tiltNeutralReached;
extern unsigned long tiltNeutralTime;
extern bool   pendingModeChange;
extern unsigned long modeChangeSentTime;

// ── Fix 2: In C, enum tags need the 'enum' keyword ──────────────────────────
enum GestureState gestureState = GESTURE_IDLE;

// updateActivity() and setLedColor() are defined in the main .c
void updateActivity(void);
void setLedColor(int r, int g, int b);

// Gesture-fail visual cue state (non-blocking).
unsigned long smFailLedUntil = 0;
static const unsigned long SM_FAIL_LED_MS = 2000;
// Cross-direction guard for tilt secondaries (ms). Lower to 300 for faster chaining.
static const unsigned long TILT_CROSS_GUARD_MS = 250;

static void sm_emit_gesture_fail(unsigned long now) {
    LOG_INF("[SM] Gesture failed (timeout/no final match)");
    send_data_over_ble((uint8_t *)"GESTURE_FAIL");
    smFailLedUntil = now + SM_FAIL_LED_MS;
    setLedColor(255, 0, 0);
}

// ─────────────────────────────────────────────────────────────────────────────
// Internal helpers
// ─────────────────────────────────────────────────────────────────────────────

// ── Fix 5: Use fabsf() for float operands to avoid double-promotion warnings ─
static inline bool sm_posZ(float sz) { return sz >=  Z_threshold; }
static inline bool sm_negZ(float sz) { return sz <= -Z_threshold; }
static inline bool sm_posY(float sy) { return sy >=  Y_threshold; }
static inline bool sm_negY(float sy) { return sy <= -Y_threshold; }
static inline bool sm_posX(float sx) { return sx >=  X_threshold; }
static inline bool sm_negX(float sx) { return sx <= -X_threshold; }

#ifndef TILT_X_POLARITY
#define TILT_X_POLARITY 1.0f
#endif

static inline bool sm_posX_tilt(float sx) { return (sx * TILT_X_POLARITY) >=  X_threshold * 0.85f; }
static inline bool sm_negX_tilt(float sx) { return (sx * TILT_X_POLARITY) <= -X_threshold * 0.85f; }

static inline bool sm_domY(float sy, float sx, float sz) {
    return fabsf(sy) >= fabsf(sx) * 0.60f && fabsf(sy) >= fabsf(sz) * 0.60f;
}
static inline bool sm_domZ(float sz, float sx, float sy) {
    return fabsf(sz) >= fabsf(sx) * 0.60f && fabsf(sz) >= fabsf(sy) * 0.60f;
}
static inline bool sm_domX(float sx, float sy, float sz) {
    return fabsf(sx) >= fabsf(sy) * 0.60f && fabsf(sx) >= fabsf(sz) * 0.60f;
}

// Chain-specific hold timers
static unsigned long smHoldRightDown     = 0;
static unsigned long smHoldRightUp       = 0;
static unsigned long smHoldRightLeft     = 0;
static unsigned long smHoldTertiaryRight = 0;
static unsigned long smHoldTertiaryLeft  = 0;
static unsigned long smHoldQuaternaryDown = 0;
static unsigned long smHoldQuaternaryUp   = 0;

// ── Fix 2: sm_transition parameter uses 'enum GestureState' ─────────────────
static void sm_transition(enum GestureState newState, unsigned long now) {
    gestureState       = newState;
    stateEntryTime     = now;
    tiltNeutralReached = false;
    tiltNeutralTime    = 0;
    smHoldRightDown = smHoldRightUp = smHoldRightLeft = 0;
    smHoldTertiaryRight = smHoldTertiaryLeft = 0;
    smHoldQuaternaryDown = smHoldQuaternaryUp = 0;
}

static int gestureIdToIndex(const char *gestureId) {
    if (gestureId[0] == 'G' && gestureId[1] != '\0') {
        int num = atoi(&gestureId[1]);
        if (num >= 1) return num - 1;
    }
    return -1;
}

// Confirm a directional gesture: check mask, send BLE message, enter DEBOUNCE.
// The state machine always traverses through PRIMARY/SECONDARY/TERTIARY/QUATERNARY
// states so that compound-gesture chains (e.g. G47) can complete.  Only the final
// confirmed output is gated here against the received binary mask.
static void sm_confirm(const char* gestureId, unsigned long now) {
  if (gestureId[0] != '\0') {
    int idx = gestureIdToIndex(gestureId);
    bool allowed = (idx < 0) || isGestureEnabled(idx);

    // Diagnostic: when G01 is confirmed, print runtime mask state and check
    if (gestureId[0]=='G' && strcmp(gestureId, "G01") == 0) {
      LOG_INF("[DBG] G01 check: current_mode= %d", current_mode);
      LOG_INF("[DBG] G01 check: phone_mode_gesture_mask= %s", phone_mode_gesture_mask);
      LOG_INF("[DBG] G01 check: isGestureEnabled(0)= %d", isGestureEnabled(0));
    }
    // Block all gestures except G19 (Up-Down-Up) while sleeping.
    // Log only the first occurrence per gesture per sleep session to avoid
    // flooding the serial monitor with thousands of identical lines.
    if (isSleeping && !(gestureId[0]=='G' && strcmp(gestureId, "G19")==0)) {
      static char lastSleepBlockId[8] = "";
      static unsigned long lastSleepBlockTime = 0;
      unsigned long nowLog = k_uptime_get();
      // Print at most once per 5 seconds per gesture to keep log readable
      if (strcmp(gestureId, lastSleepBlockId) != 0 || (nowLog - lastSleepBlockTime) > 5000) {
        strncpy(lastSleepBlockId, gestureId, sizeof(lastSleepBlockId) - 1);
        lastSleepBlockTime = nowLog;
        LOG_INF("[SLEEP] Blocked: %s", gestureId);
      }
      return;
    }
    if (allowed) {
      // Execute any local action that should only occur on confirmed gestures.
      if (gestureId[0]=='G' && strcmp(gestureId, "G04") == 0) {
        Mobile_Screen_Right_Movement();
      }
      if (gestureId[0]=='G' && strcmp(gestureId, "G03") == 0) {
        Mobile_Screen_Left_Movement();
      }
      if (gestureId[0]=='G' && strcmp(gestureId, "G12") == 0) {
        Mobile_Screen_Back_Movement();
      }
      Gesture_Message(gestureId);
      send_data_over_ble(Gesture_Val);
      LOG_INF("[GESTURE] %s", gestureId);
    } else {
      LOG_INF("[GESTURE] Masked: %s", gestureId);
    }
  } else {
    // Empty confirm indicates the gesture path timed out or did not resolve
    // to a valid final gesture; emit a local + BLE failure indication.
    sm_emit_gesture_fail(now);
  }
  gestureState   = GESTURE_DEBOUNCE;
  stateEntryTime = now;
  tiltNeutralReached = false;
  tiltNeutralTime    = 0;
  updateActivity();
}


static void sm_confirm_mode_change(const char *gestureId,
                                   void (*modeChangeFn)(void),
                                   const char *bleModeCmd,
                                   unsigned long now) {
    int idx      = gestureIdToIndex(gestureId);
    bool allowed = (idx < 0) || isGestureEnabled(idx);
    // NOTE: Previously mode-change gestures (G05, G06, G08) were always allowed
    // regardless of the received mask to ensure users could switch modes even if
    // that specific gesture was masked out. This override has been removed so
    // masks now fully control whether a mode-change gesture can trigger. If you
    // want the old behavior, re-enable the override or add a configuration flag.

    if (!allowed) {
        LOG_INF("[SM] Blocked by mask: %s", gestureId);
        gestureState       = GESTURE_DEBOUNCE;
        stateEntryTime     = now;
        tiltNeutralReached = false;
        tiltNeutralTime    = 0;
        updateActivity();
        return;
    }

    LOG_INF("[SM] sm_confirm_mode_change: gestureId= %s", gestureId);
    LOG_INF(", bleModeCmd= %s", bleModeCmd);
    Gesture_Message((char *)gestureId);
    send_data_over_ble(Gesture_Val);
    LOG_INF("[SM] Mode-change gesture confirmed: %s", gestureId);

    LOG_INF("[DEBUG] Calling modeChangeFn() for cmd: %s", bleModeCmd);
    modeChangeFn();
    // Send the CORRECT mode-request command (HGMS, HGMRL, HGMCA, HGMT, etc.)
    // Previously this was hardcoded to "HGMCA" which always asked the app for
    // the Phone Mode mask, causing every mode-change gesture to be overridden
    // back to Phone Mode when the app replied with MASK:97.
  

    send_data_over_ble((uint8_t *)bleModeCmd);
    LOG_INF("[SM] Sent BLE mode command: %s", bleModeCmd);

    // ── Set the matching waiting_for_* flag so bt_receive_cb in main.c
    //    captures the response into the right buffer, and so
    //    GESTURE_MODE_CHANGE_PENDING knows which buffer to poll. ──────────
    if (strcmp(bleModeCmd, "HGMRL") == 0) {
        waiting_for_hgmrl_response = true;
        hgmrl_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMS") == 0) {
        waiting_for_hgms_response = true;
        hgms_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMCA") == 0) {
        waiting_for_hgmca_response = true;
        hgmca_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMP") == 0) {
        waiting_for_hgmp_response = true;
        hgmp_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMRU") == 0) {
        waiting_for_hgmru_response = true;
        hgmru_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMNL") == 0) {
        waiting_for_hgmru_response = true;   // reuse HGMRU slot for numeric
        hgmru_response_ready       = false;
    } else if (strcmp(bleModeCmd, "HGMT") == 0) {
        waiting_for_hgmp_response = true;    // reuse HGMP slot for testing
        hgmp_response_ready       = false;
    }

    pendingModeChange  = true;
    modeChangeSentTime = now;
    gestureState       = GESTURE_MODE_CHANGE_PENDING;
    stateEntryTime     = now;
    tiltNeutralReached = false;
    tiltNeutralTime    = 0;
    updateActivity();
}

// ─────────────────────────────────────────────────────────────────────────────
// Main state machine — call once per main_loop() tick
// ─────────────────────────────────────────────────────────────────────────────
void updateGestureStateMachine() {
  updateSmoothedGyro(); // get latest sensor values
  float sx = readSmoothedGyroX();
  float sy = readSmoothedGyroY();
  float sz = readSmoothedGyroZ();
  unsigned long now     = (unsigned long)k_uptime_get();
  unsigned long elapsed = now - stateEntryTime;

  // Keep fail LED visible briefly without blocking; LED_loop will regain control
  // when this window expires.
  if (smFailLedUntil != 0) {
    if (now < smFailLedUntil) {
      setLedColor(255, 0, 0);
    } else {
      smFailLedUntil = 0;
    }
  }

  LOG_INF("Current gestureState - %d", gestureState);

  switch (gestureState) {

    // LOG_INF("Current gestureState - %d", gestureState);

    // ─────────────────────────────────────────────────────────────────────
    case GESTURE_IDLE: {
      // Onset gating to suppress false positives when stationary:
      // 1) motion must cross baseline threshold
      // 2) if motion is not very strong, require dynamic change from prior sample
      // 3) require short consecutive qualification before accepting a primary
      static float prevSx = 0.0f, prevSy = 0.0f, prevSz = 0.0f;
      static uint8_t motionArmCount = 0;
      float motionMag = fabsf(sx) + fabsf(sy) + fabsf(sz);
      float deltaMag = fabsf(sx - prevSx) + fabsf(sy - prevSy) + fabsf(sz - prevSz);
      prevSx = sx; prevSy = sy; prevSz = sz;

      if (motionMag < MOTION_DETECT_THRESHOLD) {
        motionArmCount = 0;
        return;
      }

      const float strongMotionGate = MOTION_DETECT_THRESHOLD * 3.0f;
      const float onsetDeltaGate   = 16.0f;
      bool onsetQualified = (motionMag >= strongMotionGate) || (deltaMag >= onsetDeltaGate);
      if (!onsetQualified) {
        motionArmCount = 0;
        return;
      }

      if (motionArmCount < 3) motionArmCount++;
      if (motionArmCount < 2) return;

      // Per-primary stability trackers (static — persist across ticks)
      static unsigned long stabT_Up = 0;   
      static float stabV_Up = 0;
      static unsigned long stabT_Dn = 0;   
      static float stabV_Dn = 0;
      static unsigned long stabT_Lt = 0;   
      static float stabV_Lt = 0;
      static unsigned long stabT_Rt = 0;   
      static float stabV_Rt = 0;
      static unsigned long stabT_TL = 0;   
      static float stabV_TL = 0;
      static unsigned long stabT_TR = 0;   
      static float stabV_TR = 0;

      // Require the intended axis to dominate cross-axis components before entering a primary state.
      // This suppresses idle jitter and tiny wrist tremors from being interpreted as valid gestures.
      const float dom = 1.15f;

      // UP: Y- with X gate; Z absolute gate removed — dominance ratio alone (1.15x) suppresses
      // false UP when RIGHT is primary. Removing the gate allows compound Up+Right (G13) to
      // enter GESTURE_P_UP correctly when sy clearly dominates sz.
        if (sm_negY(sy) && fabsf(sy) >= fabsf(sz) * dom && fabsf(sy) >= fabsf(sx) * dom
          && fabsf(sx) < X_threshold * 0.6f
          && validateGestureStability(sy, Y_threshold, &stabT_Up, &stabV_Up, 100)) {
        if (isGestureEnabled(0)) Mobile_Screen_Scroll_Up();
        sm_transition(GESTURE_P_UP, now);
        motionArmCount = 0;
        stabT_Dn = stabT_Lt = stabT_Rt = stabT_TL = stabT_TR = 0;
        return;
      }
      if (!sm_negY(sy)) stabT_Up = 0;

      // DOWN: Y+ with Z gate
        if (sm_posY(sy) && fabsf(sy) >= fabsf(sz) * dom && fabsf(sy) >= fabsf(sx) * dom
          && fabsf(sz) < Z_threshold * 0.5f
          && validateGestureStability(sy, Y_threshold, &stabT_Dn, &stabV_Dn, 100)) {
        if (isGestureEnabled(1)) Mobile_Screen_Scroll_Down();
        sm_transition(GESTURE_P_DOWN, now);
        motionArmCount = 0;
        stabT_Up = stabT_Lt = stabT_Rt = stabT_TL = stabT_TR = 0;
        return;
      }
      if (!sm_posY(sy)) stabT_Dn = 0;

      // LEFT: Z+ with Y and X gates
        if (sm_posZ(sz) && fabsf(sz) >= fabsf(sy) * dom && fabsf(sz) >= fabsf(sx) * dom
          && fabsf(sy) < Y_threshold * 0.7f && fabsf(sx) < X_threshold * 0.6f
          && validateGestureStability(sz, Z_threshold, &stabT_Lt, &stabV_Lt, 100)) {
        if (isGestureEnabled(2)) Mobile_Screen_Left_Movement();
        sm_transition(GESTURE_P_LEFT, now);
        motionArmCount = 0;
        stabT_Up = stabT_Dn = stabT_Rt = stabT_TL = stabT_TR = 0;
        return;
      }
      if (!sm_posZ(sz)) stabT_Lt = 0;

      // RIGHT: Z- with Y gate
      // Gate relaxed to 75% of Y_threshold (was 50%) — real wrist swings produce some Y cross-axis,
      // especially in elderly/young users. Dominance of Z over Y is still guaranteed by sm_negZ().
        if (sm_negZ(sz) && fabsf(sz) >= fabsf(sy) * dom && fabsf(sz) >= fabsf(sx) * dom
          && fabsf(sy) < Y_threshold * 0.75f
          && validateGestureStability(sz, Z_threshold, &stabT_Rt, &stabV_Rt, 60)) {
        if (isGestureEnabled(3)) Mobile_Screen_Right_Movement();
        sm_transition(GESTURE_P_RIGHT, now);
        motionArmCount = 0;
        stabT_Up = stabT_Dn = stabT_Lt = stabT_TL = stabT_TR = 0;
        return;
      }
      if (!sm_negZ(sz)) stabT_Rt = 0;

      // TILT RIGHT: sign depends on TILT_X_POLARITY (check before Left)
      // Further relaxed for real-user reliability: lower X trigger and wider cross-axis tolerance.
        if (sm_posX_tilt(sx) && fabsf(sx) >= fabsf(sy) * dom && fabsf(sx) >= fabsf(sz) * dom
          && fabsf(sy) < Y_threshold * 1.0f && fabsf(sz) < Z_threshold * 1.0f
          && validateGestureStability(sx, X_threshold * 0.85f, &stabT_TR, &stabV_TR, 50)) {
        // Mode-switch tilt gestures must stay reachable regardless of current mask.
        sm_transition(GESTURE_P_TILT_RIGHT, now);
        motionArmCount = 0;
        stabT_Up = stabT_Dn = stabT_Lt = stabT_Rt = stabT_TL = 0;
        return;
      }
      if (!sm_posX_tilt(sx)) stabT_TR = 0;

      // TILT LEFT: sign depends on TILT_X_POLARITY.
      // Further relaxed for real-user reliability: lower X trigger and wider cross-axis tolerance.
        if (sm_negX_tilt(sx) && fabsf(sx) >= fabsf(sy) * dom && fabsf(sx) >= fabsf(sz) * dom
          && fabsf(sy) < Y_threshold * 1.0f && fabsf(sz) < Z_threshold * 1.0f
          && validateGestureStability(sx, X_threshold * 0.85f, &stabT_TL, &stabV_TL,570)) {
        // Mode-switch tilt gestures must stay reachable regardless of current mask.
        sm_transition(GESTURE_P_TILT_LEFT, now);
        motionArmCount = 0;
        stabT_Up = stabT_Dn = stabT_Lt = stabT_Rt = stabT_TR = 0;
        return;
      }
      if (!sm_negX_tilt(sx)) stabT_TL = 0;

      break;
    }

    // ─────────────────────────────────────────────────────────────────────
    case GESTURE_DEBOUNCE:
      // Require sustained settle before re-arming IDLE.
      // A single quiet sample can occur between rebound oscillations and cause false re-entry.
      static unsigned long debounceSettleStart = 0;
      if (elapsed >= GESTURE_DEBOUNCE_MS) {
        // Exit debounce only after wrist motion settles; this prevents rebound
        // from re-entering IDLE and creating accidental primary (often G03/G04).
        float settleMag = fabsf(sx) + fabsf(sy) + fabsf(sz);
        if (settleMag < MOTION_DETECT_THRESHOLD * 0.75f) {
          if (debounceSettleStart == 0) debounceSettleStart = now;
          if ((now - debounceSettleStart) >= 120) {
            gestureState   = GESTURE_IDLE;
            stateEntryTime = now;
            debounceSettleStart = 0;
          }
        } else {
          debounceSettleStart = 0;
        }
      }
      // Debounce recovery timeout: force reset if stuck >3s
      if (elapsed > 3000) {
        LOG_INF("[GESTURE] Debounce force reset");
        gestureState = GESTURE_IDLE;
        stateEntryTime = now;
        debounceSettleStart = 0;
      }
      return;

    // ─────────────────────────────────────────────────────────────────────
    // Non-blocking BLE response wait (replaces 2-second blocking wait)
    case GESTURE_MODE_CHANGE_PENDING: {
      // modeChangeResponseReceived is set by processReceivedMessage() when a hex mask
      // arrives. We CANNOT read bleuart.available() here because BLE_loop() already
      // consumed all incoming data before updateGestureStateMachine() is called.
      if (modeChangeResponseReceived) {
        modeChangeResponseReceived = false;
        pendingModeChange = false;
        gestureState      = GESTURE_DEBOUNCE;
        stateEntryTime    = now;
        return;
      }
      if (elapsed >= 2000) {   // 2-second timeout
        modeChangeResponseReceived = false;
        pendingModeChange = false;
        gestureState      = GESTURE_DEBOUNCE;
        stateEntryTime    = now;
      }
      return;
    }

    // ─────────────────────────────────────────────────────────────────────
    // PRIMARY STATES
    // Dead-zone: 50 ms before checking secondaries (prevents wrist-rebound cross-fire)
    // ─────────────────────────────────────────────────────────────────────

    case GESTURE_P_UP:
      // Dead-zone reduced 50ms→30ms so slow users don't miss the secondary window.
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) {
        // Motion-pending guard: if the user is still actively moving they may be chaining a
        // secondary — extend up to 250ms. If they've come to rest, confirm immediately so
        // single-gesture latency is unaffected.
        float _m = fabsf(sx) + fabsf(sy) + fabsf(sz);
        if (_m >= MOTION_DETECT_THRESHOLD * 0.5f && elapsed < GESTURE_CONFIRM_WINDOW_MS + 250) break;
        sm_confirm("G01", now); return;
      }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_RIGHT, now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_DOWN,  now); return; }
      }
      break;

    case GESTURE_P_DOWN:
      // Dead-zone reduced 50ms→30ms so any-age user can chain into secondary in time.
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) {
        float _m = fabsf(sx) + fabsf(sy) + fabsf(sz);
        if (_m >= MOTION_DETECT_THRESHOLD * 0.5f && elapsed < GESTURE_CONFIRM_WINDOW_MS + 250) break;
        sm_confirm("G02", now); return;
      }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_RIGHT, now); return; }
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_UP,    now); return; }
      }
      break;

    case GESTURE_P_LEFT:
      // Dead-zone reduced 50ms→30ms so any-age user can chain into secondary in time.
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) {
        float _m = fabsf(sx) + fabsf(sy) + fabsf(sz);
        if (_m >= MOTION_DETECT_THRESHOLD * 0.5f && elapsed < GESTURE_CONFIRM_WINDOW_MS + 250) break;
        sm_confirm("G03", now); return;
      }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_UP,    now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_DOWN,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_RIGHT:
      // GESTURE_CONFIRM_WINDOW_MS (500ms) gives time to start the secondary move.
      // Dead-zone reduced 50ms→30ms so slow users moving through the chain don't miss the window.
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) {
        float _m = fabsf(sx) + fabsf(sy) + fabsf(sz);
        if (_m >= MOTION_DETECT_THRESHOLD * 0.5f && elapsed < GESTURE_CONFIRM_WINDOW_MS + 250) break;
        sm_confirm("G04", now); return;
      }
      if (elapsed >= 45) {
        // Check DOWN first with a short hold and loose dominance to avoid accidental RIGHT->UP grabs.
        bool downCandidate = sm_posY(sy) && (fabsf(sy) >= fabsf(sz) * 0.55f);
        if (downCandidate) {
          if (smHoldRightDown == 0) smHoldRightDown = now;
          if ((now - smHoldRightDown) >= 45) { sm_transition(GESTURE_P_RIGHT_S_DOWN, now); return; }
        } else {
          smHoldRightDown = 0;
        }

        bool upCandidate = sm_negY(sy) && (fabsf(sy) >= fabsf(sz) * 0.70f);
        if (upCandidate) {
          if (smHoldRightUp == 0) smHoldRightUp = now;
          if ((now - smHoldRightUp) >= 50) { sm_transition(GESTURE_P_RIGHT_S_UP, now); return; }
        } else {
          smHoldRightUp = 0;
        }

        bool leftCandidate = sm_posZ(sz) && (fabsf(sz) >= fabsf(sy) * 0.70f);
        if (leftCandidate) {
          if (smHoldRightLeft == 0) smHoldRightLeft = now;
          if ((now - smHoldRightLeft) >= 50) { sm_transition(GESTURE_P_RIGHT_S_LEFT, now); return; }
        } else {
          smHoldRightLeft = 0;
        }
      }
      break;

    // Tilt Left: wait for neutral then check secondary; confirm G05 at window timeout
    case GESTURE_P_TILT_LEFT:
      if (elapsed >= GESTURE_TILT_WINDOW_MS) {
        sm_confirm_mode_change("G05", Change_To_Roman_lowercase_keyboard_Mode, "HGMRL", now);
        return;
      }
      // Neutral threshold raised (65% -> 70%): wrist oscillation after a left tilt must cross
      // closer to true center before declaring neutral, preventing premature arm.
      if (!tiltNeutralReached && fabsf(sx) < X_threshold * 0.70f) {
        tiltNeutralReached = true;
        tiltNeutralTime    = now;
      }
      // 100ms dead zone from state entry before accepting any secondary.
      // 700ms cross-direction guard (was 400ms): after a left tilt the wrist naturally overshoots
      // slightly positive; 400ms was short enough that this resting position triggered false
      // TILT_RIGHT branch. 700ms ensures only a deliberate second tilt fires the cross path.
      if (tiltNeutralReached && elapsed >= 50) {
        if (sm_negX_tilt(sx)) {
          sm_transition(GESTURE_P_TILT_LEFT_S_TILT_LEFT, now);
          return;
        }
        if (sm_posX_tilt(sx) && (now - tiltNeutralTime) >= TILT_CROSS_GUARD_MS) {
          sm_transition(GESTURE_P_TILT_LEFT_S_TILT_RIGHT, now);
          return;
        }
        else if (sm_posX_tilt(sx)) {
          LOG_INF("[DEBUG] Secondary TILT_RIGHT detected but guard NOT satisfied: sx= %.2f", (double)sx);
        }
      }
      break;

    // Tilt Right: wait for neutral then check secondary; confirm G06 at window timeout
    case GESTURE_P_TILT_RIGHT:
      if (elapsed >= GESTURE_TILT_WINDOW_MS) {
        sm_confirm_mode_change("G06", Change_To_numeric_lowercase_Keyboard_mode, "HGMNL", now);
        return;
      }
      // Neutral threshold raised (65% -> 70%): wrist oscillation after a right tilt must cross
      // closer to true center before declaring neutral, preventing premature arm.
      if (!tiltNeutralReached && fabsf(sx) < X_threshold * 0.70f) {
        tiltNeutralReached = true;
        tiltNeutralTime    = now;
      }
      // 100ms dead zone from state entry before accepting any secondary.
      // 700ms cross-direction guard (was 400ms): after a right tilt the wrist naturally overshoots
      // slightly into the opposite axis; 400ms was short enough that this resting position
      // triggered false TILT_LEFT branch → sm_confirm("") → GESTURE_FAIL instead of G08.
      // 700ms ensures the second tilt must be deliberate, not just wrist-settle noise.
      if (tiltNeutralReached && elapsed >= 50) {
        if (sm_posX_tilt(sx)) {
          sm_transition(GESTURE_P_TILT_RIGHT_S_TILT_RIGHT, now);
          return;
        }
        if (sm_negX_tilt(sx) && (now - tiltNeutralTime) >= TILT_CROSS_GUARD_MS) {
          sm_transition(GESTURE_P_TILT_RIGHT_S_TILT_LEFT, now);
          return;
        }
        else if (sm_negX_tilt(sx)) {
          LOG_INF("[DEBUG] Secondary TILT_LEFT detected but guard NOT satisfied: sx= %.2f", (double)sx);
        }
      }
      break;

    // ─────────────────────────────────────────────────────────────────────
    // SECONDARY STATES
    // Dead-zone: 30 ms before checking tertiaries
    // ─────────────────────────────────────────────────────────────────────

    case GESTURE_P_UP_S_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G15", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_LEFT_T_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_LEFT_T_DOWN, now); return; }
      }
      break;

    case GESTURE_P_UP_S_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G13", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_DOWN, now); return; }
      }
      break;

    case GESTURE_P_UP_S_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user time to complete the Up-Down-Up combo.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_UP_S_DOWN_T_UP, now); return; }
      }
      break;

    case GESTURE_P_DOWN_S_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G16", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_DOWN, now); return; }
      }
      break;

    case GESTURE_P_DOWN_S_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G14", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_DOWN, now); return; }
      }
      break;

    case GESTURE_P_DOWN_S_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user time to complete the Down-Up-Down combo.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      if (elapsed >= 45) {
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_DOWN_S_UP_T_DOWN, now); return; }
      }
      break;

    case GESTURE_P_LEFT_S_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G11", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_UP_T_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_UP_T_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_LEFT_S_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G12", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_LEFT_S_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_LEFT_S_RIGHT_T_LEFT, now); return; }
      }
      break;

    case GESTURE_P_RIGHT_S_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives elderly/young users enough time to reach the tertiary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G09", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_RIGHT_S_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the tertiary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G10", now); return; }
      if (elapsed >= 45) {
        // Prefer intended tertiary RIGHT with hold/dominance to avoid rebound into LEFT branch.
        bool tertiaryRightCandidate = sm_negZ(sz) && (fabsf(sz) >= fabsf(sy) * 0.60f);
        if (tertiaryRightCandidate) {
          if (smHoldTertiaryRight == 0) smHoldTertiaryRight = now;
          if ((now - smHoldTertiaryRight) >= 45) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_RIGHT, now); return; }
        } else {
          smHoldTertiaryRight = 0;
        }

        bool tertiaryLeftCandidate = sm_posZ(sz) && (fabsf(sz) >= fabsf(sy) * 0.70f);
        if (tertiaryLeftCandidate) {
          if (smHoldTertiaryLeft == 0) smHoldTertiaryLeft = now;
          if ((now - smHoldTertiaryLeft) >= 50) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_LEFT, now); return; }
        } else {
          smHoldTertiaryLeft = 0;
        }
      }
      break;

    case GESTURE_P_RIGHT_S_LEFT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("", now); return; }
      if (elapsed >= 45) {
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_RIGHT_S_LEFT_T_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_TILT_LEFT_S_TILT_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { 
        sm_confirm_mode_change("G07", Change_To_Mouse_Mode, "HGMP", now); return; }
      break;

    case GESTURE_P_TILT_LEFT_S_TILT_RIGHT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { 
        sm_confirm_mode_change("G17", Change_To_Roman_uppercase_Keyboard_mode, "HGMRU", now); return; }
      break;

    case GESTURE_P_TILT_RIGHT_S_TILT_RIGHT:
      // G08 triggers Gesture mode change and requests mode mask (HGMS).
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) {
        sm_confirm_mode_change("G08", Change_To_Gesture_Mode, "HGMS", now);
        return;
      }
      break;

    case GESTURE_P_TILT_RIGHT_S_TILT_LEFT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { 
        sm_confirm_mode_change("G18", Change_To_numeric_uppercase_Keyboard_mode, "HGMNU", now); return; }
      break;

    // ─────────────────────────────────────────────────────────────────────
    // TERTIARY STATES  (Up/Down family: next axis = Y; Left/Right family: next axis = Z)
    // Dead-zone: 30 ms before checking quaternaries
    // ─────────────────────────────────────────────────────────────────────

    // Up-Left branch
    case GESTURE_P_UP_S_LEFT_T_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G39", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_LEFT_T_UP_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_LEFT_T_UP_Q_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_UP_S_LEFT_T_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G21", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_LEFT_T_DOWN_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_LEFT_T_DOWN_Q_RIGHT, now); return; }
      }
      break;

    // Up-Right branch
    case GESTURE_P_UP_S_RIGHT_T_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G40", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_UP_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_UP_Q_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_UP_S_RIGHT_T_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G22", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_DOWN_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_UP_S_RIGHT_T_DOWN_Q_RIGHT, now); return; }
      }
      break;

    // Down-Left branch
    case GESTURE_P_DOWN_S_LEFT_T_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G23", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_UP_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_UP_Q_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_DOWN_S_LEFT_T_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G37", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_RIGHT, now); return; }
      }
      break;

    // Down-Right branch
    case GESTURE_P_DOWN_S_RIGHT_T_UP:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G24", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_UP_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_UP_Q_RIGHT, now); return; }
      }
      break;

    case GESTURE_P_DOWN_S_RIGHT_T_DOWN:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G38", now); return; }
      if (elapsed >= 45) {
        if (sm_posZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_LEFT,  now); return; }
        if (sm_negZ(sz) && sm_domZ(sz, sx, sy)) { sm_transition(GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_RIGHT, now); return; }
      }
      break;

    // Left-Up branch
    case GESTURE_P_LEFT_S_UP_T_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G43", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_UP_T_LEFT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_UP_T_LEFT_Q_DOWN, now); return; }
      }
      break;

    case GESTURE_P_LEFT_S_UP_T_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G27", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_UP_T_RIGHT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_UP_T_RIGHT_Q_DOWN, now); return; }
      }
      break;

    // Left-Down branch
    case GESTURE_P_LEFT_S_DOWN_T_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G44", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_DOWN, now); return; }
      }
      break;

    case GESTURE_P_LEFT_S_DOWN_T_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) gives any-age user enough time to start the quaternary move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G28", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_DOWN, now); return; }
      }
      break;

    // Right-Up branch
    case GESTURE_P_RIGHT_S_UP_T_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary DOWN move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G25", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_LEFT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_LEFT_Q_DOWN, now); return; }
      }
      break;

    case GESTURE_P_RIGHT_S_UP_T_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G41", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_DOWN, now); return; }
      }
      break;

    // Right-Down branch
    case GESTURE_P_RIGHT_S_DOWN_T_LEFT:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary UP move.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G26", now); return; }
      if (elapsed >= 45) {
        if (sm_negY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_UP,   now); return; }
        if (sm_posY(sy) && sm_domY(sy, sx, sz)) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_DOWN, now); return; }
      }
      break;

    case GESTURE_P_RIGHT_S_DOWN_T_RIGHT:
      // GESTURE_COMBO_WINDOW_MS (700ms) allows any-age user to reach the quaternary step.
      // Add a small cushion so intended final DOWN can beat G42 fallback.
      if (elapsed >= (GESTURE_COMBO_WINDOW_MS + 180)) { sm_confirm("G42", now); return; }
      if (elapsed >= 45) {
        bool quaternaryDownCandidate = sm_posY(sy) && (fabsf(sy) >= fabsf(sz) * 0.60f);
        if (quaternaryDownCandidate) {
          if (smHoldQuaternaryDown == 0) smHoldQuaternaryDown = now;
          if ((now - smHoldQuaternaryDown) >= 40) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_DOWN, now); return; }
        } else {
          smHoldQuaternaryDown = 0;
        }

        bool quaternaryUpCandidate = sm_negY(sy) && (fabsf(sy) >= fabsf(sz) * 0.70f);
        if (quaternaryUpCandidate) {
          if (smHoldQuaternaryUp == 0) smHoldQuaternaryUp = now;
          if ((now - smHoldQuaternaryUp) >= 45) { sm_transition(GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_UP, now); return; }
        } else {
          smHoldQuaternaryUp = 0;
        }
      }
      break;

    // Special combos (Up-Down-Up = G19, Down-Up-Down = G19, Left-Right-Left = G20, Right-Left-Right = G20)
    case GESTURE_P_UP_S_DOWN_T_UP:
      // Use combo window to allow slower users to complete the special combo (Up-Down-Up).
      extern bool Primary_Up_Secondary_Down_Tertiary_Up;
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) {
        Primary_Up_Secondary_Down_Tertiary_Up = true;
        sm_confirm("G19", now);
        return;
      }
      break;

    case GESTURE_P_DOWN_S_UP_T_DOWN:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G19", now); return; }
      break;

    case GESTURE_P_LEFT_S_RIGHT_T_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G20", now); return; }
      break;

    case GESTURE_P_RIGHT_S_LEFT_T_RIGHT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("G20", now); return; }
      break;

    // ─────────────────────────────────────────────────────────────────────
    // QUATERNARY STATES  (Up/Down family: no further transitions; Left/Right family: no further)
    // ─────────────────────────────────────────────────────────────────────

    // Up-Left-Up branch
    case GESTURE_P_UP_S_LEFT_T_UP_Q_LEFT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("", now); return; }
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) {
          LOG_INF("[DEBUG] Confirming secondary TILT_LEFT after TILT_RIGHT (anticlockwise path)");
          sm_confirm("", now);
          return;
        }
      break;
    case GESTURE_P_UP_S_LEFT_T_UP_Q_RIGHT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Up-Left-Down branch
    case GESTURE_P_UP_S_LEFT_T_DOWN_Q_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_UP_S_LEFT_T_DOWN_Q_RIGHT:    // G29
      // GESTURE_COMBO_WINDOW_MS (700ms): final step — confirms G29.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G29", now); return; }
      break;

    // Up-Right-Up branch
    case GESTURE_P_UP_S_RIGHT_T_UP_Q_LEFT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_UP_S_RIGHT_T_UP_Q_RIGHT:
      if (elapsed >= GESTURE_CONFIRM_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Up-Right-Down branch
    case GESTURE_P_UP_S_RIGHT_T_DOWN_Q_LEFT:    // G30
      // GESTURE_COMBO_WINDOW_MS (700ms): final step — confirms G30.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G30", now); return; }
      break;
    case GESTURE_P_UP_S_RIGHT_T_DOWN_Q_RIGHT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Down-Left-Up branch
    case GESTURE_P_DOWN_S_LEFT_T_UP_Q_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_DOWN_S_LEFT_T_UP_Q_RIGHT:    // G31
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G31", now); return; }
      break;

    // Down-Left-Down branch
    case GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_DOWN_S_LEFT_T_DOWN_Q_RIGHT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Down-Right-Up branch
    case GESTURE_P_DOWN_S_RIGHT_T_UP_Q_LEFT:    // G32
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G32", now); return; }
      break;
    case GESTURE_P_DOWN_S_RIGHT_T_UP_Q_RIGHT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Down-Right-Down branch
    case GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_LEFT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_DOWN_S_RIGHT_T_DOWN_Q_RIGHT:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Left-Up-Left branch
    case GESTURE_P_LEFT_S_UP_T_LEFT_Q_UP:       // G46
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G46", now); return; }
      break;
    case GESTURE_P_LEFT_S_UP_T_LEFT_Q_DOWN:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Left-Up-Right branch
    case GESTURE_P_LEFT_S_UP_T_RIGHT_Q_UP:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_LEFT_S_UP_T_RIGHT_Q_DOWN:    // G33
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G33", now); return; }
      break;

    // Left-Down-Left branch
    case GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_UP:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_LEFT_S_DOWN_T_LEFT_Q_DOWN:   // G48 (+ phone mode change + HGMCA)
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) {
        // In testing mode, keep G48 as detect-only (do not switch away from testing).
        if (current_mode == 92) {
          sm_confirm("G48", now);
        } else {
          sm_confirm_mode_change("G48", Change_To_Phone_Mode, "HGMCA", now);
        }
        return;
      }
      break;

    // Left-Down-Right branch
    case GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_UP:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G34", now); return; }
      break;
    case GESTURE_P_LEFT_S_DOWN_T_RIGHT_Q_DOWN:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Right-Up-Left branch
    case GESTURE_P_RIGHT_S_UP_T_LEFT_Q_UP:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_RIGHT_S_UP_T_LEFT_Q_DOWN:    // G35
      // GESTURE_COMBO_WINDOW_MS (700ms): final step in the 4-move chain — confirms G35.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G35", now); return; }
      break;

    // Right-Up-Right branch
    case GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_UP:     // G45
      // GESTURE_COMBO_WINDOW_MS (700ms): final step — confirms G45.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G45", now); return; }
      break;
    case GESTURE_P_RIGHT_S_UP_T_RIGHT_Q_DOWN:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Right-Down-Left branch
    case GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_UP:    // G36
      // GESTURE_COMBO_WINDOW_MS (700ms): final step in the 4-move chain — confirms G36.
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("G36", now); return; }
      break;
    case GESTURE_P_RIGHT_S_DOWN_T_LEFT_Q_DOWN:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;

    // Right-Down-Right branch
    case GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_UP:
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) { sm_confirm("", now); return; }
      break;
    case GESTURE_P_RIGHT_S_DOWN_T_RIGHT_Q_DOWN:    // G47 (+ Testing mode change + HGMT)
      if (elapsed >= GESTURE_COMBO_WINDOW_MS) {
        // In testing mode, keep G47 as detect-only to avoid redundant mode-change requests.
        if (current_mode == 92) {
          sm_confirm("G47", now);
        } else {
          sm_confirm_mode_change("G47", Change_To_Testing_mode, "HGMT", now);
        }
        return;
      }
      break;

    default:
      // Unknown state — safe fallback
      gestureState   = GESTURE_IDLE;
      stateEntryTime = now;
      break;

}

// Reset the gesture flag if not in the Up-Down-Up tertiary state
extern bool Primary_Up_Secondary_Down_Tertiary_Up;
if (gestureState != GESTURE_P_UP_S_DOWN_T_UP) {
    Primary_Up_Secondary_Down_Tertiary_Up = false;
}
}