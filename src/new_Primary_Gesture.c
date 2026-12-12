#include "new_Primary_Gesture.h"

LOG_MODULE_REGISTER(new_primary_gesture);

// ===================== STATE =====================
new_GestureState new_gestureState = NEW_GESTURE_IDLE;

// ===================== TIMING =====================
static int64_t new_gestureStartTime = 0;
static int64_t lastGestureTime      = 0;
static int64_t firstTiltTime        = 0;
static int64_t leftDownLeftTime = 0;

// ===================== PREVIOUS VALUES =====================
static float prevGyroX = 0;
static float prevGyroY = 0;
static float prevGyroZ = 0;

// ===================== FLAGS =====================
static bool passedNeutralAfterUp    = false;
static bool passedNeutralAfterDown  = false;

static bool passedNeutralAfterRight = false;
static bool passedNeutralAfterLeft  = false;

static bool passedNeutralAfterTilt  = false;

static bool passedNeutralAfterLeft1  = false;
static bool passedNeutralAfterDown_L = false;

static bool passedNeutralAfterRight1 = false;
static bool passedNeutralAfterDown1  = false;
static bool passedNeutralAfterRight2 = false;

static bool passedNeutralAfterLeft2 = false;

// ===================== THRESHOLDS =====================
#define NEUTRAL_Y              30
#define NEUTRAL_Z              25
#define NEUTRAL_X              15

#define MIN_Y                  50
#define MIN_Z                  50
#define MIN_X                  80

#define GESTURE_TIMEOUT_MS     800
#define GESTURE_STEP_TIMEOUT   700
#define MAX_REASONABLE_GYRO    250

#define AXIS_DOMINANCE_MARGIN  15.0f

// ===================== HELPERS =====================
static inline void resetGestureState(void)
{
    new_gestureState = NEW_GESTURE_IDLE;

    passedNeutralAfterUp    = false;
    passedNeutralAfterDown  = false;
    passedNeutralAfterRight = false;
    passedNeutralAfterLeft  = false;
    passedNeutralAfterTilt  = false;

    passedNeutralAfterLeft1  = false;
    passedNeutralAfterDown_L = false;

    passedNeutralAfterRight1 = false;
    passedNeutralAfterDown1  = false;
    passedNeutralAfterRight2 = false;

    passedNeutralAfterLeft2 = false;
}

// ===================== EDGE DETECTION =====================
static bool detectUpEdge(float gyroY) {
    return (prevGyroY > -Y_threshold) && (gyroY <= -Y_threshold);
}

// static bool detectDownEdge(float gyroY) {
//     return (prevGyroY < Y_threshold) && (gyroY >= Y_threshold);
// }

static bool detectRightEdge(float gyroZ) {
    return (prevGyroZ > -Z_threshold) && (gyroZ <= -Z_threshold);
}

// static bool detectLeftEdge(float gyroZ) {
//     return (prevGyroZ < Z_threshold) && (gyroZ >= Z_threshold);
// }

static bool detectTiltRightEdge(float gyroX) {
    return (prevGyroX < X_threshold) && (gyroX >= X_threshold);
}

// ===================== NEUTRAL CHECKS =====================
static inline bool isNeutralX(float x) { return fabsf(x) < NEUTRAL_X; }
static inline bool isNeutralY(float y) { return fabsf(y) < NEUTRAL_Y; }
static inline bool isNeutralZ(float z) { return fabsf(z) < NEUTRAL_Z; }

// ===================== MAIN =====================
void processGestures(void)
{
    updateSmoothedGyro();   // ← single fetch, all axes in sync

    float gyroX = readSmoothedGyroX();
    float gyroY = readSmoothedGyroY();
    float gyroZ = readSmoothedGyroZ();

    int64_t now = k_uptime_get();

    // ===================== COOLDOWN =====================
    if (now - lastGestureTime < 400) {
        prevGyroX = gyroX;
        prevGyroY = gyroY;
        prevGyroZ = gyroZ;
        return;
    }

    // ===================== SANITY FILTER =====================
    bool validX = fabsf(gyroX) < MAX_REASONABLE_GYRO;
    bool validY = fabsf(gyroY) < MAX_REASONABLE_GYRO;
    bool validZ = fabsf(gyroZ) < MAX_REASONABLE_GYRO;

    float absX = fabsf(gyroX);
    float absY = fabsf(gyroY);
    float absZ = fabsf(gyroZ);

    // ===================== AXIS DOMINANCE =====================
    bool xDominant = (absX > absY + AXIS_DOMINANCE_MARGIN) &&
                     (absX > absZ + AXIS_DOMINANCE_MARGIN);
    bool zDominant = (absZ > absY + AXIS_DOMINANCE_MARGIN);
    bool yDominant = (absY > AXIS_DOMINANCE_MARGIN);

    // ===================== EDGE SIGNALS (IDLE entry) =====================
    bool up    = detectUpEdge(gyroY)    && absY > MIN_Y && validY;
    bool down  = (gyroY >= Y_threshold) && absY > MIN_Y && validY;
    bool right = detectRightEdge(gyroZ) && absZ > MIN_Z && validZ;
    bool left  = (gyroZ >= Z_threshold) && absZ > MIN_Z && validZ;
    bool tiltR = detectTiltRightEdge(gyroX) && absX > MIN_X && validX && xDominant;

    // ===================== RELAXED SIGNALS (mid-sequence, no dominance required) =====================
    bool downRelaxed = (gyroY >= Y_threshold) && absY > MIN_Y && validY;
    bool leftRelaxed = (gyroZ >= Z_threshold) && absZ > MIN_Z && validZ;

    // ===================== NEUTRAL SIGNALS =====================
    bool neutralX = isNeutralX(gyroX);
    bool neutralY = isNeutralY(gyroY);
    bool neutralZ = isNeutralZ(gyroZ);

    // ===================== STATE MACHINE =====================
    switch (new_gestureState)
    {
        // ----------------------------------------------------------------
        // IDLE — axis dominance gating prevents cross-axis false triggers
        // ----------------------------------------------------------------
        case NEW_GESTURE_IDLE:
        {
            if (xDominant) {
                if (tiltR && isGestureEnabled(7)) {
                    new_gestureState         = NEW_GESTURE_TILT_1;
                    new_gestureStartTime = now;
                    firstTiltTime        = now;
                    passedNeutralAfterTilt = false;
                }
            }
            else if (zDominant) {
                if (right && (isGestureEnabled(19) || isGestureEnabled(46))) {
                    new_gestureState = NEW_GESTURE_RIGHT_START;
                    new_gestureStartTime = now;
                    passedNeutralAfterRight = false;
                }
                else if (left && isGestureEnabled(43)) {
                    new_gestureState         = NEW_GESTURE_LEFT_1;
                    new_gestureStartTime = now;
                    passedNeutralAfterLeft1 = false;
                }
            }
            else if (yDominant) {
                if (up && isGestureEnabled(18)) {
                    new_gestureState         = NEW_GESTURE_UP_1;
                    new_gestureStartTime = now;
                    passedNeutralAfterUp = false;
                }
            }
            break;
        }

        // ----------------------------------------------------------------
        // NOD: Up → (neutral) → Down → (neutral) → Up
        // ----------------------------------------------------------------
        case NEW_GESTURE_UP_1:
        {
            if (neutralY) passedNeutralAfterUp = true;

            if (passedNeutralAfterUp && down) {
                new_gestureState         = NEW_GESTURE_UP_DOWN;
                new_gestureStartTime = now;
                passedNeutralAfterDown = false;
            }
            else if (now - new_gestureStartTime > GESTURE_STEP_TIMEOUT) {
                resetGestureState();
            }
            break;
        }

        case NEW_GESTURE_UP_DOWN:
        {
            if (neutralY) passedNeutralAfterDown = true;

            if (passedNeutralAfterDown && up) {
                Gesture_Message("G19");
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }

        // ----------------------------------------------------------------
        // RIGHT START → decide between SHAKE and R-D-R-D
        // ----------------------------------------------------------------
        case NEW_GESTURE_RIGHT_START:
        {
            if (neutralZ) passedNeutralAfterRight = true;

            if (passedNeutralAfterRight)
            {
                // PRIORITY: long gesture
                if (downRelaxed && absY > absZ && isGestureEnabled(46)) {
                    new_gestureState = NEW_GESTURE_R_D_2;
                    new_gestureStartTime = now;
                    passedNeutralAfterDown1 = false;
                }
                // fallback: shake
                else if (left && isGestureEnabled(19)) {
                    new_gestureState = NEW_GESTURE_RIGHT_LEFT;
                    new_gestureStartTime = now;
                    passedNeutralAfterLeft = false;
                }
            }
            else if (now - new_gestureStartTime > GESTURE_STEP_TIMEOUT) {
                resetGestureState();
            }
            break;
        }

        // ----------------------------------------------------------------
        // SHAKE: Right → (neutral) → Left → (neutral) → Right
        // ----------------------------------------------------------------

        case NEW_GESTURE_RIGHT_LEFT:
        {
            if (neutralZ) passedNeutralAfterLeft = true;

            if (passedNeutralAfterLeft && right) {
                Gesture_Message("G20");
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }

        // ----------------------------------------------------------------
        // DOUBLE TILT RIGHT: TiltRight → (neutral) → TiltRight
        // ----------------------------------------------------------------
        case NEW_GESTURE_TILT_1:
        {
            if (neutralX) passedNeutralAfterTilt = true;

            if (passedNeutralAfterTilt &&
                tiltR &&
                (now - firstTiltTime > 300))
            {
                Gesture_Message("G08");
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }

        // ----------------------------------------------------------------
        // LEFT → DOWN → LEFT
        // LEFT → DOWN → LEFT → DOWN
        // ----------------------------------------------------------------
        case NEW_GESTURE_LEFT_1:
        {
            if (neutralZ) passedNeutralAfterLeft1 = true;

            if (passedNeutralAfterLeft1 && downRelaxed) {
                new_gestureState         = NEW_GESTURE_LEFT_DOWN;
                new_gestureStartTime = now;
                passedNeutralAfterDown_L = false;
            }
            else if (now - new_gestureStartTime > GESTURE_STEP_TIMEOUT) {
                resetGestureState();
            }
            break;
        }

        case NEW_GESTURE_LEFT_DOWN:
        {
            if (neutralY) passedNeutralAfterDown_L = true;

            if (passedNeutralAfterDown_L && leftRelaxed) {
                // move to intermediate state ALWAYS
                new_gestureState = NEW_GESTURE_LEFT_DOWN_LEFT;
                new_gestureStartTime = now;
                leftDownLeftTime = now;
                passedNeutralAfterLeft2 = false;
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }
        case NEW_GESTURE_LEFT_DOWN_LEFT:
        {
            if (neutralZ) passedNeutralAfterLeft2 = true;

            // If user continues → G48
            if (passedNeutralAfterLeft2 && downRelaxed && isGestureEnabled(48)) {
                Gesture_Message("G48");
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            // If user stops → G44 (after short wait)
            else if ((now - leftDownLeftTime > 250) && isGestureEnabled(43)) {
                Gesture_Message("G44");
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }
        // ----------------------------------------------------------------
        // RIGHT → DOWN → RIGHT → DOWN
        // ----------------------------------------------------------------
        case NEW_GESTURE_R_D_2:
        {
            if (neutralY) passedNeutralAfterDown1 = true;

            bool rightRelaxed = (gyroZ <= -Z_threshold) && validZ;

            if (passedNeutralAfterDown1 && rightRelaxed) {
                new_gestureState = NEW_GESTURE_R_D_3;
                new_gestureStartTime = now;
                passedNeutralAfterRight2 = false;
            }
            else if (now - new_gestureStartTime > GESTURE_STEP_TIMEOUT) {
                resetGestureState();
            }
            break;
        }
        case NEW_GESTURE_R_D_3:
        {
            if (neutralZ) passedNeutralAfterRight2 = true;

            if (passedNeutralAfterRight2 && downRelaxed) {
                Gesture_Message("G47");   // or G46 depending on mapping
                send_data_over_ble(Gesture_Val);
                lastGestureTime = now;
                resetGestureState();
            }
            else if (now - new_gestureStartTime > GESTURE_TIMEOUT_MS) {
                resetGestureState();
            }
            break;
        }
        
    }

    // ===================== UPDATE PREVIOUS =====================
    prevGyroX = gyroX;
    prevGyroY = gyroY;
    prevGyroZ = gyroZ;
}