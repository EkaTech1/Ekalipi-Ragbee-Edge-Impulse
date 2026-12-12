#include "ml_gestures.h"

#define LOG_MODULE_NAME hello_ei
LOG_MODULE_REGISTER(LOG_MODULE_NAME, LOG_LEVEL_INF);

#define LOG_SEPARATOR() LOG_INF("##############################################")

#define RAD_TO_DEG 57.295779513f
#define INFERENCE_STRIDE_SAMPLES 5  /* Slide inference every 5 samples = 100 ms (matches 100ms training stride) */
#define STROKE_LOCKOUT_MS        280 /* Lockout period after an atomic stroke to absorb deceleration */
#define COMBO_WINDOW_MS          850 /* Max wait time for follow-up stroke before confirming lower-tier gesture */
#define DEBOUNCE_MIN_REFRACTORY_MS  350 /* Refractory period after confirming any gesture to absorb hand recoil */
#define DEBOUNCE_STILL_STABLE_MS    100 /* Required continuous stillness duration before re-arming */
#define DEBOUNCE_STILL_GYRO_DPS     45.0f /* Stillness gyro threshold in dps */
#define EARLY_CONFIRM_MIN_MS        500 /* Earliest single-primary confirmation if hand has settled */
#define EARLY_CONFIRM_STILL_GYRO    45.0f /* Stillness gyro threshold in dps for early confirmation */
#define EARLY_CONFIRM_SUSTAIN_MS    140 /* Required continuous stillness duration before early confirmation */
#define SLEEP_INACTIVITY_TIMEOUT_MS 30000 /* 30 seconds of stillness before entering sleep mode */

#define SAMPLES_PER_FRAME        EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME /* 6 axes */
#define BUFFER_TOTAL_FRAMES      340 /* 340 * 6 = 2040 floats, strictly frame-aligned multiple of 6 */
#define BUFFER_FLOAT_SIZE        (BUFFER_TOTAL_FRAMES * SAMPLES_PER_FRAME)

BUILD_ASSERT(EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE <= BUFFER_FLOAT_SIZE,
	"Size of data buffer is smaller than input window size");

static struct {
	float data[BUFFER_FLOAT_SIZE];
	size_t current_index;
} sample_buffer;

/* inference_cnt points to the start of the current sliding window in the circular buffer */
static size_t inference_cnt = 0;

/* Inactivity timestamp for 5-second idle sleep mode */
int64_t last_activity_time_ms = 0;

extern EI_IMPULSE_ERROR run_classifier(signal_t *signal, ei_impulse_result_t *result, bool debug);

/* --------------------------------------------------------------------------
 * Window Dynamics: computes peak angular velocity (dps), signed peak axes,
 * and accel range (m/s2) across the 6-axis frame: [ax, ay, az, gx, gy, gz]
 * -------------------------------------------------------------------------- */
static float get_window_dynamics(float *out_max_gyro, float *out_max_accel,
                                 float *out_peak_gx, float *out_peak_gy, float *out_peak_gz)
{
	size_t count = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
	const size_t buffer_size = BUFFER_FLOAT_SIZE;
	const size_t step = SAMPLES_PER_FRAME; /* 6 axes */
	float max_gyro = 0.0f;
	float peak_gx = 0.0f, peak_gy = 0.0f, peak_gz = 0.0f;
	float min_ax = 1000.0f, max_ax = -1000.0f;
	float min_ay = 1000.0f, max_ay = -1000.0f;
	float min_az = 1000.0f, max_az = -1000.0f;

	for (size_t s = 0; s < count; s++) {
		size_t idx = (inference_cnt + s * step) % buffer_size;
		float ax = sample_buffer.data[idx + 0];
		float ay = sample_buffer.data[idx + 1];
		float az = sample_buffer.data[idx + 2];
		float gx = sample_buffer.data[idx + 3];
		float gy = sample_buffer.data[idx + 4];
		float gz = sample_buffer.data[idx + 5];

		if (ax < min_ax) min_ax = ax;
		if (ax > max_ax) max_ax = ax;
		if (ay < min_ay) min_ay = ay;
		if (ay > max_ay) max_ay = ay;
		if (az < min_az) min_az = az;
		if (az > max_az) max_az = az;

		float g_mag = fabsf(gx);
		if (fabsf(gy) > g_mag) g_mag = fabsf(gy);
		if (fabsf(gz) > g_mag) g_mag = fabsf(gz);
		if (g_mag > max_gyro) {
			max_gyro = g_mag;
			peak_gx = gx;
			peak_gy = gy;
			peak_gz = gz;
		}
	}

	float range_ax = max_ax - min_ax;
	float range_ay = max_ay - min_ay;
	float range_az = max_az - min_az;
	float max_accel_range = range_ax;
	if (range_ay > max_accel_range) max_accel_range = range_ay;
	if (range_az > max_accel_range) max_accel_range = range_az;

	if (out_max_gyro) *out_max_gyro = max_gyro;
	if (out_max_accel) *out_max_accel = max_accel_range;
	if (out_peak_gx) *out_peak_gx = peak_gx;
	if (out_peak_gy) *out_peak_gy = peak_gy;
	if (out_peak_gz) *out_peak_gz = peak_gz;

	return max_gyro;
}

/* --------------------------------------------------------------------------
 * Recent Gyro Dynamics: scans only the latest N samples (e.g. 15 samples = 300 ms)
 * to resolve directional polarity of the CURRENT stroke in flight, preventing
 * high-energy past strokes in the 800 ms sliding window from corrupting polarity.
 * -------------------------------------------------------------------------- */
static void get_recent_gyro_dynamics(size_t recent_count, float *out_peak_gy, float *out_peak_gz)
{
	size_t count = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
	const size_t buffer_size = BUFFER_FLOAT_SIZE;
	const size_t step = SAMPLES_PER_FRAME; /* 6 axes */
	if (recent_count > count) {
		recent_count = count;
	}
	size_t start_s = count - recent_count;
	float max_mag_y = 0.0f;
	float peak_gy = 0.0f;
	float max_mag_z = 0.0f;
	float peak_gz = 0.0f;

	for (size_t s = start_s; s < count; s++) {
		size_t idx = (inference_cnt + s * step) % buffer_size;
		float gy = sample_buffer.data[idx + 4];
		float gz = sample_buffer.data[idx + 5];

		if (fabsf(gy) > max_mag_y) {
			max_mag_y = fabsf(gy);
			peak_gy = gy;
		}
		if (fabsf(gz) > max_mag_z) {
			max_mag_z = fabsf(gz);
			peak_gz = gz;
		}
	}

	if (out_peak_gy) *out_peak_gy = peak_gy;
	if (out_peak_gz) *out_peak_gz = peak_gz;
}

static void print_inference_result(const ei_impulse_result_t *result, uint32_t duration_us)
{
	float max_gyro = 0.0f, max_accel = 0.0f;
	float peak_gx = 0.0f, peak_gy = 0.0f, peak_gz = 0.0f;
	get_window_dynamics(&max_gyro, &max_accel, &peak_gx, &peak_gy, &peak_gz);

	LOG_INF("=== Window Dynamics ===: Max Gyro=%.1f dps [gx=%.1f, gy=%.1f, gz=%.1f], Accel Range=%.1f m/s2",
		(double)max_gyro, (double)peak_gx, (double)peak_gy, (double)peak_gz, (double)max_accel);
	LOG_INF("=== Classification Probs ===");
	for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
		LOG_INF("  %s => %.4f", result->classification[i].label,
			(double)result->classification[i].value);
	}
	LOG_INF("Inference: %u us (DSP: %lld us, NN: %lld us)",
		duration_us, result->timing.dsp_us, result->timing.classification_us);
	LOG_SEPARATOR();
}

static void print_model_info(void)
{
	LOG_INF("=== Edge Impulse 6-Axis Model Info ===");
	LOG_INF("Raw samples per frame : %d (ax, ay, az, gx, gy, gz)", EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME);
	LOG_INF("Raw sample count      : %d (Window: %d ms)", EI_CLASSIFIER_RAW_SAMPLE_COUNT,
		(int)(EI_CLASSIFIER_RAW_SAMPLE_COUNT * (1000 / EI_CLASSIFIER_FREQUENCY)));
	LOG_INF("DSP input frame size  : %d floats", EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);
	LOG_INF("Frequency             : %d Hz", EI_CLASSIFIER_FREQUENCY);
	LOG_INF("Label count           : %d", EI_CLASSIFIER_LABEL_COUNT);
	LOG_SEPARATOR();
}

static void clear_sample_buffer(void)
{
	memset(sample_buffer.data, 0, sizeof(sample_buffer.data));
	sample_buffer.current_index = 0;
	inference_cnt = 0;
}

/* Flush all samples in the circular buffer to the current resting baseline (zero gyro)
 * to instantly quench trailing echoes and prevent phantom re-triggering.
 * Bounds-safe: BUFFER_FLOAT_SIZE is an exact multiple of SAMPLES_PER_FRAME.
 */
static void flush_sample_buffer_to_idle(float ax, float ay, float az)
{
	for (size_t i = 0; i < BUFFER_FLOAT_SIZE; i += SAMPLES_PER_FRAME) {
		sample_buffer.data[i + 0] = ax;
		sample_buffer.data[i + 1] = ay;
		sample_buffer.data[i + 2] = az;
		sample_buffer.data[i + 3] = 0.0f;
		sample_buffer.data[i + 4] = 0.0f;
		sample_buffer.data[i + 5] = 0.0f;
	}
}

static void collect_frame(float ax, float ay, float az, float gx, float gy, float gz)
{
	if (sample_buffer.current_index + SAMPLES_PER_FRAME > BUFFER_FLOAT_SIZE) {
		sample_buffer.current_index = 0;
	}
	sample_buffer.data[sample_buffer.current_index + 0] = ax;
	sample_buffer.data[sample_buffer.current_index + 1] = ay;
	sample_buffer.data[sample_buffer.current_index + 2] = az;
	sample_buffer.data[sample_buffer.current_index + 3] = gx;
	sample_buffer.data[sample_buffer.current_index + 4] = gy;
	sample_buffer.data[sample_buffer.current_index + 5] = gz;
	sample_buffer.current_index += SAMPLES_PER_FRAME;
	if (sample_buffer.current_index >= BUFFER_FLOAT_SIZE) {
		sample_buffer.current_index = 0;
	}
}

static int get_samples_from_buffer(size_t offset, size_t length, float *out_ptr)
{
	__ASSERT_NO_MSG(length <= BUFFER_FLOAT_SIZE);
	__ASSERT_NO_MSG(out_ptr != NULL);

	const size_t buffer_size = BUFFER_FLOAT_SIZE;
	const size_t start_index = (inference_cnt + offset) % buffer_size;
	const size_t end_index = start_index + length;

	if (end_index <= buffer_size) {
		memcpy(out_ptr, sample_buffer.data + start_index,
			length * sizeof(float));
	} else {
		const size_t first_part_len = buffer_size - start_index;
		const size_t second_part_len = length - first_part_len;
		memcpy(out_ptr, sample_buffer.data + start_index,
		       first_part_len * sizeof(float));
		memcpy(out_ptr + first_part_len, sample_buffer.data,
		       second_part_len * sizeof(float));
	}
	return 0;
}

static EI_IMPULSE_ERROR run_ei_classification(ei_impulse_result_t *ei_result, size_t window_size)
{
	signal_t features_signal = {
		.get_data = get_samples_from_buffer,
		.total_length = window_size
	};
	return run_classifier(&features_signal, ei_result,
			      IS_ENABLED(CONFIG_HELLO_EI_DEBUG_MODE));
}

/* --------------------------------------------------------------------------
 * Multi-Tier Sequence State Machine
 * Assembles Atomic Strokes into Primary -> Secondary -> Tertiary -> Quaternary
 * -------------------------------------------------------------------------- */
enum GestureTierState {
	TIER_IDLE = 0,
	TIER_DEBOUNCE_WAIT_STILL,
	/* Primary (Single Stroke) */
	TIER_UP,                 /* G01 pending */
	TIER_DOWN,               /* G02 pending */
	TIER_LEFT,               /* G03 pending */
	TIER_RIGHT,              /* G04 pending */
	/* Secondary (Two Strokes) */
	TIER_UP_RIGHT,           /* G13 pending */
	TIER_UP_LEFT,            /* G15 pending */
	TIER_UP_DOWN,            /* G19 Nod pending */
	TIER_DOWN_RIGHT,         /* G14 pending */
	TIER_DOWN_LEFT,          /* G16 pending */
	TIER_LEFT_UP,            /* G11 pending */
	TIER_LEFT_DOWN,          /* G12 pending */
	TIER_RIGHT_UP,           /* G09 pending */
	TIER_RIGHT_DOWN,         /* G10 pending */
	TIER_LEFT_RIGHT,         /* G20 Shake pending */
	/* Tertiary (Three Strokes) */
	TIER_UP_RIGHT_DOWN,      /* G22 pending */
	TIER_UP_LEFT_DOWN,       /* G21 pending */
	TIER_DOWN_RIGHT_UP,      /* G24 pending */
	TIER_DOWN_LEFT_UP,       /* G23 pending */
	TIER_LEFT_UP_RIGHT,      /* G27 pending */
	TIER_LEFT_DOWN_RIGHT,    /* G28 pending */
	TIER_RIGHT_UP_LEFT,      /* G25 pending */
	TIER_RIGHT_DOWN_LEFT,    /* G26 pending */
	TIER_LEFT_DOWN_LEFT,     /* G44 pending */
	TIER_RIGHT_DOWN_RIGHT,   /* G42 pending */
	TIER_DOWN_LEFT_DOWN,     /* G37 pending */
	TIER_DOWN_RIGHT_DOWN,    /* G38 pending */
	TIER_UP_LEFT_UP,         /* G39 pending */
	TIER_UP_RIGHT_UP,        /* G40 pending */
	TIER_RIGHT_UP_RIGHT,     /* G41 pending */
	TIER_LEFT_UP_LEFT        /* G43 pending */
};

static enum GestureTierState current_tier = TIER_IDLE;
static int64_t tier_entry_time_ms = 0;
static int64_t debounce_entry_time_ms = 0;
static int64_t debounce_settle_start_ms = 0;
static int64_t primary_still_start_ms = 0;
static int64_t tertiary_still_start_ms = 0;

static int gestureIdToIndex(const char *gestureId)
{
	if (gestureId != NULL && gestureId[0] == 'G' && gestureId[1] != '\0') {
		int num = atoi(&gestureId[1]);
		if (num >= 1) return num - 1;
	}
	return -1;
}

/* Helper: Confirm gesture, send BLE notification, and enter post-gesture stillness debounce */
static void confirm_gesture(const char *ble_msg, const char *log_title, float ax, float ay, float az, int64_t now_ms)
{
	/* Format clean 3-character gesture ID (e.g. "G01", "G12") matching Arduino Gesture_Val */
	char g_code[4] = {0};
	if (ble_msg[0] == 'G' && (ble_msg[1] >= '0' && ble_msg[1] <= '9') && (ble_msg[2] >= '0' && ble_msg[2] <= '9')) {
		g_code[0] = ble_msg[0];
		g_code[1] = ble_msg[1];
		g_code[2] = ble_msg[2];
		g_code[3] = '\0';
	}

	int g_idx = gestureIdToIndex(g_code[0] != '\0' ? g_code : ble_msg);

	/* Check if the device is in sleep mode:
	 * When sleeping, suppress ALL gestures EXCEPT G19 (Nod), which wakes the ring.
	 * The previously selected gesture mode (current_mode) is fully retained.
	 */
	if (isSleeping) {
		if (strcmp(g_code, "G19") == 0) {
			isSleeping = false;
			last_activity_time_ms = now_ms;
			send_data_over_ble((uint8_t *)"SLEEP_WAKE");
			LOG_WRN("*******************************************************************");
			LOG_WRN("*** WAKE CONFIRMED: [ G19: NOD ] -> Resumed previous mode %d ***", current_mode);
			LOG_WRN("*******************************************************************");
			update_battery_led();
		} else {
			LOG_INF("[SLEEP] Gesture %s blocked while sleeping (trigger Nod G19 to wake)", g_code);
		}
		current_tier = TIER_DEBOUNCE_WAIT_STILL;
		debounce_entry_time_ms = now_ms;
		debounce_settle_start_ms = 0;
		primary_still_start_ms = 0;
		tertiary_still_start_ms = 0;
		flush_sample_buffer_to_idle(ax, ay, az);
		return;
	}

	last_activity_time_ms = now_ms;

	/* Mode-change gestures are always permitted so the ring never gets permanently locked in a mode */
	bool is_mode_switch = (strcmp(g_code, "G08") == 0 || strcmp(g_code, "G48") == 0 ||
	                       strcmp(g_code, "G07") == 0 || strcmp(g_code, "G47") == 0 ||
	                       strcmp(g_code, "G05") == 0 || strcmp(g_code, "G06") == 0 ||
	                       strcmp(g_code, "G17") == 0 || strcmp(g_code, "G18") == 0);

	bool allowed = is_mode_switch || (g_idx < 0) || isGestureEnabled(g_idx);

	if (allowed) {
		if (g_code[0] != '\0') {
			send_data_over_ble((uint8_t *)g_code);
		} else {
			send_data_over_ble((uint8_t *)ble_msg);
		}
		LOG_WRN("*******************************************************************");
		LOG_WRN("*** CONFIRMED: [ %s ] ***", log_title);
		LOG_WRN("*******************************************************************");

		/* Mode-change actions matching Arduino sm_confirm_mode_change */
		if (strcmp(g_code, "G08") == 0) {
			Change_To_Gesture_Mode();
			send_data_over_ble((uint8_t *)"HGMS");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G08 triggered mode change -> Gesture Mode (98), sent HGMS");
		} else if (strcmp(g_code, "G48") == 0) {
			Change_To_Phone_Mode();
			send_data_over_ble((uint8_t *)"HGMCA");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G48 triggered mode change -> Phone Mode (97), sent HGMCA");
		} else if (strcmp(g_code, "G07") == 0) {
			Change_To_Mouse_Mode();
			send_data_over_ble((uint8_t *)"HGMP");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G07 triggered mode change -> Mouse Mode (99), sent HGMP");
		} else if (strcmp(g_code, "G47") == 0) {
			Change_To_Testing_mode();
			send_data_over_ble((uint8_t *)"HGMT");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G47 triggered mode change -> Testing Mode (92), sent HGMT");
		} else if (strcmp(g_code, "G05") == 0) {
			Change_To_Roman_lowercase_keyboard_Mode();
			send_data_over_ble((uint8_t *)"HGMRL");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G05 triggered mode change -> Roman Lowercase (96), sent HGMRL");
		} else if (strcmp(g_code, "G06") == 0) {
			Change_To_numeric_lowercase_Keyboard_mode();
			send_data_over_ble((uint8_t *)"HGMNL");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G06 triggered mode change -> Numeric Lowercase (94), sent HGMNL");
		} else if (strcmp(g_code, "G17") == 0) {
			Change_To_Roman_uppercase_Keyboard_mode();
			send_data_over_ble((uint8_t *)"HGMRU");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G17 triggered mode change -> Roman Uppercase (95), sent HGMRU");
		} else if (strcmp(g_code, "G18") == 0) {
			Change_To_numeric_uppercase_Keyboard_mode();
			send_data_over_ble((uint8_t *)"HGMNU");
			pendingModeChange  = true;
			modeChangeSentTime = now_ms;
			LOG_INF("[MODE] G18 triggered mode change -> Numeric Uppercase (93), sent HGMNU");
		}
	} else {
		LOG_INF(">> Masked gesture %s (index %d, mode %d) suppressed by active mask", ble_msg, g_idx, current_mode);
	}

	current_tier = TIER_DEBOUNCE_WAIT_STILL;
	debounce_entry_time_ms = now_ms;
	debounce_settle_start_ms = 0;
	primary_still_start_ms = 0;
	tertiary_still_start_ms = 0;
	flush_sample_buffer_to_idle(ax, ay, az);
}

static void check_combo_timeout(int64_t now_ms, float ax, float ay, float az, float cur_gyro)
{
	if (current_tier == TIER_IDLE) {
		return;
	}

	/* 1. Handle post-gesture debounce & stillness settling */
	if (current_tier == TIER_DEBOUNCE_WAIT_STILL) {
		int64_t elapsed = now_ms - debounce_entry_time_ms;
		/* Minimum refractory lockout to absorb physical deceleration */
		if (elapsed >= DEBOUNCE_MIN_REFRACTORY_MS) {
			/* Require finger stillness (gyro < 45 dps) sustained for 100 ms */
			if (cur_gyro < DEBOUNCE_STILL_GYRO_DPS) {
				if (debounce_settle_start_ms == 0) {
					debounce_settle_start_ms = now_ms;
				} else if ((now_ms - debounce_settle_start_ms) >= DEBOUNCE_STILL_STABLE_MS) {
					LOG_INF(">> Motion settled (gyro=%.1f dps). Re-armed gesture engine to IDLE.",
						(double)cur_gyro);
					current_tier = TIER_IDLE;
					debounce_settle_start_ms = 0;
					primary_still_start_ms = 0;
					tertiary_still_start_ms = 0;
					flush_sample_buffer_to_idle(ax, ay, az);
				}
			} else {
				debounce_settle_start_ms = 0;
			}
		}
		/* Safety timeout: force re-arm after 1200 ms max */
		if (elapsed > 1200) {
			current_tier = TIER_IDLE;
			debounce_settle_start_ms = 0;
			primary_still_start_ms = 0;
			tertiary_still_start_ms = 0;
			flush_sample_buffer_to_idle(ax, ay, az);
		}
		return;
	}

	/* 2. Adaptive early confirmation:
	 * - Single primary flick: confirms early ONLY when the hand has settled into SUSTAINED stillness
	 *   (cur_gyro < EARLY_CONFIRM_STILL_GYRO for >= EARLY_CONFIRM_SUSTAIN_MS and >= EARLY_CONFIRM_MIN_MS elapsed).
	 * - Tertiary combo: 3 strokes already completed. If hand settles into stillness (cur_gyro < 45 dps)
	 *   for >= 120 ms with >= 380 ms in tier, confirm early without waiting full 850 ms combo window.
	 * If the hand is in motion, still_start_ms resets to 0, keeping the window open for combo followers.
	 */
	int64_t elapsed_in_tier = now_ms - tier_entry_time_ms;
	bool can_early_confirm = false;
	if (current_tier == TIER_UP || current_tier == TIER_DOWN ||
	    current_tier == TIER_LEFT || current_tier == TIER_RIGHT) {
		if (cur_gyro < EARLY_CONFIRM_STILL_GYRO) {
			if (primary_still_start_ms == 0) {
				primary_still_start_ms = now_ms;
			} else if ((now_ms - primary_still_start_ms) >= EARLY_CONFIRM_SUSTAIN_MS &&
			           elapsed_in_tier >= EARLY_CONFIRM_MIN_MS) {
				can_early_confirm = true;
			}
		} else {
			primary_still_start_ms = 0;
		}
	} else if (current_tier >= TIER_UP_RIGHT_DOWN && current_tier <= TIER_LEFT_UP_LEFT) {
		/* Tertiary states early stillness confirmation */
		if (cur_gyro < EARLY_CONFIRM_STILL_GYRO) {
			if (tertiary_still_start_ms == 0) {
				tertiary_still_start_ms = now_ms;
			} else if ((now_ms - tertiary_still_start_ms) >= 120 &&
			           elapsed_in_tier >= 380) {
				can_early_confirm = true;
			}
		} else {
			tertiary_still_start_ms = 0;
		}
	} else {
		primary_still_start_ms = 0;
		tertiary_still_start_ms = 0;
	}

	/* Motion-pending guard: If elapsed reached COMBO_WINDOW_MS but user is still actively moving
	 * (cur_gyro > 65 dps), extend up to 1000 ms to avoid cutting off a stroke in flight.
	 */
	if (elapsed_in_tier >= COMBO_WINDOW_MS && !can_early_confirm) {
		if (cur_gyro > 65.0f && elapsed_in_tier < (COMBO_WINDOW_MS + 150)) {
			return;
		}
	}

	/* If timeout window expired or early confirmation threshold reached */
	if (elapsed_in_tier >= COMBO_WINDOW_MS || can_early_confirm) {
		switch (current_tier) {
		case TIER_UP:
			confirm_gesture("G01: UP\n", "G01: UP (Single Primary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN:
			confirm_gesture("G02: DOWN\n", "G02: DOWN (Single Primary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT:
			confirm_gesture("G03: LEFT\n", "G03: LEFT (Single Primary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT:
			confirm_gesture("G04: RIGHT\n", "G04: RIGHT (Single Primary)", ax, ay, az, now_ms);
			break;

		case TIER_UP_RIGHT:
			confirm_gesture("G13: UP-RIGHT\n", "G13: UP-RIGHT (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_UP_LEFT:
			confirm_gesture("G15: UP-LEFT\n", "G15: UP-LEFT (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_RIGHT:
			confirm_gesture("G14: DOWN-RIGHT\n", "G14: DOWN-RIGHT (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_LEFT:
			confirm_gesture("G16: DOWN-LEFT\n", "G16: DOWN-LEFT (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_UP:
			confirm_gesture("G11: LEFT-UP\n", "G11: LEFT-UP (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_DOWN:
			confirm_gesture("G12: LEFT-DOWN\n", "G12: LEFT-DOWN (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_UP:
			confirm_gesture("G09: RIGHT-UP\n", "G09: RIGHT-UP (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_DOWN:
			confirm_gesture("G10: RIGHT-DOWN\n", "G10: RIGHT-DOWN (Secondary)", ax, ay, az, now_ms);
			break;
		case TIER_UP_DOWN:
			confirm_gesture("G19: NOD\n", "G19: NOD (Up-Down)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_RIGHT:
			confirm_gesture("G20: SHAKE\n", "G20: SHAKE (Left-Right)", ax, ay, az, now_ms);
			break;

		case TIER_UP_RIGHT_DOWN:
			confirm_gesture("G22: UP-RIGHT-DOWN\n", "G22: UP-RIGHT-DOWN (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_UP_LEFT_DOWN:
			confirm_gesture("G21: UP-LEFT-DOWN\n", "G21: UP-LEFT-DOWN (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_RIGHT_UP:
			confirm_gesture("G24: DOWN-RIGHT-UP\n", "G24: DOWN-RIGHT-UP (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_LEFT_UP:
			confirm_gesture("G23: DOWN-LEFT-UP\n", "G23: DOWN-LEFT-UP (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_UP_RIGHT:
			confirm_gesture("G27: LEFT-UP-RIGHT\n", "G27: LEFT-UP-RIGHT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_DOWN_RIGHT:
			confirm_gesture("G28: LEFT-DOWN-RIGHT\n", "G28: LEFT-DOWN-RIGHT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_UP_LEFT:
			confirm_gesture("G25: RIGHT-UP-LEFT\n", "G25: RIGHT-UP-LEFT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_DOWN_LEFT:
			confirm_gesture("G26: RIGHT-DOWN-LEFT\n", "G26: RIGHT-DOWN-LEFT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_DOWN_LEFT:
			confirm_gesture("G44: LEFT-DOWN-LEFT\n", "G44: LEFT-DOWN-LEFT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_DOWN_RIGHT:
			confirm_gesture("G42: RIGHT-DOWN-RIGHT\n", "G42: RIGHT-DOWN-RIGHT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_LEFT_DOWN:
			confirm_gesture("G37: DOWN-LEFT-DOWN\n", "G37: DOWN-LEFT-DOWN (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_DOWN_RIGHT_DOWN:
			confirm_gesture("G38: DOWN-RIGHT-DOWN\n", "G38: DOWN-RIGHT-DOWN (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_UP_LEFT_UP:
			confirm_gesture("G39: UP-LEFT-UP\n", "G39: UP-LEFT-UP (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_UP_RIGHT_UP:
			confirm_gesture("G40: UP-RIGHT-UP\n", "G40: UP-RIGHT-UP (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_RIGHT_UP_RIGHT:
			confirm_gesture("G41: RIGHT-UP-RIGHT\n", "G41: RIGHT-UP-RIGHT (Tertiary)", ax, ay, az, now_ms);
			break;
		case TIER_LEFT_UP_LEFT:
			confirm_gesture("G43: LEFT-UP-LEFT\n", "G43: LEFT-UP-LEFT (Tertiary)", ax, ay, az, now_ms);
			break;

		default:
			current_tier = TIER_IDLE;
			flush_sample_buffer_to_idle(ax, ay, az);
			break;
		}
	}
}

/* Helper: Detect if an incoming stroke is an immediate duplicate of the stroke
 * that established the current tier (tail window leakage across primary, secondary, and tertiary states).
 */
static bool is_duplicate_tail_stroke(enum GestureTierState tier, const char *label)
{
	bool is_up = (strcmp(label, "up") == 0 || strcmp(label, "UP") == 0);
	bool is_down = (strcmp(label, "down") == 0 || strcmp(label, "DOWN") == 0);
	bool is_left = (strcmp(label, "left") == 0 || strcmp(label, "LEFT") == 0);
	bool is_right = (strcmp(label, "right") == 0 || strcmp(label, "RIGHT") == 0);

	switch (tier) {
	/* Primary */
	case TIER_UP:               return is_up;
	case TIER_DOWN:             return is_down;
	case TIER_LEFT:             return is_left;
	case TIER_RIGHT:            return is_right;

	/* Secondary */
	case TIER_UP_RIGHT:         return is_right;
	case TIER_UP_LEFT:          return is_left;
	case TIER_UP_DOWN:          return is_down;
	case TIER_DOWN_RIGHT:       return is_right;
	case TIER_DOWN_LEFT:        return is_left;
	case TIER_LEFT_UP:          return is_up;
	case TIER_LEFT_DOWN:        return is_down;
	case TIER_RIGHT_UP:         return is_up;
	case TIER_RIGHT_DOWN:       return is_down;
	case TIER_LEFT_RIGHT:       return is_right;

	/* Tertiary */
	case TIER_UP_RIGHT_DOWN:    return is_down;
	case TIER_UP_LEFT_DOWN:     return is_down;
	case TIER_DOWN_RIGHT_UP:    return is_up;
	case TIER_DOWN_LEFT_UP:     return is_up;
	case TIER_LEFT_UP_RIGHT:    return is_right;
	case TIER_LEFT_DOWN_RIGHT:  return is_right;
	case TIER_RIGHT_UP_LEFT:    return is_left;
	case TIER_RIGHT_DOWN_LEFT:  return is_left;
	case TIER_LEFT_DOWN_LEFT:   return is_left;
	case TIER_RIGHT_DOWN_RIGHT: return is_right;
	case TIER_DOWN_LEFT_DOWN:   return is_down;
	case TIER_DOWN_RIGHT_DOWN:  return is_down;
	case TIER_UP_LEFT_UP:       return is_up;
	case TIER_UP_RIGHT_UP:      return is_up;
	case TIER_RIGHT_UP_RIGHT:   return is_right;
	case TIER_LEFT_UP_LEFT:     return is_left;

	default:
		return false;
	}
}

static bool process_atomic_stroke(const char *label, float conf, int64_t now_ms, float ax, float ay, float az,
                                   float recent_gy, float recent_gz)
{
	/* Ignore all strokes during the post-gesture debounce settling period */
	if (current_tier == TIER_DEBOUNCE_WAIT_STILL) {
		LOG_INF(">> Discarded [%s] during debounce settle window", label);
		return false;
	}

	int64_t elapsed_in_tier = now_ms - tier_entry_time_ms;

	/* Same-axis recoil filter & deliberate opposite stroke distinction:
	 * In single primary states, opposite same-axis motion is natural recoil unless it satisfies
	 * the triple gate for intentional reversal (elapsed >= 220 ms, rate >= 160 dps, dominant axis):
	 *   - UP -> deliberate DOWN (elapsed >= 220 ms, gy >= 160 dps, |gy| > 1.5x |gz|): advances to G19 NOD
	 *   - LEFT -> deliberate RIGHT (elapsed >= 220 ms, gz <= -160 dps, |gz| > 1.5x |gy|): advances to G20 SHAKE
	 * Passive return-to-center motion failing any of these gates is safely dropped as recoil.
	 */
	if (current_tier == TIER_UP && (strcmp(label, "down") == 0 || strcmp(label, "DOWN") == 0)) {
		bool deliberate_nod = (elapsed_in_tier >= 220) && (recent_gy >= 160.0f) &&
				      (fabsf(recent_gy) > 1.5f * fabsf(recent_gz));
		if (!deliberate_nod) {
			LOG_INF(">> Filtered opposite stroke [down] while in TIER_UP (recoil: elapsed=%lld ms, gy=%.1f)",
				elapsed_in_tier, (double)recent_gy);
			return false;
		}
	}
	if (current_tier == TIER_DOWN && (strcmp(label, "up") == 0 || strcmp(label, "UP") == 0)) {
		LOG_INF(">> Filtered opposite stroke [up] while in TIER_DOWN (return-to-neutral recoil)");
		return false;
	}
	if (current_tier == TIER_LEFT && (strcmp(label, "right") == 0 || strcmp(label, "RIGHT") == 0)) {
		bool deliberate_shake = (elapsed_in_tier >= 220) && (recent_gz <= -160.0f) &&
					(fabsf(recent_gz) > 1.5f * fabsf(recent_gy));
		if (!deliberate_shake) {
			LOG_INF(">> Filtered opposite stroke [right] while in TIER_LEFT (recoil: elapsed=%lld ms, gz=%.1f)",
				elapsed_in_tier, (double)recent_gz);
			return false;
		}
	}
	if (current_tier == TIER_RIGHT && (strcmp(label, "left") == 0 || strcmp(label, "LEFT") == 0)) {
		LOG_INF(">> Filtered opposite stroke [left] while in TIER_RIGHT (return-to-neutral recoil)");
		return false;
	}

	/* Discard duplicate stroke matching the current tier's completing stroke (tail window leakage) */
	if (is_duplicate_tail_stroke(current_tier, label)) {
		LOG_INF(">> Discarded duplicate stroke [%s] while already in tier %d (tail window leakage)",
			label, current_tier);
		return false;
	}

	LOG_INF(">>> ATOMIC STROKE: [%s] (conf=%.1f%%) | Current Tier: %d",
		label, (double)(conf * 100.0f), current_tier);

	bool transitioned = false;

	if (strcmp(label, "up") == 0 || strcmp(label, "UP") == 0) {
		if (current_tier == TIER_IDLE) {
			current_tier = TIER_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> [UP] started. Waiting for combo follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT) {
			current_tier = TIER_LEFT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-UP]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT) {
			current_tier = TIER_RIGHT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-UP]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_RIGHT) {
			current_tier = TIER_DOWN_RIGHT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-RIGHT-UP]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_LEFT) {
			current_tier = TIER_DOWN_LEFT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-LEFT-UP]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_LEFT) {
			current_tier = TIER_UP_LEFT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-LEFT-UP]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_RIGHT) {
			current_tier = TIER_UP_RIGHT_UP;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-RIGHT-UP]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_DOWN_RIGHT) {
			confirm_gesture("G34: LEFT-DOWN-RIGHT-UP\n",
					"G34: LEFT-DOWN-RIGHT-UP (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_DOWN_LEFT) {
			confirm_gesture("G36: RIGHT-DOWN-LEFT-UP\n",
					"G36: RIGHT-DOWN-LEFT-UP (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_UP_RIGHT) {
			confirm_gesture("G45: RIGHT-UP-RIGHT-UP\n",
					"G45: RIGHT-UP-RIGHT-UP (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_UP_LEFT) {
			confirm_gesture("G46: LEFT-UP-LEFT-UP\n",
					"G46: LEFT-UP-LEFT-UP (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		}
	} else if (strcmp(label, "right") == 0 || strcmp(label, "RIGHT") == 0) {
		if (current_tier == TIER_IDLE) {
			current_tier = TIER_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> [RIGHT] started. Waiting for combo follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP) {
			current_tier = TIER_UP_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-RIGHT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN) {
			current_tier = TIER_DOWN_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-RIGHT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_UP) {
			current_tier = TIER_LEFT_UP_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-UP-RIGHT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_DOWN) {
			current_tier = TIER_LEFT_DOWN_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-DOWN-RIGHT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_UP) {
			current_tier = TIER_RIGHT_UP_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-UP-RIGHT]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_DOWN) {
			current_tier = TIER_RIGHT_DOWN_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-DOWN-RIGHT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT) {
			current_tier = TIER_LEFT_RIGHT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-RIGHT] (Shake pending). Waiting for settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_LEFT_DOWN) {
			confirm_gesture("G29: UP-LEFT-DOWN-RIGHT\n",
					"G29: UP-LEFT-DOWN-RIGHT (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_LEFT_UP) {
			confirm_gesture("G31: DOWN-LEFT-UP-RIGHT\n",
					"G31: DOWN-LEFT-UP-RIGHT (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		}
	} else if (strcmp(label, "down") == 0 || strcmp(label, "DOWN") == 0) {
		if (current_tier == TIER_IDLE) {
			current_tier = TIER_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> [DOWN] started. Waiting for combo follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP) {
			current_tier = TIER_UP_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-DOWN] (Nod pending). Waiting for settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_RIGHT) {
			current_tier = TIER_UP_RIGHT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-RIGHT-DOWN]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_LEFT) {
			current_tier = TIER_UP_LEFT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-LEFT-DOWN]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT) {
			current_tier = TIER_LEFT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-DOWN]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT) {
			current_tier = TIER_RIGHT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-DOWN]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_LEFT) {
			current_tier = TIER_DOWN_LEFT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-LEFT-DOWN]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_RIGHT) {
			current_tier = TIER_DOWN_RIGHT_DOWN;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-RIGHT-DOWN]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_UP_RIGHT) {
			confirm_gesture("G33: LEFT-UP-RIGHT-DOWN\n",
					"G33: LEFT-UP-RIGHT-DOWN (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_UP_LEFT) {
			confirm_gesture("G35: RIGHT-UP-LEFT-DOWN\n",
					"G35: RIGHT-UP-LEFT-DOWN (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_DOWN_LEFT) {
			confirm_gesture("G48: LEFT-DOWN-LEFT-DOWN\n",
					"G48: LEFT-DOWN-LEFT-DOWN (Quaternary Complete - Phone Mode)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_DOWN_RIGHT) {
			confirm_gesture("G47: RIGHT-DOWN-RIGHT-DOWN\n",
					"G47: RIGHT-DOWN-RIGHT-DOWN (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		}
	} else if (strcmp(label, "left") == 0 || strcmp(label, "LEFT") == 0) {
		if (current_tier == TIER_IDLE) {
			current_tier = TIER_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> [LEFT] started. Waiting for combo follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP) {
			current_tier = TIER_UP_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [UP-LEFT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_DOWN) {
			current_tier = TIER_DOWN_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [DOWN-LEFT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_UP) {
			current_tier = TIER_RIGHT_UP_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-UP-LEFT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_RIGHT_DOWN) {
			current_tier = TIER_RIGHT_DOWN_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [RIGHT-DOWN-LEFT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_UP) {
			current_tier = TIER_LEFT_UP_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-UP-LEFT]. Waiting for follower or settle...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_LEFT_DOWN) {
			current_tier = TIER_LEFT_DOWN_LEFT;
			tier_entry_time_ms = now_ms;
			LOG_INF(">> Combo advanced: [LEFT-DOWN-LEFT]. Waiting for follower...");
			flush_sample_buffer_to_idle(ax, ay, az);
			transitioned = true;
		} else if (current_tier == TIER_UP_RIGHT_DOWN) {
			confirm_gesture("G30: UP-RIGHT-DOWN-LEFT\n",
					"G30: UP-RIGHT-DOWN-LEFT (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		} else if (current_tier == TIER_DOWN_RIGHT_UP) {
			confirm_gesture("G32: DOWN-RIGHT-UP-LEFT\n",
					"G32: DOWN-RIGHT-UP-LEFT (Quaternary Complete)", ax, ay, az, now_ms);
			transitioned = true;
		}
	}

	if (transitioned) {
		primary_still_start_ms = 0;
		tertiary_still_start_ms = 0;
	}

	return transitioned;
}

/* --------------------------------------------------------------------------
 * Tilt / Roll Engine (G05, G06, G07, G08)
 * Operates strictly on the X-axis gyroscope (roll around the longitudinal finger axis).
 * Physically orthogonal to Y (pitch) and Z (yaw) directional strokes.
 * Double-tilt requires BOTH flicks to complete and return to neutral before confirmation.
 * -------------------------------------------------------------------------- */
enum TiltRollState {
	TILT_IDLE = 0,
	TILT_PENDING_LEFT_1,      /* 1st flick left in flight */
	TILT_PENDING_RIGHT_1,     /* 1st flick right in flight */
	TILT_NEUTRAL_AFTER_LEFT,  /* Returned to neutral after 1st left flick, waiting for 2nd or timeout */
	TILT_NEUTRAL_AFTER_RIGHT, /* Returned to neutral after 1st right flick, waiting for 2nd or timeout */
	TILT_PENDING_LEFT_2,      /* 2nd flick left in flight, waiting for return to neutral */
	TILT_PENDING_RIGHT_2      /* 2nd flick right in flight, waiting for return to neutral */
};

static enum TiltRollState tilt_state = TILT_IDLE;
static int64_t tilt_flick_start_ms = 0;
static int64_t tilt_neutral_start_ms = 0;

#define TILT_FLICK_THRESHOLD_DPS    110.0f
#define TILT_NEUTRAL_DPS            45.0f
#define TILT_DOMINANCE_RATIO        1.25f
#define TILT_COMBO_WINDOW_MS        550   /* Relaxed from 450 ms for comfortable human double-flick */
#define TILT_MAX_FLICK_MS           380

static bool process_roll_tilt(int64_t now_ms, float ax, float ay, float az,
                              float gx, float gy, float gz)
{
	/* Only allow tilt when not executing a directional combo and not in debounce */
	if (current_tier != TIER_IDLE) {
		tilt_state = TILT_IDLE;
		return false;
	}

	float mag_x = fabsf(gx);
	float mag_y = fabsf(gy);
	float mag_z = fabsf(gz);

	bool is_dom_x = (mag_x >= TILT_FLICK_THRESHOLD_DPS) &&
	                (mag_x > TILT_DOMINANCE_RATIO * mag_y) &&
	                (mag_x > TILT_DOMINANCE_RATIO * mag_z);

	switch (tilt_state) {
	case TILT_IDLE:
		if (is_dom_x) {
			if (gx < -TILT_FLICK_THRESHOLD_DPS) {
				tilt_state = TILT_PENDING_LEFT_1;
				tilt_flick_start_ms = now_ms;
				LOG_INF(">> Tilt Left flick started (gx=%.1f dps)", (double)gx);
			} else if (gx > TILT_FLICK_THRESHOLD_DPS) {
				tilt_state = TILT_PENDING_RIGHT_1;
				tilt_flick_start_ms = now_ms;
				LOG_INF(">> Tilt Right flick started (gx=%.1f dps)", (double)gx);
			}
		}
		break;

	case TILT_PENDING_LEFT_1:
		if (mag_x < TILT_NEUTRAL_DPS) {
			tilt_state = TILT_NEUTRAL_AFTER_LEFT;
			tilt_neutral_start_ms = now_ms;
			LOG_INF(">> Tilt Left returned to neutral. Waiting for double tilt or confirm...");
		} else if ((now_ms - tilt_flick_start_ms) > TILT_MAX_FLICK_MS) {
			tilt_state = TILT_IDLE;
		}
		break;

	case TILT_NEUTRAL_AFTER_LEFT:
		if (is_dom_x && (gx < -TILT_FLICK_THRESHOLD_DPS)) {
			tilt_state = TILT_PENDING_LEFT_2;
			tilt_flick_start_ms = now_ms;
			LOG_INF(">> Double Tilt Left: 2nd flick started. Waiting for return to neutral...");
			return false;
		}
		if ((now_ms - tilt_neutral_start_ms) >= TILT_COMBO_WINDOW_MS && mag_x < TILT_NEUTRAL_DPS) {
			confirm_gesture("G05: TILT-LEFT\n", "G05: TILT-LEFT", ax, ay, az, now_ms);
			tilt_state = TILT_IDLE;
			return true;
		}
		break;

	case TILT_PENDING_LEFT_2:
		/* Confirm Double Tilt ONLY when 2nd flick finishes and returns to neutral */
		if (mag_x < TILT_NEUTRAL_DPS) {
			confirm_gesture("G07: DOUBLE TILT-LEFT\n", "G07: DOUBLE TILT-LEFT", ax, ay, az, now_ms);
			tilt_state = TILT_IDLE;
			return true;
		} else if ((now_ms - tilt_flick_start_ms) > TILT_MAX_FLICK_MS) {
			tilt_state = TILT_IDLE;
		}
		break;

	case TILT_PENDING_RIGHT_1:
		if (mag_x < TILT_NEUTRAL_DPS) {
			tilt_state = TILT_NEUTRAL_AFTER_RIGHT;
			tilt_neutral_start_ms = now_ms;
			LOG_INF(">> Tilt Right returned to neutral. Waiting for double tilt or confirm...");
		} else if ((now_ms - tilt_flick_start_ms) > TILT_MAX_FLICK_MS) {
			tilt_state = TILT_IDLE;
		}
		break;

	case TILT_NEUTRAL_AFTER_RIGHT:
		if (is_dom_x && (gx > TILT_FLICK_THRESHOLD_DPS)) {
			tilt_state = TILT_PENDING_RIGHT_2;
			tilt_flick_start_ms = now_ms;
			LOG_INF(">> Double Tilt Right: 2nd flick started. Waiting for return to neutral...");
			return false;
		}
		if ((now_ms - tilt_neutral_start_ms) >= TILT_COMBO_WINDOW_MS && mag_x < TILT_NEUTRAL_DPS) {
			confirm_gesture("G06: TILT-RIGHT\n", "G06: TILT-RIGHT", ax, ay, az, now_ms);
			tilt_state = TILT_IDLE;
			return true;
		}
		break;

	case TILT_PENDING_RIGHT_2:
		/* Confirm Double Tilt ONLY when 2nd flick finishes and returns to neutral */
		if (mag_x < TILT_NEUTRAL_DPS) {
			confirm_gesture("G08: DOUBLE TILT-RIGHT\n", "G08: DOUBLE TILT-RIGHT", ax, ay, az, now_ms);
			tilt_state = TILT_IDLE;
			return true;
		} else if ((now_ms - tilt_flick_start_ms) > TILT_MAX_FLICK_MS) {
			tilt_state = TILT_IDLE;
		}
		break;
	}

	return false;
}

/* --------------------------------------------------------------------------
 * Fluid Arc Tracker (G17: Clockwise, G18: Anti-Clockwise)
 * Detects continuous half-circle rainbow/curved sweeps in the vertical motion plane.
 * Velocity continuity floor (speed >= 65 dps without pausing) guarantees that
 * discrete sequential combos (e.g. G27 LEFT-UP-RIGHT) are NEVER swallowed.
 * Confirms cleanly upon reaching completion deceleration (speed < 65 dps or full 160 deg).
 * -------------------------------------------------------------------------- */
static float arc_accum_angle_rad = 0.0f;
static float arc_prev_angle_rad = 0.0f;
static int64_t arc_start_ms = 0;
static bool arc_in_progress = false;

#define ARC_MIN_SPEED_DPS        60.0f    /* Continuous velocity floor (no stops) */
#define ARC_DROP_SPEED_DPS       35.0f    /* Velocity valley that indicates a pause/stop */
#define ARC_MIN_DURATION_MS      180      /* Minimum duration of a valid half-circle arc */
#define ARC_MAX_DURATION_MS      650      /* Maximum duration of a valid half-circle arc */
#define ARC_TRIGGER_ANGLE_RAD    1.85f    /* 106 degrees (1.85 rad) minimum rotation for human arc */
#define ARC_COMPLETE_ANGLE_RAD   2.35f    /* 135 degrees (2.35 rad) full arc completion */

static inline float unwrap_angle_diff(float current, float prev)
{
	float diff = current - prev;
	while (diff > 3.14159265f) diff -= 6.2831853f;
	while (diff < -3.14159265f) diff += 6.2831853f;
	return diff;
}

static bool process_fluid_arc(int64_t now_ms, float ax, float ay, float az,
                              float gx, float gy, float gz)
{
	if (current_tier != TIER_IDLE || tilt_state != TILT_IDLE) {
		arc_in_progress = false;
		arc_accum_angle_rad = 0.0f;
		return false;
	}

	/* Planar angular speed in the vertical motion plane (Pitch Y + Yaw Z) */
	float planar_speed = sqrtf(gy * gy + gz * gz);

	/* If X-axis roll dominates, user is tilting, not drawing in the air */
	if (fabsf(gx) > 1.25f * planar_speed) {
		arc_in_progress = false;
		arc_accum_angle_rad = 0.0f;
		return false;
	}

	/* Instantaneous direction angle in the vertical plane (+gz = LEFT, -gz = RIGHT, -gy = UP, +gy = DOWN) */
	float current_angle = atan2f(-gy, gz);

	if (!arc_in_progress) {
		/* Onset of continuous arc */
		if (planar_speed >= ARC_MIN_SPEED_DPS) {
			arc_in_progress = true;
			arc_start_ms = now_ms;
			arc_prev_angle_rad = current_angle;
			arc_accum_angle_rad = 0.0f;
		}
		return false;
	}

	int64_t elapsed = now_ms - arc_start_ms;

	/* 1. Accumulate unwrapped angular delta for the CURRENT tick first */
	float d_theta = unwrap_angle_diff(current_angle, arc_prev_angle_rad);
	arc_prev_angle_rad = current_angle;
	if (fabsf(d_theta) < 1.2f) {
		arc_accum_angle_rad += d_theta;
	}

	/* 2. Check for completion:
	 * Once human half-circle threshold is reached (>= 106 deg) and hand begins natural deceleration (speed < 60 dps),
	 * or if full 135 deg arc completion is achieved: confirm cleanly at the natural pause!
	 */
	if (elapsed >= ARC_MIN_DURATION_MS) {
		bool qualified_cw  = (arc_accum_angle_rad >= ARC_TRIGGER_ANGLE_RAD);
		bool qualified_acw = (arc_accum_angle_rad <= -ARC_TRIGGER_ANGLE_RAD);

		if (qualified_cw || qualified_acw) {
			bool at_finish = (planar_speed < ARC_MIN_SPEED_DPS) ||
			                 (fabsf(arc_accum_angle_rad) >= ARC_COMPLETE_ANGLE_RAD);
			if (at_finish) {
				if (qualified_cw) {
					confirm_gesture("G17: CLOCKWISE\n", "G17: CLOCKWISE (Half-Circle Arc)", ax, ay, az, now_ms);
				} else {
					confirm_gesture("G18: ANTI-CLOCKWISE\n", "G18: ANTI-CLOCKWISE (Half-Circle Arc)", ax, ay, az, now_ms);
				}
				arc_in_progress = false;
				arc_accum_angle_rad = 0.0f;
				return true;
			}
		}
	}

	/* 3. If planar speed drops below valley threshold before qualifying, or arc timed out:
	 * Reset arc tracker cleanly so normal directional strokes continue without sample loss.
	 */
	if (planar_speed < ARC_DROP_SPEED_DPS || elapsed > ARC_MAX_DURATION_MS) {
		arc_in_progress = false;
		arc_accum_angle_rad = 0.0f;
		return false;
	}

	return false;
}

/* --------------------------------------------------------------------------
 * Main Real-Time Inference Loop
 * -------------------------------------------------------------------------- */
int ml_gesture_test(void)
{
	int err;

	/* 1. Turn on the IMU Power Regulator */
	const struct device *const regulator = DEVICE_DT_GET(DT_PATH(lsm6ds3tr_c_en));
	if (!device_is_ready(regulator)) {
		LOG_ERR("LSM6DS3TR_C regulator device not ready");
		return -ENODEV;
	}
	err = regulator_enable(regulator);
	if (err < 0) {
		LOG_ERR("Failed to enable IMU regulator: %d", err);
		return err;
	}
	LOG_INF("IMU Regulator enabled successfully");
	k_msleep(100);

	/* 2. Retrieve and verify the IMU device */
	const struct device *const imu_dev = DEVICE_DT_GET_ONE(st_lsm6dsl);
	if (!device_is_ready(imu_dev)) {
		LOG_ERR("IMU sensor device is not ready");
		return -ENODEV;
	}
	LOG_INF("IMU sensor device is ready");

	print_model_info();
	clear_sample_buffer();

	struct sensor_value accel_x, accel_y, accel_z;
	struct sensor_value gyro_x, gyro_y, gyro_z;

	size_t total_samples_collected = 0;
	size_t samples_since_last_inference = 0;
	int64_t last_idle_log_ms = 0;
	int64_t last_stroke_time_ms = 0;

	/* Delay in ms to match EI_CLASSIFIER_FREQUENCY (50 Hz = 20 ms) */
	int sample_delay_ms = 1000 / EI_CLASSIFIER_FREQUENCY;
	if (sample_delay_ms == 0) {
		sample_delay_ms = 20;
	}

	LOG_INF("Starting real-time 6-axis inference loop (50 Hz, stride %d samples = %d ms)...",
		INFERENCE_STRIDE_SAMPLES, INFERENCE_STRIDE_SAMPLES * sample_delay_ms);
	LOG_SEPARATOR();

	while (1) {
		int64_t loop_start_ms = k_uptime_get();

		/* 0. Service non-blocking startup handshake if BLE is connected and handshake is pending */
		if (Device_Connect_Status && Starting_Message_Flag) {
			Starting_Message();
			last_activity_time_ms = loop_start_ms;
		} else if (Device_Connect_Status && !Starting_Message_Flag) {
			/* Service periodic battery monitor (every 60s) once connected and handshake complete */
			Battery_percentage_periodic();
		}

		/* Always maintain battery / charging / sleep LED state */
		update_battery_led();

		/* 1. Fetch both Accelerometer and Gyroscope */
		err = sensor_sample_fetch_chan(imu_dev, SENSOR_CHAN_ACCEL_XYZ);
		if (err < 0) {
			LOG_ERR("Error fetching accelerometer: %d", err);
		}
		err = sensor_sample_fetch_chan(imu_dev, SENSOR_CHAN_GYRO_XYZ);
		if (err < 0) {
			LOG_ERR("Error fetching gyroscope: %d", err);
		}

		sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_X, &accel_x);
		sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_Y, &accel_y);
		sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_Z, &accel_z);

		sensor_channel_get(imu_dev, SENSOR_CHAN_GYRO_X, &gyro_x);
		sensor_channel_get(imu_dev, SENSOR_CHAN_GYRO_Y, &gyro_y);
		sensor_channel_get(imu_dev, SENSOR_CHAN_GYRO_Z, &gyro_z);

		/* 2. Convert units:
		 *    Accel: Zephyr returns m/s2 (matches training data)
		 *    Gyro : Zephyr returns rad/s -> convert to deg/s (dps) using RAD_TO_DEG
		 */
		float ax_val = (float)sensor_value_to_double(&accel_x);
		float ay_val = (float)sensor_value_to_double(&accel_y);
		float az_val = (float)sensor_value_to_double(&accel_z);

		float gx_val = (float)sensor_value_to_double(&gyro_x) * RAD_TO_DEG;
		float gy_val = (float)sensor_value_to_double(&gyro_y) * RAD_TO_DEG;
		float gz_val = (float)sensor_value_to_double(&gyro_z) * RAD_TO_DEG;

		/* 3. Feed frame into circular buffer: [ax, ay, az, gx, gy, gz] */
		collect_frame(ax_val, ay_val, az_val, gx_val, gy_val, gz_val);

		total_samples_collected++;
		samples_since_last_inference++;

		/* Calculate current instantaneous angular velocity */
		float cur_gyro = fabsf(gx_val);
		if (fabsf(gy_val) > cur_gyro) cur_gyro = fabsf(gy_val);
		if (fabsf(gz_val) > cur_gyro) cur_gyro = fabsf(gz_val);

		/* Check combo timeouts and debounce settling on every tick */
		int64_t now_ms = k_uptime_get();
		bool gestures_active = (Device_Connect_Status && !Starting_Message_Flag);

		if (gestures_active) {
			/* Inactivity tracking for 5-second idle sleep mode */
			if (last_activity_time_ms == 0) {
				last_activity_time_ms = now_ms;
			}

			/* Any active motion (gyro > 25 dps) or in-flight gesture resets inactivity timer */
			if (!isSleeping && (cur_gyro > 25.0f || current_tier != TIER_IDLE || tilt_state != TILT_IDLE)) {
				last_activity_time_ms = now_ms;
			}

			/* Check idle timeout to enter sleep mode (30 seconds of inactivity) */
			if (!isSleeping && (now_ms - last_activity_time_ms) >= SLEEP_INACTIVITY_TIMEOUT_MS) {
				isSleeping = true;
				send_data_over_ble((uint8_t *)"SLEEP_ENTER");
				LOG_WRN("[SLEEP] Ring IDLE for %d s -> Entering sleep mode. Trigger Nod gesture (G19) to wake.",
					SLEEP_INACTIVITY_TIMEOUT_MS / 1000);
				setLedColor(0, 0, 0);
			}

			check_combo_timeout(now_ms, ax_val, ay_val, az_val, cur_gyro);

			/* Check tilt/roll (G05-G08) and fluid half-circle arcs (G17-G18) */
			process_roll_tilt(now_ms, ax_val, ay_val, az_val, gx_val, gy_val, gz_val);
			process_fluid_arc(now_ms, ax_val, ay_val, az_val, gx_val, gy_val, gz_val);
		} else {
			if (current_tier != TIER_IDLE) {
				current_tier = TIER_IDLE;
			}
			last_activity_time_ms = now_ms;
		}

		/* 4. Run sliding window inference once buffer is primed and stride interval is reached */
		if (gestures_active &&
		    total_samples_collected >= EI_CLASSIFIER_RAW_SAMPLE_COUNT &&
		    samples_since_last_inference >= INFERENCE_STRIDE_SAMPLES) {

			samples_since_last_inference = 0;

			/* Align inference_cnt to the start of the latest window in the circular buffer */
			inference_cnt = (sample_buffer.current_index + BUFFER_FLOAT_SIZE -
					 EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE) % BUFFER_FLOAT_SIZE;

			uint32_t start_cycles = k_cycle_get_32();
			ei_impulse_result_t inference_result;

			err = run_ei_classification(&inference_result,
						    EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);
			uint32_t delta_us = k_cyc_to_us_floor32(k_cycle_get_32() - start_cycles);

			if (err != EI_IMPULSE_OK) {
				LOG_ERR("Classification failed with error: %d", err);
			} else {
				bool gesture_detected = false;
				int detected_label_idx = -1;
				float max_gyro = 0.0f;
				float peak_gx = 0.0f, peak_gy = 0.0f, peak_gz = 0.0f;
				get_window_dynamics(&max_gyro, NULL, &peak_gx, &peak_gy, &peak_gz);

				/* Check non-idle predictions:
				 * Threshold is 70% from IDLE (preserves primary precision and rejects noise).
				 * If already in a primary tier, user is actively moving; allow 62% for secondary followers.
				 */
				float min_conf = (current_tier == TIER_IDLE) ? 0.70f : 0.62f;

				for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
					const char *lbl = inference_result.classification[ix].label;
					float conf = inference_result.classification[ix].value;

					if (conf >= min_conf &&
					    strcmp(lbl, "idle") != 0 &&
					    strcmp(lbl, "IDLE") != 0) {
						
						/* Physical motion gate: Intentional finger stroke reaches > 100 dps
						 * (During IDLE or resting, gyro noise is < 20 dps)
						 */
						if (max_gyro >= 100.0f) {
							gesture_detected = true;
							detected_label_idx = (int)ix;
						} else {
							LOG_INF("Filtered low-velocity candidate '%s' (conf=%.1f%%, max_gyro=%.1f dps < 100)",
								lbl, (double)(conf * 100.0f), (double)max_gyro);
						}
						break;
					}
				}

				/* Log detected strokes immediately, or log idle periodically */
				if (gesture_detected || (now_ms - last_idle_log_ms) >= 1500) {
					print_inference_result(&inference_result, delta_us);
					if (!gesture_detected) {
						last_idle_log_ms = now_ms;
					}
				}

				/* Stroke dispatch with recoil lockout */
				if (gesture_detected && (now_ms - last_stroke_time_ms) > STROKE_LOCKOUT_MS) {
					/* If active wrist roll tilt is in progress, hold off directional NN stroke dispatch */
					if (tilt_state != TILT_IDLE) {
						LOG_INF(">> Suppressed NN stroke candidate during active wrist tilt roll");
					} else {
						const char *label = inference_result.classification[detected_label_idx].label;
						float conf = inference_result.classification[detected_label_idx].value;

						/* Directional polarity resolution:
						 * Spectral analysis uses FFT magnitude / RMS which can lose sign polarity.
						 * We resolve polarity using the gyro sign of the RECENT stroke in flight (latest 15 samples = 300 ms)
						 * so that an earlier high-amplitude stroke in the 800 ms window cannot override a subsequent stroke.
						 * Ground truth directions:
						 *   Z-axis: +gz = LEFT, -gz = RIGHT
						 *   Y-axis: -gy = UP,   +gy = DOWN
						 */
						float recent_gy = 0.0f, recent_gz = 0.0f;
						get_recent_gyro_dynamics(15, &recent_gy, &recent_gz);

						/* Dominant-axis physical cross-check during combos:
						 * When a combo follower is executed (current_tier != TIER_IDLE), hand posture tilt
						 * can split neural network softmax probabilities across orthogonal axes
						 * (e.g. a strong lateral RIGHT sweep splitting between down and right).
						 * If angular velocity on one axis is decisively dominant (|rate| >= 120 dps and > 1.5x the orthogonal axis),
						 * align the label with the physical motion axis to prevent false recoil drops.
						 */
						if (current_tier != TIER_IDLE) {
							if (fabsf(recent_gz) >= 120.0f && fabsf(recent_gz) > (1.5f * fabsf(recent_gy))) {
								if (recent_gz > 70.0f) {
									label = "left";
								} else if (recent_gz < -70.0f) {
									label = "right";
								}
							} else if (fabsf(recent_gy) >= 120.0f && fabsf(recent_gy) > (1.5f * fabsf(recent_gz))) {
								if (recent_gy < -70.0f) {
									label = "up";
								} else if (recent_gy > 70.0f) {
									label = "down";
								}
							}
						}

						if (strcmp(label, "left") == 0 || strcmp(label, "right") == 0) {
							if (recent_gz > 70.0f) {
								label = "left";
							} else if (recent_gz < -70.0f) {
								label = "right";
							}
						} else if (strcmp(label, "up") == 0 || strcmp(label, "down") == 0) {
							if (recent_gy < -70.0f) {
								label = "up";
							} else if (recent_gy > 70.0f) {
								label = "down";
							}
						}

						bool accepted = process_atomic_stroke(label, conf, now_ms, ax_val, ay_val, az_val,
						                                     recent_gy, recent_gz);
						if (accepted) {
							last_stroke_time_ms = now_ms;
						}
					}
				}
			}
		}

		/* Maintain 50 Hz loop timing */
		int64_t elapsed_ms = k_uptime_get() - loop_start_ms;
		if (elapsed_ms < sample_delay_ms) {
			k_msleep(sample_delay_ms - elapsed_ms);
		}
	}

	return 0;
}
