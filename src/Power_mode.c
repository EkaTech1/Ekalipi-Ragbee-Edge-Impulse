#include "Power_mode.h"
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <hal/nrf_saadc.h>
#include <hal/nrf_power.h>

LOG_MODULE_DECLARE(Ragbee_Firmware_main);

/* --------------------------------------------------------------------------
 * Seeed XIAO nRF52840 Battery Monitoring Implementation
 *
 * Hardware connections:
 * - VBAT is monitored via an onboard resistive divider (1M upper, 510k lower).
 * - PIN_EN_BAT: P0.14 on gpio0 (Active-LOW enable gate).
 *   Must be driven LOW to connect the voltage divider before sampling.
 *   Must be driven HIGH / disconnected when idle to eliminate parasitic leakage.
 * - PIN_VBAT: P0.31 on gpio0 -> SAADC Analog Input 7 (AIN7).
 *   In Zephyr SAADC driver, input_positive is the index into the external AIN table:
 *   AIN0=0, AIN1=1, ..., AIN7=7.
 * - Compensation factor: 3.05f (matches original Arduino calibration).
 * - Sampling: 5 samples averaged with 3ms settling delay between samples.
 * -------------------------------------------------------------------------- */

#define PIN_EN_BAT              14      /* P0.14 on gpio0 */
#define VBAT_DIVIDER_COMP       (3.05f) /* Compensation multiplier matching Arduino */
#define NUM_SAMPLES             5       /* Number of ADC samples to average */
#define BATTERY_PERIODIC_MS     60000   /* Periodic refresh interval: 60 seconds */

#ifndef NRF_SAADC_AIN7
#define NRF_SAADC_AIN7          7UL     /* Index 7 in nrfx_saadc_external_ain_psels[] */
#endif

static int64_t last_battery_sample_time_ms = 0;

bool isUsbConnected(void)
{
#if defined(NRF_POWER) && defined(NRF_POWER_HAS_USBREG) && (NRF_POWER_HAS_USBREG != 0)
    return nrf_power_usbregstatus_vbusdet_get(NRF_POWER);
#else
    return false;
#endif
}

static void enableBatteryRead(bool enable)
{
    const struct device *gpio0_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
    if (!device_is_ready(gpio0_dev)) {
        LOG_ERR("GPIO0 device not ready for battery enable pin");
        return;
    }

    if (enable) {
        /* Drive P0.14 LOW to activate battery divider */
        gpio_pin_configure(gpio0_dev, PIN_EN_BAT, GPIO_OUTPUT);
        gpio_pin_set(gpio0_dev, PIN_EN_BAT, 0);
        k_msleep(5); /* Allow voltage divider and filter capacitor to stabilize */
    } else {
        /* Drive P0.14 HIGH and set to input/disconnected to eliminate leakage current */
        gpio_pin_set(gpio0_dev, PIN_EN_BAT, 1);
        gpio_pin_configure(gpio0_dev, PIN_EN_BAT, GPIO_INPUT);
    }
}

float readVBAT(void)
{
    const struct device *adc_dev = DEVICE_DT_GET(DT_NODELABEL(adc));
    if (!device_is_ready(adc_dev)) {
        LOG_ERR("ADC device not ready");
        return 3700.0f; /* Safe fallback */
    }

    /* Configure SAADC channel 0:
     * - Gain 1/6, Internal 0.6V reference -> input full scale = 3.6V (covers up to ~11V with 3.05x divider)
     * - Positive input: NRF_SAADC_AIN7 (P0.31 on XIAO nRF52840, index 7 in SAADC table)
     * - Acquisition time: 40 us
     */
    struct adc_channel_cfg channel_cfg = {
        .gain = ADC_GAIN_1_6,
        .reference = ADC_REF_INTERNAL,
        .acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_MICROSECONDS, 40),
        .channel_id = 0,
#if defined(CONFIG_ADC_NRFX_SAADC)
        .input_positive = NRF_SAADC_AIN7,
#endif
    };

    int err = adc_channel_setup(adc_dev, &channel_cfg);
    if (err < 0) {
        LOG_ERR("ADC channel setup failed (err: %d)", err);
        return 3700.0f;
    }

    int16_t sample_buffer = 0;
    struct adc_sequence sequence = {
        .channels = BIT(0),
        .buffer = &sample_buffer,
        .buffer_size = sizeof(sample_buffer),
        .resolution = 12, /* 12-bit resolution: 0 - 4095 */
        .calibrate = true,
    };

    enableBatteryRead(true);

    int32_t total_pin_mv = 0;
    int valid_samples = 0;

    for (int i = 0; i < NUM_SAMPLES; i++) {
        err = adc_read(adc_dev, &sequence);
        sequence.calibrate = false; /* Calibrate offset only on first sample */
        if (err == 0) {
            int32_t val = sample_buffer;
            if (val < 0) {
                val = 0;
            }
            /* Internal ref 600 mV, gain 1/6 -> full scale 3600 mV */
            adc_raw_to_millivolts(600, ADC_GAIN_1_6, 12, &val);
            total_pin_mv += val;
            valid_samples++;
        }
        k_msleep(3);
    }

    enableBatteryRead(false);

    if (valid_samples == 0) {
        LOG_WRN("No valid ADC samples collected, using fallback 3.7V");
        return 3700.0f;
    }

    float avg_pin_mv = (float)total_pin_mv / (float)valid_samples;
    float vbat_mv = avg_pin_mv * VBAT_DIVIDER_COMP;

    LOG_INF("Battery ADC: pin=%.1f mV, VBAT=%.1f mV (%.2f V) [USB=%s]",
            (double)avg_pin_mv, (double)vbat_mv, (double)(vbat_mv / 1000.0f),
            isUsbConnected() ? "CONNECTED" : "DISCONNECTED");

    return vbat_mv;
}

uint8_t mvToPercent(float mvolts)
{
    if (mvolts <= 2700.0f) {
        return 0;   /* Below 2.7V: battery empty */
    }
    if (mvolts >= 4200.0f) {
        return 100; /* 4.2V and above: full capacity */
    }

    /* Linear scaling matching Arduino: (mV - 2700) * 100 / (4200 - 2700) */
    return (uint8_t)((mvolts - 2700.0f) * 100.0f / (4200.0f - 2700.0f));
}

void Battery_percentage(void)
{
    float vbat_mv = readVBAT();
    uint8_t battPercent = mvToPercent(vbat_mv);

    batteryPercentage = (float)battPercent;
    last_battery_sample_time_ms = k_uptime_get();

    LOG_INF("VBAT = %.2f V (%u%%)", (double)(vbat_mv / 1000.0f), battPercent);

    /* Format "BP<percent>\n" string and send over BLE NUS */
    char BP_String[8];
    snprintf(BP_String, sizeof(BP_String), "%u", battPercent);

    char BATT_CHAR[24] = "BP";
    strncat(BATT_CHAR, BP_String, sizeof(BATT_CHAR) - strlen(BATT_CHAR) - 1);
    strncat(BATT_CHAR, "\n", sizeof(BATT_CHAR) - strlen(BATT_CHAR) - 1);

    send_data_over_ble((uint8_t *)BATT_CHAR);
}

void Battery_percentage_periodic(void)
{
    int64_t now = k_uptime_get();
    if (last_battery_sample_time_ms == 0 ||
        (now - last_battery_sample_time_ms) >= BATTERY_PERIODIC_MS) {
        Battery_percentage();
    }
}
