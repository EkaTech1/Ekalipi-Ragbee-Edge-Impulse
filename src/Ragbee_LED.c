#include "Ragbee_LED.h"
#include "Power_mode.h"
#include "Ragbee_Firmware_main.h"
#include "Variable.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(Ragbee_LED, LOG_LEVEL_INF);

/* --------------------------------------------------------------------------
 * Seeed XIAO nRF52840 Onboard RGB LED Control
 *
 * Hardware connections (defined in Devicetree):
 *   DK_LED1 (led0 / P0.26) = Red LED
 *   DK_LED2 (led1 / P0.30) = Green LED
 *   DK_LED3 (led2 / P0.06) = Blue LED
 *
 * Active-low common anode configuration is handled automatically by Zephyr's
 * dk_buttons_and_leds library.
 * -------------------------------------------------------------------------- */

void setLedColor(int r, int g, int b)
{
    uint32_t val = 0;
    if (r > 0) {
        val |= DK_LED1_MSK; /* Red */
    }
    if (g > 0) {
        val |= DK_LED2_MSK; /* Green */
    }
    if (b > 0) {
        val |= DK_LED3_MSK; /* Blue */
    }
    dk_set_leds_state(val, DK_ALL_LEDS_MSK);
}

/* --------------------------------------------------------------------------
 * Update RGB LED based on charging status, battery percentage, or sleep:
 *
 * 1. Sleep Mode:
 *    - LEDs are OFF (0,0,0) to conserve power.
 *
 * 2. USB Connected (Charging):
 *    - Fully charged (>= 95%): Solid Green
 *    - Charging in progress (< 95%): Solid Blue
 *
 * 3. Normal Battery Operation (USB Disconnected):
 *    - >= 90%: White (Red + Green + Blue)
 *    - 30% - 89%: Green
 *    - 10% - 29%: Red
 *    - < 10%: Blinking Red (toggles every 500 ms)
 * -------------------------------------------------------------------------- */
void update_battery_led(void)
{
    if (isSleeping) {
        setLedColor(0, 0, 0);
        return;
    }

    bool usb = isUsbConnected();
    uint8_t pct = (uint8_t)batteryPercentage;
    int64_t now = k_uptime_get();

    if (usb) {
        /* USB Power Connected */
        if (pct >= 95) {
            setLedColor(0, 255, 0); /* Solid Green: Fully charged */
        } else {
            setLedColor(0, 0, 255); /* Solid Blue: Charging in progress */
        }
    } else {
        /* Normal Battery Operation */
        if (pct >= 90) {
            setLedColor(255, 255, 255); /* White: 90% - 100% */
        } else if (pct >= 30) {
            setLedColor(0, 255, 0);     /* Green: 30% - 89% */
        } else if (pct >= 10) {
            setLedColor(255, 0, 0);     /* Red: 10% - 29% */
        } else {
            /* Blinking Red: < 10% (500ms toggle) */
            if ((now / 500) % 2 == 0) {
                setLedColor(255, 0, 0);
            } else {
                setLedColor(0, 0, 0);
            }
        }
    }
}
