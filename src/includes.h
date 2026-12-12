#ifndef _INCLUDES_H_
#define _INCLUDES_H_

    #include <stdio.h>
    #include <stdbool.h>
    #include <string.h>
    #include <math.h>
    
    #include <edge-impulse-sdk/dsp/numpy_types.h>
    #include <edge-impulse-sdk/classifier/ei_classifier_types.h>

    #include <zephyr/sys/printk.h>

    #include <uart_async_adapter.h>

    #include <zephyr/device.h>
    #include <zephyr/types.h>
    #include <zephyr/kernel.h>
    #include <zephyr/drivers/uart.h>
    #include <zephyr/usb/usb_device.h>

    #include <zephyr/device.h>
    #include <zephyr/devicetree.h>
    #include <zephyr/drivers/regulator.h>
    #include <zephyr/drivers/sensor.h>
    #include <soc.h>

    #include <zephyr/bluetooth/bluetooth.h>
    #include <zephyr/bluetooth/uuid.h>
    #include <zephyr/bluetooth/gatt.h>
    #include <zephyr/bluetooth/hci.h>

    #include <bluetooth/services/nus.h>

    #include <dk_buttons_and_leds.h>

    #include <zephyr/sys/reboot.h>

    #include <zephyr/settings/settings.h>
    #include <zephyr/sys/util.h>
    #include <zephyr/sys/printk.h>


    #include <zephyr/logging/log.h>

    #include "Variable.h"
    #include "Ragbee_internal.h"
    #include "Ragbee_Firmware_main.h"
    #include "Gesture_Status.h"
    // #include "Ragbee_BLE.h"
    #include "Ragbee_LED.h"
    #include "Power_mode.h"
    #include "Power_Management.h"
    #include "Ragbee_initial_position.h"
    #include "Ragbee_BLE_message_received.h"
    #include "LSM6DS3_Sensor.h"
    // #include "Ragbee_info.h"
    #include "Mouse_movement.h"
    #include "ml_gestures.h"
    #include "Primary_Gesture.h"
    #include "Ragbee_info.h"
    
    #include "new_Primary_Gesture.h"
    #include "new_gesture_algo_main.h"
    #include "Gesture_StateMachine.h"

    
    extern const struct device *const lsm6dsl_dev;
    extern bool Device_Connect_Status;

    extern void send_data_over_ble( uint8_t* tx_data);
    extern void ble_adv_stop(void);

#endif /* _INCLUDES_H_ */