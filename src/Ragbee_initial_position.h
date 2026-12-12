#ifndef _RAGBEE_INITIAL_POSITION_H_
#define _RAGBEE_INITIAL_POSITION_H_

    #include "includes.h"
    extern bool Starting_Message_Flag;

    /* Wait for BLE response (up to 2 seconds) and update roman_uppercase_mask */
    extern volatile bool waiting_for_hgmru_response;
    extern volatile bool hgmru_response_ready;
    extern char hgmru_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];

    extern volatile bool waiting_for_hgmca_response;
    extern char hgmca_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];
    extern volatile bool hgmca_response_ready;

    extern volatile bool waiting_for_hgmp_response;
    extern volatile bool hgmp_response_ready;
    extern char hgmp_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];

    
    extern volatile bool waiting_for_hgmrl_response;
    extern volatile bool hgmrl_response_ready;
    extern char hgmrl_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];

    extern volatile bool waiting_for_hgms_response;
    extern volatile bool hgms_response_ready;
    extern char hgms_response_buf[CONFIG_BT_NUS_UART_BUFFER_SIZE];

    extern void Starting_Message(void);
    extern void Initialization_Starting_Message();
    extern void hexToBinary(const char *hex_in, char *bin_out, size_t bin_out_size);


#endif /* _RAGBEE_INITIAL_POSITION_H_ */