#ifndef PATROL_RADIO_H
#define PATROL_RADIO_H
#include "control.h"
#include "journal.h"
enum RadioFault {
    RADIO_BOOT = 1, RADIO_UART, RADIO_WIFI_DISCONNECTED, RADIO_ESP_READY,
    RADIO_PEER_CLOSED, RADIO_AT_ERROR, RADIO_SEND_FAILED, RADIO_AT_TIMEOUT,
    RADIO_BAD_INPUT, RADIO_DEFERRED_REQUEST, RADIO_OWNER_IDLE
};
void radio_init(Car *car, Journal *log);
void radio_byte(char c, uint32_t now);
void radio_uart_fault(uint32_t now, unsigned flags);
void radio_tick(uint32_t now);
/* Board transport, also implemented by the transcript test. */
void radio_flush_tx(void);
void radio_write(const char *data);
#endif
