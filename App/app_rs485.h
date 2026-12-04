/**
 * @file app_rs485.h
 * @brief RS485 USART1 protocol handler, telemetry, and self-healing comms timeout.
 */

#ifndef APP_RS485_H
#define APP_RS485_H

#include <stdbool.h>
#include <stdint.h>

#include "airctrl_proto.h"

void app_rs485_init(void);
void app_rs485_irq_handler(void);
void app_rs485_poll(void);
void app_rs485_check_timeout(void);

bool app_rs485_is_timed_out(void);
void app_rs485_fill_status(airctrl_status_t *st);

#endif /* APP_RS485_H */
