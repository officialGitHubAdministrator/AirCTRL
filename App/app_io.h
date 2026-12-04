/**
 * @file app_io.h
 * @brief 10-channel pneumatic GPIO output, interlock, and 1ms pulse engine.
 */

#ifndef APP_IO_H
#define APP_IO_H

#include <stdbool.h>
#include <stdint.h>

#include "airctrl_proto.h"

void app_io_init(void);
void app_io_set_outputs(uint16_t mask, uint16_t value, uint8_t interlock_mask);
void app_io_toggle_outputs(uint16_t mask, uint8_t interlock_mask);
void app_io_pulse_outputs(uint16_t mask, uint16_t duration_ms, uint8_t interlock_mask);
void app_io_all_off(void);
void app_io_apply_failsafe(uint16_t failsafe_mask, uint8_t interlock_mask);
void app_io_tick_1ms(uint32_t elapsed_ms);

uint16_t app_io_get_outputs(void);
uint16_t app_io_get_pulse_mask(void);
bool app_io_is_interlock_clipped(void);
void app_io_clear_interlock_clipped(void);

#endif /* APP_IO_H */
