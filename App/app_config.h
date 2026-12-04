/**
 * @file app_config.h
 * @brief Persistent Flash configuration and STM32 96-bit UID access.
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "airctrl_proto.h"

#define APP_FW_MAJOR 1U
#define APP_FW_MINOR 0U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t  node_id;
    uint8_t  interlock_mask;
    uint16_t timeout_ms;
    uint16_t failsafe_mask;
    uint32_t crc32;
} app_config_t;

void app_config_init(void);
const app_config_t *app_config_get(void);
void app_config_get_uid(uint8_t uid_out[AIRCTRL_UID_LEN]);

bool app_config_set_node_id(uint8_t node_id, bool save_flash);
bool app_config_set_params(uint8_t interlock_mask, uint16_t timeout_ms,
                           uint16_t failsafe_mask, bool save_flash);
bool app_config_save(void);
bool app_config_has_flash_err(void);

#endif /* APP_CONFIG_H */
