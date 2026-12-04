/**
 * @file app_config.c
 * @brief Persistent Flash configuration stored in the last 2KB page of STM32G030C6.
 */

#include "app_config.h"

#include <string.h>

#include "stm32g0xx_hal.h"

#define APP_CONFIG_MAGIC      0x41495231UL /* "AIR1" */
#define APP_CONFIG_VERSION    0x0001U
#define APP_CONFIG_FLASH_PAGE 15U
#define APP_CONFIG_FLASH_ADDR (FLASH_BASE + (APP_CONFIG_FLASH_PAGE * FLASH_PAGE_SIZE))

static app_config_t g_cfg;
static bool g_flash_err = false;

static uint32_t calc_crc32(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            if ((crc & 1UL) != 0UL) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFFUL;
}

static void load_defaults(app_config_t *cfg) {
    cfg->magic = APP_CONFIG_MAGIC;
    cfg->version = APP_CONFIG_VERSION;
    cfg->node_id = 1U;
    cfg->interlock_mask = 0U;
    cfg->timeout_ms = 0U;
    cfg->failsafe_mask = 0U;
    cfg->crc32 = 0U;
}

static bool is_valid_config(const app_config_t *cfg) {
    if ((cfg->magic != APP_CONFIG_MAGIC) || (cfg->version != APP_CONFIG_VERSION)) {
        return false;
    }
    if ((cfg->node_id < AIRCTRL_ADDR_MIN) || (cfg->node_id > AIRCTRL_ADDR_MAX)) {
        return false;
    }
    uint32_t expected = calc_crc32((const uint8_t *)cfg, offsetof(app_config_t, crc32));
    return (cfg->crc32 == expected);
}

void app_config_init(void) {
    app_config_t stored;
    memcpy(&stored, (const void *)APP_CONFIG_FLASH_ADDR, sizeof(stored));

    if (is_valid_config(&stored)) {
        g_cfg = stored;
        g_cfg.interlock_mask &= AIRCTRL_ALL_CH_MASK;
        g_cfg.failsafe_mask &= AIRCTRL_ALL_OUT_MASK;
    } else {
        load_defaults(&g_cfg);
    }
    g_flash_err = false;
}

const app_config_t *app_config_get(void) {
    return &g_cfg;
}

void app_config_get_uid(uint8_t uid_out[AIRCTRL_UID_LEN]) {
    if (uid_out != NULL) {
        memcpy(uid_out, (const void *)UID_BASE, AIRCTRL_UID_LEN);
    }
}

bool app_config_set_node_id(uint8_t node_id, bool save_flash) {
    if ((node_id < AIRCTRL_ADDR_MIN) || (node_id > AIRCTRL_ADDR_MAX)) {
        return false;
    }
    g_cfg.node_id = node_id;
    if (save_flash) {
        return app_config_save();
    }
    return true;
}

bool app_config_set_params(uint8_t interlock_mask, uint16_t timeout_ms,
                           uint16_t failsafe_mask, bool save_flash) {
    g_cfg.interlock_mask = (uint8_t)(interlock_mask & AIRCTRL_ALL_CH_MASK);
    g_cfg.timeout_ms = timeout_ms;
    g_cfg.failsafe_mask = (uint16_t)(failsafe_mask & AIRCTRL_ALL_OUT_MASK);
    if (save_flash) {
        return app_config_save();
    }
    return true;
}

bool app_config_save(void) {
    g_cfg.magic = APP_CONFIG_MAGIC;
    g_cfg.version = APP_CONFIG_VERSION;
    g_cfg.crc32 = calc_crc32((const uint8_t *)&g_cfg, offsetof(app_config_t, crc32));

    uint64_t words[2];
    memcpy(words, &g_cfg, sizeof(words));

    IWDG->KR = 0x0000AAAAUL;

    if (HAL_FLASH_Unlock() != HAL_OK) {
        g_flash_err = true;
        return false;
    }

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = APP_CONFIG_FLASH_PAGE;
    erase.NbPages = 1U;

    uint32_t page_err = 0U;
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &page_err);
    if ((st == HAL_OK) && (page_err == 0xFFFFFFFFUL)) {
        for (uint32_t i = 0U; i < 2U; ++i) {
            st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                                   APP_CONFIG_FLASH_ADDR + (i * 8U),
                                   words[i]);
            if (st != HAL_OK) {
                break;
            }
        }
    } else {
        st = HAL_ERROR;
    }

    (void)HAL_FLASH_Lock();
    IWDG->KR = 0x0000AAAAUL;

    if (st != HAL_OK) {
        g_flash_err = true;
        return false;
    }

    app_config_t verify;
    memcpy(&verify, (const void *)APP_CONFIG_FLASH_ADDR, sizeof(verify));
    bool ok = (memcmp(&verify, &g_cfg, sizeof(verify)) == 0);
    g_flash_err = !ok;
    return ok;
}

bool app_config_has_flash_err(void) {
    return g_flash_err;
}
