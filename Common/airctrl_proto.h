/**
 * @file airctrl_proto.h
 * @brief AirCTRL RS485 binary protocol definitions and C99 codec.
 *
 * Shared between the STM32G030 node firmware and the Robocon host controller.
 * All multi-byte fields on the wire use little-endian byte order.
 */

#ifndef AIRCTRL_PROTO_H
#define AIRCTRL_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* Protocol & Frame Constants                                                 */
/* -------------------------------------------------------------------------- */

#define AIRCTRL_SOF0               0xAAU
#define AIRCTRL_SOF1               0x55U
#define AIRCTRL_PROTO_VER          0x01U

#define AIRCTRL_DEFAULT_BAUDRATE   500000UL

#define AIRCTRL_ADDR_MIN           0x01U
#define AIRCTRL_ADDR_MAX           247U
#define AIRCTRL_ADDR_BROADCAST     0xFFU

#define AIRCTRL_FLAG_NO_ACK        0x01U
#define AIRCTRL_FLAG_RESPONSE      0x02U

#define AIRCTRL_CMD_ERR_FLAG       0x80U

#define AIRCTRL_MAX_PAYLOAD        64U
#define AIRCTRL_FRAME_OVERHEAD     8U /* SOF(2)+VER_FLAGS(1)+ID(1)+CMD(1)+LEN(1)+CRC(2) */
#define AIRCTRL_MAX_FRAME_LEN      (AIRCTRL_MAX_PAYLOAD + AIRCTRL_FRAME_OVERHEAD)

#define AIRCTRL_UID_LEN            12U

/* -------------------------------------------------------------------------- */
/* Channel & Output Mapping (CH1..CH5, OUT1..OUT2)                            */
/* -------------------------------------------------------------------------- */

#define AIRCTRL_CH_COUNT           5U
#define AIRCTRL_OUT_PER_CH         2U
#define AIRCTRL_TOTAL_OUTS         (AIRCTRL_CH_COUNT * AIRCTRL_OUT_PER_CH)
#define AIRCTRL_ALL_OUT_MASK       0x03FFU
#define AIRCTRL_ALL_CH_MASK        0x1FU

/**
 * @brief Convert 1-based (ch=1..5, out=1..2) to 10-bit output bitmask.
 */
#define AIRCTRL_OUT_BIT(ch, out) \
    ((uint16_t)(1U << ((((uint16_t)(ch) - 1U) * 2U) + ((uint16_t)(out) - 1U))))

/**
 * @brief Convert 1-based channel (ch=1..5) to 5-bit interlock mask bit.
 */
#define AIRCTRL_CH_INTERLOCK_BIT(ch) \
    ((uint8_t)(1U << ((uint8_t)(ch) - 1U)))

enum {
    AIRCTRL_CH1_OUT1 = (1U << 0), /* J1 Pin3 -> PB9  -> Driver OUT0/J4 */
    AIRCTRL_CH1_OUT2 = (1U << 1), /* J1 Pin2 -> PB8  -> Driver OUT1/J5 */
    AIRCTRL_CH2_OUT1 = (1U << 2), /* J8 Pin3 -> PD0  -> Driver OUT0/J4 */
    AIRCTRL_CH2_OUT2 = (1U << 3), /* J8 Pin2 -> PD1  -> Driver OUT1/J5 */
    AIRCTRL_CH3_OUT1 = (1U << 4), /* J10 Pin3-> PB14 -> Driver OUT0/J4 */
    AIRCTRL_CH3_OUT2 = (1U << 5), /* J10 Pin2-> PB13 -> Driver OUT1/J5 */
    AIRCTRL_CH4_OUT1 = (1U << 6), /* J11 Pin3-> PC7  -> Driver OUT0/J4 */
    AIRCTRL_CH4_OUT2 = (1U << 7), /* J11 Pin2-> PC6  -> Driver OUT1/J5 */
    AIRCTRL_CH5_OUT1 = (1U << 8), /* J12 Pin3-> PB12 -> Driver OUT0/J4 */
    AIRCTRL_CH5_OUT2 = (1U << 9)  /* J12 Pin2-> PB11 -> Driver OUT1/J5 */
};

/* -------------------------------------------------------------------------- */
/* Commands, States, Faults & Errors                                          */
/* -------------------------------------------------------------------------- */

typedef enum {
    AIRCTRL_CMD_PING             = 0x01U,
    AIRCTRL_CMD_GET_INFO         = 0x02U,

    AIRCTRL_CMD_SET_OUTPUTS      = 0x10U,
    AIRCTRL_CMD_TOGGLE_OUTPUTS   = 0x11U,
    AIRCTRL_CMD_PULSE_OUTPUT     = 0x12U,
    AIRCTRL_CMD_ALL_OFF          = 0x13U,

    AIRCTRL_CMD_SET_CONFIG       = 0x20U,
    AIRCTRL_CMD_SET_ID           = 0x21U,
    AIRCTRL_CMD_IDENTIFY         = 0x22U,
    AIRCTRL_CMD_CLEAR_FAULTS     = 0x23U,

    AIRCTRL_CMD_CLAIM_MODE       = 0x30U,
    AIRCTRL_CMD_POLL_CLAIMED     = 0x31U,
    AIRCTRL_CMD_ASSIGN_ID_BY_UID = 0x32U,
    AIRCTRL_CMD_SCAN_UID         = 0x33U
} airctrl_cmd_t;

typedef enum {
    AIRCTRL_STATE_RUN            = 0U,
    AIRCTRL_STATE_COMMS_TIMEOUT  = 1U,
    AIRCTRL_STATE_CLAIM_WAIT     = 2U,
    AIRCTRL_STATE_CLAIM_PENDING  = 3U,
    AIRCTRL_STATE_LOCAL_ID_EDIT  = 4U
} airctrl_state_t;

enum {
    AIRCTRL_FAULT_COMMS_TIMEOUT     = (1U << 0),
    AIRCTRL_FAULT_WAS_TIMEOUT       = (1U << 1),
    AIRCTRL_FAULT_UART_ERR          = (1U << 2),
    AIRCTRL_FAULT_INTERLOCK_CLIPPED = (1U << 3),
    AIRCTRL_FAULT_FLASH_ERR         = (1U << 4)
};

typedef enum {
    AIRCTRL_ERR_OK               = 0x00U,
    AIRCTRL_ERR_UNKNOWN_CMD      = 0x01U,
    AIRCTRL_ERR_BAD_LEN          = 0x02U,
    AIRCTRL_ERR_BAD_PARAM        = 0x03U,
    AIRCTRL_ERR_FLASH_FAIL       = 0x04U
} airctrl_err_t;

/* -------------------------------------------------------------------------- */
/* Payload Structures                                                         */
/* -------------------------------------------------------------------------- */

#define AIRCTRL_STATUS_WIRE_LEN        16U
#define AIRCTRL_INFO_WIRE_LEN          22U
#define AIRCTRL_SET_OUTPUTS_WIRE_LEN   4U
#define AIRCTRL_TOGGLE_WIRE_LEN        2U
#define AIRCTRL_PULSE_WIRE_LEN         4U
#define AIRCTRL_SET_CONFIG_WIRE_LEN    6U
#define AIRCTRL_SET_ID_WIRE_LEN        2U
#define AIRCTRL_IDENTIFY_WIRE_LEN      2U
#define AIRCTRL_CLAIM_MODE_WIRE_LEN    3U
#define AIRCTRL_UID_REPORT_WIRE_LEN    13U
#define AIRCTRL_ASSIGN_ID_UID_WIRE_LEN 14U
#define AIRCTRL_SCAN_UID_WIRE_LEN      2U
#define AIRCTRL_ERR_RESP_WIRE_LEN      2U

typedef struct {
    uint8_t  node_id;
    uint8_t  state;
    uint16_t actual_out_mask;
    uint16_t pulse_active_mask;
    uint16_t fault_flags;
    uint16_t rx_err_cnt;
    uint16_t timeout_cnt;
    uint32_t uptime_ms;
} airctrl_status_t;

typedef struct {
    uint8_t  proto_ver;
    uint8_t  fw_major;
    uint8_t  fw_minor;
    uint8_t  node_id;
    uint8_t  interlock_mask;
    uint8_t  reserved;
    uint16_t timeout_ms;
    uint16_t failsafe_mask;
    uint8_t  uid[AIRCTRL_UID_LEN];
} airctrl_info_t;

typedef struct {
    uint8_t uid[AIRCTRL_UID_LEN];
    uint8_t current_id;
} airctrl_uid_report_t;

typedef struct {
    uint8_t ver;
    uint8_t flags;
    uint8_t node_id;
    uint8_t cmd;
    uint8_t len;
    uint8_t payload[AIRCTRL_MAX_PAYLOAD];
} airctrl_frame_t;

/* -------------------------------------------------------------------------- */
/* Little-Endian Pack / Unpack Helpers                                        */
/* -------------------------------------------------------------------------- */

static inline void airctrl_put_u16(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void airctrl_put_u32(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8) & 0xFFU);
    dst[2] = (uint8_t)((v >> 16) & 0xFFU);
    dst[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint16_t airctrl_get_u16(const uint8_t *src) {
    return (uint16_t)src[0] | ((uint16_t)src[1] << 8);
}

static inline uint32_t airctrl_get_u32(const uint8_t *src) {
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

/* -------------------------------------------------------------------------- */
/* CRC-16 (Modbus/IBM: poly 0xA001, init 0xFFFF)                              */
/* -------------------------------------------------------------------------- */

static inline uint16_t airctrl_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i];
        for (uint8_t b = 0U; b < 8U; ++b) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* -------------------------------------------------------------------------- */
/* Generic Frame Encoder & Streaming Parser                                   */
/* -------------------------------------------------------------------------- */

static inline size_t airctrl_frame_encode(uint8_t *out_buf, size_t out_cap,
                                          uint8_t flags, uint8_t node_id,
                                          uint8_t cmd, const uint8_t *payload,
                                          uint8_t len) {
    if ((out_buf == NULL) || (len > AIRCTRL_MAX_PAYLOAD) ||
        (out_cap < ((size_t)len + AIRCTRL_FRAME_OVERHEAD))) {
        return 0U;
    }

    out_buf[0] = AIRCTRL_SOF0;
    out_buf[1] = AIRCTRL_SOF1;
    out_buf[2] = (uint8_t)(((AIRCTRL_PROTO_VER & 0x0FU) << 4) | (flags & 0x0FU));
    out_buf[3] = node_id;
    out_buf[4] = cmd;
    out_buf[5] = len;
    if ((len > 0U) && (payload != NULL)) {
        memcpy(&out_buf[6], payload, len);
    }

    uint16_t crc = airctrl_crc16(&out_buf[2], (size_t)len + 4U);
    airctrl_put_u16(&out_buf[6U + len], crc);
    return (size_t)len + AIRCTRL_FRAME_OVERHEAD;
}

typedef enum {
    AIRCTRL_PARSE_SOF0 = 0,
    AIRCTRL_PARSE_SOF1,
    AIRCTRL_PARSE_VER_FLAGS,
    AIRCTRL_PARSE_NODE_ID,
    AIRCTRL_PARSE_CMD,
    AIRCTRL_PARSE_LEN,
    AIRCTRL_PARSE_PAYLOAD,
    AIRCTRL_PARSE_CRC0,
    AIRCTRL_PARSE_CRC1
} airctrl_parse_state_t;

typedef struct {
    airctrl_parse_state_t state;
    uint8_t raw[4U + AIRCTRL_MAX_PAYLOAD]; /* ver_flags, node_id, cmd, len, payload */
    uint8_t idx;
    uint16_t rx_crc;
    uint32_t crc_err_count;
} airctrl_parser_t;

static inline void airctrl_parser_init(airctrl_parser_t *p) {
    if (p != NULL) {
        memset(p, 0, sizeof(*p));
    }
}

/**
 * @brief Feed one byte to the streaming frame parser.
 * @return true when a CRC-verified complete frame has been written to out_frame.
 */
static inline bool airctrl_parser_feed(airctrl_parser_t *p, uint8_t byte,
                                       airctrl_frame_t *out_frame) {
    if ((p == NULL) || (out_frame == NULL)) {
        return false;
    }

    switch (p->state) {
        case AIRCTRL_PARSE_SOF0:
            if (byte == AIRCTRL_SOF0) {
                p->state = AIRCTRL_PARSE_SOF1;
            }
            break;

        case AIRCTRL_PARSE_SOF1:
            if (byte == AIRCTRL_SOF1) {
                p->state = AIRCTRL_PARSE_VER_FLAGS;
            } else if (byte != AIRCTRL_SOF0) {
                p->state = AIRCTRL_PARSE_SOF0;
            }
            break;

        case AIRCTRL_PARSE_VER_FLAGS:
            if (((byte >> 4) & 0x0FU) != AIRCTRL_PROTO_VER) {
                p->state = (byte == AIRCTRL_SOF0) ? AIRCTRL_PARSE_SOF1 : AIRCTRL_PARSE_SOF0;
                break;
            }
            p->raw[0] = byte;
            p->state = AIRCTRL_PARSE_NODE_ID;
            break;

        case AIRCTRL_PARSE_NODE_ID:
            p->raw[1] = byte;
            p->state = AIRCTRL_PARSE_CMD;
            break;

        case AIRCTRL_PARSE_CMD:
            p->raw[2] = byte;
            p->state = AIRCTRL_PARSE_LEN;
            break;

        case AIRCTRL_PARSE_LEN:
            if (byte > AIRCTRL_MAX_PAYLOAD) {
                p->state = (byte == AIRCTRL_SOF0) ? AIRCTRL_PARSE_SOF1 : AIRCTRL_PARSE_SOF0;
                break;
            }
            p->raw[3] = byte;
            p->idx = 0U;
            p->state = (byte == 0U) ? AIRCTRL_PARSE_CRC0 : AIRCTRL_PARSE_PAYLOAD;
            break;

        case AIRCTRL_PARSE_PAYLOAD:
            p->raw[4U + p->idx] = byte;
            p->idx++;
            if (p->idx >= p->raw[3]) {
                p->state = AIRCTRL_PARSE_CRC0;
            }
            break;

        case AIRCTRL_PARSE_CRC0:
            p->rx_crc = (uint16_t)byte;
            p->state = AIRCTRL_PARSE_CRC1;
            break;

        case AIRCTRL_PARSE_CRC1: {
            p->rx_crc |= ((uint16_t)byte << 8);
            p->state = AIRCTRL_PARSE_SOF0;

            uint8_t plen = p->raw[3];
            uint16_t calc_crc = airctrl_crc16(p->raw, (size_t)plen + 4U);
            if (calc_crc != p->rx_crc) {
                p->crc_err_count++;
                return false;
            }

            out_frame->ver = (uint8_t)((p->raw[0] >> 4) & 0x0FU);
            out_frame->flags = (uint8_t)(p->raw[0] & 0x0FU);
            out_frame->node_id = p->raw[1];
            out_frame->cmd = p->raw[2];
            out_frame->len = plen;
            if (plen > 0U) {
                memcpy(out_frame->payload, &p->raw[4], plen);
            }
            return true;
        }

        default:
            p->state = AIRCTRL_PARSE_SOF0;
            break;
    }

    return false;
}

/* -------------------------------------------------------------------------- */
/* Payload Pack / Unpack Helpers (Host & Node)                                */
/* -------------------------------------------------------------------------- */

static inline void airctrl_pack_status(uint8_t *buf, const airctrl_status_t *st) {
    buf[0] = st->node_id;
    buf[1] = st->state;
    airctrl_put_u16(&buf[2], st->actual_out_mask);
    airctrl_put_u16(&buf[4], st->pulse_active_mask);
    airctrl_put_u16(&buf[6], st->fault_flags);
    airctrl_put_u16(&buf[8], st->rx_err_cnt);
    airctrl_put_u16(&buf[10], st->timeout_cnt);
    airctrl_put_u32(&buf[12], st->uptime_ms);
}

static inline bool airctrl_decode_status(const airctrl_frame_t *f, airctrl_status_t *st) {
    if ((f == NULL) || (st == NULL) || (f->len != AIRCTRL_STATUS_WIRE_LEN)) {
        return false;
    }
    st->node_id           = f->payload[0];
    st->state             = f->payload[1];
    st->actual_out_mask   = airctrl_get_u16(&f->payload[2]);
    st->pulse_active_mask = airctrl_get_u16(&f->payload[4]);
    st->fault_flags       = airctrl_get_u16(&f->payload[6]);
    st->rx_err_cnt        = airctrl_get_u16(&f->payload[8]);
    st->timeout_cnt       = airctrl_get_u16(&f->payload[10]);
    st->uptime_ms         = airctrl_get_u32(&f->payload[12]);
    return true;
}

static inline void airctrl_pack_info(uint8_t *buf, const airctrl_info_t *info) {
    buf[0] = info->proto_ver;
    buf[1] = info->fw_major;
    buf[2] = info->fw_minor;
    buf[3] = info->node_id;
    buf[4] = info->interlock_mask;
    buf[5] = info->reserved;
    airctrl_put_u16(&buf[6], info->timeout_ms);
    airctrl_put_u16(&buf[8], info->failsafe_mask);
    memcpy(&buf[10], info->uid, AIRCTRL_UID_LEN);
}

static inline bool airctrl_decode_info(const airctrl_frame_t *f, airctrl_info_t *info) {
    if ((f == NULL) || (info == NULL) || (f->len != AIRCTRL_INFO_WIRE_LEN)) {
        return false;
    }
    info->proto_ver      = f->payload[0];
    info->fw_major       = f->payload[1];
    info->fw_minor       = f->payload[2];
    info->node_id        = f->payload[3];
    info->interlock_mask = f->payload[4];
    info->reserved       = f->payload[5];
    info->timeout_ms     = airctrl_get_u16(&f->payload[6]);
    info->failsafe_mask  = airctrl_get_u16(&f->payload[8]);
    memcpy(info->uid, &f->payload[10], AIRCTRL_UID_LEN);
    return true;
}

static inline bool airctrl_decode_uid_report(const airctrl_frame_t *f,
                                             airctrl_uid_report_t *rep) {
    if ((f == NULL) || (rep == NULL) || (f->len != AIRCTRL_UID_REPORT_WIRE_LEN)) {
        return false;
    }
    memcpy(rep->uid, f->payload, AIRCTRL_UID_LEN);
    rep->current_id = f->payload[AIRCTRL_UID_LEN];
    return true;
}

/* -------------------------------------------------------------------------- */
/* Host Convenience Request Encoders                                          */
/* -------------------------------------------------------------------------- */

static inline size_t airctrl_encode_ping(uint8_t *out, size_t cap, uint8_t node_id) {
    return airctrl_frame_encode(out, cap, 0U, node_id, AIRCTRL_CMD_PING, NULL, 0U);
}

static inline size_t airctrl_encode_get_info(uint8_t *out, size_t cap, uint8_t node_id) {
    return airctrl_frame_encode(out, cap, 0U, node_id, AIRCTRL_CMD_GET_INFO, NULL, 0U);
}

static inline size_t airctrl_encode_set_outputs(uint8_t *out, size_t cap,
                                                uint8_t node_id, bool no_ack,
                                                uint16_t mask, uint16_t value) {
    uint8_t p[AIRCTRL_SET_OUTPUTS_WIRE_LEN];
    airctrl_put_u16(&p[0], mask);
    airctrl_put_u16(&p[2], value);
    return airctrl_frame_encode(out, cap, no_ack ? AIRCTRL_FLAG_NO_ACK : 0U,
                                node_id, AIRCTRL_CMD_SET_OUTPUTS, p, sizeof(p));
}

static inline size_t airctrl_encode_toggle_outputs(uint8_t *out, size_t cap,
                                                   uint8_t node_id, bool no_ack,
                                                   uint16_t mask) {
    uint8_t p[AIRCTRL_TOGGLE_WIRE_LEN];
    airctrl_put_u16(&p[0], mask);
    return airctrl_frame_encode(out, cap, no_ack ? AIRCTRL_FLAG_NO_ACK : 0U,
                                node_id, AIRCTRL_CMD_TOGGLE_OUTPUTS, p, sizeof(p));
}

static inline size_t airctrl_encode_pulse(uint8_t *out, size_t cap,
                                          uint8_t node_id, bool no_ack,
                                          uint16_t mask, uint16_t duration_ms) {
    uint8_t p[AIRCTRL_PULSE_WIRE_LEN];
    airctrl_put_u16(&p[0], mask);
    airctrl_put_u16(&p[2], duration_ms);
    return airctrl_frame_encode(out, cap, no_ack ? AIRCTRL_FLAG_NO_ACK : 0U,
                                node_id, AIRCTRL_CMD_PULSE_OUTPUT, p, sizeof(p));
}

static inline size_t airctrl_encode_all_off(uint8_t *out, size_t cap,
                                            uint8_t node_id, bool no_ack) {
    return airctrl_frame_encode(out, cap, no_ack ? AIRCTRL_FLAG_NO_ACK : 0U,
                                node_id, AIRCTRL_CMD_ALL_OFF, NULL, 0U);
}

static inline size_t airctrl_encode_set_config(uint8_t *out, size_t cap,
                                               uint8_t node_id, bool save_flash,
                                               uint8_t interlock_mask,
                                               uint16_t timeout_ms,
                                               uint16_t failsafe_mask) {
    uint8_t p[AIRCTRL_SET_CONFIG_WIRE_LEN];
    p[0] = save_flash ? 1U : 0U;
    p[1] = interlock_mask;
    airctrl_put_u16(&p[2], timeout_ms);
    airctrl_put_u16(&p[4], failsafe_mask);
    return airctrl_frame_encode(out, cap, 0U, node_id,
                                AIRCTRL_CMD_SET_CONFIG, p, sizeof(p));
}

static inline size_t airctrl_encode_set_id(uint8_t *out, size_t cap,
                                           uint8_t node_id, uint8_t new_id,
                                           bool save_flash) {
    uint8_t p[AIRCTRL_SET_ID_WIRE_LEN];
    p[0] = new_id;
    p[1] = save_flash ? 1U : 0U;
    return airctrl_frame_encode(out, cap, 0U, node_id,
                                AIRCTRL_CMD_SET_ID, p, sizeof(p));
}

static inline size_t airctrl_encode_identify(uint8_t *out, size_t cap,
                                             uint8_t node_id, uint16_t duration_ms) {
    uint8_t p[AIRCTRL_IDENTIFY_WIRE_LEN];
    airctrl_put_u16(&p[0], duration_ms);
    return airctrl_frame_encode(out, cap, 0U, node_id,
                                AIRCTRL_CMD_IDENTIFY, p, sizeof(p));
}

/**
 * @brief Encode one step of a host-driven multi-node LED waterfall/marquee.
 * Call periodically (e.g. every on_ms) while incrementing step_idx.
 */
static inline size_t airctrl_encode_waterfall_step(uint8_t *out, size_t cap,
                                                   const uint8_t *ids,
                                                   size_t id_count,
                                                   size_t step_idx,
                                                   uint16_t on_ms) {
    if ((ids == NULL) || (id_count == 0U)) {
        return 0U;
    }
    uint8_t target_id = ids[step_idx % id_count];
    return airctrl_encode_identify(out, cap, target_id, on_ms);
}

static inline size_t airctrl_encode_clear_faults(uint8_t *out, size_t cap,
                                                 uint8_t node_id) {
    return airctrl_frame_encode(out, cap, 0U, node_id,
                                AIRCTRL_CMD_CLEAR_FAULTS, NULL, 0U);
}

static inline size_t airctrl_encode_claim_mode(uint8_t *out, size_t cap,
                                               bool enable, uint16_t auto_exit_s) {
    uint8_t p[AIRCTRL_CLAIM_MODE_WIRE_LEN];
    p[0] = enable ? 1U : 0U;
    airctrl_put_u16(&p[1], auto_exit_s);
    return airctrl_frame_encode(out, cap, 0U, AIRCTRL_ADDR_BROADCAST,
                                AIRCTRL_CMD_CLAIM_MODE, p, sizeof(p));
}

static inline size_t airctrl_encode_poll_claimed(uint8_t *out, size_t cap) {
    return airctrl_frame_encode(out, cap, 0U, AIRCTRL_ADDR_BROADCAST,
                                AIRCTRL_CMD_POLL_CLAIMED, NULL, 0U);
}

static inline size_t airctrl_encode_assign_id_by_uid(uint8_t *out, size_t cap,
                                                     const uint8_t uid[AIRCTRL_UID_LEN],
                                                     uint8_t new_id,
                                                     bool save_flash) {
    uint8_t p[AIRCTRL_ASSIGN_ID_UID_WIRE_LEN];
    memcpy(&p[0], uid, AIRCTRL_UID_LEN);
    p[12] = new_id;
    p[13] = save_flash ? 1U : 0U;
    return airctrl_frame_encode(out, cap, 0U, AIRCTRL_ADDR_BROADCAST,
                                AIRCTRL_CMD_ASSIGN_ID_BY_UID, p, sizeof(p));
}

static inline size_t airctrl_encode_scan_uid(uint8_t *out, size_t cap,
                                             uint8_t slot_count, uint8_t slot_ms) {
    uint8_t p[AIRCTRL_SCAN_UID_WIRE_LEN];
    p[0] = slot_count;
    p[1] = slot_ms;
    return airctrl_frame_encode(out, cap, 0U, AIRCTRL_ADDR_BROADCAST,
                                AIRCTRL_CMD_SCAN_UID, p, sizeof(p));
}

#ifdef __cplusplus
}
#endif

#endif /* AIRCTRL_PROTO_H */
