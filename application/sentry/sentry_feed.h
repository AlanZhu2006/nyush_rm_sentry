#ifndef SENTRY_FEED_H
#define SENTRY_FEED_H

#include <stdint.h>

#include "fdcan.h"

/*
 * Sentry feed mechanism for the Nav2 swerve firmware:
 *   indexer  (拨盘)   M2006 / C610, speed loop or one-piece angle steps
 *   rollers  (供弹口) two M3508 / C620, speed loop
 *
 * There is no USB command for it yet. A host writes `sentry_feed_cmd` over
 * J-Link while the MCU runs (scripts/diagnostics/feed_board_test.py) and reads
 * `sentry_feed_status`. Output is allowed only while `heartbeat` keeps
 * changing; if the host stops writing for SENTRY_FEED_CMD_TIMEOUT_MS, every
 * feed motor is stopped.
 */

#define SENTRY_FEED_CMD_MAGIC 0x46454544u /* "FEED" */
#define SENTRY_FEED_CMD_TIMEOUT_MS 300u
#define SENTRY_FEED_MOTOR_COUNT 3u

typedef enum
{
    SENTRY_FEED_INDEXER = 0,
    SENTRY_FEED_ROLLER_L = 1,
    SENTRY_FEED_ROLLER_R = 2,
} SentryFeedMotor_e;

typedef enum
{
    SENTRY_FEED_INDEXER_STOP = 0,
    SENTRY_FEED_INDEXER_SPEED = 1, /* continuous, indexer_rpm at the output shaft */
    SENTRY_FEED_INDEXER_STEP = 2,  /* advance one piece each time step_request changes */
} SentryFeedIndexerMode_e;

/* Registration result per motor, readable in the status block. */
typedef enum
{
    SENTRY_FEED_REG_DISABLED = 0,
    SENTRY_FEED_REG_OK = 1,
    SENTRY_FEED_REG_ID_CONFLICT = 2, /* (bus, feedback ID) already used by another motor */
    SENTRY_FEED_REG_FAILED = 3,
} SentryFeedRegistration_e;

typedef struct
{
    uint32_t magic;       /* must equal SENTRY_FEED_CMD_MAGIC */
    uint32_t heartbeat;   /* host increments it at >= 10 Hz */
    uint8_t indexer_mode; /* SentryFeedIndexerMode_e */
    uint8_t step_request; /* STEP mode: each change advances one piece */
    uint8_t rollers_on;
    uint8_t reserved;
    float indexer_rpm;    /* output-shaft rpm, sign = direction */
    float roller_rpm;     /* rotor rpm, both rollers, sign = direction */
} SentryFeedCommand_s;

typedef struct
{
    uint8_t registration;   /* SentryFeedRegistration_e */
    uint8_t online;
    uint8_t can_bus;        /* 1..3 */
    uint8_t motor_id;       /* ESC ID 1..8 */
    uint16_t feedback_id;   /* 0x201..0x208 */
    uint16_t ecd;
    float rpm;              /* rotor rpm (after the direction flag) */
    float total_angle_deg;  /* rotor degrees */
    float output;           /* last command sent to the ESC (raw units) */
    int16_t current;        /* measured, raw units */
    uint8_t temperature;
    uint8_t enabled;
    uint32_t feedback_frames; /* counted by the control task, ~1 per cycle when online */
} SentryFeedMotorStatus_s;

typedef struct
{
    uint32_t magic;
    uint32_t build_enabled;   /* SENTRY_FEED_ENABLED at compile time */
    uint32_t command_active;  /* 1 while a fresh, valid command is being executed */
    uint32_t heartbeat_seen;
    uint32_t steps_done;
    uint32_t indexer_stalled; /* latched; clears when the host sends indexer_mode = STOP */
    float indexer_target_angle_deg; /* rotor degrees in STEP mode */
    SentryFeedMotorStatus_s motor[SENTRY_FEED_MOTOR_COUNT];
} SentryFeedStatus_s;

/*
 * The blocks live in cacheable AXI SRAM, and debugger accesses bypass the M7
 * D-cache. They are therefore 32-byte aligned, padded to whole cache lines and
 * symbol-exported as `sentry_feed_cmd` / `sentry_feed_status` (struct at
 * offset 0). The firmware invalidates the command lines before reading them
 * and cleans the status lines after writing them.
 */

/**
 * Returns non-zero if (bus, rx_id) is already taken by another motor. The
 * DJI driver loops forever on an ID clash, so the feed module asks first.
 */
typedef uint8_t (*SentryFeedRxIdTakenFn)(const FDCAN_HandleTypeDef *bus, uint32_t rx_id);

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken);
void SentryFeedTask(uint32_t now_ms);
void SentryFeedSetUsbCommand(uint32_t now_ms, uint8_t enable, uint8_t indexer_mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm);
/* Populate 0x83 health bytes 23..26 for USB/Foxglove telemetry. */
void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_out,
                                uint8_t *roller_rpm_25_out);
/* 1 if a registered feed motor sends feedback on rx_id on this bus. */
uint8_t SentryFeedUsesRxId(const FDCAN_HandleTypeDef *bus, uint32_t rx_id);
/* Bits 0..2: indexer, left roller, right roller online. Bits 4..6: registered. */
uint8_t SentryFeedOnlineBitmap(void);

#endif // SENTRY_FEED_H
