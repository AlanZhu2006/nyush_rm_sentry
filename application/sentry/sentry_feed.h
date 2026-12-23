#ifndef SENTRY_FEED_H
#define SENTRY_FEED_H

#include <stdint.h>

#include "fdcan.h"

/*
 * Sentry feed mechanism for the Nav2 swerve firmware:
 *   indexer  (拨盘)   M2006 / C610, speed loop (continuous + unjam backoff)
 *                     or angle loop (one-piece steps)
 *   rollers  (供弹口) two M3508 / C620, speed loop
 *
 * Control sources:
 *   1. J-Link debugger writes `sentry_feed_cmd` with an advancing heartbeat
 *      (scripts/diagnostics/feed_board_test.py) and reads `sentry_feed_status`
 *      / `sentry_feed_diag`.
 *   2. USB 0x03 feed frames arrive via `SentryFeedSetUsbCommandEx()`.
 *
 * `SentryFeedMotorTick()` is invoked at 1 kHz inside the motor control hook
 * (`LimitMotorOutputs`) and is the sole runtime owner of all feed motor PIDs,
 * enable/stop state, command timeout enforcement, jam detection, graduated
 * anti-jam recovery, roller-ready interlock, and local heat gating.
 */

#define SENTRY_FEED_CMD_MAGIC 0x46454544u  /* "FEED" */
#define SENTRY_FEED_DIAG_MAGIC 0x46444947u /* "FDIG" */
#define SENTRY_FEED_DIAG_VERSION 1u
#define SENTRY_FEED_CMD_TIMEOUT_MS 300u
#define SENTRY_FEED_MOTOR_COUNT 3u

/* Runtime flag bits packed into 0x83 health frame byte [23]. */
#define SENTRY_FEED_STATUS_FLAG_ACTIVE 0x01u
#define SENTRY_FEED_STATUS_FLAG_ROLLERS 0x02u
#define SENTRY_FEED_STATUS_FLAG_INDEXER 0x04u
#define SENTRY_FEED_STATUS_FLAG_STALLED 0x08u
#define SENTRY_FEED_STATUS_FLAG_MODE_MASK 0x30u
#define SENTRY_FEED_STATUS_FLAG_INHIBITED 0x40u
#define SENTRY_FEED_STATUS_FLAG_USB_SUPPORTED 0x80u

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

typedef enum
{
    SENTRY_FEED_SRC_NONE = 0,
    SENTRY_FEED_SRC_JLINK = 1,
    SENTRY_FEED_SRC_USB = 2,
} SentryFeedSource_e;

typedef enum
{
    SENTRY_FEED_UNJAM_NORMAL = 0,
    SENTRY_FEED_UNJAM_BACKOFF = 1,
    SENTRY_FEED_UNJAM_SETTLE = 2,
    SENTRY_FEED_UNJAM_HARD_JAM = 3,
} SentryFeedUnjamState_e;

typedef enum
{
    SENTRY_FEED_INHIBIT_NONE = 0u,
    SENTRY_FEED_INHIBIT_OFFLINE = (1u << 0),
    SENTRY_FEED_INHIBIT_PMM_OFF = (1u << 1),
    SENTRY_FEED_INHIBIT_ROLLERS = (1u << 2),
    SENTRY_FEED_INHIBIT_HEAT = (1u << 3),
    SENTRY_FEED_INHIBIT_HARD_JAM = (1u << 4),
} SentryFeedInhibit_e;

/* 20-byte J-Link command block (ABI-locked to feed_board_test.py). */
typedef struct
{
    uint32_t magic;       /* must equal SENTRY_FEED_CMD_MAGIC */
    uint32_t heartbeat;   /* host increments it at >= 10 Hz */
    uint8_t indexer_mode; /* SentryFeedIndexerMode_e */
    uint8_t step_request; /* STEP mode: each change advances one piece */
    uint8_t rollers_on;
    uint8_t reserved;     /* bit 0: explicit clear_fault request (with STOP) */
    float indexer_rpm;    /* output-shaft rpm, sign = direction */
    float roller_rpm;     /* rotor rpm, both rollers, sign = direction */
} SentryFeedCommand_s;

/* 28-byte motor telemetry slot (ABI-locked to feed_board_test.py). */
typedef struct
{
    uint8_t registration;   /* SentryFeedRegistration_e */
    uint8_t online;
    uint8_t can_bus;        /* 1..3 */
    uint8_t motor_id;       /* ESC ID 1..8 */
    uint16_t feedback_id;   /* 0x201..0x208 */
    uint16_t ecd;
    float rpm;              /* rotor rpm (after the direction flag) */
    float total_angle_deg;  /* rotor degrees (after the direction flag) */
    float output;           /* last command sent to the ESC (raw ESC polarity) */
    int16_t current;        /* measured, raw ESC polarity */
    uint8_t temperature;
    uint8_t enabled;
    uint32_t feedback_frames; /* incremented on new CAN RX frames */
} SentryFeedMotorStatus_s;

/* 112-byte J-Link status block (ABI-locked to feed_board_test.py). */
typedef struct
{
    uint32_t magic;
    uint32_t build_enabled;   /* SENTRY_FEED_ENABLED at compile time */
    uint32_t command_active;  /* 1 while a fresh, valid command is being executed */
    uint32_t heartbeat_seen;
    uint32_t steps_done;
    uint32_t indexer_stalled; /* latched on L3 hard jam until explicitly cleared */
    float indexer_target_angle_deg; /* logical rotor degrees in STEP mode */
    SentryFeedMotorStatus_s motor[SENTRY_FEED_MOTOR_COUNT];
} SentryFeedStatus_s;

/* Versioned diagnostic & calibration block (all signals in logical polarity). */
typedef struct
{
    uint32_t magic;                 /* SENTRY_FEED_DIAG_MAGIC ("FDIG") */
    uint32_t version;               /* SENTRY_FEED_DIAG_VERSION */
    uint8_t unjam_state;            /* SentryFeedUnjamState_e */
    uint8_t unjam_level;            /* 0=none, 1=micro, 2=deep, 3=hard_jam */
    uint8_t unjam_attempts;         /* consecutive unjam attempts since clean progress */
    uint8_t inhibit_flags;          /* SentryFeedInhibit_e bitmask */
    uint8_t rollers_ready;          /* 1 when both rollers track target with hysteresis */
    uint8_t command_source;         /* SentryFeedSource_e */
    uint8_t pmm_latched_off;        /* 1 if referee PMM feed 24V off (latched across dropout) */
    uint8_t dob_actuate_enabled;    /* SENTRY_FEED_DOB_ACTUATE at compile time */
    uint32_t total_unjams;          /* cumulative anti-jam triggers */
    uint32_t roller_shots_detected; /* diagnostic dual-roller dip count */
    uint32_t high_water_shots;      /* tooth high-water advances counted for heat */
    uint32_t ref_shots_seen;        /* referee 0x0207 events observed */
    float indexer_logical_rpm;      /* rotor rpm, logical polarity */
    float indexer_logical_current;  /* C610 raw units, logical polarity */
    float indexer_logical_output;   /* PID pre_current_ref, logical polarity */
    float dob_load;                 /* DOB disturbance torque estimate (raw units) */
    float dob_spike;                /* DOB fast-minus-slow residual (raw units) */
    float jam_energy;               /* forward blocked-impulse integrator (raw * s) */
    float rev_jam_energy;           /* reverse blocked-impulse integrator (raw * s) */
    float est_heat;                 /* local delay-compensated barrel heat */
    float heat_limit;               /* active barrel heat limit (0 = unknown/bench) */
    float cooling_rate;             /* barrel cooling per second */
    float ref_bullet_speed;         /* latest 0x0207 bullet speed (m/s) */
} SentryFeedDiag_s;

typedef struct
{
    uint8_t referee_online;    /* both 0x0201 state and 0x0202 power/heat fresh */
    uint8_t state_online;      /* 0x0201 robot state fresh (PMM 24V & limits valid) */
    uint8_t match_active;      /* game_progress == 4 */
    uint8_t pmm_feed_power_on; /* 0x0201 power_management_feed_output */
    uint8_t power_counter;     /* 0x0202 packet sequence counter */
    uint8_t shot_counter;      /* 0x0207 packet sequence counter */
    uint16_t barrel_heat;
    uint16_t barrel_heat_limit;
    uint16_t cooling_value;
    float bullet_speed;
} SentryFeedReferee_s;

_Static_assert(sizeof(SentryFeedCommand_s) == 20u, "SentryFeedCommand_s ABI changed");
_Static_assert(sizeof(SentryFeedMotorStatus_s) == 28u, "SentryFeedMotorStatus_s ABI changed");
_Static_assert(sizeof(SentryFeedStatus_s) == 112u, "SentryFeedStatus_s ABI changed");
_Static_assert(sizeof(SentryFeedDiag_s) == 76u, "SentryFeedDiag_s ABI changed");

/**
 * Returns non-zero if (bus, rx_id) is already taken by another motor. The
 * DJI driver loops forever on an ID clash, so the feed module asks first.
 */
typedef uint8_t (*SentryFeedRxIdTakenFn)(const FDCAN_HandleTypeDef *bus, uint32_t rx_id);

void SentryFeedInit(SentryFeedRxIdTakenFn rx_id_taken);
/* 1 kHz hook called from LimitMotorOutputs() inside StartMOTORTASK. */
void SentryFeedMotorTick(uint32_t now_ms);
/* 200 Hz housekeeping: J-Link command poll, diagnostics flush, and rate-limited logs. */
void SentryFeedTask(uint32_t now_ms);
/* Push a validated USB 0x03 feed command (rx_ms captured at RX ISR). */
void SentryFeedSetUsbCommand(uint32_t rx_ms, uint8_t enabled, uint8_t indexer_mode,
                             uint8_t step_request, uint8_t rollers_on,
                             float indexer_rpm, float roller_rpm);
void SentryFeedSetUsbCommandEx(uint32_t rx_ms, uint8_t enabled, uint8_t indexer_mode,
                               uint8_t step_request, uint8_t rollers_on,
                               uint8_t clear_fault, uint8_t disable_seen,
                               float indexer_rpm, float roller_rpm);
/* Immediate ISR notification when USB 0x03 disable arrives (dominates at 1 kHz). */
void SentryFeedNotifyUsbDisableFromIsr(void);
/* Push latest referee power/heat/shot telemetry from StartROBOTTASK. */
void SentryFeedSetReferee(uint32_t now_ms, const SentryFeedReferee_s *ref);
/* 1 if a registered feed motor sends feedback on rx_id on this bus. */
uint8_t SentryFeedUsesRxId(const FDCAN_HandleTypeDef *bus, uint32_t rx_id);
/* Bits 0..2: indexer, left roller, right roller online. Bits 4..6: registered. */
uint8_t SentryFeedOnlineBitmap(void);
/* Runtime flags and telemetry packed into 0x83 health frame bytes [23..26]:
   flags: bit0 active, bit1 rollers_on, bit2 indexer_on, bit3 stalled,
          bits4..5 indexer_mode (0=stop,1=speed,2=step), bit6 inhibited,
          bit7 usb_supported. */
void SentryFeedGetRuntimeStatus(uint8_t *flags_out, uint16_t *steps_done_out,
                                uint8_t *roller_rpm_25_out);

#endif // SENTRY_FEED_H
