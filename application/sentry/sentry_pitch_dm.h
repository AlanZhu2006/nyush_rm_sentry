#ifndef SENTRY_PITCH_DM_H
#define SENTRY_PITCH_DM_H

#include <stdint.h>

#include "fdcan.h"

/*
 * Head pitch driven by a DaMiao motor in speed mode, with a position loop and
 * travel limits in this firmware.
 *
 * The operator sends a pitch rate in the USB head frame (positive = up). The
 * firmware integrates it into a target position clamped between the soft limits
 * (hard stops moved inward by a margin) and commands the DaMiao speed loop
 * toward that target. No host input can move the target past a soft limit.
 *
 * Arming: the first fresh head command enables the motor at zero speed. Motion
 * is allowed only after its feedback arrives and the measured position lies
 * between the hard stops (with a tolerance). A position outside them means the
 * DaMiao position frame has shifted (for example a multi-turn reset after power
 * loss), so the motor is stopped and a fault latches until the head command is
 * released and sent again.
 */

#define SENTRY_PITCH_STATUS_MAGIC 0x48435450u /* "PTCH" */

typedef enum
{
    SENTRY_PITCH_OFF = 0,      /* not registered (disabled in config) */
    SENTRY_PITCH_IDLE = 1,     /* registered, motor disabled */
    SENTRY_PITCH_ARMING = 2,   /* enabled at zero speed, waiting for feedback */
    SENTRY_PITCH_ACTIVE = 3,   /* position loop running */
    SENTRY_PITCH_FAULT = 4,    /* stopped; see fault */
} SentryPitchState_e;

typedef enum
{
    SENTRY_PITCH_FAULT_NONE = 0,
    SENTRY_PITCH_FAULT_NO_FEEDBACK = 1,  /* no enabled feedback while arming */
    SENTRY_PITCH_FAULT_OUT_OF_RANGE = 2, /* position outside the hard stops */
    SENTRY_PITCH_FAULT_LOST = 3,         /* feedback stopped while active */
    SENTRY_PITCH_FAULT_CAN_ID = 4,       /* speed-command CAN ID used by another motor */
    SENTRY_PITCH_FAULT_REGISTER = 5,     /* DaMiao registration failed */
} SentryPitchFault_e;

typedef uint8_t (*SentryPitchRxIdTakenFn)(const FDCAN_HandleTypeDef *bus, uint32_t rx_id);

/* Readable over J-Link as sentry_pitch_status.v (cache-line padded). */
typedef struct
{
    uint32_t magic;
    uint8_t state;
    uint8_t fault;
    uint8_t at_upper_limit;
    uint8_t at_lower_limit;
    float position_rad;      /* DaMiao output position */
    float target_rad;
    float rate_cmd_rad_s;    /* operator request, positive = up */
    float speed_cmd_rad_s;   /* sent to the DaMiao speed loop */
    float soft_upper_rad;
    float soft_lower_rad;
    uint32_t feedback_count;
    uint32_t arm_count;
    float velocity_rad_s;
} SentryPitchStatus_s;

void SentryPitchInit(SentryPitchRxIdTakenFn rx_id_taken);
/* enabled: a fresh head command with the enable flag. rate_mrad_s: positive = up. */
void SentryPitchUpdate(uint32_t now_ms, float dt_s, uint8_t enabled, int16_t rate_mrad_s);
/* Direct SP-frame vision angle+velocity tracking (sp_pitch_rad positive = up). */
void SentryPitchUpdateVision(uint32_t now_ms, float dt_s, uint8_t active, float sp_pitch_rad, float sp_pitch_vel_rad_s);
uint8_t SentryPitchAvailable(void);
uint8_t SentryPitchOnline(void);
uint8_t SentryPitchActive(void);
uint8_t SentryPitchAtUpperLimit(void);
uint8_t SentryPitchAtLowerLimit(void);
/* Copy of the published status (for USB health telemetry). */
void SentryPitchGetStatus(SentryPitchStatus_s *out);

#endif
