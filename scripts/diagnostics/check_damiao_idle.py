#!/usr/bin/env python3
"""Host check for the stopped-motor DaMiao status query."""

from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory


root = Path(__file__).resolve().parents[2]
driver = (root / 'modules/motor/DMmotor/dmmotor.c').read_text()
app = (root / 'application/sentry/sentry_steer_nav2.c').read_text()
status_query = re.search(r'^void DMMotorReadEscId\(.*?^}', driver, re.M | re.S)
poll = re.search(r'^static void PollLowerYawStatus\(.*?^}', app, re.M | re.S)
period = re.search(r'^#define LOWER_YAW_STATUS_PERIOD_MS .*$', app, re.M)
assert status_query and poll and period, 'Stopped lower yaw has no status polling path'
conflict = re.search(r'^static uint8_t LowerYawSpeedIdConflicts\(.*?^}', app, re.M | re.S)
assert conflict, 'Lower yaw has no speed CAN ID collision check'
driver_header = (root / 'modules/motor/DMmotor/dmmotor.h').read_text()
speed_offset = re.search(r'^#define DM_SPEED_CONTROL_CAN_OFFSET .*$', driver_header, re.M)
assert speed_offset and 'enabled && rx_lower_spin_request && !lower_yaw_can_conflict' in app

harness = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#define FDCAN_STANDARD_ID 0u
#define FDCAN_DATA_FRAME 0u
#define FDCAN_DLC_BYTES_8 8u
#define FDCAN_ESI_ACTIVE 0u
#define FDCAN_BRS_OFF 0u
#define FDCAN_CLASSIC_CAN 0u
#define FDCAN_NO_TX_EVENTS 0u
#define MOTOR_STOP 0u

typedef int FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl;
} TxHeader;
typedef struct {
    void *can_handle;
    uint32_t tx_id;
    TxHeader txconf;
    uint8_t tx_buff[8];
} CANInstance;
typedef struct {
    CANInstance *motor_can_instace;
    uint8_t stop_flag;
    uint16_t esc_id_probe_target;
} DMMotorInstance;

static unsigned int sent;
static int can3;
static DMMotorInstance *lower_yaw_motor;
static uint8_t CANTransmit(CANInstance *frame, float timeout)
{
    const uint16_t motor_id = SENTRY_LOWER_YAW_MOTOR_ID;
    const uint8_t expected[8] = {(uint8_t)motor_id, (uint8_t)(motor_id >> 8), 0x33, 8, 0, 0, 0, 0};
    assert(frame->can_handle == &can3);
    assert(frame->txconf.Identifier == 0x7ff && frame->txconf.DataLength == 8);
    assert(frame->txconf.IdType == FDCAN_STANDARD_ID);
    assert(frame->txconf.TxFrameType == FDCAN_DATA_FRAME && frame->txconf.FDFormat == FDCAN_CLASSIC_CAN);
    assert(memcmp(frame->tx_buff, expected, sizeof(expected)) == 0);
    assert(timeout == 0.0f);
    ++sent;
    return 1;
}
'''

checks = r'''
int main(void)
{
    CANInstance can = {.can_handle = &can3, .tx_id = SENTRY_LOWER_YAW_MOTOR_ID, .tx_buff = {0x55}};
    DMMotorInstance motor = {.motor_can_instace = &can};
    lower_yaw_motor = &motor;
    DMMotorReadEscId(0, SENTRY_LOWER_YAW_MOTOR_ID);
    assert(sent == 0);
    PollLowerYawStatus(LOWER_YAW_STATUS_PERIOD_MS - 1);
    assert(sent == 0);
    PollLowerYawStatus(LOWER_YAW_STATUS_PERIOD_MS);
    PollLowerYawStatus(LOWER_YAW_STATUS_PERIOD_MS + 1);
    assert(sent == 1);
    PollLowerYawStatus(2 * LOWER_YAW_STATUS_PERIOD_MS);
    assert(sent == 2 && can.tx_buff[0] == 0x55);
    assert(can.tx_id == SENTRY_LOWER_YAW_MOTOR_ID && motor.esc_id_probe_target == can.tx_id);
    motor.stop_flag = 1;
    PollLowerYawStatus(3 * LOWER_YAW_STATUS_PERIOD_MS);
    assert(sent == 2);
    int can2;
    assert(LowerYawSpeedIdConflicts(&can3, 8, &can3, 0x208));
    assert(!LowerYawSpeedIdConflicts(&can3, 7, &can3, 0x208));
    assert(!LowerYawSpeedIdConflicts(&can3, 8, &can2, 0x208));
    return 0;
}
'''

with TemporaryDirectory() as tmp:
    executable = Path(tmp) / 'damiao_idle_check'
    config = (root / 'application/robot_configs/robot_sentry_swerve.h').read_text()
    target = re.search(r'^#define SENTRY_LOWER_YAW_MOTOR_ID .*$', config, re.M)
    assert target
    source = '\n'.join((target[0], harness, period[0], speed_offset[0], status_query[0], poll[0], conflict[0], checks))
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-x', 'c', '-', '-o', executable],
                   input=source, text=True, check=True)
    subprocess.run([executable], check=True)
print('DaMiao idle CAN3 status query check passed')
