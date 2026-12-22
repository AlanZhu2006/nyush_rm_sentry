#!/usr/bin/env python3
"""Host-side unit tests for bsp/can/bsp_can.c bus-off / error-passive isolation."""

from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSP_CAN_C = ROOT / "bsp" / "can" / "bsp_can.c"

STUB_HEADER = r"""
#ifndef TEST_STUB_H
#define TEST_STUB_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;

#define FDCAN_PSR_BO  (1UL << 7)
#define FDCAN_PSR_EW  (1UL << 6)
#define FDCAN_PSR_EP  (1UL << 5)
#define FDCAN_CCCR_INIT (1UL << 0)
#define FDCAN_TXFQS_TFQPI_Pos 16U
#define FDCAN_TXFQS_TFQPI (0x1FUL << FDCAN_TXFQS_TFQPI_Pos)
#define FDCAN_TXFQS_TFQF  (1UL << 21)

#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME  0U
#define FDCAN_FILTER_MASK 0U
#define FDCAN_FILTER_TO_RXFIFO0 0U
#define FDCAN_REJECT 0U
#define FDCAN_REJECT_REMOTE 0U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_RX_FIFO0 0U

#define FDCAN_DLC_BYTES_0 0U
#define FDCAN_DLC_BYTES_1 1U
#define FDCAN_DLC_BYTES_2 2U
#define FDCAN_DLC_BYTES_3 3U
#define FDCAN_DLC_BYTES_4 4U
#define FDCAN_DLC_BYTES_5 5U
#define FDCAN_DLC_BYTES_6 6U
#define FDCAN_DLC_BYTES_7 7U
#define FDCAN_DLC_BYTES_8 8U

#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE  (1UL << 0)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST (1UL << 3)
#define FDCAN_IT_ERROR_PASSIVE         (1UL << 23)
#define FDCAN_IT_ERROR_WARNING         (1UL << 24)
#define FDCAN_IT_BUS_OFF               (1UL << 25)

#define HAL_FDCAN_STATE_RESET 0U
#define HAL_FDCAN_STATE_READY 1U
#define HAL_FDCAN_STATE_BUSY  2U
#define HAL_FDCAN_ERROR_NONE  0U

#define CLEAR_BIT(REG, BIT) ((REG) &= ~(BIT))
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk (1UL << 0)

typedef struct {
    volatile uint32_t CCCR;
    volatile uint32_t ECR;
    volatile uint32_t PSR;
    volatile uint32_t TXFQS;
    volatile uint32_t TXBRP;
    volatile uint32_t TXBCR;
    volatile uint32_t TXBTO;
} FDCAN_GlobalTypeDef;

typedef struct {
    uint32_t AutoRetransmission;
    uint32_t Mode;
} FDCAN_InitTypeDef;

typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    FDCAN_InitTypeDef Init;
    uint32_t State;
    uint32_t ErrorCode;
} FDCAN_HandleTypeDef;

typedef struct {
    uint32_t IdType;
    uint32_t FilterIndex;
    uint32_t FilterType;
    uint32_t FilterConfig;
    uint32_t FilterID1;
    uint32_t FilterID2;
} FDCAN_FilterTypeDef;

typedef struct {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct {
    uint32_t Identifier;
    uint32_t DataLength;
} FDCAN_RxHeaderTypeDef;

typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
typedef struct { volatile uint32_t CTRL; volatile uint32_t CYCCNT; } DWT_Type;

extern CoreDebug_Type fake_coredebug;
extern DWT_Type fake_dwt;
extern uint32_t SystemCoreClock;
#define CoreDebug (&fake_coredebug)
#define DWT (&fake_dwt)

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t pri);
void __DMB(void);

HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan, FDCAN_FilterTypeDef *sFilterConfig);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t ActiveITs, uint32_t BufferIndexes);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *hfdcan);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *pTxHeader, const uint8_t *pTxData);
uint32_t HAL_FDCAN_GetError(const FDCAN_HandleTypeDef *hfdcan);
uint32_t HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *hfdcan);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo, FDCAN_RxHeaderTypeDef *pRxHeader, uint8_t *pRxData);

#endif
"""

BSP_LOG_STUB = r"""
#ifndef BSP_LOG_H
#define BSP_LOG_H
extern int log_info_count;
extern int log_warn_count;
extern int log_err_count;
#define LOGINFO(...)    do { if (0) printf(__VA_ARGS__); log_info_count++; } while (0)
#define LOGWARNING(...) do { if (0) printf(__VA_ARGS__); log_warn_count++; } while (0)
#define LOGERROR(...)   do { if (0) printf(__VA_ARGS__); log_err_count++; } while (0)
#endif
"""

TEST_HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include "bsp_can.h"

CoreDebug_Type fake_coredebug = {.DEMCR = CoreDebug_DEMCR_TRCENA_Msk};
DWT_Type fake_dwt = {.CTRL = DWT_CTRL_CYCCNTENA_Msk, .CYCCNT = 0U};
uint32_t SystemCoreClock = 550000000U;

static FDCAN_GlobalTypeDef reg1, reg2, reg3;
FDCAN_HandleTypeDef hfdcan1 = {.Instance = &reg1, .State = HAL_FDCAN_STATE_READY};
FDCAN_HandleTypeDef hfdcan2 = {.Instance = &reg2, .State = HAL_FDCAN_STATE_READY};
FDCAN_HandleTypeDef hfdcan3 = {.Instance = &reg3, .State = HAL_FDCAN_STATE_READY};

int log_info_count = 0;
int log_warn_count = 0;
int log_err_count = 0;

static uint32_t fake_tick_ms = 0U;
static uint32_t primask = 0U;
static int stop_count[3] = {0};
static int start_count[3] = {0};
static int tx_enq_count[3] = {0};
static int tffl_poll_count[3] = {0};
static int rx_pending[3] = {0};
static uint32_t rx_id_pending[3] = {0};
static int rx_cb_count = 0;

static int bus_idx(const FDCAN_HandleTypeDef *h) {
    if (h == &hfdcan1) return 0;
    if (h == &hfdcan2) return 1;
    if (h == &hfdcan3) return 2;
    return -1;
}

uint32_t HAL_GetTick(void) { return fake_tick_ms; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1U; }
void __set_PRIMASK(uint32_t pri) { primask = pri; }
void __DMB(void) {}

HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) { h->State = HAL_FDCAN_STATE_READY; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d) { (void)h;(void)a;(void)b;(void)c;(void)d; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b) { (void)h;(void)a;(void)b; return HAL_OK; }

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) {
    int i = bus_idx(h);
    if (h->State != HAL_FDCAN_STATE_READY) return HAL_ERROR;
    h->State = HAL_FDCAN_STATE_BUSY;
    h->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    start_count[i]++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) {
    int i = bus_idx(h);
    if (h->State != HAL_FDCAN_STATE_BUSY) return HAL_ERROR;
    h->Instance->CCCR |= FDCAN_CCCR_INIT;
    h->Instance->TXBRP = 0U;
    h->Instance->TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 28U;
    h->State = HAL_FDCAN_STATE_READY;
    stop_count[i]++;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) {
    int i = bus_idx(h);
    tffl_poll_count[i]++;
    /* Advance DWT slightly per poll so any healthy-bus timeout terminates cleanly */
    fake_dwt.CYCCNT += 55000U; /* 0.1 ms per poll */
    return h->Instance->TXFQS & 0x3FU;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data) {
    int i = bus_idx(h);
    (void)hdr; (void)data;
    uint32_t free_lvl = h->Instance->TXFQS & 0x3FU;
    if (h->State != HAL_FDCAN_STATE_BUSY || free_lvl == 0U) return HAL_ERROR;
    uint32_t put = (h->Instance->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    h->Instance->TXBTO &= ~(1UL << put);
    h->Instance->TXBRP |= (1UL << put);
    uint32_t next_put = (put < 31U) ? (put + 1U) : 4U;
    h->Instance->TXFQS = (next_put << FDCAN_TXFQS_TFQPI_Pos) | (free_lvl - 1U);
    tx_enq_count[i]++;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetError(const FDCAN_HandleTypeDef *h) { return h->ErrorCode; }
uint32_t HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *h) { return h->State; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo) {
    (void)fifo;
    return (uint32_t)rx_pending[bus_idx(h)];
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data) {
    int i = bus_idx(h);
    (void)fifo;
    if (rx_pending[i] <= 0) return HAL_ERROR;
    rx_pending[i]--;
    hdr->Identifier = rx_id_pending[i];
    hdr->DataLength = 8U;
    memset(data, 0xAA, 8U);
    return HAL_OK;
}

static void dummy_rx_cb(CANInstance *inst) { (void)inst; rx_cb_count++; }

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its);
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs);

int main(void) {
    reg1.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 28U;
    reg2.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 28U;
    reg3.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 28U;

    CAN_Init_Config_s cfg1 = {.can_handle = &hfdcan1, .tx_id = 0x200, .rx_id = 0x201, .can_module_callback = dummy_rx_cb};
    CAN_Init_Config_s cfg3 = {.can_handle = &hfdcan3, .tx_id = 0x1FF, .rx_id = 0x208, .can_module_callback = dummy_rx_cb};
    CANInstance *c1 = CANRegister(&cfg1);
    CANInstance *c3 = CANRegister(&cfg3);
    assert(c1 && c3);
    assert(start_count[0] == 1 && start_count[1] == 1 && start_count[2] == 1);

    /* Test 1: Healthy CAN1 transmits immediately without busy-waiting */
    tffl_poll_count[0] = 0;
    assert(CANTransmit(c1, 1.0f) == 1U);
    assert(tx_enq_count[0] == 1);
    assert(tffl_poll_count[0] <= 2);

    /* Test 2: CAN3 enters persistent Bus-Off (Bit0Error: BO=1, INIT=1, TEC=248).
       Verify: zero busy-wait, zero FIFO spam, exponential backoff 0 -> 50 -> 100 -> 250 -> 500 ms */
    reg3.PSR = FDCAN_PSR_BO | FDCAN_PSR_EP | FDCAN_PSR_EW | 5U;
    reg3.ECR = 0x000000F8U;
    reg3.CCCR = FDCAN_CCCR_INIT;
    reg3.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 0U; /* even if FIFO looked full */

    HAL_FDCAN_ErrorStatusCallback(&hfdcan3, FDCAN_IT_BUS_OFF);
    /* ISR must NOT call HAL_FDCAN_Stop/Start */
    assert(stop_count[2] == 0);

    fake_tick_ms = 5U;
    tffl_poll_count[2] = 0;
    tx_enq_count[2] = 0;
    /* 1st recovery runs immediately, clears INIT, but BO stays 1 during 128x11 bits -> TX skipped, 0 polls! */
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 1 && start_count[2] == 2);
    assert(tx_enq_count[2] == 0);
    assert(tffl_poll_count[2] == 0);

    /* Simulate bus-off re-latching immediately on probe */
    reg3.CCCR = FDCAN_CCCR_INIT;
    /* At t=54 ms (+49 ms): still throttled (< 50 ms) */
    fake_tick_ms = 54U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 1);
    /* At t=55 ms (+50 ms): 2nd recovery fires */
    fake_tick_ms = 55U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 2);

    /* Backoff -> 100 ms */
    reg3.CCCR = FDCAN_CCCR_INIT;
    fake_tick_ms = 154U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 2);
    fake_tick_ms = 155U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 3);

    /* Backoff -> 250 ms */
    reg3.CCCR = FDCAN_CCCR_INIT;
    fake_tick_ms = 404U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 3);
    fake_tick_ms = 405U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 4);

    /* Backoff -> 500 ms cap */
    reg3.CCCR = FDCAN_CCCR_INIT;
    fake_tick_ms = 904U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 4);
    fake_tick_ms = 905U;
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 5);

    /* Verify log spam rate-limiting across 1000 dropped TX calls */
    int warn_before = log_warn_count;
    reg3.CCCR = FDCAN_CCCR_INIT;
    for (int k = 0; k < 1000; ++k) {
        fake_tick_ms = 910U + (uint32_t)(k % 50);
        assert(CANTransmit(c3, 1.0f) == 0U);
    }
    assert(tffl_poll_count[2] == 0);
    assert((log_warn_count - warn_before) <= 1);

    /* Test 3: Physical bus recovers! BO clears, probe frame succeeds (TXBTO bit set) -> backoff resets! */
    fake_tick_ms = 1405U;
    assert(CANTransmit(c3, 1.0f) == 0U); /* triggers recovery #6, INIT=0, BO still 1 */
    assert(stop_count[2] == 6);
    reg3.PSR = 0U; /* 128x11 complete -> BO=0 */
    reg3.ECR = 0U;
    assert(CANTransmit(c3, 1.0f) == 1U); /* enqueues probe into slot 4 */
    assert(tx_enq_count[2] == 1);
    /* Hardware ACKs slot 4 -> TXBTO bit 4 set */
    reg3.TXBTO |= (1UL << 4);
    reg3.TXBRP = 0U;
    CANPollRecover(&hfdcan3);
    /* Now a later transient glitch should recover in 50 ms (NOT 500 ms)! */
    reg3.PSR = FDCAN_PSR_BO | 5U;
    reg3.CCCR = FDCAN_CCCR_INIT;
    fake_tick_ms = 1455U; /* +50 ms */
    assert(CANTransmit(c3, 1.0f) == 0U);
    assert(stop_count[2] == 7);

    /* Test 4: Disconnected/unpowered bus (AckError: BO=0, EP=1, TEC=128) -> at most 1 probe, 0 busy-wait, flushed every 100 ms */
    reg3.CCCR = 0U;
    reg3.PSR = FDCAN_PSR_EP | FDCAN_PSR_EW | 3U;
    reg3.ECR = 128U;
    reg3.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 28U;
    reg3.TXBRP = 0U;
    reg3.TXBCR = 0U;
    tx_enq_count[2] = 0;
    tffl_poll_count[2] = 0;

    fake_tick_ms = 2000U;
    assert(CANTransmit(c3, 1.0f) == 1U); /* 1 probe frame enqueued */
    assert(tx_enq_count[2] == 1 && reg3.TXBRP != 0U);
    /* Next 50 calls while un-ACKed: fail fast, 0 enqueue, 0 busy-wait! */
    for (int k = 1; k <= 50; ++k) {
        fake_tick_ms = 2000U + (uint32_t)k;
        assert(CANTransmit(c3, 1.0f) == 0U);
    }
    assert(tx_enq_count[2] == 1);
    assert(tffl_poll_count[2] <= 2);

    /* At +100 ms, CANPollRecover cancels stale pending TX (TXBCR = TXBRP) */
    fake_tick_ms = 2105U;
    CANPollRecover(&hfdcan3);
    assert(reg3.TXBCR != 0U);
    reg3.TXBRP = 0U; /* hardware finishes cancel */
    assert(CANTransmit(c3, 1.0f) == 1U); /* fresh probe enqueued! */
    assert(tx_enq_count[2] == 2);

    /* Test 5: RX frame resets backoff cleanly */
    rx_pending[2] = 1;
    rx_id_pending[2] = 0x208;
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(rx_cb_count == 1);

    /* Test 6: Healthy bus temporary TX FIFO full respects DWT timeout without hanging */
    reg1.PSR = 0U;
    reg1.ECR = 0U;
    reg1.CCCR = 0U;
    reg1.TXFQS = (4U << FDCAN_TXFQS_TFQPI_Pos) | 0U; /* full */
    tffl_poll_count[0] = 0;
    assert(CANTransmit(c1, 1.0f) == 0U);
    assert(tffl_poll_count[0] >= 10 && tffl_poll_count[0] <= 15); /* ~1.0 ms at 0.1 ms/poll */

    printf("ALL 6 CAN RECOVERY & ISOLATION TESTS PASSED!\n");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        (td / "fdcan.h").write_text(STUB_HEADER)
        (td / "bsp_log.h").write_text(BSP_LOG_STUB)
        (td / "test_can.c").write_text(TEST_HARNESS)
        exe = td / "test_can"
        cmd = [
            "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
            f"-I{td}", f"-I{BSP_CAN_C.parent}",
            str(BSP_CAN_C), str(td / "test_can.c"),
            "-o", str(exe),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
