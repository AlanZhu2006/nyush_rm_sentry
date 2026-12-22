#include "bsp_can.h"

#include "bsp_log.h"

#include <stdlib.h>
#include <string.h>

#define CAN_BUS_COUNT 3U
#define CAN_BUSOFF_RETRY_MIN_MS 50U
#define CAN_BUSOFF_RETRY_MID_MS 100U
#define CAN_BUSOFF_RETRY_HIGH_MS 250U
#define CAN_BUSOFF_RETRY_MAX_MS 500U
#define CAN_EP_STALL_FLUSH_MS 100U
#define CAN_STATUS_LOG_MIN_MS 2000U

static CANInstance *can_instance[CAN_MX_REGISTER_CNT];
static uint8_t instance_count;

typedef struct
{
    volatile uint8_t started;
    volatile uint8_t recovering;
    volatile uint8_t recover_request;
    volatile uint8_t warning_request;
    volatile uint8_t tx_drop_log_pending;
    volatile uint8_t has_recovered;
    volatile uint8_t has_logged_status;
    volatile uint8_t has_logged_tx_drop;
    volatile uint8_t consecutive_busoff;
    volatile uint32_t psr;
    volatile uint32_t ecr;
    volatile uint32_t drop_psr;
    volatile uint32_t drop_ecr;
    volatile uint32_t recover_count;
    volatile uint32_t warning_count;
    volatile uint32_t tx_drop_count;
    volatile uint32_t probe_tx_mask;
    uint32_t last_recover_ms;
    uint32_t last_status_log_ms;
    uint32_t last_tx_drop_log_ms;
    uint32_t last_ep_flush_ms;
} CANBusHealth_s;

static CANBusHealth_s can_health[CAN_BUS_COUNT];

static uint32_t CANNowMs(void)
{
    return HAL_GetTick();
}

static FDCAN_HandleTypeDef *CANHandleByIndex(uint8_t index)
{
    switch (index)
    {
    case 0:
        return &hfdcan1;
    case 1:
        return &hfdcan2;
    case 2:
        return &hfdcan3;
    default:
        return NULL;
    }
}

static int8_t CANIndexByHandle(const FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1)
        return 0;
    if (hfdcan == &hfdcan2)
        return 1;
    if (hfdcan == &hfdcan3)
        return 2;
    return -1;
}

static uint32_t CANLengthToDlc(uint8_t length)
{
    static const uint32_t dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8,
    };
    return dlc[length];
}

static uint8_t CANDlcToLength(uint32_t dlc)
{
    return (uint8_t)(dlc & 0x0FU);
}

static uint32_t CANBusOffRetryIntervalMs(uint8_t consecutive_busoff)
{
    if (consecutive_busoff <= 1U)
        return CAN_BUSOFF_RETRY_MIN_MS;
    if (consecutive_busoff == 2U)
        return CAN_BUSOFF_RETRY_MID_MS;
    if (consecutive_busoff == 3U)
        return CAN_BUSOFF_RETRY_HIGH_MS;
    return CAN_BUSOFF_RETRY_MAX_MS;
}

static uint8_t CANBusInBusOffOrInit(const FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL || hfdcan->Instance == NULL)
        return 1U;
    return ((hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U) ||
           ((hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U);
}

static uint8_t CANBusNeedsRecovery(uint8_t index, const FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL || hfdcan->Instance == NULL || !can_health[index].started)
        return 0U;
    /* H7 FDCAN sets CCCR.INIT on bus-off and stays halted until software clears it. */
    return ((hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) != 0U);
}

static void CANMarkBusHealthyIfConfirmed(uint8_t index, const FDCAN_HandleTypeDef *hfdcan)
{
    CANBusHealth_s *health = &can_health[index];
    const uint32_t mask = health->probe_tx_mask;

    if (mask != 0U && (hfdcan->Instance->TXBTO & mask) != 0U)
    {
        health->probe_tx_mask = 0U;
        health->consecutive_busoff = 0U;
    }
}

static void CANRecordTxDrop(uint8_t index, uint32_t psr, uint32_t ecr)
{
    CANBusHealth_s *health = &can_health[index];
    health->tx_drop_count++;
    health->drop_psr = psr;
    health->drop_ecr = ecr;
    health->tx_drop_log_pending = 1U;
}

static HAL_StatusTypeDef CANConfigureReceive(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = 0,
        .FilterID2 = 0,
    };

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
        return HAL_ERROR;

    return HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                        FDCAN_REJECT,
                                        FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE,
                                        FDCAN_REJECT_REMOTE);
}

static HAL_StatusTypeDef CANEnableNotifications(FDCAN_HandleTypeDef *hfdcan)
{
    return HAL_FDCAN_ActivateNotification(hfdcan,
                                          FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                              FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                                              FDCAN_IT_BUS_OFF |
                                              FDCAN_IT_ERROR_WARNING |
                                              FDCAN_IT_ERROR_PASSIVE,
                                          0);
}

static HAL_StatusTypeDef CANStartBus(FDCAN_HandleTypeDef *hfdcan)
{
    const int8_t index = CANIndexByHandle(hfdcan);

    if (CANConfigureReceive(hfdcan) != HAL_OK)
        return HAL_ERROR;
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
        return HAL_ERROR;
    if (CANEnableNotifications(hfdcan) != HAL_OK)
        return HAL_ERROR;
    if (index >= 0)
        can_health[index].started = 1U;
    return HAL_OK;
}

static void CANLeaveBusOff(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL)
        return;

    /*
     * H7 FDCAN sets CCCR.INIT on bus-off and stays there until software
     * clears it. HAL_FDCAN_Start() only runs from READY, so force that
     * state rather than waiting for a full HAL_FDCAN_Init().
     */
    if (hfdcan->State == HAL_FDCAN_STATE_BUSY)
        (void)HAL_FDCAN_Stop(hfdcan);

    if (hfdcan->State != HAL_FDCAN_STATE_READY)
        hfdcan->State = HAL_FDCAN_STATE_READY;

    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
        hfdcan->State = HAL_FDCAN_STATE_BUSY;
    }

    hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;
    (void)CANEnableNotifications(hfdcan);
}

static void CANRecoverHandle(FDCAN_HandleTypeDef *hfdcan)
{
    const int8_t index = CANIndexByHandle(hfdcan);
    const uint32_t now_ms = CANNowMs();
    CANBusHealth_s *health;
    uint32_t retry_ms;

    if (index < 0)
        return;

    health = &can_health[index];
    retry_ms = CANBusOffRetryIntervalMs(health->consecutive_busoff);

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (health->recovering ||
        !CANBusNeedsRecovery((uint8_t)index, hfdcan) ||
        (health->has_recovered &&
         (uint32_t)(now_ms - health->last_recover_ms) < retry_ms))
    {
        __set_PRIMASK(irq_state);
        return;
    }

    health->recovering = 1U;
    health->has_recovered = 1U;
    health->last_recover_ms = now_ms;
    health->psr = hfdcan->Instance->PSR;
    health->ecr = hfdcan->Instance->ECR;
    health->recover_count++;
    health->recover_request = 1U;
    health->probe_tx_mask = 0U;
    if (health->consecutive_busoff < 255U)
        health->consecutive_busoff++;
    __set_PRIMASK(irq_state);

    CANLeaveBusOff(hfdcan);

    __DMB();
    health->recovering = 0U;
}

static void CANFlushStalledErrorPassive(uint8_t index, FDCAN_HandleTypeDef *hfdcan, uint32_t now_ms)
{
    CANBusHealth_s *health = &can_health[index];
    const uint32_t psr = hfdcan->Instance->PSR;
    const uint32_t ecr = hfdcan->Instance->ECR;
    const uint32_t pending = hfdcan->Instance->TXBRP;

    if (health->recovering || CANBusInBusOffOrInit(hfdcan))
        return;
    if ((psr & FDCAN_PSR_EP) == 0U || (ecr & 0xFFU) < 128U || pending == 0U)
        return;
    if ((uint32_t)(now_ms - health->last_ep_flush_ms) < CAN_EP_STALL_FLUSH_MS)
        return;

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (!health->recovering &&
        !CANBusInBusOffOrInit(hfdcan) &&
        (uint32_t)(now_ms - health->last_ep_flush_ms) >= CAN_EP_STALL_FLUSH_MS)
    {
        health->last_ep_flush_ms = now_ms;
        hfdcan->Instance->TXBCR = hfdcan->Instance->TXBRP;
    }
    __set_PRIMASK(irq_state);
}

static void CANLogPendingHealth(uint8_t index)
{
    CANBusHealth_s *health = &can_health[index];
    const uint32_t now_ms = CANNowMs();

    if ((health->recover_request || health->warning_request) &&
        (!health->has_logged_status ||
         (uint32_t)(now_ms - health->last_status_log_ms) >= CAN_STATUS_LOG_MIN_MS))
    {
        const uint32_t psr = health->psr;
        const uint32_t ecr = health->ecr;

        health->has_logged_status = 1U;
        health->last_status_log_ms = now_ms;

        if (health->recover_request)
        {
            health->recover_request = 0U;
            LOGERROR("[bsp_can] FDCAN%u bus-off recover count=%lu PSR=0x%08lx ECR=0x%08lx TEC=%lu REC=%lu LEC=%lu",
                     (unsigned)(index + 1U),
                     (unsigned long)health->recover_count,
                     (unsigned long)psr,
                     (unsigned long)ecr,
                     (unsigned long)(ecr & 0xFFU),
                     (unsigned long)((ecr >> 8) & 0x7FU),
                     (unsigned long)(psr & 0x7U));
        }

        if (health->warning_request)
        {
            health->warning_request = 0U;
            LOGWARNING("[bsp_can] FDCAN%u error status count=%lu PSR=0x%08lx ECR=0x%08lx TEC=%lu REC=%lu",
                       (unsigned)(index + 1U),
                       (unsigned long)health->warning_count,
                       (unsigned long)psr,
                       (unsigned long)ecr,
                       (unsigned long)(ecr & 0xFFU),
                       (unsigned long)((ecr >> 8) & 0x7FU));
        }
    }

    if (health->tx_drop_log_pending &&
        (!health->has_logged_tx_drop ||
         (uint32_t)(now_ms - health->last_tx_drop_log_ms) >= CAN_STATUS_LOG_MIN_MS))
    {
        const uint32_t psr = health->drop_psr;
        const uint32_t ecr = health->drop_ecr;

        health->tx_drop_log_pending = 0U;
        health->has_logged_tx_drop = 1U;
        health->last_tx_drop_log_ms = now_ms;
        LOGWARNING("[bsp_can] FDCAN%u TX skipped count=%lu PSR=0x%08lx TEC=%lu LEC=%lu",
                   (unsigned)(index + 1U),
                   (unsigned long)health->tx_drop_count,
                   (unsigned long)psr,
                   (unsigned long)(ecr & 0xFFU),
                   (unsigned long)(psr & 0x7U));
    }
}

void CANPollRecover(FDCAN_HandleTypeDef *hfdcan)
{
    const int8_t index = CANIndexByHandle(hfdcan);

    if (index < 0)
        return;

    CANMarkBusHealthyIfConfirmed((uint8_t)index, hfdcan);

    if (CANBusNeedsRecovery((uint8_t)index, hfdcan))
        CANRecoverHandle(hfdcan);
    else
        CANFlushStalledErrorPassive((uint8_t)index, hfdcan, CANNowMs());

    CANLogPendingHealth((uint8_t)index);
}

void CANPollRecoverAll(void)
{
    for (uint8_t i = 0; i < CAN_BUS_COUNT; ++i)
        CANPollRecover(CANHandleByIndex(i));
}

static void CANServiceInit(void)
{
    if (CANStartBus(&hfdcan1) != HAL_OK ||
        CANStartBus(&hfdcan2) != HAL_OK ||
        CANStartBus(&hfdcan3) != HAL_OK)
    {
        LOGERROR("[bsp_can] failed to start one or more FDCAN buses");
    }
    else
    {
        LOGINFO("[bsp_can] FDCAN1/2/3 service initialized");
    }
}

static void CANRestart(FDCAN_HandleTypeDef *hfdcan)
{
    const int8_t index = CANIndexByHandle(hfdcan);

    if (index >= 0)
        can_health[index].recovering = 1U;
    (void)HAL_FDCAN_Stop(hfdcan);
    if (HAL_FDCAN_Init(hfdcan) != HAL_OK || CANStartBus(hfdcan) != HAL_OK)
        LOGERROR("[bsp_can] FDCAN restart failed");
    if (index >= 0)
    {
        __DMB();
        can_health[index].recovering = 0U;
    }
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (config == NULL || config->can_handle == NULL || config->rx_id > 0x7FFU || config->tx_id > 0x7FFU)
    {
        LOGERROR("[bsp_can] invalid registration config");
        return NULL;
    }

    if (instance_count == 0U)
        CANServiceInit();

    if (instance_count >= CAN_MX_REGISTER_CNT)
    {
        LOGERROR("[bsp_can] CAN instance count exceeded %u", CAN_MX_REGISTER_CNT);
        return NULL;
    }

    for (uint8_t i = 0; i < instance_count; i++)
    {
        if (can_instance[i]->rx_id == config->rx_id &&
            can_instance[i]->can_handle == config->can_handle)
        {
            LOGERROR("[bsp_can] duplicate RX ID 0x%03lx", (unsigned long)config->rx_id);
            return NULL;
        }
    }

    CANInstance *instance = malloc(sizeof(*instance));
    if (instance == NULL)
    {
        LOGERROR("[bsp_can] allocation failed");
        return NULL;
    }
    memset(instance, 0, sizeof(*instance));

    instance->txconf.Identifier = config->tx_id;
    instance->txconf.IdType = FDCAN_STANDARD_ID;
    instance->txconf.TxFrameType = FDCAN_DATA_FRAME;
    instance->txconf.DataLength = FDCAN_DLC_BYTES_8;
    instance->txconf.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    instance->txconf.BitRateSwitch = FDCAN_BRS_OFF;
    instance->txconf.FDFormat = FDCAN_CLASSIC_CAN;
    instance->txconf.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    instance->txconf.MessageMarker = 0;
    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id;
    instance->rx_id = config->rx_id;
    instance->can_module_callback = config->can_module_callback;
    instance->id = config->id;

    can_instance[instance_count++] = instance;
    return instance;
}

uint8_t CANTransmit(CANInstance *instance, float timeout)
{
    FDCAN_HandleTypeDef *hfdcan;
    CANBusHealth_s *health;
    int8_t index;
    uint32_t psr;
    uint32_t ecr;

    if (instance == NULL || instance->can_handle == NULL)
        return 0;

    hfdcan = instance->can_handle;
    index = CANIndexByHandle(hfdcan);
    if (index < 0)
        return 0;

    health = &can_health[index];
    CANPollRecover(hfdcan);

    /* Never enqueue into or busy-wait on a bus that is bus-off, halted, or mid-recovery. */
    if (health->recovering || CANBusInBusOffOrInit(hfdcan))
    {
        CANRecordTxDrop((uint8_t)index, hfdcan->Instance->PSR, hfdcan->Instance->ECR);
        return 0;
    }

    /*
     * TX Error Passive (TEC >= 128, e.g. disconnected/unpowered bus with AckError):
     * keep at most one probe frame pending on the wire (refreshed by CANPollRecover)
     * instead of filling the 28-slot FIFO and starving healthy buses in a busy-wait.
     */
    psr = hfdcan->Instance->PSR;
    ecr = hfdcan->Instance->ECR;
    if ((psr & FDCAN_PSR_EP) != 0U && (ecr & 0xFFU) >= 128U && hfdcan->Instance->TXBRP != 0U)
    {
        CANRecordTxDrop((uint8_t)index, psr, ecr);
        return 0;
    }

    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        if (timeout <= 0.0f || (psr & FDCAN_PSR_EP) != 0U)
        {
            CANRecordTxDrop((uint8_t)index, psr, ecr);
            return 0;
        }

        const uint8_t use_dwt =
            ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U) &&
            ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) &&
            (SystemCoreClock >= 1000000U) &&
            (timeout <= 100.0f);
        const uint32_t start_cyc = use_dwt ? DWT->CYCCNT : 0U;
        const uint32_t timeout_cyc = use_dwt ? (uint32_t)(timeout * ((float)SystemCoreClock * 0.001f)) : 0U;
        const uint32_t start_tick = CANNowMs();
        const uint32_t timeout_ms = (uint32_t)(timeout + 0.999f);

        while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
        {
            psr = hfdcan->Instance->PSR;
            ecr = hfdcan->Instance->ECR;
            if (health->recovering || CANBusInBusOffOrInit(hfdcan) || (psr & FDCAN_PSR_EP) != 0U)
            {
                CANPollRecover(hfdcan);
                CANRecordTxDrop((uint8_t)index, psr, ecr);
                return 0;
            }
            if (use_dwt)
            {
                if ((uint32_t)(DWT->CYCCNT - start_cyc) > timeout_cyc)
                {
                    CANRecordTxDrop((uint8_t)index, psr, ecr);
                    return 0;
                }
            }
            else if ((uint32_t)(CANNowMs() - start_tick) >= timeout_ms)
            {
                CANRecordTxDrop((uint8_t)index, psr, ecr);
                return 0;
            }
        }
    }

    /* HAL selects the FIFO slot before writing it. Serialize concurrent senders and recovery. */
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (health->recovering || CANBusInBusOffOrInit(hfdcan) ||
        HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
    {
        __set_PRIMASK(irq_state);
        CANRecordTxDrop((uint8_t)index, hfdcan->Instance->PSR, hfdcan->Instance->ECR);
        return 0;
    }
    const uint32_t put_idx = (hfdcan->Instance->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    const HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,
                                                                   &instance->txconf,
                                                                   instance->tx_buff);
    if (status == HAL_OK && health->consecutive_busoff != 0U && health->probe_tx_mask == 0U)
        health->probe_tx_mask = (1UL << put_idx);
    __set_PRIMASK(irq_state);

    if (status != HAL_OK)
    {
        CANPollRecover(hfdcan);
        CANRecordTxDrop((uint8_t)index, hfdcan->Instance->PSR, hfdcan->Instance->ECR);
        return 0;
    }
    return 1;
}

void CANGetDebugInfo(FDCAN_HandleTypeDef *hfdcan, CAN_Debug_Info_s *out)
{
    if (hfdcan == NULL || out == NULL)
        return;

    out->tx_free_level = (uint8_t)HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
    out->hal_error = HAL_FDCAN_GetError(hfdcan);
    out->state = (uint32_t)HAL_FDCAN_GetState(hfdcan);
    out->esr = hfdcan->Instance->ECR;
    out->tsr = hfdcan->Instance->TXFQS;
    out->msr = hfdcan->Instance->PSR;
}

void CANSetAutoRetransmission(FDCAN_HandleTypeDef *hfdcan, uint8_t enable)
{
    if (hfdcan == NULL)
        return;
    hfdcan->Init.AutoRetransmission = enable ? ENABLE : DISABLE;
    CANRestart(hfdcan);
}

void CANSetAutoBusOff(FDCAN_HandleTypeDef *hfdcan, uint8_t enable)
{
    (void)hfdcan;
    (void)enable;
    LOGINFO("[bsp_can] FDCAN bus-off recovery is always enabled in software");
}

void CANSetMode(FDCAN_HandleTypeDef *hfdcan, uint32_t mode)
{
    if (hfdcan == NULL)
        return;
    hfdcan->Init.Mode = mode;
    CANRestart(hfdcan);
}

void CANSetDLC(CANInstance *instance, uint8_t length)
{
    if (instance == NULL || length == 0U || length > 8U)
    {
        LOGERROR("[bsp_can] invalid classic CAN payload length");
        return;
    }
    instance->txconf.DataLength = CANLengthToDlc(length);
}

static void CANFIFO0Callback(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    const int8_t index = CANIndexByHandle(hfdcan);

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
            return;

        if (index >= 0)
        {
            can_health[index].probe_tx_mask = 0U;
            can_health[index].consecutive_busoff = 0U;
        }

        uint8_t rx_length = CANDlcToLength(rx_header.DataLength);
        if (rx_length > sizeof(rx_data))
            rx_length = sizeof(rx_data);

        for (uint8_t i = 0; i < instance_count; i++)
        {
            CANInstance *instance = can_instance[i];
            if (instance->can_handle == hfdcan && instance->rx_id == rx_header.Identifier)
            {
                instance->rx_len = rx_length;
                memcpy(instance->rx_buff, rx_data, rx_length);
                if (instance->can_module_callback != NULL)
                    instance->can_module_callback(instance);
            }
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its)
{
    if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
        CANFIFO0Callback(hfdcan);

    if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        const int8_t index = CANIndexByHandle(hfdcan);
        if (index >= 0)
        {
            can_health[index].psr = hfdcan->Instance->PSR;
            can_health[index].ecr = hfdcan->Instance->ECR;
            can_health[index].warning_count++;
            can_health[index].warning_request = 1U;
        }
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    const int8_t index = CANIndexByHandle(hfdcan);
    CANBusHealth_s *health;

    if (index < 0)
        return;

    health = &can_health[index];
    health->psr = hfdcan->Instance->PSR;
    health->ecr = hfdcan->Instance->ECR;

    /*
     * Keep ISR strictly lock-free and reentrant: defer HAL_FDCAN_Stop/Start and
     * logging to task-context CANPollRecover() instead of mutating HAL state or
     * calling non-reentrant timing helpers from interrupt context.
     */
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U &&
        (hfdcan->Instance->PSR & FDCAN_PSR_BO) != 0U)
        return;

    if ((ErrorStatusITs & (FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE)) != 0U)
    {
        health->warning_count++;
        health->warning_request = 1U;
    }
}
