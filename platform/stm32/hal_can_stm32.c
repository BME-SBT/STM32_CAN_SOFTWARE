#include <string.h>

#include "fdcan.h"
#include "hal_can.h"
#include "hal_time.h"
#include "main.h"

#define STM32_CAN_MAX_FILTERS 8u

static hal_can_error_cb_t error_cb;
static hal_can_state_t last_reported_state = HAL_CAN_ERROR_ACTIVE;

static int dlc_to_hal(uint8_t dlc, uint32_t *hal_dlc)
{
    static const uint32_t values[] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };

    if (dlc > 8u) return -1;
    *hal_dlc = values[dlc];
    return 0;
}

static int dlc_from_hal(uint32_t hal_dlc, uint8_t *dlc)
{
    switch (hal_dlc) {
    case FDCAN_DLC_BYTES_0: *dlc = 0u; return 0;
    case FDCAN_DLC_BYTES_1: *dlc = 1u; return 0;
    case FDCAN_DLC_BYTES_2: *dlc = 2u; return 0;
    case FDCAN_DLC_BYTES_3: *dlc = 3u; return 0;
    case FDCAN_DLC_BYTES_4: *dlc = 4u; return 0;
    case FDCAN_DLC_BYTES_5: *dlc = 5u; return 0;
    case FDCAN_DLC_BYTES_6: *dlc = 6u; return 0;
    case FDCAN_DLC_BYTES_7: *dlc = 7u; return 0;
    case FDCAN_DLC_BYTES_8: *dlc = 8u; return 0;
    default: return -1;
    }
}

int hal_can_init(const uint16_t *accept_ids, uint8_t n_ids)
{
    FDCAN_FilterTypeDef filter;

    if ((n_ids != 0u && accept_ids == NULL) || n_ids > STM32_CAN_MAX_FILTERS) {
        Error_Handler();
        return -1;
    }

    for (uint8_t i = 0; i < n_ids; i++) {
        if (accept_ids[i] > 0x7FFu) {
            Error_Handler();
            return -1;
        }

        memset(&filter, 0, sizeof filter);
        filter.IdType = FDCAN_STANDARD_ID;
        filter.FilterIndex = i;
        filter.FilterType = FDCAN_FILTER_MASK;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1 = accept_ids[i];
        filter.FilterID2 = 0x7FFu;
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) {
            Error_Handler();
            return -1;
        }
    }

    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        Error_Handler();
        return -1;
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
        return -1;
    }

    last_reported_state = HAL_CAN_ERROR_ACTIVE;
    return 0;
}

int hal_can_send(const hal_can_frame_t *frame)
{
    FDCAN_TxHeaderTypeDef header;
    uint32_t data_length;

    if (frame == NULL || frame->id > 0x7FFu || dlc_to_hal(frame->dlc, &data_length) != 0)
        return -1;
    if (hal_can_get_state() == HAL_CAN_BUS_OFF) return -1;

    memset(&header, 0, sizeof header);
    header.Identifier = frame->id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = data_length;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0u;

    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, (uint8_t *)frame->data) == HAL_OK ? 0 : -1;
}

int hal_can_receive(hal_can_frame_t *frame)
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (frame == NULL) return -1;
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) != 0u) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
            Error_Handler();
            return -1;
        }
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME)
            continue;
        if (dlc_from_hal(header.DataLength, &frame->dlc) != 0) continue;

        frame->id = (uint16_t)header.Identifier;
        memcpy(frame->data, data, frame->dlc);
        frame->timestamp_ms = hal_time_tick_ms();
        return 1;
    }
    return 0;
}

hal_can_state_t hal_can_get_state(void)
{
    FDCAN_ProtocolStatusTypeDef status;
    hal_can_state_t state = HAL_CAN_BUS_OFF;

    if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &status) == HAL_OK) {
        state = status.BusOff ? HAL_CAN_BUS_OFF :
                (status.ErrorPassive ? HAL_CAN_ERROR_PASSIVE : HAL_CAN_ERROR_ACTIVE);
    }
    if (state != last_reported_state) {
        last_reported_state = state;
        if (error_cb != NULL) error_cb(state);
    }
    return state;
}

int hal_can_restart(void)
{
    if (HAL_FDCAN_Stop(&hfdcan1) != HAL_OK) return -1;
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) return -1;
    last_reported_state = HAL_CAN_ERROR_ACTIVE;
    return 0;
}

void hal_can_set_error_cb(hal_can_error_cb_t cb)
{
    error_cb = cb;
}
