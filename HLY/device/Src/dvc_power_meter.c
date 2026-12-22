/**
 * @file dvc_power_meter.c
 * @brief CAN 功率计（power_meter_V3.0，INA228）底盘侧接收解码与控制实现。
 * @author YLING
 * @date 2026/12/21
 *
 * 接收中断按 0x401 → 0x402 → 0x403 顺序校验并暂存小端 IEEE-754 浮点数，
 * 收到 0x404 状态帧并通过版本与位图校验后整块提交，主循环/控制中断经短临界区原子读取。
 */

#include "dvc_power_meter.h"
#include <math.h>
#include <string.h>

#define POWER_METER_DATA_FRAME_MASK     0x07U  /* bit0~bit2 依次对应 0x401~0x403 */

Struct_Power_Meter chassis_power_meter = {0};

/**
 * @brief 从 4 字节大端缓冲区解码 uint32_t（对应 0x404 的 D3~D6 运行时间）。
 */
static uint32_t Unpack_U32_BE(const uint8_t *src)
{
    return ((uint32_t)src[0] << 24U) |
           ((uint32_t)src[1] << 16U) |
           ((uint32_t)src[2] << 8U) |
           ((uint32_t)src[3]);
}

void Dvc_Power_Meter_Init(Struct_Power_Meter *pm, FDCAN_HandleTypeDef *hfdcan)
{
    if (pm == NULL)
    {
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(pm, 0, sizeof(*pm));
    pm->hfdcan = hfdcan;
    __set_PRIMASK(primask);
}

void Dvc_Power_Meter_Reset(Struct_Power_Meter *pm)
{
    if (pm == NULL)
    {
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    FDCAN_HandleTypeDef *saved_hfdcan = pm->hfdcan;
    memset(pm, 0, sizeof(*pm));
    pm->hfdcan = saved_hfdcan;
    __set_PRIMASK(primask);
}

void Dvc_Power_Meter_CAN_RxCallback(Struct_Power_Meter *pm, const Struct_FDCAN_Rx_Buffer *rx)
{
    if ((pm == NULL) ||
        (rx == NULL) ||
        (rx->Header.IdType != FDCAN_STANDARD_ID) ||
        (rx->Header.RxFrameType != FDCAN_DATA_FRAME) ||
        (rx->Header.FDFormat != FDCAN_CLASSIC_CAN) ||
        (rx->Header.DataLength != FDCAN_DLC_BYTES_8))
    {
        return;
    }

    const uint32_t id = rx->Header.Identifier;
    if ((id < POWER_METER_VI_ID) || (id > POWER_METER_STATUS_ID))
    {
        return;
    }

    /* 1. 数据帧 0x401 ~ 0x403：严格按顺序写入暂存区，任一浮点非法即丢弃本组 */
    if (id <= POWER_METER_QT_ID)
    {
        Float_Uint_TypeDef val0 = {0};
        Float_Uint_TypeDef val1 = {0};
        memcpy(val0.b, &rx->Rx_Data[0], sizeof(val0.b));
        memcpy(val1.b, &rx->Rx_Data[4], sizeof(val1.b));

        if (!isfinite(val0.f) || !isfinite(val1.f))
        {
            pm->frame_mask = 0U;
            return;
        }

        switch (id)
        {
        case POWER_METER_VI_ID:  /* 0x401：每组第一帧，重置位图防止拼入上一轮残留帧 */
            pm->staging.bus_voltage = val0.f;
            pm->staging.current     = val1.f;
            pm->frame_mask          = 0x01U;
            break;

        case POWER_METER_PE_ID:  /* 0x402 */
            if (pm->frame_mask != 0x01U)
            {
                pm->frame_mask = 0U;
                return;
            }
            pm->staging.power  = val0.f;
            pm->staging.energy = val1.f;
            pm->frame_mask     = 0x03U;
            break;

        case POWER_METER_QT_ID:  /* 0x403 */
            if (pm->frame_mask != 0x03U)
            {
                pm->frame_mask = 0U;
                return;
            }
            pm->staging.charge   = val0.f;
            pm->staging.die_temp = val1.f;
            pm->frame_mask       = 0x07U;
            break;

        default:
            break;
        }
        return;
    }

    /* 2. 状态帧 0x404：每组最后一帧，版本与位图均校验通过后整块提交 */
    const uint8_t version = rx->Rx_Data[0];
    if ((version != POWER_METER_PROTOCOL_VERSION) ||
        (pm->frame_mask != POWER_METER_DATA_FRAME_MASK))
    {
        pm->frame_mask = 0U;
        return;
    }

    Struct_Power_Meter_Status next_status = {0};
    const uint8_t seq   = rx->Rx_Data[1];
    const uint8_t flags = rx->Rx_Data[2];

    next_status.version      = version;
    next_status.sequence     = seq;
    next_status.vi_valid     = (flags & POWER_METER_FLAG_VI_VALID) != 0U;
    next_status.pe_valid     = (flags & POWER_METER_FLAG_PE_VALID) != 0U;
    next_status.qt_valid     = (flags & POWER_METER_FLAG_QT_VALID) != 0U;
    next_status.alert_active = (flags & POWER_METER_FLAG_ALERT_ACTIVE) != 0U;
    next_status.uptime_ms    = Unpack_U32_BE(&rx->Rx_Data[3]);
    next_status.diag_flags   = rx->Rx_Data[7];

    /* 按 8 位回绕序号统计丢包组数 */
    if (pm->seq_initialized)
    {
        const uint8_t delta = (uint8_t)(seq - pm->last_seq);
        if (delta > 1U)
        {
            pm->rx_drop_cnt += (uint32_t)(delta - 1U);
        }
    }
    pm->last_seq        = seq;
    pm->seq_initialized = true;

    /* 整块提交并刷新本地接收时间戳 */
    pm->data       = pm->staging;
    pm->status     = next_status;
    pm->last_rx_ms = HAL_GetTick();
    pm->rx_valid   = true;
    pm->rx_packet_cnt++;
    pm->frame_mask = 0U;
}

bool Dvc_Power_Meter_Get_Snapshot(Struct_Power_Meter *pm,
                                  Struct_Power_Meter_Data *data_out,
                                  Struct_Power_Meter_Status *status_out)
{
    if (pm == NULL)
    {
        if (data_out != NULL)   { memset(data_out, 0, sizeof(*data_out)); }
        if (status_out != NULL) { memset(status_out, 0, sizeof(*status_out)); }
        return false;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now_ms = HAL_GetTick();
    if (pm->rx_valid && ((now_ms - pm->last_rx_ms) >= POWER_METER_TIMEOUT_MS))
    {
        pm->rx_valid = false;
    }

    const bool valid = pm->rx_valid;
    if (valid)
    {
        if (data_out != NULL)
        {
            *data_out = pm->data;
        }
        if (status_out != NULL)
        {
            *status_out = pm->status;
        }
    }

    __set_PRIMASK(primask);

    if (!valid)
    {
        if (data_out != NULL)
        {
            memset(data_out, 0, sizeof(*data_out));
        }
        if (status_out != NULL)
        {
            memset(status_out, 0, sizeof(*status_out));
        }
    }

    return valid;
}

bool Dvc_Power_Meter_Is_Online(Struct_Power_Meter *pm)
{
    return Dvc_Power_Meter_Get_Snapshot(pm, NULL, NULL);
}

bool Dvc_Power_Meter_Is_Timeout(Struct_Power_Meter *pm)
{
    return !Dvc_Power_Meter_Get_Snapshot(pm, NULL, NULL);
}

float Dvc_Power_Meter_Get_Power(Struct_Power_Meter *pm, float fallback_power)
{
    Struct_Power_Meter_Data data = {0};
    Struct_Power_Meter_Status status = {0};

    if (Dvc_Power_Meter_Get_Snapshot(pm, &data, &status) &&
        status.pe_valid &&
        ((status.diag_flags & POWER_METER_DIAG_MATHOF) == 0U) &&
        isfinite(data.power))
    {
        return data.power;
    }

    return fallback_power;
}

bool Dvc_Power_Meter_Get_Voltage(Struct_Power_Meter *pm, float *voltage_out)
{
    if (voltage_out == NULL)
    {
        return false;
    }

    Struct_Power_Meter_Data data = {0};
    Struct_Power_Meter_Status status = {0};
    if (Dvc_Power_Meter_Get_Snapshot(pm, &data, &status) &&
        status.vi_valid &&
        isfinite(data.bus_voltage))
    {
        *voltage_out = data.bus_voltage;
        return true;
    }

    *voltage_out = 0.0f;
    return false;
}

bool Dvc_Power_Meter_Get_Current(Struct_Power_Meter *pm, float *current_out)
{
    if (current_out == NULL)
    {
        return false;
    }

    Struct_Power_Meter_Data data = {0};
    Struct_Power_Meter_Status status = {0};
    if (Dvc_Power_Meter_Get_Snapshot(pm, &data, &status) &&
        status.vi_valid &&
        ((status.diag_flags & POWER_METER_DIAG_MATHOF) == 0U) &&
        isfinite(data.current))
    {
        *current_out = data.current;
        return true;
    }

    *current_out = 0.0f;
    return false;
}

HAL_StatusTypeDef Dvc_Power_Meter_Send_Clear_Accum(Struct_Power_Meter *pm)
{
    if ((pm == NULL) || (pm->hfdcan == NULL))
    {
        return HAL_ERROR;
    }

    const uint8_t tx_data[POWER_METER_FRAME_SIZE] = {
        POWER_METER_PROTOCOL_VERSION,
        POWER_METER_CMD_CLEAR_ACCUM,
        0U, 0U, 0U, 0U, 0U, 0U
    };

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    HAL_StatusTypeDef st;
    if (HAL_FDCAN_GetState(pm->hfdcan) != HAL_FDCAN_STATE_BUSY)
    {
        st = HAL_ERROR;
    }
    else if (HAL_FDCAN_GetTxFifoFreeLevel(pm->hfdcan) == 0U)
    {
        st = HAL_BUSY;
    }
    else
    {
        st = FDCAN_Send_Data(pm->hfdcan, POWER_METER_CMD_ID, FDCAN_STANDARD_ID, tx_data);
    }

    __set_PRIMASK(primask);
    return st;
}
