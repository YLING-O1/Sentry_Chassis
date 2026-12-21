/**
 * @file app_data_exchange.c
 * @brief 底盘分帧接收云台遥控通道与云台反馈，按 0x101~0x106 的顺序回传底盘 IMU 数据和状态。
 * @author YLING
 * @date 2026/12/20
 *
 * 接收中断先校验帧内四路脉宽，全部合格后才更新对应通道、时间戳及有效标志。
 * 遥控脉宽与运行时间为大端，IMU 为 STM32G4 原生小端 float，发送过程不等待 FIFO。
 */

#include "app_data_exchange.h"
#include "app_chassis.h"
#include "app_IMU.h"
#include "drv_math.h"
#include <math.h>
#include <string.h>

#define GIMBAL_DATA_FRAME_MASK 0x3FU  /* bit0~bit5 依次对应 0x304~0x309 */

volatile uint16_t ch1 = 0U;
volatile uint16_t ch2 = 0U;
volatile uint16_t ch3 = 0U;
volatile uint16_t ch4 = 0U;
volatile uint16_t ch5 = 0U;
volatile uint16_t ch6 = 0U;
volatile uint16_t ch7 = 0U;
volatile uint16_t ch8 = 0U;

Struct_Chassis_To_Gimbal_Status chassis_status = {0};

volatile uint32_t last_ch1_4_ms = 0U;
volatile uint32_t last_ch5_8_ms = 0U;
volatile bool received_ch1_4 = false;
volatile bool received_ch5_8 = false;
static uint8_t next_seq = 0U;

static Struct_Gimbal_Yaw_Motor_Data gimbal_yaw_staging = {0};
static Struct_IMU_Data gimbal_imu_staging = {0};
static uint8_t gimbal_frame_mask = 0U;

Struct_Gimbal_Yaw_Motor_Data gimbal_yaw_motor = {0};
Struct_IMU_Data gimbal_imu = {0};
Struct_Gimbal_To_Chassis_Status gimbal_status = {0};

volatile uint32_t last_gimbal_rx_ms = 0U;
volatile bool gimbal_rx_valid = false;

/**
 * @brief 将两个浮点数打包到一帧数据中。
 *
 * 按本机字节序依次复制 a、b 各 4 字节，目标缓冲区须至少容纳 8 字节。
 */
static void Pack_Two_Float(uint8_t *dst, float a, float b)
{
    memcpy(&dst[0], &a, 4U);
    memcpy(&dst[4], &b, 4U);
}

bool App_Data_Exchange_Get_Gimbal_Snapshot(Struct_Gimbal_Yaw_Motor_Data *yaw_out,
                                           Struct_IMU_Data *imu_out,
                                           Struct_Gimbal_To_Chassis_Status *status_out)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now_ms = HAL_GetTick();
    if (gimbal_rx_valid && ((now_ms - last_gimbal_rx_ms) >= GIMBAL_TO_CHASSIS_TIMEOUT_MS))
    {
        gimbal_rx_valid = false;
    }

    const bool valid = gimbal_rx_valid;
    if (valid)
    {
        if (yaw_out != NULL)
        {
            *yaw_out = gimbal_yaw_motor;
        }
        if (imu_out != NULL)
        {
            *imu_out = gimbal_imu;
        }
        if (status_out != NULL)
        {
            *status_out = gimbal_status;
        }
    }

    __set_PRIMASK(primask);

    if (!valid)
    {
        if (yaw_out != NULL)
        {
            memset(yaw_out, 0, sizeof(*yaw_out));
        }
        if (imu_out != NULL)
        {
            memset(imu_out, 0, sizeof(*imu_out));
        }
        if (status_out != NULL)
        {
            memset(status_out, 0, sizeof(*status_out));
        }
    }

    return valid;
}

bool App_Data_Exchange_Is_Gimbal_Timeout(void)
{
    return !App_Data_Exchange_Get_Gimbal_Snapshot(NULL, NULL, NULL);
}

/**
 * @brief 启动 FDCAN3 并注册云台数据接收回调。
 *
 * 在 MX_FDCAN3_Init 完成后调用。启动后总线状态为 HAL_FDCAN_STATE_BUSY 时返回 HAL_OK，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef App_Data_Exchange_Init(void)
{
    CAN_Init(&hfdcan3, App_Data_Exchange_Gimbal_Callback);

    if (HAL_FDCAN_GetState(&hfdcan3) != HAL_FDCAN_STATE_BUSY)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief 将一组底盘 IMU 数据和状态分六帧发送给云台。
 *
 * 每组开始组包时复制数据、设置有效位并递增序号；发送队列满时保留当前帧索引，下次调用继续。
 *
 * @retval HAL_OK   全部帧已成功入队。
 * @retval HAL_BUSY 发送队列已满，下次调用继续发送。
 * @retval HAL_ERROR FDCAN3 未启动或发送失败。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Chassis(void)
{
    static uint8_t tx_data[6][8];
    static uint8_t tx_index = 6U;
    static uint32_t last_send_ms = 0U;
    static bool started = false;

    if (HAL_FDCAN_GetState(&hfdcan3) != HAL_FDCAN_STATE_BUSY)
    {
        tx_index = 6U;
        return HAL_ERROR;
    }

    /* 上一组数据发送完成后，重新获取底盘 IMU 数据 */
    if (tx_index == 6U)
    {
        const uint32_t now_ms = HAL_GetTick();
        if (started && ((now_ms - last_send_ms) < CHASSIS_TO_GIMBAL_SEND_PERIOD_MS))
        {
            return HAL_OK;
        }
        last_send_ms = now_ms;
        started = true;

        Struct_IMU_Data imu = chassis_imu;

        /* 判断 BMI088 是否初始化成功且读取正常。 */
        const bool read_valid = imu_ready && (imu_read_status == BMI088_OK);

        /* 判断六轴数据是否有效。 */
        chassis_status.imu_valid =
            read_valid &&
            isfinite(imu.Accel_X) &&
            isfinite(imu.Accel_Y) &&
            isfinite(imu.Accel_Z) &&
            isfinite(imu.Gyro_X) &&
            isfinite(imu.Gyro_Y) &&
            isfinite(imu.Gyro_Z);

        /* 判断姿态解算数据是否有效。 */
        const bool attitude_valid =
            chassis_status.imu_valid &&
            chassis_attitude_ready &&
            isfinite(imu.Roll) &&
            isfinite(imu.Pitch) &&
            isfinite(imu.Yaw);

        /* 判断温度数据是否有效。 */
        const bool temperature_valid = read_valid && isfinite(imu.temperature);

        /* 更新解算数据有效标志。 */
        chassis_status.solved_valid = attitude_valid && temperature_valid;

        /* 六轴数据异常时置零。 */
        if (!chassis_status.imu_valid)
        {
            imu.Accel_X = 0.0f;
            imu.Accel_Y = 0.0f;
            imu.Accel_Z = 0.0f;

            imu.Gyro_X = 0.0f;
            imu.Gyro_Y = 0.0f;
            imu.Gyro_Z = 0.0f;
        }

        /* 姿态解算异常时置零。 */
        if (!attitude_valid)
        {
            imu.Roll  = 0.0f;
            imu.Pitch = 0.0f;
            imu.Yaw   = 0.0f;
        }

        /* 温度数据异常时置零。 */
        if (!temperature_valid)
        {
            imu.temperature = 0.0f;
        }

        /* 每帧携带两个小端 IEEE-754 单精度浮点数 */
        Pack_Two_Float(tx_data[0], imu.Accel_X, imu.Accel_Y);      /* 0x101 */
        Pack_Two_Float(tx_data[1], imu.Accel_Z, imu.Gyro_X);       /* 0x102 */
        Pack_Two_Float(tx_data[2], imu.Gyro_Y,  imu.Gyro_Z);       /* 0x103 */
        Pack_Two_Float(tx_data[3], imu.Roll,    imu.Pitch);        /* 0x104 */
        Pack_Two_Float(tx_data[4], imu.Yaw,     imu.temperature);  /* 0x105 */

        /* 更新底盘运行状态 */
        chassis_status.version = CHASSIS_TO_GIMBAL_VERSION;
        chassis_status.sequence = next_seq++;
        chassis_status.uptime_ms = HAL_GetTick();

        /* 组装状态帧 0x106 */
        tx_data[5][0] = chassis_status.version;
        tx_data[5][1] = chassis_status.sequence;
        tx_data[5][2] = (chassis_status.imu_valid ? 0x01U : 0x00U) | (chassis_status.solved_valid ? 0x02U : 0x00U);
        Math_Endian_Reverse_32_Copy(&chassis_status.uptime_ms, &tx_data[5][3]);
        tx_data[5][7] = 0U;

        tx_index = 0U;
    }

    /* 按照 0x101~0x106 的顺序依次发送 */
    while (tx_index < 6U)
    {
        if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) == 0U)
        {
            return HAL_BUSY;
        }

        HAL_StatusTypeDef status = FDCAN_Send_Data(&hfdcan3, 0x101U + tx_index,
                                                   FDCAN_STANDARD_ID, tx_data[tx_index]);

        if (status != HAL_OK)
        {
            tx_index = 6U;   /* 顺手避免异常返回后卡在半组旧缓存 */
            return status;
        }

        tx_index++;
    }

    return HAL_OK;
}

/**
 * @brief 接收并校验云台发来的遥控通道（0x302/0x303）与云台反馈（0x304~0x309、0x301）。
 *
 * 只处理指定的 8 字节经典 CAN 标准数据帧：
 * - 0x302/0x303：四路脉宽全部合格后才更新时间戳及通道值，任一路越界则清除该组有效标志；
 * - 0x304~0x309：按顺序写入暂存区，收齐并在 0x301 校验版本通过后整块提交。
 *
 * @param Rx_Buffer CAN 驱动接收到的帧头和数据。
 */
void App_Data_Exchange_Gimbal_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    if (Rx_Buffer == NULL ||
        Rx_Buffer->Header.IdType != FDCAN_STANDARD_ID ||
        Rx_Buffer->Header.RxFrameType != FDCAN_DATA_FRAME ||
        Rx_Buffer->Header.FDFormat != FDCAN_CLASSIC_CAN ||
        Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
    {
        return;
    }

    const uint32_t id = Rx_Buffer->Header.Identifier;

    /* 1. 遥控帧 0x302 / 0x303（逻辑与原来完全一致） */
    if (id == GIMBAL_TO_CHASSIS_RC_CH1_4_ID || id == GIMBAL_TO_CHASSIS_RC_CH5_8_ID)
    {
        const bool first_group = (id == GIMBAL_TO_CHASSIS_RC_CH1_4_ID);
        uint16_t us[4];
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            Math_Endian_Reverse_16_Copy(&Rx_Buffer->Rx_Data[2U * i], &us[i]);
            if (us[i] < REMOTE_CH_MIN_US || us[i] > REMOTE_CH_MAX_US)
            {
                if (first_group)
                {
                    received_ch1_4 = false;
                }
                else
                {
                    received_ch5_8 = false;
                }
                return;
            }
        }

        if (first_group)
        {
            ch1 = us[0];
            ch2 = us[1];
            ch3 = us[2];
            ch4 = us[3];
            last_ch1_4_ms = HAL_GetTick();
            received_ch1_4 = true;
        }
        else
        {
            ch5 = us[0];
            ch6 = us[1];
            ch7 = us[2];
            ch8 = us[3];
            last_ch5_8_ms = HAL_GetTick();
            received_ch5_8 = true;
        }
        return;
    }

    /* 2. 云台反馈数据帧 0x304~0x309：严格按顺序写入暂存区 */
    if (id >= GIMBAL_TO_CHASSIS_YAW_MOTOR_ID && id <= GIMBAL_TO_CHASSIS_IMU_YAW_T_ID)
    {
        Float_Uint_TypeDef value_0 = {0};
        Float_Uint_TypeDef value_1 = {0};
        memcpy(value_0.b, &Rx_Buffer->Rx_Data[0], sizeof(value_0.b));
        memcpy(value_1.b, &Rx_Buffer->Rx_Data[4], sizeof(value_1.b));

        if (!isfinite(value_0.f) || !isfinite(value_1.f))
        {
            gimbal_frame_mask = 0U;
            return;
        }

        switch (id)
        {
        case GIMBAL_TO_CHASSIS_YAW_MOTOR_ID:   /* 0x304：每组第一帧，重置位图 */
            gimbal_yaw_staging.yaw_angle = value_0.f;
            gimbal_yaw_staging.yaw_omega = value_1.f;
            gimbal_frame_mask = (1U << 0);
            break;
        case GIMBAL_TO_CHASSIS_IMU_ACC_XY_ID:  /* 0x305 */
            if (gimbal_frame_mask != 0x01U) { gimbal_frame_mask = 0U; return; }
            gimbal_imu_staging.Accel_X = value_0.f;
            gimbal_imu_staging.Accel_Y = value_1.f;
            gimbal_frame_mask = 0x03U;
            break;
        case GIMBAL_TO_CHASSIS_IMU_ACCZ_GX_ID: /* 0x306 */
            if (gimbal_frame_mask != 0x03U) { gimbal_frame_mask = 0U; return; }
            gimbal_imu_staging.Accel_Z = value_0.f;
            gimbal_imu_staging.Gyro_X  = value_1.f;
            gimbal_frame_mask = 0x07U;
            break;
        case GIMBAL_TO_CHASSIS_IMU_GYRO_YZ_ID: /* 0x307 */
            if (gimbal_frame_mask != 0x07U) { gimbal_frame_mask = 0U; return; }
            gimbal_imu_staging.Gyro_Y = value_0.f;
            gimbal_imu_staging.Gyro_Z = value_1.f;
            gimbal_frame_mask = 0x0FU;
            break;
        case GIMBAL_TO_CHASSIS_IMU_RP_ID:      /* 0x308 */
            if (gimbal_frame_mask != 0x0FU) { gimbal_frame_mask = 0U; return; }
            gimbal_imu_staging.Roll  = value_0.f;
            gimbal_imu_staging.Pitch = value_1.f;
            gimbal_frame_mask = 0x1FU;
            break;
        case GIMBAL_TO_CHASSIS_IMU_YAW_T_ID:   /* 0x309 */
            if (gimbal_frame_mask != 0x1FU) { gimbal_frame_mask = 0U; return; }
            gimbal_imu_staging.Yaw         = value_0.f;
            gimbal_imu_staging.temperature = value_1.f;
            gimbal_frame_mask = 0x3FU;
            break;
        default:
            break;
        }
        return;
    }

    /* 3. 云台状态帧 0x301：每组最后一帧，校验通过后整块提交 */
    if (id == GIMBAL_TO_CHASSIS_STATUS_ID)
    {
        const uint8_t version = Rx_Buffer->Rx_Data[0];
        if (version != GIMBAL_TO_CHASSIS_VERSION ||
            gimbal_frame_mask != GIMBAL_DATA_FRAME_MASK)
        {
            gimbal_frame_mask = 0U;
            return;
        }

        Struct_Gimbal_To_Chassis_Status next_status = {0};
        const uint8_t flags = Rx_Buffer->Rx_Data[2];
        next_status.version         = version;
        next_status.sequence        = Rx_Buffer->Rx_Data[1];
        next_status.yaw_motor_valid = (flags & (1U << 0)) != 0U;
        next_status.imu_valid       = (flags & (1U << 1)) != 0U;
        next_status.attitude_valid  = (flags & (1U << 2)) != 0U;
        Math_Endian_Reverse_32_Copy(&Rx_Buffer->Rx_Data[3], &next_status.uptime_ms);

        gimbal_yaw_motor  = gimbal_yaw_staging;
        gimbal_imu        = gimbal_imu_staging;
        gimbal_status     = next_status;
        last_gimbal_rx_ms = HAL_GetTick();
        gimbal_rx_valid   = true;
        gimbal_frame_mask = 0U;
    }
}
