/**
 * @file app_data_exchange.h
 * @brief 底盘通过 FDCAN3 接收云台遥控通道与云台反馈，回传底盘 IMU 数据和状态。
 * @author YLING
 * @date 2026/12/20
 *
 * 0x302 和 0x303 各携带四路遥控脉宽，单位为 µs。读取多路通道及其状态时应使用同一临界区。
 * 0x304~0x309 携带云台 Yaw 电机与 IMU 数据，0x301 携带云台运行状态和数据有效位。
 * 0x101~0x105 携带底盘 IMU 数据，0x106 携带底盘运行状态和数据有效位。
 */
#ifndef SENTRY_CHASSIS_APP_DATA_EXCHANGE_H
#define SENTRY_CHASSIS_APP_DATA_EXCHANGE_H

#include <stdbool.h>
#include <stdint.h>
#include "alg_rotation_matrix.h"
#include "drv_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GIMBAL_TO_CHASSIS_STATUS_ID       0x301U
#define GIMBAL_TO_CHASSIS_RC_CH1_4_ID     0x302U
#define GIMBAL_TO_CHASSIS_RC_CH5_8_ID     0x303U
#define GIMBAL_TO_CHASSIS_YAW_MOTOR_ID    0x304U
#define GIMBAL_TO_CHASSIS_IMU_ACC_XY_ID   0x305U
#define GIMBAL_TO_CHASSIS_IMU_ACCZ_GX_ID  0x306U
#define GIMBAL_TO_CHASSIS_IMU_GYRO_YZ_ID  0x307U
#define GIMBAL_TO_CHASSIS_IMU_RP_ID       0x308U
#define GIMBAL_TO_CHASSIS_IMU_YAW_T_ID    0x309U
#define GIMBAL_TO_CHASSIS_FRAME_SIZE      8U
#define GIMBAL_TO_CHASSIS_VERSION         1U
#define CHASSIS_TO_GIMBAL_VERSION         1U
#define GIMBAL_TO_CHASSIS_TIMEOUT_MS      100U
#define REMOTE_TIMEOUT_MS                 100U
#define REMOTE_CH_MIN_US                  1000U
#define REMOTE_CH_MAX_US                  2000U
#define CHASSIS_TO_GIMBAL_SEND_PERIOD_MS  5U   /* 200 Hz，总线负载更宽松；需要更高频可调回 2U~4U */

/** 云台 0x304 帧携带的 Yaw 电机相对角度与角速度。 */
typedef struct
{
    float yaw_angle;         /**< Yaw 相对底盘机械角，已折算到 [-pi, pi]，单位 rad。 */
    float yaw_omega;         /**< Yaw 关节角速度，单位 rad/s。 */
} Struct_Gimbal_Yaw_Motor_Data;

/** 云台 0x301 状态帧解码结果。 */
typedef struct
{
    uint32_t uptime_ms;      /**< 云台发送状态帧时的 HAL 毫秒计数。 */
    uint8_t version;         /**< 云台侧协议版本，当前应为 1。 */
    uint8_t sequence;        /**< 状态帧序号，0~255 回绕。 */
    bool yaw_motor_valid;    /**< flags bit0：Yaw 电机在线/反馈有效。 */
    bool imu_valid;          /**< flags bit1：云台 IMU 读取有效。 */
    bool attitude_valid;     /**< flags bit2：云台姿态解算与温度有效。 */
} Struct_Gimbal_To_Chassis_Status;

/**
 * @brief 底盘发送给云台的 0x106 状态帧所需的本地字段。
 *
 * 发送时按协议逐字段组帧，字节 0、1、2 依次存放版本、序号和有效位，字节 3 至 6 存放运行时间。
 * 字节 7 保留并置零。结构体内存布局与报文布局不同，应使用发送接口组帧。
 */
typedef struct
{
    uint32_t uptime_ms;      /**< 生成本组数据时的 HAL 毫秒计数，以大端顺序写入状态帧。 */
    uint8_t version;         /**< 协议版本号，取自 CHASSIS_TO_GIMBAL_VERSION，当前为 1。 */
    uint8_t sequence;        /**< 本组报文序号，每组装包时加 1，从 255 回绕到 0。 */
    bool imu_valid;          /**< 有效标志的第 0 位，要求设备就绪、读取成功且三轴加速度与角速度均为有限值。 */
    bool solved_valid;       /**< 有效标志的第 1 位，要求 imu_valid 为真、姿态已就绪且欧拉角和温度均为有限值。 */
} Struct_Chassis_To_Gimbal_Status;

/** 接收中断写入的最近有效脉宽。使用前还需检查对应帧的有效标志及超时状态 */
extern volatile uint16_t ch1;
extern volatile uint16_t ch2;
extern volatile uint16_t ch3;
extern volatile uint16_t ch4;
extern volatile uint16_t ch5;
extern volatile uint16_t ch6;
extern volatile uint16_t ch7;
extern volatile uint16_t ch8;

/** 由底盘发送函数更新的 0x106 状态。 */
extern Struct_Chassis_To_Gimbal_Status chassis_status;

extern volatile uint32_t last_ch1_4_ms;
extern volatile uint32_t last_ch5_8_ms;
extern volatile bool received_ch1_4;
extern volatile bool received_ch5_8;

extern Struct_Gimbal_Yaw_Motor_Data gimbal_yaw_motor;
extern Struct_IMU_Data gimbal_imu;
extern Struct_Gimbal_To_Chassis_Status gimbal_status;

extern volatile uint32_t last_gimbal_rx_ms;
extern volatile bool gimbal_rx_valid;

/**
 * @brief 短临界区内原子读取云台 Yaw 电机、IMU 与状态快照，并自动检查超时。
 * @note 任意输出指针可传 NULL；返回 true 仅代表 CAN 链路收到完整有效帧且未超时，
 *       各项传感器数据是否可用仍需检查 status_out 中的对应 valid 标志。
 */
bool App_Data_Exchange_Get_Gimbal_Snapshot(Struct_Gimbal_Yaw_Motor_Data *yaw_out,
                                           Struct_IMU_Data *imu_out,
                                           Struct_Gimbal_To_Chassis_Status *status_out);

/** @brief 云台反馈帧是否失联/超时。 */
bool App_Data_Exchange_Is_Gimbal_Timeout(void);

/**
 * @brief 启动 FDCAN3 并注册云台数据接收回调。
 *
 * 在 MX_FDCAN3_Init 完成后调用。启动后总线状态为 HAL_FDCAN_STATE_BUSY 时返回 HAL_OK，否则返回 HAL_ERROR。
 */
HAL_StatusTypeDef App_Data_Exchange_Init(void);

/**
 * @brief 将一组底盘 IMU 数据和状态分六帧发送给云台。
 *
 * 每组开始组包时复制数据、设置有效位并递增序号；发送队列满时保留当前帧索引，下次调用继续。
 *
 * @retval HAL_OK   全部帧已成功入队。
 * @retval HAL_BUSY 发送队列已满，下次调用继续发送。
 * @retval HAL_ERROR FDCAN3 未启动或发送失败。
 */
HAL_StatusTypeDef App_Data_Exchange_Send_Chassis(void);

/**
 * @brief 接收并校验云台发来的遥控通道（0x302/0x303）与云台反馈（0x304~0x309、0x301）。
 *
 * 只处理指定的 8 字节经典 CAN 标准数据帧：
 * - 0x302/0x303：每路为大端 uint16_t 脉宽（µs），四路全部合格后才更新时间戳及通道值，任一路越界则清除该组有效标志；
 * - 0x304~0x309：按顺序写入暂存区，收齐并在 0x301 校验版本通过后整块提交到 gimbal_yaw_motor、gimbal_imu 和 gimbal_status。
 *
 * @param Rx_Buffer CAN 驱动接收到的帧头和数据。
 */
void App_Data_Exchange_Gimbal_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);

#ifdef __cplusplus
}
#endif

#endif /* SENTRY_CHASSIS_APP_DATA_EXCHANGE_H */
