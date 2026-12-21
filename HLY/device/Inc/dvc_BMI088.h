/**
 * @file dvc_BMI088.h
 * @brief BMI088 加速度计、陀螺仪和外部加热电阻的驱动接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 两个传感器共用 SPI1，通过各自的片选引脚区分。
 * 温控由独立接口启用；普通测温、加速度和角速度读取不会启动加热。
 */

#ifndef GIMBAL_G4_DVC_BMI088_H
#define GIMBAL_G4_DVC_BMI088_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
/* 允许 C++ 代码按 C 语言的链接方式调用本驱动。 */
extern "C" {
#endif

/**
 * @brief BMI088 初始化、寄存器通信和采样接口的返回状态。
 *
 * 调用方应先检查状态再使用输出。独立测温遇到无效读数时返回专用错误，整组采样则可能用 NAN 表示无效温度。
 */
typedef enum {
    BMI088_OK = 0,           /**< 当前操作成功。整组读取成功后仍需单独检查温度是否为有限值。 */
    BMI088_NOT_INITIALIZED,  /**< 传感器尚未通过初始化或重新初始化失败，读取接口暂不可用。 */
    BMI088_INVALID_ARGUMENT, /**< 参数或调用环境不符合要求，例如输出指针为空、时限为零或处于中断上下文。 */
    BMI088_SPI_ERROR,        /**< SPI 总线忙或传输出错，HAL 返回的超时单独映射为 BMI088_TIMEOUT。 */
    BMI088_ACC_ID_ERROR,     /**< 加速度计芯片标识与驱动期望的 0x1E 不符。 */
    BMI088_GYRO_ID_ERROR,    /**< 陀螺仪芯片标识与驱动期望的 0x0F 不符。 */
    BMI088_CONFIG_ERROR,     /**< 寄存器回读结果按有效位掩码筛选后与写入的配置值不一致。 */
    BMI088_TIMEOUT,          /**< 单次 SPI 传输超时，或整组读取已达到给定的毫秒时限。 */
    BMI088_TEMP_INVALID      /**< 独立测温接口未取得有效温度，调用方的温度输出值保持不变。 */
} Enum_BMI088_Status;

/**
 * @brief 一次 BMI088 读取完成后的六轴物理量、内部温度和主机时间。
 *
 * 加速度计与陀螺仪分次读取，两个传感器的采样时刻可能不同。加速度包含重力分量，六轴数据均未扣除零偏。
 * 整组读取失败时保留上一次样本，使用时需同时检查接口返回状态。
 */
typedef struct {
    float accel_x_m_s2;        /**< 传感器 X 轴加速度，由 ±6 g 量程下的有符号计数换算，单位为 m/s²。 */
    float accel_y_m_s2;        /**< 传感器 Y 轴加速度，由 ±6 g 量程下的有符号计数换算，单位为 m/s²。 */
    float accel_z_m_s2;        /**< 传感器 Z 轴加速度，由 ±6 g 量程下的有符号计数换算，单位为 m/s²。 */
    float gyro_x_rad_s;        /**< 绕传感器 X 轴的角速度，单位为 rad/s，应用层随后扣除 X 轴静止零偏。 */
    float gyro_y_rad_s;        /**< 绕传感器 Y 轴的角速度，单位为 rad/s，应用层随后扣除 Y 轴静止零偏。 */
    float gyro_z_rad_s;        /**< 绕传感器 Z 轴的角速度，单位为 rad/s，应用层随后扣除 Z 轴静止零偏。 */
    float temperature_c;       /**< 加速度计内部温度，单位为 ℃，温度寄存器高字节为 0x80 时取 NAN。 */
    uint32_t read_complete_ms; /**< 主机完成本组寄存器读取时的 HAL 毫秒计数，与传感器内部采样时刻可能有偏差。 */
} Struct_BMI088_Data;

/**
 * @brief 复位并配置 BMI088 加速度计与陀螺仪。
 *
 * 先停止正在运行的温控，在软复位前后分别探测芯片。逐项写入配置并按掩码回读校验，全部通过后才标记为就绪。
 *
 * @return 成功返回 BMI088_OK，失败返回对应的错误状态。
 * @note 必须先完成 MX_GPIO_Init() 和 MX_SPI1_Init()。
 *       本接口使用阻塞式 SPI 和启动延时，应由单个任务调用，避免并发访问。
 *       加速度计量程为 ±6 g，陀螺仪量程为 ±2000 °/s，输出数据率均为 400 Hz。
 */
Enum_BMI088_Status BMI088_Init(void);

/**
 * @brief 使用默认的 10 ms 总时限读取一组 BMI088 数据。
 *
 * 通过 BMI088_Read_Timed 获取三轴加速度、角速度、温度和读取完成时间。失败时保留原样本。
 *
 * @param sample 用于接收结果的结构体指针，不能为 NULL。
 * @return 成功返回 BMI088_OK；参数无效、未初始化或通信异常时返回对应状态。
 * @note 加速度计和陀螺仪分别读取，不保证采样时刻同步；温度通道更新较慢。
 *       本接口与初始化接口共用 SPI1 和驱动状态，应在同一任务中串行调用。
 */
Enum_BMI088_Status BMI088_Read(Struct_BMI088_Data *sample);

/**
 * @brief 单独读取并检查加速度计内部温度。
 *
 * 先核对加速度计标识，再读取温度。只在时限内得到有效结果时写入 temperature_c，单位为 ℃。
 */
Enum_BMI088_Status BMI088_ReadTemperature(float *temperature_c);
/**
 * @brief 在指定总时限内读取 BMI088 六轴数据及温度。
 *
 * budget_ms 须大于零，标识校验和各次寄存器读取共用该时限。整组读取成功后才写回样本。
 * 温度无效时六轴数据仍可能读取成功，此时 temperature_c 为 NAN。
 *
 * @param[out] sample 输出样本，读取失败时保留原值。
 * @param[in] budget_ms 整组 SPI 事务的总时限，单位为 ms。
 * @return 成功返回 BMI088_OK，达到时限返回 BMI088_TIMEOUT，其他错误返回相应状态。
 * @note 仅在允许 SysTick 运行的前台任务中调用。
 */
Enum_BMI088_Status BMI088_Read_Timed(Struct_BMI088_Data *sample, uint32_t budget_ms);

/**
 * @brief 初始化加热 PWM、BMI088 和温控 PID。
 *
 * 目标温度范围为 −40 至 84 ℃。初始化时先关闭输出，首次有效调节前保持关闭。
 *
 * @param[in] kp 比例增益（‰/℃），按当前温差（目标温度减去实测温度）调节加热占空比。
 * @param[in] ki 积分增益（‰/(℃·s)），按温差的时间积分调节占空比，取 0 时关闭积分项。
 * @param[in] kd 微分增益（‰·s/℃），按温差的变化率调节占空比，取 0 时关闭微分项。
 * @param[in] target_c 目标温度（℃），有效范围为 -40 至 84，含两端点。
 * @return 成功返回 true；失败返回 false，加热保持关闭。
 */
bool BMI088_Heater_Init(float kp, float ki, float kd, float target_c);

/**
 * @brief 根据温度反馈周期性调节加热占空比。
 *
 * 在同一前台任务反复调用，测温间隔为 1.5 s，占空比上限为 50%。实际调节间隔超过 3 s 时暂停加热并报告失败。
 * 温度比目标值高出至少 1 ℃ 时关闭加热并清除积分，仍视为正常状态。
 *
 * @return 正常返回 true；未启动、超时或硬件故障时返回 false。
 */
bool BMI088_Heater_Update(void);

/**
 * @brief 停止 BMI088 恒温控制并关闭加热输出。
 *
 * 清除运行和健康标志，关闭 PWM 并复位 PID。可重复调用，恢复温控前需要重新初始化。
 */
void BMI088_Heater_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* 结束 BMI088 驱动头文件的重复包含保护。 */
