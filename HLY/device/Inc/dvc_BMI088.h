/**
 * @file dvc_BMI088.h
 * @brief BMI088 加速度计、陀螺仪和外部加热电阻的驱动接口
 * @author YLING
 * @date 2026/12/20
 *
 * 两个传感器共用 SPI1，通过各自的片选引脚区分
 * 温控由独立接口启用；普通测温、加速度和角速度读取不会启动加热
 */

#ifndef DVC_BMI088_H
#define DVC_BMI088_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief BMI088 初始化、通信和采样结果
 *
 * 调用方应检查状态后再使用输出。超时单独返回 BMI088_TIMEOUT，其他 SPI 传输错误返回 BMI088_SPI_ERROR
 */
typedef enum
{
    BMI088_OK = 0,            /**< 本次操作成功 */
    BMI088_NOT_INITIALIZED,   /**< 传感器尚未成功初始化 */
    BMI088_INVALID_ARGUMENT,  /**< 参数、调用环境或时限设置无效 */
    BMI088_SPI_ERROR,         /**< SPI 总线忙或发生超时以外的传输错误 */
    BMI088_ACC_ID_ERROR,      /**< 加速度计标识与预期值 0x1E 不符 */
    BMI088_GYRO_ID_ERROR,     /**< 陀螺仪标识与预期值 0x0F 不符 */
    BMI088_CONFIG_ERROR,      /**< 寄存器回读值与配置的有效位不符 */
    BMI088_TIMEOUT,           /**< SPI 传输超时或整组读取时限耗尽 */
    BMI088_TEMP_INVALID       /**< 独立测温接口未获得有效温度 */
} Enum_BMI088_Status;

/**
 * @brief BMI088 一次读取的三轴加速度、角速度和温度
 *
 * 加速度包含重力分量，两组三轴数据按传感器坐标系保存，尚未校正零偏。读取完成时间由主机记录
 */
typedef struct
{
    float accel_x_m_s2;         /**< X 轴加速度（m/s²） */
    float accel_y_m_s2;         /**< Y 轴加速度（m/s²） */
    float accel_z_m_s2;         /**< Z 轴加速度（m/s²） */
    float gyro_x_rad_s;         /**< X 轴角速度（rad/s） */
    float gyro_y_rad_s;         /**< Y 轴角速度（rad/s） */
    float gyro_z_rad_s;         /**< Z 轴角速度（rad/s） */
    float temperature_c;        /**< 传感器温度（℃），温度通道无有效结果时为 NAN */
    uint32_t read_complete_ms;  /**< 主机完成整组寄存器读取时的系统时钟读数（ms） */
} Struct_BMI088_Data;

/**
 * @brief BMI088 DMA 整组采样完成回调函数类型
 *
 * 在 SPI1 DMA 完成中断上下文中被调用：
 * - status == BMI088_OK 时，sample 指向本次解算好的完整六轴与缓存温度数据；
 * - status != BMI088_OK 时，sample 可能为 NULL，表示本次 SPI/DMA 传输或芯片 ID 校验异常
 */
typedef void (*BMI088_DMA_Sample_Callback)(const Struct_BMI088_Data *sample, Enum_BMI088_Status status);

/**
 * @brief 探测、复位并配置 BMI088 加速度计与陀螺仪
 *
 * 首次探测和软复位后均需确认芯片标识，所有配置项通过掩码回读校验后才标记为就绪
 * 同时配置陀螺仪 1000 Hz DRDY 中断输出引脚（默认 INT3，推挽高电平有效）
 *
 * @return 成功返回 BMI088_OK，失败返回对应的错误状态
 * @note 必须先完成 MX_GPIO_Init() 和 MX_SPI1_Init()
 *       本接口使用阻塞式 SPI 和启动延时，应由单个任务调用，避免并发访问
 *       加速度计量程为 ±6 g（400 Hz），陀螺仪量程为 ±2000 °/s（1000 Hz）
 *       重新初始化会先停止正在运行的温控与 DMA 采样；初始化失败后需先恢复初始化再读取
 */
Enum_BMI088_Status BMI088_Init(void);

/**
 * @brief 核对加速度计标识并读取内部温度
 *
 * 驱动初始化后在前台调用，仅当测温结果有限且未超时时才更新输出变量（℃）
 */
Enum_BMI088_Status BMI088_ReadTemperature(float *temperature_c);

/**
 * @brief 在指定总时限内读取 BMI088 数据
 *
 * 芯片标识、三轴加速度、三轴角速度和温度读取共用 budget_ms，超时则保留原采样值
 * 在允许系统节拍运行的前台调用，温度无效时即使读取成功也可能得到 NaN
 */
Enum_BMI088_Status BMI088_Read_Timed(Struct_BMI088_Data *sample, uint32_t budget_ms);

/**
 * @brief 按默认时限读取 BMI088 六轴数据与温度
 *
 * 使用 10 ms 的总时限，成功时一并写入加速度（m/s²）、角速度（rad/s）、温度（℃）和完成时间
 *
 * @param sample 用于接收结果的结构体指针，不能为 NULL
 * @return 成功返回 BMI088_OK；参数无效、未初始化或通信异常时返回对应状态
 * @note 加速度计和陀螺仪分别读取，不保证采样时刻同步；温度通道更新较慢
 *       所有读取均成功后才更新 sample，失败时保留调用者原有数据
 *       本接口与初始化接口共用 SPI1 和驱动状态，应在同一任务中串行调用
 */
Enum_BMI088_Status BMI088_Read(Struct_BMI088_Data *sample);

/**
 * @brief 停止恒温控制并关闭加热
 *
 * 清除运行及健康标志，关闭 PWM 并复位 PID。恢复温控需重新初始化
 */
void BMI088_Heater_Stop(void);

/**
 * @brief 初始化 BMI088 加热控制
 *
 * 先关闭加热并校验目标温度（℃），再启动 PWM 计数、初始化传感器并配置温控 PID
 * 首次有效测温前保持加热输出关闭
 *
 * @param[in] kp 比例增益（‰/℃），按当前温差（目标温度减去实测温度）调节加热占空比
 * @param[in] ki 积分增益（‰/(℃·s)），按温差的时间积分调节占空比，取 0 时关闭积分项
 * @param[in] kd 微分增益（‰·s/℃），按温差的变化率调节占空比，取 0 时关闭微分项
 * @param[in] target_c 目标温度（℃），有效范围为 -40 至 84，含两端点
 * @return 成功返回 true；失败返回 false，加热保持关闭
 */
bool BMI088_Heater_Init(float kp, float ki, float kd, float target_c);

/**
 * @brief 按采样周期调整 BMI088 加热占空比
 *
 * 在同一前台任务反复调用，内部每 1.5 s 调节一次，占空比上限为 50%。未到采样时间时返回上次状态
 * 间隔超过 3 s、测温异常或调节失败时关闭加热并复位 PID
 *
 * @return 正常返回 true；未启动、超时或硬件故障时返回 false
 */
bool BMI088_Heater_Update(void);

/**
 * @brief 启动 BMI088 的 EXTI1 + SPI1 DMA 非阻塞采样状态机
 *
 * 须在 BMI088_Init() 成功后由前台调用。启动后 SPI1 由 DMA 状态机独占，
 * 温控测温改为读取 DMA 周期刷新的温度缓存，不再在前台发起阻塞 SPI 访问
 */
bool BMI088_DMA_Start(BMI088_DMA_Sample_Callback callback);

/**
 * @brief 停止 BMI088 的 DMA 非阻塞采样并关闭陀螺仪 EXTI1 触发
 *
 * 在前台调用，中止进行中的 SPI1 DMA 事务并释放两个片选引脚
 */
void BMI088_DMA_Stop(void);

/**
 * @brief 查询 BMI088 DMA 采样状态机是否已启动
 */
bool BMI088_DMA_Is_Running(void);

/**
 * @brief 在陀螺仪 DRDY（INT_Gyro / EXTI1）中断回调中触发一轮 DMA 读取
 *
 * 非阻塞执行：若 DMA 状态机空闲则立即发起陀螺仪 -> 加速度计（以及定期温度/ID校验）链式读取；
 * 若上一轮尚未结束或 DMA 模式未启动则直接返回
 */
void BMI088_DMA_Trigger(void);

/**
 * @brief 在前台监测 DMA 采样健康状态并在卡死时自动恢复
 *
 * 若单轮 DMA 传输卡住超过 5 ms，会自动中止 SPI1 DMA、释放片选并复位状态机；
 * 若超过 20 ms 未产生有效采样，返回 BMI088_TIMEOUT
 */
Enum_BMI088_Status BMI088_DMA_Watchdog(void);

/**
 * @brief 获取累计成功完成的 DMA 采样帧数（诊断用）
 */
uint32_t BMI088_DMA_Get_Sample_Count(void);

/**
 * @brief 获取累计 DMA 传输/校验/卡死恢复错误次数（诊断用）
 */
uint32_t BMI088_DMA_Get_Error_Count(void);

#ifdef __cplusplus
}
#endif

#endif
