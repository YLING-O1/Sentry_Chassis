/**
 * @file dvc_BMI088.c
 * @brief BMI088 的 SPI 通信、物理量读取及板载电阻恒温控制。
 * @author YLING
 * @date 2026/12/20
 *
 * 加速度计和陀螺仪共用 SPI1，片选分别使用工程定义的 CS_Accel 和 CS_Gyro。
 * 恒温控制复用 alg_PID 与 drv_pwm；普通采样不启动加热，温控须由同一前台任务维护。
 */
#include "dvc_BMI088.h"
#include "alg_PID.h"
#include "drv_pwm.h"
#include "drv_spi.h"
#include "spi.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/**
 * @brief 标识本次 SPI 事务访问的 BMI088 子器件。
 *
 * 枚举值同时用作设备表下标，选择片选引脚，并决定读取数据时跳过的前导字节数。
 */
typedef enum { ACCEL, /**< 加速度计，跳过两个前导字节。 */ GYRO /**< 陀螺仪，跳过一个前导字节。 */ } Sensor;

/**
 * @brief BMI088 寄存器地址、复位命令和读取参数。
 *
 * 寄存器地址在所选子器件的地址空间内解释。读操作由 read_window 设置地址最高位，写操作直接使用原地址。
 */
enum {
    CHIP_ID = 0x00,                  /**< 两个子器件各自的芯片标识寄存器，初始化与采样前用于核对器件。 */
    ACC_X_LSB = 0x12, /**< 三轴加速度连续读取起点。 */ ACC_TEMP_MSB = 0x22, /**< 温度高字节地址，连续读取两字节。 */
    ACC_CONF = 0x40, /**< 加速度计采样率与带宽配置。 */ ACC_RANGE = 0x41, /**< 加速度量程配置，当前为 ±6 g。 */
    ACC_PWR_CONF = 0x7C, /**< 加速度计电源模式。 */ ACC_PWR_CTRL = 0x7D, /**< 加速度测量使能。 */ ACC_SOFTRESET = 0x7E, /**< 加速度计软复位地址。 */
    GYRO_X_LSB = 0x02, /**< 三轴角速度读取起点。 */ GYRO_RANGE = 0x0F, /**< 角速度量程，当前为 ±2000 °/s。 */ GYRO_BANDWIDTH = 0x10, /**< 陀螺仪采样率与带宽配置。 */
    GYRO_SOFTRESET = 0x14, /**< 陀螺仪软复位寄存器。 */ RESET_CMD = 0xB6, /**< 两个子器件共用的软复位命令字。 */
    XYZ_BYTES = 6, /**< 三轴原始数据总字节数，每轴两字节。 */ SPI_TIMEOUT_MS = 10 /**< 默认 SPI 超时时限及整组采样默认时限，单位为 ms。 */
};

/* 仅当芯片检查、复位和全部配置均成功后置为 true。 */
static bool initialized;

/**
 * @brief BMI088 加热控制的测温间隔和 PWM 占空比上限。
 *
 * 板上四只 150 Ω、125 mW 加热电阻使用 5 V 供电，控制器将加热占空比限制在 50% 以内。
 * 两次调节间隔超过两个采样周期时，驱动暂停加热并报告更新失败。
 */
enum { SAMPLE_INTERVAL_MS = 1500U, /**< 温控调节间隔，单位为 ms。 */ MAX_DUTY_PERMILLE = 500U /**< 占空比上限，500‰ 对应 50%。 */ };
/* 台架起始参数：比例单位为 ‰/℃，积分单位为 ‰/(℃·s)。 */
static const float cutoff_margin_c = 1.0f;
static const float min_operating_c = -40.0f;
static const float max_operating_c = 85.0f;

static bool heater_running;
static bool heater_healthy;
static Struct_PID heater_pid;
static uint32_t heater_last_update_ms;

static const Drv_SPI_Device devices[] = {
    [ACCEL] = {&hspi1, CS_Accel_GPIO_Port, CS_Accel_Pin},
    [GYRO]  = {&hspi1, CS_Gyro_GPIO_Port, CS_Gyro_Pin}
};

/**
 * @brief 与选定的 BMI088 传感器执行一次 SPI 全双工传输。
 *
 * 按传感器选择片选配置，并将 HAL 返回值转换为 BMI088 的成功、超时或通信错误状态。
 *
 * @param[in] sensor 目标传感器：ACCEL 为加速度计，GYRO 为陀螺仪。
 * @param[in] tx 发送缓冲区，包含寄存器地址及后续数据或占位字节。
 * @param[out] rx 接收缓冲区，至少可容纳 length 字节。
 * @param[in] length 本次收发的字节数。
 * @param[in] timeout 本次 SPI 传输的超时时间，单位 ms。
 * @return 成功返回 BMI088_OK，超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status transfer(Sensor sensor, uint8_t *tx, uint8_t *rx, uint16_t length, uint32_t timeout)
{
    HAL_StatusTypeDef result = Drv_SPI_Transfer(&devices[sensor], tx, rx, length, timeout);
    if (result == HAL_TIMEOUT) return BMI088_TIMEOUT;
    return result == HAL_OK ? BMI088_OK : BMI088_SPI_ERROR;
}

/**
 * @brief 从指定寄存器连续读取一段传感器数据。
 *
 * 用总时限减去已耗时长作为传输超时。成功后跳过加速度计的两个前导字节或陀螺仪的一个前导字节。
 *
 * @param[in] sensor 目标传感器，决定片选引脚和需要跳过的占位字节数。
 * @param[in] reg 起始寄存器地址，不含读标志位。
 * @param[out] data 接收缓冲区，至少可容纳 count 字节；失败时保留原值。
 * @param[in] count 要读取的有效字节数，不能超过 XYZ_BYTES（6 字节）。
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 从 start 起算的整组读取时限，单位 ms。
 * @return 成功返回 BMI088_OK，预算耗尽或传输超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status read_window(Sensor sensor, uint8_t reg, uint8_t *data, uint8_t count,
                                 uint32_t start, uint32_t budget)
{
    /* 最大接收长度：1 字节地址 + 1 字节加速度计占位 + 6 字节三轴数据。 */
    uint8_t tx[2 + XYZ_BYTES] = {0};
    uint8_t rx[sizeof(tx)];
    /* 加速度计需跳过地址阶段和额外占位字节，陀螺仪只需跳过地址阶段。 */
    uint8_t offset = sensor == ACCEL ? 2U : 1U;
    tx[0] = reg | 0x80U; /* 地址最高位置 1 表示读操作，其余发送字节用于产生时钟。 */
    uint32_t elapsed = HAL_GetTick() - start;
    if (elapsed >= budget) return BMI088_TIMEOUT;
    Enum_BMI088_Status status = transfer(sensor, tx, rx, offset + count, budget - elapsed);
    if (status == BMI088_OK) {
        /* 去掉无效前缀，只向调用者复制有效寄存器数据。 */
        memcpy(data, rx + offset, count);
    }
    return status;
}

/**
 * @brief 向指定传感器写入一个寄存器值。
 *
 * 依次发送寄存器地址和数据字节。传输结束后等待 2 ms，再返回传输状态。
 *
 * @param[in] sensor 要写入的加速度计或陀螺仪。
 * @param[in] reg 目标寄存器地址，最高位必须为 0（写操作）。
 * @param[in] value 要写入的单字节寄存器值。
 * @return 写入成功返回 BMI088_OK；超时返回 BMI088_TIMEOUT，其他传输错误返回 BMI088_SPI_ERROR。
 */
static Enum_BMI088_Status write_register(Sensor sensor, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg, value}; /* 先发送寄存器地址，再发送配置值。 */
    uint8_t rx[2]; /* 全双工接口仍需接收缓冲区，写操作不使用其内容。 */
    Enum_BMI088_Status status = transfer(sensor, tx, rx, sizeof(tx), SPI_TIMEOUT_MS);
    HAL_Delay(2); /* 等待写操作生效，也覆盖挂起模式下的写入间隔要求。 */
    return status;
}

/**
 * @brief 在同一读取时限内核对两个传感器的芯片标识。
 *
 * 先检查加速度计的 0x1E，再检查陀螺仪的 0x0F。读取失败或标识不符时立即返回对应错误。
 *
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 两次标识读取共用的时限，从 start 起算，单位 ms。
 * @return 两个标识均匹配时返回 BMI088_OK；标识不符时返回 BMI088_ACC_ID_ERROR 或
 *         BMI088_GYRO_ID_ERROR，读取失败时返回相应的通信或超时状态。
 */
static Enum_BMI088_Status check_chip_ids(uint32_t start, uint32_t budget)
{
    uint8_t id;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1, start, budget);
    if (status != BMI088_OK) {
        return status;
    }
    if (id != 0x1E) { /* 加速度计的预期芯片标识。 */
        return BMI088_ACC_ID_ERROR;
    }
    status = read_window(GYRO, CHIP_ID, &id, 1, start, budget);
    if (status != BMI088_OK) {
        return status;
    }
    return id == 0x0F ? BMI088_OK : BMI088_GYRO_ID_ERROR; /* 陀螺仪的预期芯片标识。 */
}

/**
 * @brief 使加速度计进入 SPI 模式并探测两个传感器。
 *
 * 丢弃首次读取的标识字节，等待 1 ms 后重新检查加速度计和陀螺仪的标识。
 *
 * @return 两个传感器均通过检查时返回 BMI088_OK；否则返回传输、超时或芯片标识错误。
 */
static Enum_BMI088_Status probe(void)
{
    /* 首次传输结束并释放加速度计片选 CSB1 后，完成其 SPI 模式选择。
     * 此次读取结果只作占位，等待后再正式检查芯片标识。 */
    uint8_t dummy;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &dummy, 1,
                                            HAL_GetTick(), SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    HAL_Delay(1);
    return check_chip_ids(HAL_GetTick(), SPI_TIMEOUT_MS);
}

/**
 * @brief 复位并配置 BMI088 加速度计与陀螺仪。
 *
 * 先停止正在运行的温控，在软复位前后分别探测芯片。逐项写入配置并按掩码回读校验，全部通过后才标记为就绪。
 *
 * @return 全部配置生效并通过校验时返回 BMI088_OK；失败时返回对应错误并保留未初始化状态。
 * @note 调用前须完成 GPIO 和 SPI1 初始化。此函数使用阻塞延时，须在允许系统节拍运行的非中断环境中调用。
 */
Enum_BMI088_Status BMI088_Init(void)
{
    /**
     * @brief BMI088 初始化时单个寄存器的写入与回读校验配置。
     *
     * 依次选择传感器并写入配置值，再将回读字节与掩码按位相与，结果须等于写入值。
     */
    static const struct 
    {
        Sensor sensor; /**< 本项配置作用的子器件，决定使用加速度计或陀螺仪的片选引脚。 */
        uint8_t reg, /**< 寄存器地址。 */ value, /**< 待写入的配置字节。 */ mask; /**< 回读时参与比较的有效位掩码。 */
    } settings[] = 
    {
        {ACCEL, ACC_PWR_CONF,  0x00, 0x03}, /* 加速度计进入工作模式。 */
        {ACCEL, ACC_PWR_CTRL,  0x04, 0x04}, /* 使能加速度测量。 */
        {ACCEL, ACC_CONF,      0xAA, 0xFF}, /* 输出数据率 400 Hz，普通带宽模式。 */
        {ACCEL, ACC_RANGE,     0x01, 0x03}, /* 加速度量程 ±6 g。 */
        {GYRO, GYRO_RANGE,     0x00, 0x07}, /* 角速度量程 ±2000 °/s。 */
        {GYRO, GYRO_BANDWIDTH, 0x02, 0x07}  /* 输出数据率 1000 Hz，带宽 116 Hz。 */
    };

    /* 重新初始化时先撤销就绪状态，防止失败后继续按已初始化处理。 */
    if (heater_running) {
        BMI088_Heater_Stop();
    }
    initialized = false;
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U) 
    {
        return BMI088_INVALID_ARGUMENT;
    }
    HAL_Delay(50); /* 等待上电稳定，陀螺仪启动可能需要 30 ms。 */
    Enum_BMI088_Status status = probe();
    if (status != BMI088_OK) 
    {
        return status;
    }
    /* 分别复位两个传感器，消除此前运行留下的配置。 */
    status = write_register(ACCEL, ACC_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) 
    {
        return status;
    }
    status = write_register(GYRO, GYRO_SOFTRESET, RESET_CMD);
    if (status != BMI088_OK) 
    {
        return status;
    }
    HAL_Delay(50); /* 等待软复位结束及器件重新启动。 */
    status = probe(); /* 软复位也会重置加速度计接口选择，因此需要重新探测。 */
    if (status != BMI088_OK) 
    {
        return status;
    }
    /* 逐项写入并回读校验；任一步失败都保留未初始化状态。 */
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) 
    {
        uint8_t actual;
        status = write_register(settings[i].sensor, settings[i].reg, settings[i].value);
        if (status != BMI088_OK) 
        {
            return status;
        }
        status = read_window(settings[i].sensor, settings[i].reg, &actual, 1, 
                             HAL_GetTick(), SPI_TIMEOUT_MS);
        if (status != BMI088_OK) 
        {
            return status;
        }
        /* 只检查配置表中掩码指定的有效位是否与目标值一致。 */
        if ((actual & settings[i].mask) != settings[i].value) 
        {
            return BMI088_CONFIG_ERROR;
        }
    }
    HAL_Delay(10); /* 等待首次测量数据写入输出寄存器。 */
    initialized = true;
    return BMI088_OK;
}

/**
 * @brief 将低字节在前的两字节轴数据解码为有符号计数。
 *
 * 按 16 位补码恢复负值，返回符号扩展后的原始计数，量程换算由采样接口完成。
 *
 * @param[in] data 指向连续两个字节，data[0] 为低字节，data[1] 为高字节。
 * @return 符号扩展后的原始计数，范围为 -32768 至 32767，尚未换算为物理单位。
 */
static int32_t signed_axis(const uint8_t *data)
{
    /* 先按无符号数拼接，再对最高位为 1 的值减去 65536，完成补码符号扩展。 */
    int32_t value = data[0] | ((int32_t)data[1] << 8);
    return (value >= 32768) ? value - 65536 : value;
}

/**
 * @brief 读取 BMI088 温度寄存器并换算为摄氏度。
 *
 * 将 11 位有符号读数按每计数 0.125 ℃ 换算，并加上 23 ℃ 偏移。高字节为 0x80 时写入 NAN。
 *
 * @param[out] value 温度输出指针，单位 ℃；读取失败时保留原值。
 * @param[in] start 整组读取开始时的 HAL_GetTick() 值，单位 ms。
 * @param[in] budget 从 start 起算的整组读取时限，单位 ms。
 * @return 寄存器读取成功返回 BMI088_OK，否则返回通信或超时状态。
 */
static Enum_BMI088_Status read_temperature(float *value, uint32_t start, uint32_t budget)
{
    uint8_t bytes[2];
    Enum_BMI088_Status status = read_window(ACCEL, ACC_TEMP_MSB, bytes, sizeof(bytes), start, budget);
    if (status != BMI088_OK) 
    {
        return status;
    }
    int32_t raw = ((int32_t)bytes[0] << 3) | (bytes[1] >> 5);
    if (raw >= 1024) {
        raw -= 2048;
    }
    *value = bytes[0] == 0x80U ? NAN : 23.0f + (float)raw * 0.125f;
    return BMI088_OK;
}

/**
 * @brief 单独读取并检查加速度计内部温度。
 *
 * 先核对加速度计标识，再读取温度。只在时限内得到有效结果时写入 temperature_c，单位为 ℃。
 *
 * @param[out] temperature_c 接收温度的非空指针，单位 ℃；仅在成功时写入。
 * @return 温度有效时返回 BMI088_OK，温度无效时返回 BMI088_TEMP_INVALID；其他失败返回对应状态。
 * @note 须先成功初始化驱动，在允许系统节拍运行的非中断环境中调用。
 */
Enum_BMI088_Status BMI088_ReadTemperature(float *temperature_c)
{
    if (temperature_c == NULL || __get_IPSR() != 0U || __get_PRIMASK() != 0U) 
    {
        return BMI088_INVALID_ARGUMENT;
    }
    if (!initialized) 
    {
        return BMI088_NOT_INITIALIZED;
    }

    /* SPI 断开也可能读到全零；验证提供温度的加速度计，再发布结果。 */
    uint32_t start = HAL_GetTick();
    uint8_t id;
    Enum_BMI088_Status status = read_window(ACCEL, CHIP_ID, &id, 1U, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    if (id != 0x1E) 
    {
        return BMI088_ACC_ID_ERROR;
    }
    float measured;
    status = read_temperature(&measured, start, SPI_TIMEOUT_MS);
    if (status != BMI088_OK) 
    {
        return status;
    }
    if (HAL_GetTick() - start >= SPI_TIMEOUT_MS) 
    {
        return BMI088_TIMEOUT;
    }
    if (!isfinite(measured)) 
    {
        return BMI088_TEMP_INVALID;
    }
    *temperature_c = measured;
    return BMI088_OK;
}

/**
 * @brief 使用默认的 10 ms 总时限读取一组 BMI088 数据。
 *
 * 通过 BMI088_Read_Timed 获取三轴加速度、角速度、温度和读取完成时间。失败时保留原样本。
 *
 * @param[out] sample 接收整组数据的非空指针；失败时保留原值。
 * @return 与 BMI088_Read_Timed() 相同，成功返回 BMI088_OK，失败返回对应状态。
 */
Enum_BMI088_Status BMI088_Read(Struct_BMI088_Data *sample)
{
    return BMI088_Read_Timed(sample, SPI_TIMEOUT_MS);
}

/**
 * @brief 在指定总时限内读取 BMI088 六轴数据及温度。
 *
 * budget_ms 须大于零，标识校验和各次寄存器读取共用该时限。整组读取成功后才写回样本。
 * 温度无效时六轴数据仍可能读取成功，此时 temperature_c 为 NAN。
 *
 * @param[out] sample 接收加速度（m/s²）、角速度（rad/s）、温度（℃）及主机读取完成时间（ms）的非空指针。
 * @param[in] budget_ms 整组读取共用的时限，单位 ms，必须大于 0。
 * @return 完成整组读取返回 BMI088_OK，超时返回 BMI088_TIMEOUT；其他失败返回对应状态，sample 保留原值。
 * @note 须在允许系统节拍运行的非中断环境中调用。两组三轴数据分别读取，不保证采样时刻相同。
 */
Enum_BMI088_Status BMI088_Read_Timed(Struct_BMI088_Data *sample, uint32_t budget_ms)
{
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || budget_ms == 0U) return BMI088_INVALID_ARGUMENT;
    uint32_t start = HAL_GetTick();
    /* 加速度和角速度各 6 字节，温度占 2 字节。 */
    uint8_t accel[XYZ_BYTES], gyro[XYZ_BYTES];
    float temperature;
    if (sample == NULL) { /* 防止向空指针写入结果。 */
        return BMI088_INVALID_ARGUMENT;
    }
    if (!initialized) { /* 配置未完成时不允许发布采样数据。 */
        return BMI088_NOT_INITIALIZED;
    }
    /* SPI 没有从机应答机制，先检查芯片标识，以识别断开等异常，
     * 避免把总线上的全零或全一数据当成正常采样结果。 */
    Enum_BMI088_Status status = check_chip_ids(start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    /* 从各自的 X 轴低字节开始连续读取 X、Y、Z 三轴数据。 */
    status = read_window(ACCEL, ACC_X_LSB, accel, sizeof(accel), start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = read_window(GYRO, GYRO_X_LSB, gyro, sizeof(gyro), start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }
    /* 温度寄存器位于加速度计中，高字节在前，与三轴数据字节序不同。 */
    status = read_temperature(&temperature, start, budget_ms);
    if (status != BMI088_OK)
    {
        return status;
    }

    /* 以下比例系数必须与初始化时选择的量程一致。
     * 加速度：原始值 / 32768 × 6 g × 9.80665，得到 m/s²。
     * 角速度：原始值 / 32768 × 2000 °/s × π/180，得到 rad/s。 */
    uint32_t finished = HAL_GetTick();
    if (finished - start >= budget_ms) return BMI088_TIMEOUT;
    sample->read_complete_ms = finished;
    const float accel_scale = 6.0f * 9.80665f / 32768.0f;
    const float gyro_scale = 2000.0f * 0.01745329252f / 32768.0f;
    sample->accel_x_m_s2 = signed_axis(&accel[0]) * accel_scale;
    sample->accel_y_m_s2 = signed_axis(&accel[2]) * accel_scale;
    sample->accel_z_m_s2 = signed_axis(&accel[4]) * accel_scale;
    sample->gyro_x_rad_s = signed_axis(&gyro[0]) * gyro_scale;
    sample->gyro_y_rad_s = signed_axis(&gyro[2]) * gyro_scale;
    sample->gyro_z_rad_s = signed_axis(&gyro[4]) * gyro_scale;
    sample->temperature_c = temperature;
    return BMI088_OK;
}

/**
 * @brief 暂停加热并复位温控 PID。
 *
 * 关闭 PWM 并清除积分和输出，保留目标温度及运行标志，供后续温控周期重新判断。
 */
static void suspend_heat(void)
{
    Drv_PWM_Stop();
    PID_Reset(&heater_pid);
}

/**
 * @brief 停止 BMI088 恒温控制并关闭加热输出。
 *
 * 清除运行和健康标志，关闭 PWM 并复位 PID。可重复调用，恢复温控前需要重新初始化。
 */
void BMI088_Heater_Stop(void)
{
    heater_running = false;
    heater_healthy = false;
    suspend_heat();
}

/**
 * @brief 初始化加热 PWM、BMI088 和温控 PID。
 *
 * 目标温度范围为 −40 至 84 ℃。初始化时先关闭输出，首次有效调节前保持关闭。
 *
 * @param[in] kp 比例增益（‰/℃），按当前温差（目标温度减去实测温度）调节加热占空比。
 * @param[in] ki 积分增益（‰/(℃·s)），按温差的时间积分调节占空比，取 0 时关闭积分项。
 * @param[in] kd 微分增益（‰·s/℃），按温差的变化率调节占空比，取 0 时关闭微分项。
 * @param[in] target_c 目标温度（℃），有效范围为 -40 至 84，含两端点。
 * @return 初始化成功返回 true，参数或硬件初始化失败返回 false。
 * @note GPIO、SPI1 和 HRTIM1 须先初始化；从允许系统节拍运行的前台调用。
 */
bool BMI088_Heater_Init(float kp, float ki, float kd, float target_c)
{
    BMI088_Heater_Stop();
    if (!isfinite(target_c) || target_c < min_operating_c || target_c > max_operating_c - cutoff_margin_c)
    {
        return false;
    }
    if (Drv_PWM_Init() != HAL_OK || BMI088_Init() != BMI088_OK)
    {
        return false;
    }
    /* 加热占空比以千分比计，微分增益由 kd 指定，前馈和死区关闭。 */
    PID_Init(&heater_pid, kp, ki, kd, 0.0f, MAX_DUTY_PERMILLE, MAX_DUTY_PERMILLE,
             SAMPLE_INTERVAL_MS / 1000.0f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             0.0f, 0.0f, 0.0f, PID_D_First_Disable);
    PID_Set_Target(&heater_pid, target_c);
    heater_last_update_ms = HAL_GetTick();
    heater_running = true;
    heater_healthy = true;
    return true;
}

/**
 * @brief 根据温度反馈周期性调节加热占空比。
 *
 * 在同一前台任务反复调用，测温间隔为 1.5 s，占空比上限为 50%。实际调节间隔超过 3 s 时暂停加热并报告失败。
 * 温度比目标值高出至少 1 ℃ 时关闭加热并清除积分，仍视为正常状态。
 *
 * @return 正常调节时返回 true，未到采样时间时返回上次状态，未启动或发生故障时返回 false。
 */
bool BMI088_Heater_Update(void)
{
    if (!heater_running) {
        return false;
    }
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms = now - heater_last_update_ms;
    if (elapsed_ms < SAMPLE_INTERVAL_MS) {
        return heater_healthy;
    }
    heater_last_update_ms = now;
    if (elapsed_ms > 2U * SAMPLE_INTERVAL_MS) {
        /* 前台调度中断后先关热并清除积分，下一节拍用新温度恢复。 */
        suspend_heat();
        heater_healthy = false;
        return false;
    }

    float measured_c;
    if (BMI088_ReadTemperature(&measured_c) != BMI088_OK || !isfinite(measured_c) ||
        measured_c < min_operating_c || measured_c > max_operating_c) {
        suspend_heat();
        heater_healthy = false;
        return false;
    }
    if (measured_c >= heater_pid.Target + cutoff_margin_c) {
        suspend_heat();
        heater_healthy = true;
        return true;
    }

    PID_Set_Now(&heater_pid, measured_c);
    heater_pid.D_T = (float)elapsed_ms / 1000.0f;
    /* 用本次温差和上次积分判断加热端是否已饱和，实际占空比由 PID API 计算。 */
    float previous_integral = PID_Get_I_Error(&heater_pid);
    float error = heater_pid.Target - measured_c;
    float duty_before_integration = heater_pid.K_P * error + heater_pid.K_I * previous_integral;
    if (!PID_TIM_Adjust_PeriodElapsedCallback(&heater_pid)) {
        suspend_heat();
        heater_healthy = false;
        return false;
    }

    if ((duty_before_integration >= MAX_DUTY_PERMILLE && error > 0.0f) ||
        (duty_before_integration <= 0.0f && error < 0.0f)) {
        PID_Set_I_Error(&heater_pid, previous_integral);
    }
    float command = fmaxf(0.0f, PID_Get_Out(&heater_pid));
    heater_healthy = Drv_PWM_SetDuty((uint16_t)(command + 0.5f)) == HAL_OK;
    if (!heater_healthy) {
        suspend_heat();
    }
    return heater_healthy;
}
