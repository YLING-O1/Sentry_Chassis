/**
 * @file alg_filter.h
 * @brief Fourier 滤波器和标量 Kalman 滤波器的数据结构及接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 声明低通、高通、带通、带阻滤波配置，以及采样输入和周期计算接口。
 * Fourier 滤波器使用动态缓冲区，停止使用时应调用对应释放接口。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H

#include <stdint.h>
#include <math.h>
#include <stdlib.h>

// 采样频率
#define FOURIER_FILTER_DEFAULT_SAMPLING_FREQUENCY (1000.0f)
#ifndef PI
#define PI 3.14159265358979323846f
#endif

/**
 * @brief 选择 Fourier 滤波器的频率响应类型。
 *
 * 初始化时根据该选项和截止频率生成卷积系数。带通与带阻同时使用上下两个截止频率。
 */
typedef enum
{
    Filter_Fourier_Type_LOWPASS = 0, /**< 低通，保留低于 Frequency_Low 的频率分量。 */
    Filter_Fourier_Type_HIGHPASS,    /**< 高通，保留高于 Frequency_High 的频率分量。 */
    Filter_Fourier_Type_BANDPASS,    /**< 带通，保留两个截止频率之间的频率分量。 */
    Filter_Fourier_Type_BANDSTOP,    /**< 带阻，抑制两个截止频率之间的频率分量。 */
} Enum_Filter_Fourier_Type;

/**
 * @brief Fourier 滤波器的频率参数、卷积系数和采样窗口。
 *
 * 每次写入一个采样值，随后执行卷积得到输出。系数和采样窗口均由初始化函数动态分配。
 * 停止使用或重新初始化前，调用 Free_Filter_Fourier 释放两块缓冲区。
 */
typedef struct
{
    float Value_Constrain_Low;                    /**< 写入采样窗口前的输入下限，与采样值使用相同单位。 */
    float Value_Constrain_High;                   /**< 输入上限。上下限同时为零时，采样值直接写入窗口。 */

    Enum_Filter_Fourier_Type Filter_Fourier_Type; /**< 决定初始化时采用低通、高通、带通还是带阻的系数公式。 */
    float Frequency_Low;                          /**< 低通截止频率或带通、带阻的下边界，单位为 Hz。 */
    float Frequency_High;                         /**< 高通截止频率或带通、带阻的上边界，单位为 Hz。 */
    float Sampling_Frequency;                     /**< 实际采样频率，单位为 Hz，须大于零，用于计算归一化角频率。 */
    uint32_t Filter_Fourier_Order;                /**< 滤波器阶数 N，卷积系数和采样窗口各占 N + 1 个元素。 */

    float *System_Function;                       /**< 指向初始化时生成的 FIR 系数数组，卷积时按下标依次取系数。 */
    float *Input_Signal;                          /**< 指向按时间循环写入的采样数组，初始化时各位置均为零。 */

    uint8_t Signal_Flag;                          /**< 下一次写入的数组下标，也是本次卷积遍历采样窗口的起点。 */
    float Out;                                    /**< 最近一次卷积的加权和，单独写入新采样不会立即更新此值。 */
} Struct_Filter_Fourier;

/**
 * @brief 标量 Kalman 滤波器的测量值、估计值和误差参数。
 *
 * 用估计误差与测量误差之和计算增益，再根据测量值和上次估计值的差修正输出。
 * 两个误差参数应使用相同量纲，计算时其和须非零。
 */
typedef struct
{
    float Error_Measure;  /**< 测量误差参数，参与增益分母，初始化后在递推中保持不变。 */
    float Error_Estimate; /**< 当前估计误差参数，每次递推时乘以 (1 − Kalman_Gain)，供下次增益计算使用。 */
    float Kalman_Gain;    /**< 本次修正系数，等于估计误差除以估计误差与测量误差之和。 */
    float Out;            /**< 递推得到的状态估计值，初始化时为零，单位与测量值相同。 */
    float Now;            /**< 最近写入的测量值，下一次递推用它与 Out 的差修正估计。 */
} Struct_Filter_Kalman;

/* Fourier 滤波器函数声明 */
/**
 * @brief 初始化 Fourier 滤波器并生成卷积系数。
 *
 * 按滤波类型、截止频率和采样频率生成 order + 1 个系数，同时分配等长的采样缓冲区。
 * 各频率单位为 Hz，采样频率应大于零。重新初始化前应释放原有缓冲区。
 */
void Init_Filter_Fourier(Struct_Filter_Fourier *filter, uint32_t order, float constrain_low, float constrain_high, Enum_Filter_Fourier_Type type, float freq_low, float freq_high, float sampling_freq);
/**
 * @brief 释放 Fourier 滤波器的系数和采样缓冲区。
 *
 * 释放后将两个数据指针置空。如需恢复采样，应重新初始化滤波器。
 */
void Free_Filter_Fourier(Struct_Filter_Fourier *filter);
/**
 * @brief 读取最近一次卷积得到的滤波值。
 *
 * 读取操作不推进采样位置。尚未执行卷积或传入空指针时返回 0。
 */
float Get_Filter_Fourier_Out(Struct_Filter_Fourier *filter);
/**
 * @brief 将一次采样写入 Fourier 滤波器的环形缓冲区。
 *
 * 上下限同时为零时跳过限幅。写入后将索引移到下一位置，到达末尾时回绕。
 */
void Set_Filter_Fourier_Now(Struct_Filter_Fourier *filter, float now);
/**
 * @brief 用当前采样窗口计算一次 FIR 卷积。
 *
 * 从环形缓冲区的下一写入位置开始，依次将各采样值与对应系数相乘并累加到 Out。
 */
void Filter_Fourier_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Fourier *filter);

/* Kalman 滤波器函数声明 */
/**
 * @brief 初始化标量 Kalman 滤波器。
 *
 * 保存测量误差、当前测量值和初始估计误差。增益与输出从零开始，首次估计由更新函数完成。
 */
void Init_Filter_Kalman(Struct_Filter_Kalman *filter, float error_measure, float now, float error_estimate);
/**
 * @brief 读取标量 Kalman 滤波器的估计值。
 *
 * 返回最近一次递推后的 Out，传入空指针时返回 0。
 */
float Get_Filter_Kalman_Out(Struct_Filter_Kalman *filter);
/**
 * @brief 写入 Kalman 滤波器的最新测量值。
 *
 * 新值保存在 Now 中，下一次递推时才会影响估计值和估计误差。
 */
void Set_Filter_Kalman_Now(Struct_Filter_Kalman *filter, float now);
/**
 * @brief 根据当前测量值更新一次 Kalman 估计。
 *
 * 先计算增益，再修正输出与估计误差。计算时估计误差与测量误差之和应为非零值。
 */
void Filter_Kalman_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman *filter);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FILTER_H
