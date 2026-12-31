/**
 * @file alg_fourier_filter.c
 * @brief Fourier 卷积滤波实现
 * @author YLING
 * @date 2026/12/20
 *
 * 负责 Fourier 滤波系数生成、动态缓冲区管理、采样环形缓冲更新和 FIR 卷积计算
 * 调用方先设置当前采样值再执行周期计算；采样频率配置应与实际更新周期一致
 */

#include "alg_fourier_filter.h"
#include "drv_math.h"
#include <math.h>
#include <stdlib.h>

/**
 * @brief 计算滤波系数所需的 sinc 函数
 *
 * 按 sin(x)/x 计算，输入绝对值小于 1e-6 时取极限值 1
 *
 * @param x 输入值（通常为归一化频率与滤波器半阶数的乘积）
 * @return static float sinc(x) 的值，范围约在 [-0.217, 1.0] 之间
 */
static float Math_Sinc_C(float x)
{
    if (fabsf(x) < 1e-6f) return 1.0f;
    return sinf(x) / x;
}

/**
 * @brief 将浮点数值约束在指定范围内（原地修改）
 *
 * 把采样值限制在指定区间内，结果写回原地址
 *
 * @param val     待约束值的指针
 * @param min_val 下限值
 * @param max_val 上限值
 */
static void Math_Constrain_C(float *val, float min_val, float max_val)
{
    if (*val < min_val) *val = min_val;
    else if (*val > max_val) *val = max_val;
}

/**
 * @brief 初始化 Fourier 滤波器
 *
 * 按采样频率及截止频率（Hz）计算卷积系数并做归一化，分配两个长度为 order + 1 的动态数组
 * 同一对象重新初始化前应先调用 Free_Filter_Fourier 释放旧缓冲区
 *
 * @param filter         Fourier 滤波器结构体指针
 * @param order          滤波器阶数（实际卷积系数与缓冲区长度为 order + 1）
 * @param constrain_low  输入采样值下限（与上限同时为 0 时关闭限幅）
 * @param constrain_high 输入采样值上限（与下限同时为 0 时关闭限幅）
 * @param type           滤波类型（低通、高通、带通或带阻）
 * @param freq_low       低通截止频率或带通/带阻下界频率（Hz）
 * @param freq_high      高通截止频率或带通/带阻上界频率（Hz）
 * @param sampling_freq  信号采样频率（Hz），应与实际周期调用频率一致
 */
void Init_Filter_Fourier(Struct_Filter_Fourier *filter, uint32_t order, float constrain_low, float constrain_high,
                         Enum_Filter_Fourier_Type type, float freq_low, float freq_high, float sampling_freq)
{
    if (filter == NULL) return;

    filter->Filter_Fourier_Order = order;
    filter->Value_Constrain_Low = constrain_low;
    filter->Value_Constrain_High = constrain_high;
    filter->Filter_Fourier_Type = type;
    filter->Frequency_Low = freq_low;
    filter->Frequency_High = freq_high;
    filter->Sampling_Frequency = sampling_freq;
    filter->Signal_Flag = 0;
    filter->Out = 0.0f;

    // 动态分配内存
    filter->System_Function = (float *)calloc(order + 1, sizeof(float));
    filter->Input_Signal = (float *)calloc(order + 1, sizeof(float));

    float system_function_sum = 0.0f;
    float omega_low = 2.0f * PI * filter->Frequency_Low / filter->Sampling_Frequency;
    float omega_high = 2.0f * PI * filter->Frequency_High / filter->Sampling_Frequency;

    // 计算滤波器系统
    for (uint32_t i = 0; i < filter->Filter_Fourier_Order + 1; i++)
    {
        float x = i - filter->Filter_Fourier_Order / 2.0f;

        switch (filter->Filter_Fourier_Type)
        {
        case Filter_Fourier_Type_LOWPASS:
            filter->System_Function[i] = omega_low / PI * Math_Sinc_C(x * omega_low);
        break;
        case Filter_Fourier_Type_HIGHPASS:
            filter->System_Function[i] = Math_Sinc_C(x * PI) - omega_high / PI * Math_Sinc_C(x * omega_high);
        break;
        case Filter_Fourier_Type_BANDPASS:
            filter->System_Function[i] = omega_high / PI * Math_Sinc_C(x * omega_high) - omega_low / PI *
                                         Math_Sinc_C(x * omega_low);
        break;
        case Filter_Fourier_Type_BANDSTOP:
            filter->System_Function[i] = Math_Sinc_C(x * PI) + omega_low / PI * Math_Sinc_C(x * omega_low) -
                                         omega_high / PI * Math_Sinc_C(x * omega_high);
        break;
        }
        system_function_sum += filter->System_Function[i];
    }

    // 归一化
    if (fabsf(system_function_sum) > 1e-6f)
    {
        for (uint32_t i = 0; i < filter->Filter_Fourier_Order + 1; i++)
        {
            filter->System_Function[i] /= system_function_sum;
        }
    }
}

/**
 * @brief 释放 Fourier 滤波器的动态存储
 *
 * 释放系数和采样数组并将两个指针置空，再次采样前需重新初始化
 *
 * @param filter Fourier 滤波器结构体指针
 */
void Free_Filter_Fourier(Struct_Filter_Fourier *filter)
{
    if (filter != NULL)
    {
        if (filter->System_Function != NULL) free(filter->System_Function);
        if (filter->Input_Signal != NULL) free(filter->Input_Signal);
        filter->System_Function = NULL;
        filter->Input_Signal = NULL;
    }
}

/**
 * @brief 读取 Fourier 滤波器的卷积输出
 *
 * 读取最近一次卷积结果，未传入滤波器对象时返回零
 *
 * @param filter Fourier 滤波器结构体指针
 * @return float 滤波后的输出值，filter 为空时返回 0.0
 */
float Get_Filter_Fourier_Out(Struct_Filter_Fourier *filter)
{
    return (filter != NULL) ? filter->Out : 0.0f;
}

/**
 * @brief 向 Fourier 滤波器写入当前采样值
 *
 * 上下限不全为零时先对输入限幅，再写入环形缓冲区。写入位置到达末尾后回到起点
 *
 * @param filter Fourier 滤波器结构体指针
 * @param now    当前输入的采样值
 */
void Set_Filter_Fourier_Now(Struct_Filter_Fourier *filter, float now)
{
    if (filter == NULL || filter->Input_Signal == NULL) return;
    if (filter->Value_Constrain_Low != 0.0f || filter->Value_Constrain_High != 0.0f)
    {
        Math_Constrain_C(&now, filter->Value_Constrain_Low, filter->Value_Constrain_High);
    }

    filter->Input_Signal[filter->Signal_Flag] = now;
    filter->Signal_Flag++;
    if (filter->Signal_Flag == filter->Filter_Fourier_Order + 1)
    {
        filter->Signal_Flag = 0;
    }
}

/**
 * @brief 按采样周期执行一次 FIR 卷积
 *
 * 以环形缓冲区的下一写入位置为起点，按系数顺序累加乘积并更新 Out
 *
 * @param filter Fourier 滤波器结构体指针
 */
void Filter_Fourier_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Fourier *filter)
{
    if (filter == NULL || filter->System_Function == NULL || filter->Input_Signal == NULL) return;

    filter->Out = 0.0f;
    for (uint32_t i = 0; i < filter->Filter_Fourier_Order + 1; i++)
    {
        uint32_t index = (filter->Signal_Flag + i) % (filter->Filter_Fourier_Order + 1);
        filter->Out += filter->System_Function[i] * filter->Input_Signal[index];
    }
}
