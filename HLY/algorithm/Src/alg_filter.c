/**
 * @file alg_filter.c
 * @brief Fourier 卷积滤波与标量 Kalman 递推滤波实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 负责 Fourier 滤波系数生成、采样缓冲更新和卷积计算，以及 Kalman 增益与估计值更新。
 * 调用方先设置当前采样值再执行计算；Fourier 采样频率应与实际更新周期一致。
 */

#include "alg_filter.h"

/* 私有数学辅助函数 */
/**
 * @brief 计算滤波系数用到的 sin(x)/x。
 *
 * 当 x 的绝对值小于 1e-6 时取极限值 1，避免在中心采样点除以零。
 *
 * @param x 归一化角频率与采样位置相对中心偏移量的乘积。
 * @return sin(x)/x 在该点的值。
 */
static float Math_Sinc_C(float x)
{
    if (fabsf(x) < 1e-6f) return 1.0f;
    return sinf(x) / x;
}

/**
 * @brief 将采样值限制在给定的闭区间内。
 *
 * 若输入越界，直接用相应边界值覆盖 val 指向的浮点数。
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
 * @brief 初始化 Fourier 滤波器并生成卷积系数。
 *
 * 按滤波类型、截止频率和采样频率生成 order + 1 个系数，同时分配等长的采样缓冲区。
 * 各频率单位为 Hz，采样频率应大于零。重新初始化前应释放原有缓冲区。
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
 * @brief 释放 Fourier 滤波器的系数和采样缓冲区。
 *
 * 释放后将两个数据指针置空。如需恢复采样，应重新初始化滤波器。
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
 * @brief 读取最近一次卷积得到的滤波值。
 *
 * 读取操作不推进采样位置。尚未执行卷积或传入空指针时返回 0。
 *
 * @param filter Fourier 滤波器结构体指针
 * @return float 滤波后的输出值，filter 为空时返回 0.0
 */
float Get_Filter_Fourier_Out(Struct_Filter_Fourier *filter)
{
    return (filter != NULL) ? filter->Out : 0.0f;
}

/**
 * @brief 将一次采样写入 Fourier 滤波器的环形缓冲区。
 *
 * 上下限同时为零时跳过限幅。写入后将索引移到下一位置，到达末尾时回绕。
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
 * @brief 用当前采样窗口计算一次 FIR 卷积。
 *
 * 从环形缓冲区的下一写入位置开始，依次将各采样值与对应系数相乘并累加到 Out。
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

/**
 * @brief 初始化标量 Kalman 滤波器。
 *
 * 保存测量误差、当前测量值和初始估计误差。增益与输出从零开始，首次估计由更新函数完成。
 */
void Init_Filter_Kalman(Struct_Filter_Kalman *filter, float error_measure, float now, float error_estimate)
{
    if (filter == NULL) return;
    filter->Error_Measure = error_measure;
    filter->Now = now;
    filter->Error_Estimate = error_estimate;
    filter->Kalman_Gain = 0.0f;
    filter->Out = 0.0f;
}

/**
 * @brief 读取标量 Kalman 滤波器的估计值。
 *
 * 返回最近一次递推后的 Out，传入空指针时返回 0。
 *
 * @param filter Kalman 滤波器结构体指针
 * @return float 当前估计值，filter 为空时返回 0.0
 */
float Get_Filter_Kalman_Out(Struct_Filter_Kalman *filter)
{
    return (filter != NULL) ? filter->Out : 0.0f;
}

/**
 * @brief 写入 Kalman 滤波器的最新测量值。
 *
 * 新值保存在 Now 中，下一次递推时才会影响估计值和估计误差。
 *
 * @param filter Kalman 滤波器结构体指针
 * @param now    当前测量值
 */
void Set_Filter_Kalman_Now(Struct_Filter_Kalman *filter, float now)
{
    if (filter != NULL) filter->Now = now;
}

/**
 * @brief 根据当前测量值更新一次 Kalman 估计。
 *
 * 先计算增益，再修正输出与估计误差。计算时估计误差与测量误差之和应为非零值。
 *
 * @param filter Kalman 滤波器结构体指针
 */
void Filter_Kalman_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman *filter)
{
    if (filter == NULL) return;

    filter->Kalman_Gain = filter->Error_Estimate / (filter->Error_Estimate + filter->Error_Measure);
    filter->Out = filter->Out + filter->Kalman_Gain * (filter->Now - filter->Out);
    filter->Error_Estimate = (1.0f - filter->Kalman_Gain) * filter->Error_Estimate;
}


