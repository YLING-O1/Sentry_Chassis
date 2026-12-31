/**
 * @file alg_kalman_filter.c
 * @brief 标量 Kalman 滤波与完整一维 Kalman 递推滤波实现
 * @author YLING
 * @date 2026/12/20
 *
 * 负责简化标量 Kalman 的增益与估计值更新，以及完整一维 Kalman 的状态预测、误差预测与观测更新
 * 调用方先写入当前测量值（及可选控制输入）再执行周期计算函数
 */

#include "alg_kalman_filter.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 初始化标量 Kalman 滤波器
 *
 * 保存测量误差、初始测量值和估计误差，增益与输出从零开始
 *
 * @param filter         Kalman 滤波器结构体指针
 * @param error_measure  传感器测量误差（R）
 * @param now            初始测量值
 * @param error_estimate 初始估计误差（P0）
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
 * @brief 读取 Kalman 滤波器的估计值
 *
 * 返回最近一次递推得到的估计值，空指针时返回零
 *
 * @param filter Kalman 滤波器结构体指针
 * @return float 最优估计值，filter 为空时返回 0.0
 */
float Get_Filter_Kalman_Out(Struct_Filter_Kalman *filter)
{
    return (filter != NULL) ? filter->Out : 0.0f;
}

/**
 * @brief 写入 Kalman 滤波器的当前测量值
 *
 * 仅保存测量值，调用周期计算函数后才会更新估计值
 *
 * @param filter Kalman 滤波器结构体指针
 * @param now    当前测量值
 */
void Set_Filter_Kalman_Now(Struct_Filter_Kalman *filter, float now)
{
    if (filter != NULL) filter->Now = now;
}

/**
 * @brief 执行一次标量 Kalman 滤波更新
 *
 * 根据估计误差与测量误差计算增益，再用当前测量值修正输出并更新估计误差
 * 1. Kalman_Gain = Error_Estimate / (Error_Estimate + Error_Measure)
 * 2. Out = Out + Kalman_Gain * (Now - Out)
 * 3. Error_Estimate = (1 - Kalman_Gain) * Error_Estimate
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

/**
 * @brief 初始化完整一维 Kalman 滤波器
 *
 * 配置系统模型参数、过程噪声与测量噪声协方差，并将增益与控制输入清零
 * 初始状态输出与测量值均设为 init_out，避免启动阶段从零跃变
 *
 * @param filter              完整一维 Kalman 滤波器结构体指针
 * @param a                   状态转移系数 A（常规一维滤波取 1.0f）
 * @param b                   控制输入系数 B（无控制输入时取 0.0f，用变化率预测时可取采样周期 dt）
 * @param h                   观测映射系数 H（测量值与状态同量纲时取 1.0f）
 * @param error_process       过程噪声协方差 Q（动态跟踪场景下应大于 0）
 * @param error_measure       测量噪声协方差 R
 * @param init_out            初始状态估计值（同时作为初始测量值）
 * @param init_error_estimate 初始估计误差协方差 P0
 */
void Init_Filter_Kalman_1D(Struct_Filter_Kalman_1D *filter,
                           float a, float b, float h,
                           float error_process, float error_measure,
                           float init_out, float init_error_estimate)
{
    if (filter == NULL) return;

    filter->A = a;
    filter->B = b;
    filter->H = h;
    filter->Error_Process = error_process;
    filter->Error_Measure = error_measure;
    filter->Error_Estimate = init_error_estimate;
    filter->Kalman_Gain = 0.0f;
    filter->Control = 0.0f;
    filter->Now = init_out;
    filter->Out = init_out;  // 用初始值而非 0 初始化，避免开机阶跃跳变
}

/**
 * @brief 读取完整一维 Kalman 滤波器的最优估计值
 *
 * 返回最近一次预测与更新后的后验状态估计值，空指针时返回零
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 * @return float 当前最优状态估计值，filter 为空时返回 0.0
 */
float Get_Filter_Kalman_1D_Out(Struct_Filter_Kalman_1D *filter)
{
    return (filter != NULL) ? filter->Out : 0.0f;
}

/**
 * @brief 写入完整一维 Kalman 滤波器的当前测量值
 *
 * 仅保存本周期传感器测量值 z_k，调用周期计算函数后才会更新估计值
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 * @param now    当前传感器测量值 z_k
 */
void Set_Filter_Kalman_1D_Now(Struct_Filter_Kalman_1D *filter, float now)
{
    if (filter != NULL) filter->Now = now;
}

/**
 * @brief 写入完整一维 Kalman 滤波器的当前控制/预测输入
 *
 * 仅保存本周期控制输入 u_k，在下次周期计算的预测步中按 B * u_k 参与状态外推
 *
 * @param filter  完整一维 Kalman 滤波器结构体指针
 * @param control 当前控制/预测输入值 u_k
 */
void Set_Filter_Kalman_1D_Control(Struct_Filter_Kalman_1D *filter, float control)
{
    if (filter != NULL) filter->Control = control;
}

/**
 * @brief 执行一次完整的一维 Kalman 滤波（预测 + 更新）
 *
 * 按标准一维卡尔曼递推公式完成预测与校正，并对分母做防除零保护、对协方差做非负钳位：
 * 1. x_pred = A * Out + B * Control
 * 2. P_pred = A^2 * Error_Estimate + Error_Process
 * 3. Kalman_Gain = (P_pred * H) / (H^2 * P_pred + Error_Measure)
 * 4. Out = x_pred + Kalman_Gain * (Now - H * x_pred)
 * 5. Error_Estimate = (1 - Kalman_Gain * H) * P_pred
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 */
void Filter_Kalman_1D_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman_1D *filter)
{
    if (filter == NULL) return;

    /* 1. 预测步（Predict） */
    // 先验状态估计: x_pred = A * x_{k-1} + B * u_k
    float x_pred = filter->A * filter->Out + filter->B * filter->Control;
    // 先验误差协方差: P_pred = A^2 * P_{k-1} + Q
    float p_pred = filter->A * filter->A * filter->Error_Estimate + filter->Error_Process;

    /* 2. 更新步（Update） */
    float denom = filter->H * filter->H * p_pred + filter->Error_Measure;
    if (fabsf(denom) < 1e-12f) return;  // 防止除零产生 NaN

    // 卡尔曼增益: K = (P_pred * H) / (H^2 * P_pred + R)
    filter->Kalman_Gain = (p_pred * filter->H) / denom;
    // 后验状态估计: x_k = x_pred + K * (z_k - H * x_pred)
    filter->Out = x_pred + filter->Kalman_Gain * (filter->Now - filter->H * x_pred);
    // 后验误差协方差: P_k = (1 - K * H) * P_pred
    filter->Error_Estimate = (1.0f - filter->Kalman_Gain * filter->H) * p_pred;
    if (filter->Error_Estimate < 0.0f) filter->Error_Estimate = 0.0f;
}
