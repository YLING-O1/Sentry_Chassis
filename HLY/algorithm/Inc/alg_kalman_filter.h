/**
 * @file alg_kalman_filter.h
 * @brief 标量 Kalman 滤波器与完整一维 Kalman 滤波器的数据结构及接口
 * @author YLING
 * @date 2026/12/20
 *
 * 提供两种一维滤波接口：
 * 1. 简化标量 Kalman 滤波器（Struct_Filter_Kalman）：仅包含更新步，适用于静态常量估计
 * 2. 完整一维 Kalman 滤波器（Struct_Filter_Kalman_1D）：包含状态/误差预测步与观测更新步，适用于动态信号滤波与多源融合
 * 调用方先写入当前测量值（及可选控制输入），再调用周期计算函数更新估计输出
 */

#ifndef ALG_KALMAN_FILTER_H
#define ALG_KALMAN_FILTER_H

/**
 * @brief 标量 Kalman 滤波器的测量值与估计状态
 *
 * 每次更新先根据估计误差和测量误差计算增益，再用当前测量值修正估计结果
 */
typedef struct
{
    float Error_Measure;   /**< 初始化时设定的测量误差 */
    float Error_Estimate;  /**< 随滤波计算递推更新的估计误差 */
    float Kalman_Gain;     /**< 当前测量值在本次估计修正中的权重 */
    float Out;             /**< 最近一次更新后的状态估计值 */
    float Now;             /**< 用于下次滤波计算的测量值 */
} Struct_Filter_Kalman;

/**
 * @brief 完整一维标量 Kalman 滤波器（含预测步与更新步）
 *
 * 状态方程: x_k = A * x_{k-1} + B * u_k + w_k,  Var(w_k) = Error_Process (Q)
 * 观测方程: z_k = H * x_k + v_k,                Var(v_k) = Error_Measure (R)
 */
typedef struct
{
    /* 系统模型参数 */
    float A;               /**< 状态转移系数（一般取 1.0f） */
    float B;               /**< 控制输入系数（无控制输入时取 0.0f，如用角速度预测角度时取 dt） */
    float H;               /**< 观测映射系数（测量值与状态同量纲时取 1.0f） */

    /* 噪声参数 */
    float Error_Process;   /**< 过程噪声协方差 Q（必须 > 0 才能跟踪动态信号） */
    float Error_Measure;   /**< 测量噪声协方差 R */

    /* 运行状态量 */
    float Error_Estimate;  /**< 当前估计误差协方差 P */
    float Kalman_Gain;     /**< 卡尔曼增益 K */
    float Control;         /**< 本周期的控制/预测输入 u_k */
    float Now;             /**< 本周期的传感器测量值 z_k */
    float Out;             /**< 当前最优状态估计值 x_hat */
} Struct_Filter_Kalman_1D;

/* 简化标量 Kalman 滤波器函数声明 */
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
void Init_Filter_Kalman(Struct_Filter_Kalman *filter, float error_measure, float now, float error_estimate);

/**
 * @brief 读取 Kalman 滤波器的估计值
 *
 * 返回最近一次递推得到的估计值，空指针时返回零
 *
 * @param filter Kalman 滤波器结构体指针
 * @return float 最优估计值，filter 为空时返回 0.0
 */
float Get_Filter_Kalman_Out(Struct_Filter_Kalman *filter);

/**
 * @brief 写入 Kalman 滤波器的当前测量值
 *
 * 仅保存测量值，调用周期计算函数后才会更新估计值
 *
 * @param filter Kalman 滤波器结构体指针
 * @param now    当前测量值
 */
void Set_Filter_Kalman_Now(Struct_Filter_Kalman *filter, float now);

/**
 * @brief 执行一次标量 Kalman 滤波更新
 *
 * 先计算增益，再修正输出和估计误差。调用时应保证两项误差之和非零
 *
 * @param filter Kalman 滤波器结构体指针
 */
void Filter_Kalman_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman *filter);

/* 完整一维 Kalman 滤波器函数声明 */
/**
 * @brief 初始化完整一维 Kalman 滤波器
 *
 * 配置系统模型系数、过程噪声与测量噪声协方差，并使用初始值初始化状态输出，避免启动阶跃跳变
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
                           float init_out, float init_error_estimate);

/**
 * @brief 读取完整一维 Kalman 滤波器的最优估计值
 *
 * 返回最近一次预测与更新后的后验状态估计值，空指针时返回零
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 * @return float 当前最优状态估计值，filter 为空时返回 0.0
 */
float Get_Filter_Kalman_1D_Out(Struct_Filter_Kalman_1D *filter);

/**
 * @brief 写入完整一维 Kalman 滤波器的当前测量值
 *
 * 仅保存本周期传感器观测值 z_k，调用周期计算函数后才会参与滤波更新
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 * @param now    当前传感器测量值 z_k
 */
void Set_Filter_Kalman_1D_Now(Struct_Filter_Kalman_1D *filter, float now);

/**
 * @brief 写入完整一维 Kalman 滤波器的当前控制/预测输入
 *
 * 仅保存本周期控制输入 u_k，在下次周期计算的预测步中按 B * u_k 参与状态外推
 *
 * @param filter  完整一维 Kalman 滤波器结构体指针
 * @param control 当前控制/预测输入值 u_k
 */
void Set_Filter_Kalman_1D_Control(Struct_Filter_Kalman_1D *filter, float control);

/**
 * @brief 执行一次完整一维 Kalman 滤波（预测 + 更新）
 *
 * 依次完成先验状态与误差协方差预测、卡尔曼增益计算以及后验状态与误差协方差更新
 * 当观测创新方差分母接近零时跳过本次更新以防止除零
 *
 * @param filter 完整一维 Kalman 滤波器结构体指针
 */
void Filter_Kalman_1D_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Kalman_1D *filter);

#endif