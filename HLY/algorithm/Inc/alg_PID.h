/**
 * @file alg_PID.h
 * @brief PID 控制器的数据结构、配置选项及对外接口声明。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义 PID 控制状态、普通或连续死区及微分先行选项，提供参数设置和周期计算接口。
 * 积分与输出限幅、变速积分、积分分离等功能由参数配置，计算周期 D_T 的单位为秒。
 */

#ifndef __ALG_PID_H__
#define __ALG_PID_H__

#include "drv_math.h"

/**
 * @brief 选择 PID 微分项的计算依据。
 *
 * 两种模式均使用 D_T 计算变化率。微分先行时，目标值的突变不会直接进入微分项。
 */
typedef enum
{
    PID_D_First_Disable = 0, /**< 对经过死区处理的误差作差分，使用本次误差与 Pre_Error 的差。 */
    PID_D_First_Enable = 1,  /**< 对测量值作差分并取反，使用 Pre_Now 与本次测量值的差。 */
}Enum_PID_D_First;

/**
 * @brief 选择原始误差经过死区时的处理方式。
 *
 * 原始误差等于目标值减去测量值。处理后的误差参与比例、积分和常规微分计算。
 */
typedef enum
{
    PID_Dead_Zone_Continuous_Disable = 0, /**< 普通死区，误差绝对值小于阈值时置零，其余保留原误差。 */
    PID_Dead_Zone_Continuous_Enable = 1,  /**< 连续死区，区内输出零误差，区外仅保留超出阈值的有符号差值。 */
}Enum_PID_Dead_Zone_Continuous;

/**
 * @brief PID 控制器的输入输出、增益、计算历史和限幅参数。
 *
 * 每个控制周期先写入目标与测量值，再执行调节回调。D_T 应与实际调用间隔相符。
 * 积分分离、变速积分和积分限幅分别决定积分是否清零、累积速度及允许幅值。
 */
typedef struct
{
    float Out;                                          /**< 比例、积分、微分及前馈项相加并按 Out_Max 限幅后的控制量。 */

    float I_Error;                                      /**< 误差随时间的累积量，乘以 K_I 后得到积分项输出。 */

    float Target;                                       /**< 本周期的目标值，与 Now 使用相同单位，也用于计算目标变化率。 */
    float Now;                                          /**< 当前测量值，原始控制误差为 Target 减去 Now。 */

    float K_P;                                          /**< 比例增益，乘以经过死区处理的误差得到比例项。 */
    float K_I;                                          /**< 积分增益，绝对值不超过 FLT_EPSILON 时调节回调清除积分。 */
    float K_D;                                          /**< 微分增益，用于缩放误差变化率或测量值变化率的相反数。 */
    float K_F;                                          /**< 前馈增益，乘以相邻两次目标值之差再除以 D_T 得到前馈项。 */

    float Pre_Now;                                      /**< 上一次调节保存的测量值，用于微分先行计算。 */
    float Pre_Target;                                   /**< 上一次调节保存的目标值，用于计算本周期的前馈量。 */
    float Pre_Out;                                      /**< 上一次调节结束时保存的控制输出，复位时清零。 */
    float Pre_Error;                                    /**< 上一次经死区处理的误差，供普通微分模式计算差分。 */

    float D_T;                                          /**< 相邻控制周期的时间间隔，单位为 s，必须是有限正数。 */
    float Dead_Zone;                                    /**< 误差死区阈值，单位与目标值相同，具体边界处理由 Dead_Zone_Continuous 选择。 */
    Enum_PID_Dead_Zone_Continuous Dead_Zone_Continuous; /**< 选择普通死区或连续死区，决定超出死区后是否扣除阈值。 */
    Enum_PID_D_First D_First;                           /**< 微分模式选择，启用时按测量值的变化率计算微分项。 */

    float I_Out_Max;                                    /**< 积分项输出幅值上限，正值按积分增益折算为 I_Error 上限，零表示不限幅。 */
    float Out_Max;                                      /**< 总输出的对称限幅值，正值限制 Out 的绝对值，零表示不限幅。 */

    float I_Variable_Speed_A;                           /**< 变速积分的全速区上限 A，误差绝对值不超过 A 时积分倍率为 1。 */
    float I_Variable_Speed_B;                           /**< 过渡区宽度 B，倍率在 A 至 A+B 间由 1 降到 0。A、B 均非正时关闭变速积分。 */
    float I_Separate_Threshold;                         /**< 积分分离阈值，正值生效。误差绝对值超过该阈值时清零积分。 */
}Struct_PID;


/**
 * @brief 初始化 PID 增益、周期、限幅和误差处理选项。
 *
 * 清零目标、反馈、积分及历史输出。d_t 为正数，单位为 s，应与实际计算周期一致。
 */
void PID_Init(Struct_PID *pid, float k_p, float k_i, float k_d, float k_f, float i_out_max,float out_max,
              float d_t,float dead_zone, Enum_PID_Dead_Zone_Continuous dead_zone_continuous,
              float i_variable_a, float i_variable_b, float i_separate_threshold, Enum_PID_D_First d_first);

/**
 * @brief 读取 PID 累积的积分误差。
 *
 * 返回积分状态 I_Error，乘以 K_I 后才是积分项对输出的贡献。
 */
float PID_Get_I_Error(Struct_PID *pid);
/**
 * @brief 读取 PID 最近一次计算的控制量。
 *
 * 返回经过输出限幅处理的 Out。修改目标或反馈后，需执行周期计算才能得到新结果。
 */
float PID_Get_Out(Struct_PID *pid);

/**
 * @brief 设置 PID 比例增益。
 *
 * 下一周期将该增益乘以经过死区处理的误差，得到比例输出。
 */
void PID_Set_K_P(Struct_PID *pid, float k_p);
/**
 * @brief 设置 PID 积分增益。
 *
 * 下一周期若增益绝对值不超过 FLT_EPSILON，控制器会清零积分状态和积分输出。
 */
void PID_Set_K_I(Struct_PID *pid, float k_i);
/**
 * @brief 设置 PID 微分增益。
 *
 * 普通模式使用误差变化率，微分先行模式使用测量值变化率的相反数。
 */
void PID_Set_K_D(Struct_PID *pid, float k_d);
/**
 * @brief 设置 PID 的目标变化率前馈增益。
 *
 * 前馈量由相邻两次目标值之差除以周期后乘以该增益得到。
 */
void PID_Set_K_F(Struct_PID *pid, float k_f);
/**
 * @brief 设置积分项输出的绝对值上限。
 *
 * 正数限制积分输出幅值，0 关闭积分限幅。计算时控制器按积分增益换算积分误差上限。
 */
void PID_Set_I_Out_Max(Struct_PID *pid, float i_out_max);
/**
 * @brief 设置 PID 总输出的绝对值上限。
 *
 * 正数对各项之和施加对称限幅，0 关闭总输出限幅。
 */
void PID_Set_Out_Max(Struct_PID *pid, float out_max);
/**
 * @brief 设置变速积分的全速区间上限 A。
 *
 * 误差绝对值不超过 A 时积分倍率为 1。A 和 B 均不大于零时关闭变速积分。
 */
void PID_Set_I_Variable_Speed_A(Struct_PID *pid, float i_variable_a);
/**
 * @brief 设置变速积分的过渡区间宽度 B。
 *
 * B 为正时，误差绝对值从 A 增至 A + B 的过程中，积分倍率由 1 线性降至 0。
 */
void PID_Set_I_Variable_Speed_B(Struct_PID *pid, float i_variable_b);
/**
 * @brief 设置积分分离阈值。
 *
 * 阈值为正且误差绝对值超过阈值时清零积分，阈值不大于零时关闭积分分离。
 */
void PID_Set_I_Separate_Threshold(Struct_PID *pid, float i_separate_threshold);
/**
 * @brief 写入 PID 本周期的目标值。
 *
 * 目标值应与测量值使用相同单位。周期计算还会用相邻目标之差求前馈量。
 */
void PID_Set_Target(Struct_PID *pid, float target);
/**
 * @brief 写入 PID 本周期的测量值。
 *
 * 周期计算以目标值减去测量值得到原始误差，微分先行模式还会使用测量值的变化量。
 */
void PID_Set_Now(Struct_PID *pid, float now);
/**
 * @brief 直接写入 PID 的积分误差。
 *
 * 写入的是乘以积分增益前的累积量，可单独将其置零并保留其他历史状态。
 */
void PID_Set_I_Error(Struct_PID *pid, float error);

/**
 * @brief 清除 PID 的积分、输出与误差历史。
 *
 * 用当前目标和反馈同步各自的历史值，非有限值按零处理。原有增益和限幅配置保持不变。
 */
void PID_Reset(Struct_PID *pid);
/**
 * @brief 执行一次 PID 调节并保存控制输出。
 *
 * 按 D_T 周期更新比例、积分、微分和前馈项。成功返回 1，空指针、参数校验失败或计算结果异常时返回 0。
 */
uint8_t PID_TIM_Adjust_PeriodElapsedCallback(Struct_PID *pid);

#endif //__ALG_PID_H__
