/**
 * @file alg_PID.h
 * @brief PID 控制器的数据结构、配置选项及对外接口声明
 * @author YLING
 * @date 2026/12/20
 *
 * 定义 PID 控制状态、普通或连续死区及微分先行选项，提供参数设置和周期计算接口
 * 积分与输出限幅、变速积分、积分分离等功能由参数配置，计算周期 D_T 的单位为秒
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#include "drv_math.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief PID 微分项的输入选择
 *
 * 普通微分使用误差变化率，微分先行使用测量变化率，避免目标阶跃直接进入微分项
 */
typedef enum
{
    PID_D_First_Disable = 0,  /**< 对原始误差求差分，死区内抑制该项 */
    PID_D_First_Enable = 1,   /**< 对测量值求差分并取反 */
} Enum_PID_D_First;

/**
 * @brief PID 误差死区的处理方式
 *
 * 两种模式均将死区内的误差置零，区别在于越过边界后是否扣除死区宽度
 */
typedef enum
{
    PID_Dead_Zone_Continuous_Disable = 0,  /**< 普通死区，区间外使用原始误差 */
    PID_Dead_Zone_Continuous_Enable = 1,   /**< 连续死区，区间外保留符号并从误差幅值扣除死区宽度 */
} Enum_PID_Dead_Zone_Continuous;

/**
 * @brief PID 控制参数、输入输出和历史状态
 *
 * 按 D_T 指定的周期更新目标值与测量值。首次计算或刚复位时跳过微分项与前馈项
 * 各限幅参数、死区、积分阈值和滤波时间常数均须为非负有限数
 */
typedef struct
{
    //读变量
    float Out;                                           /**< 本周期比例、积分、微分与前馈叠加并限幅后的控制输出 */

    //读写变量
    float I_Error;                                       /**< 误差的时间积分，尚未乘以积分系数 K_I */

    float Target;                                        /**< 本周期目标值，与测量值采用相同单位 */
    float Now;                                           /**< 本周期测量值 */

    //写变量
    float K_P;                                           /**< 比例系数，作用于死区处理后的误差 */
    float K_I;                                           /**< 积分系数，设为零时在周期计算中清除积分 */
    float K_D;                                           /**< 微分系数，微分输入由 D_First 选择 */
    float K_F;                                           /**< 目标变化率前馈系数，未滤波的前馈量为 K_F × (Target − Pre_Target) / D_T */

    //内部变量
    float Pre_Now;                                       /**< 上一次有效计算使用的测量值 */
    float Pre_Target;                                    /**< 上一次有效计算使用的目标值 */
    float Pre_Out;                                       /**< 上一次计算保存的控制输出 */
    float Pre_Error;                                     /**< 上一次计算的原始误差，即目标值减去测量值 */
    float Pre_D_Out;                                     /**< 上一次微分项输出，供本次低通滤波使用 */
    float Pre_F_Out;                                     /**< 上一次前馈项输出，供本次低通滤波使用 */
    uint8_t History_Valid;                               /**< 非零表示历史样本有效，为零时本次跳过微分和前馈计算 */

    //初始化相关常量
    float D_T;                                           /**< 实际控制周期（s），须为正数 */
    float Dead_Zone;                                     /**< 误差死区半宽，原始误差绝对值不超过该值时按零处理 */
    Enum_PID_Dead_Zone_Continuous Dead_Zone_Continuous;  /**< 普通死区或连续死区的选择 */
    Enum_PID_D_First D_First;                            /**< 微分输入选择，决定是否采用微分先行 */

    float I_Out_Max;                                     /**< 积分输出的幅值上限，零表示不限幅 */
    float Out_Max;                                       /**< 总输出的幅值上限，正值启用限幅与条件积分抗饱和，零表示不限幅 */

    float I_Variable_Speed_A;                            /**< 全速积分区间上界 A，以原始误差绝对值判断，仅在 B 大于零时生效 */
    float I_Variable_Speed_B;                            /**< 变速积分区间宽度 B，积分比例从 A 到 A+B 线性降至零，B 为零时关闭 */
    float I_Separate_Threshold;                          /**< 积分分离阈值，超过正阈值时仅允许消减已有积分，零表示关闭 */

    float D_Filter_Tau;                                  /**< 微分项一阶低通滤波时间常数（s），零表示不滤波 */
    float F_Filter_Tau;                                  /**< 前馈项一阶低通滤波时间常数（s），零表示不滤波 */
} Struct_PID;

/**
 * @brief 初始化 PID 参数与控制状态
 *
 * 计算周期 d_t 以秒为单位，应与实际调度周期一致
 * 清空积分与历史值，默认关闭微分和前馈滤波
 */
void PID_Init(Struct_PID *pid, float k_p, float k_i, float k_d, float k_f, float i_out_max,float out_max,
              float d_t,float dead_zone, Enum_PID_Dead_Zone_Continuous dead_zone_continuous,
              float i_variable_a, float i_variable_b, float i_separate_threshold, Enum_PID_D_First d_first);

/**
 * @brief 读取 PID 累计积分误差
 *
 * 返回尚未乘以 K_I 的 I_Error，空指针时返回零
 */
float PID_Get_I_Error(Struct_PID *pid);

/**
 * @brief 读取 PID 控制输出
 *
 * 返回上次计算保存在 Out 中的结果，复位后或传入空指针时返回零
 */
float PID_Get_Out(Struct_PID *pid);

/**
 * @brief 设置 PID 比例系数
 *
 * 下次计算时，比例项使用经过死区处理的误差
 */
void PID_Set_K_P(Struct_PID *pid, float k_p);

/**
 * @brief 更新 PID 积分系数
 *
 * 当新旧系数均为有限非零值且原积分输出有效时，按新系数反算积分误差并应用限幅
 */
void PID_Set_K_I(Struct_PID *pid, float k_i);

/**
 * @brief 设置 PID 微分系数
 *
 * 普通模式使用误差变化率，启用微分先行后使用测量值变化率的相反数
 */
void PID_Set_K_D(Struct_PID *pid, float k_d);

/**
 * @brief 设置目标变化率的前馈系数
 *
 * 前馈项由相邻两次目标值之差与计算周期求得，系数为零时关闭
 */
void PID_Set_K_F(Struct_PID *pid, float k_f);

/**
 * @brief 设置积分输出的幅值上限
 *
 * 正值对积分项做对称限幅，设为零时关闭该项限幅
 */
void PID_Set_I_Out_Max(Struct_PID *pid, float i_out_max);

/**
 * @brief 设置 PID 总输出的幅值上限
 *
 * 正值限制最终输出并约束使饱和加重的积分增量，设为零时关闭
 */
void PID_Set_Out_Max(Struct_PID *pid, float out_max);

/**
 * @brief 设置变速积分的全速区间阈值 A
 *
 * 启用变速积分时，原始误差绝对值不大于 A 的区间使用完整积分增量
 */
void PID_Set_I_Variable_Speed_A(Struct_PID *pid, float i_variable_a);

/**
 * @brief 设置变速积分的过渡区间宽度 B
 *
 * B 为正时，积分比例从误差幅值 A 到 A + B 线性降至零。B 为零时关闭变速积分
 */
void PID_Set_I_Variable_Speed_B(Struct_PID *pid, float i_variable_b);

/**
 * @brief 设置积分分离阈值
 *
 * 误差幅值超过正阈值时只允许消减已有积分，设为零时关闭积分分离
 */
void PID_Set_I_Separate_Threshold(Struct_PID *pid, float i_separate_threshold);

/**
 * @brief 设置微分项低通滤波时间常数
 *
 * 单位为 s。正值与 D_T 共同决定一阶滤波权重，零表示直接使用本周期微分值
 */
void PID_Set_D_Filter_Tau(Struct_PID *pid, float d_filter_tau);

/**
 * @brief 设置前馈项低通滤波时间常数
 *
 * 单位为 s。正值用于平滑目标变化率产生的前馈，零表示关闭滤波
 */
void PID_Set_F_Filter_Tau(Struct_PID *pid, float f_filter_tau);

/**
 * @brief 写入 PID 目标值
 *
 * 在周期计算前更新，目标与测量值应使用同一单位
 */
void PID_Set_Target(Struct_PID *pid, float target);

/**
 * @brief 写入 PID 当前测量值
 *
 * 在周期计算前更新，启用微分先行时还会使用相邻采样值之差
 */
void PID_Set_Now(Struct_PID *pid, float now);

/**
 * @brief 手动设置累计积分误差
 *
 * 直接写入 I_Error，可传入零清除累计误差。积分输出在下次计算时更新
 */
void PID_Set_I_Error(Struct_PID *pid, float error);

/**
 * @brief 复位 PID 积分、输出和历史状态
 *
 * 保留控制参数和当前输入，恢复后的首个周期跳过微分项与前馈项
 */
void PID_Reset(Struct_PID *pid);

/**
 * @brief 按设定周期计算 PID 和前馈输出
 *
 * 先写入目标值与测量值，再按 D_T 调用。成功返回 1，输入或计算结果无效时返回 0
 */
uint8_t PID_TIM_Adjust_PeriodElapsedCallback(Struct_PID *pid);

#ifdef __cplusplus
}
#endif

#endif //ALG_PID_H
