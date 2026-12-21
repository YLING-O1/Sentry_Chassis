/**
 * @file alg_power_management.h
 * @brief 底盘功率估计模型、四轮电机状态及功率限制接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义基础模型和二阶 Maclaurin 模型，支持按功率或目标电流计算衰减系数。
 * 功率单位为 W，角速度单位为 rad/s，目标电流的量纲应与模型标定时一致。
 *
 * @note 原文件由 34285 于 2026/07/14 创建。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_POWER_MANAGEMENT_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_POWER_MANAGEMENT_H

#include "alg_PID.h"

/**
 * @brief 用于单电机功率估计的转速反馈与电流指令。
 *
 * 估计本周期指令对应的功率时，使用当前角速度和即将下发的目标电流，二者应与模型标定采用相同的尺度。
 */
typedef struct
{
    float omega;   /**< 电机当前角速度，单位为 rad/s。Maclaurin 模型使用减速前的电机本体角速度。 */
    float current; /**< 本周期待下发的转矩电流，按模型标定使用 A 或相同尺度的归一化指令。 */
}Struct_Motor_State;

/**
 * @brief 整车四个轮电机在同一控制周期的功率估计输入。
 *
 * 功率控制器先逐轮估算需求，再汇总四轮功率，计算共用的衰减系数。
 */
typedef struct
{
    Struct_Motor_State LF; /**< 左前轮电机的角速度反馈和本周期目标电流。 */
    Struct_Motor_State LB; /**< 左后轮电机的角速度反馈和本周期目标电流。 */
    Struct_Motor_State RB; /**< 右后轮电机的角速度反馈和本周期目标电流。 */
    Struct_Motor_State RF; /**< 右前轮电机的角速度反馈和本周期目标电流。 */
}Struct_Chassis_Motors_State;

/**
 * @brief 基础电机功率模型的机械功率、热损耗和固定损耗参数。
 *
 * 用角速度 ω 和目标电流 I 估算单轮功率 P = k1·abs(ω·I) + k2·I² + p0，结果单位为 W。
 */
typedef struct
{
    float k1; /**< 机械功率项系数，将角速度与电流乘积的绝对值换算为功率。 */
    float k2; /**< 电流平方项系数，用于估计与电流方向无关的发热损耗。 */
    float p0; /**< 单台电机的固定功率损耗，单位为 W，目标电流为零时仍计入。 */
}Struct_Power_Estimate_Config;

/**
 * @brief 使用基础功率模型的底盘功率控制状态。
 *
 * 以功率 PID 输出修正裁判系统给出的功率上限，再与四轮估算功率比较，确定衰减比例。
 */
typedef struct
{
    Struct_PID power_pid;                         /**< 功率反馈控制器，以设定功率为目标、实测功率为反馈，输出功率修正量。 */
    Struct_Power_Estimate_Config estimate_config; /**< 初始化时复制的单电机模型参数，四轮估计共用这一组系数。 */
}Struct_Power_Control;

/**
 * @brief 电机功率关于目标电流 I 和本体角速度 ω 的二阶 Maclaurin 模型。
 *
 * 单轮估算功率 P = k0 + k1·I + k2·ω + k3·I·ω + k4·I² + k5·ω²，单位为 W。
 * 六个系数应采用同一组电流、转速单位和正方向标定，计算时保留输入符号。
 */
typedef struct
{
    float k0; /**< 常数项，表示电流和角速度均为零时的模型功率，单位为 W。 */
    float k1; /**< 电流一次项系数，决定与有符号电流 I 成正比的功率分量。 */
    float k2; /**< 角速度一次项系数，决定与有符号角速度 ω 成正比的功率分量。 */
    float k3; /**< 电流与角速度的交叉项系数，乘积 I·ω 的符号随两者相对方向变化。 */
    float k4; /**< 电流平方项系数，用于构造电流衰减方程中的二次项。 */
    float k5; /**< 角速度平方项系数，仅缩放电流时该功率分量保持不变。 */
}Struct_Maclaurin_Estimate_Config;

/**
 * @brief 基于二阶电机功率模型的底盘功率控制状态。
 *
 * 功率缩放、整体电流缩放及分量电流缩放接口都用此结构保存控制历史和估计系数。
 */
typedef struct
{
    Struct_PID power_pid;                             /**< 根据目标功率与实测功率之差计算可用功率修正量，单位为 W。 */
    Struct_Maclaurin_Estimate_Config estimate_config; /**< 单电机模型的六个拟合系数，用于计算原始功率及电流缩放后的功率。 */
}Struct_Maclaurin_Power_Control;

/**
 * @brief 将单轮的动力学电流与辅助补偿电流分开保存。
 *
 * 分量衰减时，模型使用 I = η·dynamic_current + others_current，系数 η 仅作用于动力学分量。
 */
typedef struct
{
    float dynamic_current; /**< 由动力学解算得到的转矩电流，功率受限时按衰减系数缩放。 */
    float others_current;  /**< 上坡前馈、阻力补偿等电流的合计值，与动力学分量同单位，计算时保留。 */
    float omega;           /**< 电机本体当前角速度，单位为 rad/s，用于计算转速项与电流交叉项。 */
}Struct_Split_Motor_State;

/**
 * @brief 分量电流衰减计算使用的四轮电机状态。
 *
 * 按轮位分别保存角速度、动力学电流和补偿电流，四轮动力学分量共用同一衰减系数。
 */
typedef struct
{
    Struct_Split_Motor_State LF; /**< 左前轮的本体角速度和两部分电流，参与左前轮功率估计。 */
    Struct_Split_Motor_State LB; /**< 左后轮的本体角速度和两部分电流，参与左后轮功率估计。 */
    Struct_Split_Motor_State RB; /**< 右后轮的本体角速度和两部分电流，参与右后轮功率估计。 */
    Struct_Split_Motor_State RF; /**< 右前轮的本体角速度和两部分电流，参与右前轮功率估计。 */
}Struct_Chassis_Split_Motors_State;

//电机功率模型
/**
 * @brief 初始化基础功率模型及功率调节 PID。
 *
 * 复制估计参数，按给定增益和周期建立功率控制器。pid_dt 的单位为 s。
 */
void Power_Control_Init(Struct_Power_Control* power_ctrl,
                        const Struct_Power_Estimate_Config* est_config,
                        float pid_kp, float pid_ki, float pid_kd, float pid_dt);
/**
 * @brief 用基础模型估计单个电机的功率。
 *
 * 将角速度与目标电流乘积的绝对值、电流平方项和固定损耗按模型系数组合，返回功率估计值，单位为 W。
 */
float Estimate_Single_Motor_Power(const Struct_Power_Estimate_Config* config,
                                  const Struct_Motor_State* state);
/**
 * @brief 计算四轮共用的正功率衰减系数。
 *
 * 用 PID 修正裁判系统功率限制，预估总功率未超限时返回 1，超限时扣除负功率贡献后按比例分配。
 */
float Calculate_Power_Attenuation_Factor(Struct_Power_Control* power_ctrl,
                                         float max_power,
                                         float current_power,
                                         float referee_limit_power,
                                         const Struct_Chassis_Motors_State* motors_state);

//功率控制
/**
 * @brief 初始化二阶 Maclaurin 功率模型和功率调节 PID。
 *
 * 复制六个模型系数并初始化控制器。应按 pid_dt 指定的秒数间隔更新功率控制。
 */
void Maclaurin_Power_Control_Init(Struct_Maclaurin_Power_Control* power_ctrl,
                                  const Struct_Maclaurin_Estimate_Config* est_config,
                                  float pid_kp, float pid_ki, float pid_kd, float pid_dt);
/**
 * @brief 按二阶 Maclaurin 模型估算单个电机的功率。
 *
 * 使用待下发的目标电流和电机本体角速度，保留输入的正负号。模型包含一次项、交叉项及平方项。
 *
 * @note 模型为 P = k0 + k1·I + k2·ω + k3·I·ω + k4·I² + k5·ω²。
 *
 */
float Estimate_Single_Motor_Power_Maclaurin(const Struct_Maclaurin_Estimate_Config* config,
                                            const Struct_Motor_State* state);
/**
 * @brief 按 Maclaurin 模型计算四轮正功率的缩放比例。
 *
 * 分别累加各轮的正功率和负功率，按修正后的功率上限求出 0 到 1 之间的系数。
 */
float Calculate_Maclaurin_Power_Attenuation(Struct_Maclaurin_Power_Control* power_ctrl,
                                            float max_power,
                                            float current_power,
                                            float referee_limit_power,
                                            const Struct_Chassis_Motors_State* motors_state);

/**
 * @brief 计算四轮全部目标电流的统一衰减系数。
 *
 * 将各轮电流乘以同一系数，汇总功率模型的二次、一次和常数项。原始需求未超限时返回 1。
 *
 * @note 单轮功率 P(η) = A·η² + B·η + C，其中 A = k4·I²，B = k1·I + k3·I·ω，
 *       C = k0 + k2·ω + k5·ω²。四轮系数分别求和，再令总功率等于允许功率，求 η ∈ [0, 1]。
 *
 */
float Calculate_Maclaurin_Current_Attenuation(Struct_Maclaurin_Power_Control* power_ctrl,
                                              float max_power,
                                              float current_power,
                                              float referee_limit_power,
                                              const Struct_Chassis_Motors_State* motors_state);
/**
 * @brief 保留补偿电流，计算动力学电流的衰减系数。
 *
 * 用各轮的 dynamic_current 和 others_current 分别建模，返回值仅用于缩放 dynamic_current。
 */
float Calculate_Maclaurin_Special_Current_Attenuation(Struct_Maclaurin_Power_Control* power_ctrl,
                                                      float max_power,
                                                      float current_power,
                                                      float referee_limit_power,
                                                      const Struct_Chassis_Split_Motors_State* split_motors_state);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_POWER_MANAGEMENT_H
