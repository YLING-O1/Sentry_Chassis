/**
 * @file alg_spin_top.h
 * @brief 小陀螺模式的自转参数和底盘目标速度接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 输入云台坐标系的平移速度、相对偏航角及底盘当前角速度。
 * 偏航角用 rad 表示，自转角速度用 rad/s 表示，前馈系数用 s 表示。
 *
 * @note 原文件由 34285 于 2026/07/16 创建。
 */

#ifndef CHASSIS_ALG_SPIN_TOP_H
#define CHASSIS_ALG_SPIN_TOP_H

#include "alg_omni_wheel_chassis.h"
#include <math.h>

/**
 * @brief 小陀螺模式的自转目标和相位补偿参数。
 *
 * 坐标变换角等于云台相对偏航角加上前馈系数与实测底盘角速度的乘积，平移速度按该角度旋转。
 */
typedef struct
{
    float spin_omega;      /**< 底盘自转角速度目标，单位为 rad/s，逆时针为正，直接写入输出速度的 omega。 */
    float feedforward_k;   /**< 延迟补偿时间，单位为 s，乘以实际角速度得到补偿角，设为零时不补偿。 */
} Struct_Spin_Top_Config;

/**
 * @brief 计算小陀螺模式下底盘坐标系的目标速度。
 *
 * 用当前角速度乘以前馈系数修正相对偏航角，再旋转云台平移指令。自转目标直接取配置的 spin_omega。
 */
void Calculate_Spin_Top_Target_Velocity(const Struct_Spin_Top_Config* config,
                                        const Struct_Target_Velocity* gimbal_target_vel,
                                        float gimbal_yaw_angle,
                                        float current_chassis_omega,
                                        Struct_Target_Velocity* chassis_target_vel);

#endif
