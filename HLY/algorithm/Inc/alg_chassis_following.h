/**
 * @file alg_chassis_following.h
 * @brief 底盘跟随云台的控制参数与角速度补偿接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 跟随对象保存归一化后的相对角、PID 状态和最近一次补偿值。
 * 相对角及死区用 rad 表示，控制周期用 s 表示，输出单位为 rad/s。
 *
 * @note 原文件由 34285 于 2026/07/20 创建。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_CHASSIS_TRACKING_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_CHASSIS_TRACKING_H

#include "alg_PID.h"
#include <math.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

/**
 * @brief 底盘相对云台的偏航跟随控制状态。
 *
 * 以相对角为反馈、零角度为目标，周期计算底盘追随云台所需的自转角速度。
 * 应用层传入云台相对底盘的偏航角时，需先取反以匹配控制器的角度定义。
 */
typedef struct
{
    float Out;              /**< 底盘跟随角速度指令，单位为 rad/s，取自本次 PID 调节的输出。 */

    float Normalized_Angle; /**< 底盘相对云台的偏航角，折算到 [−π, π]，单位为 rad。 */

    Struct_PID PID;         /**< 跟随控制器，初始化时仅启用比例项，并设置角度死区和输出上限。 */
}Struct_Chassis_Follow;

/**
 * @brief 初始化底盘跟随控制器。
 *
 * 清零相对角和输出，将内置 PID 设为零角度目标，仅启用比例项。周期 d_t 的单位为 s。
 */
void Init_Chassis_Follow(Struct_Chassis_Follow* follow, float kp, float out_max, float d_t, float dead_zone);
/**
 * @brief 读取底盘跟随角速度补偿量。
 *
 * 返回上一次跟随计算的结果，单位为 rad/s。传入空指针时返回 0。
 */
float Get_Chassis_Follow_Out(Struct_Chassis_Follow* follow);
/**
 * @brief 由当前相对角更新底盘跟随输出。
 *
 * 将输入角度按 2π 折算到 [−π, π]，以归一化角度作为 PID 反馈，保存本周期补偿量。
 */
void Chassis_Follow_Calculate(Struct_Chassis_Follow* follow, float current_angle);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_CHASSIS_TRACKING_H
