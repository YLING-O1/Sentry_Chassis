/**
 * @file alg_omni_wheel_chassis.c
 * @brief 四轮全向底盘的速度逆解与驱动力矩分配。
 * @author YLING
 * @date 2026/12/20
 *
 * 将平移和自转分量投影到各轮的驱动方向，通过轮半径换算角速度或扭矩。
 * 任一轮超过相应上限时，按相同比例缩小四轮输出。
 *
 * @note 原文件由 34285 于 2026/07/07 创建。
 */
#include "alg_omni_wheel_chassis.h"

#include <tgmath.h>

/**
 * @brief 由底盘平移速度和自转角速度求四轮目标角速度。
 *
 * 将各轮切向速度除以轮半径 R，得到 rad/s。若最大绝对轮速超过 max_omega，等比例缩小四轮轮速。
 *
 * @param config 底盘物理参数，含轮心距 r_center、轮半径 R 和轮速上限 max_omega。
 * @param target 期望的底盘三轴速度
 * @param output 解算后的四轮电机角速度输出
 */
void Omni_Wheel_Inverse_Kinematics(const Struct_Chassis_Config* config, const Struct_Target_Velocity* target,
                                   Struct_Wheel_Velocity* output)
{
    //基础运动学方程：计算车轮处所需的线速度 (m/s)
    //底盘坐标系：+vx 向右，+vy 向前，+omega 逆时针（俯视 CCW）
    //标准外伸轴 M3508（面对输出轴 CCW 为正）正转时底盘顺时针转，故取 -1.0f；
    //若实车电机安装方向相反，改为 +1.0f
    const float wheel_dir = -1.0f;
    float v_LF = wheel_dir * (-SQRT_2_OVER_2 * target->vx - SQRT_2_OVER_2 * target->vy + target->omega * config->r_center);
    float v_LB = wheel_dir * ( SQRT_2_OVER_2 * target->vx - SQRT_2_OVER_2 * target->vy + target->omega * config->r_center);
    float v_RB = wheel_dir * ( SQRT_2_OVER_2 * target->vx + SQRT_2_OVER_2 * target->vy + target->omega * config->r_center);
    float v_RF = wheel_dir * (-SQRT_2_OVER_2 * target->vx + SQRT_2_OVER_2 * target->vy + target->omega * config->r_center);

    //线速度转角速度：v = ω * R -> ω = v / R (rad/s)
    output->LF = v_LF / config->R;
    output->LB = v_LB / config->R;
    output->RB = v_RB / config->R;
    output->RF = v_RF / config->R;

    //关键安全防护：等比例缩放防饱和
    //寻找当前四个轮子中的最大转速绝对值
    float max_calc_omega = fabs(output->LF);
    if (fabs(output->LB) > max_calc_omega)
    {
        max_calc_omega = fabs(output->LB);
    }
    if (fabs(output->RB) > max_calc_omega)
    {
        max_calc_omega = fabs(output->RB);
    }
    if (fabs(output->RF) > max_calc_omega)
    {
        max_calc_omega = fabs(output->RF);
    }
    if (max_calc_omega > config->max_omega)
    {
        //缩放比例必须是正数，范围在(0,1)之间
        float scale = config->max_omega / max_calc_omega;
        output->LF *= scale;
        output->LB *= scale;
        output->RB *= scale;
        output->RF *= scale;
    }
}

/**
 * @brief 将底盘合力和偏航力矩分配为四轮扭矩。
 *
 * 按轮心距分配偏航力矩，再用轮半径将切向力换算为 N·m。四轮共用同一限幅比例。
 *
 * @param config 底盘物理参数 (需提供 r_center, R 和 max_torque)
 * @param target_force 期望的底盘三轴合力与力矩
 * @param output_torque 解算后的四轮电机扭矩输出
 */
void Omni_Wheel_Inverse_Dynamics(const Struct_Chassis_Config* config, const Struct_Target_Force* target_force,
                                 Struct_Wheel_Torque* output_torque)
{
    //逆动力学分配系数：由于4轮对称均摊受力，各轮分担 1/4 的总需求
    //SQRT_2_OVER_2 / 2.0f 相当于 sqrt(2)/4
    float sqrt2_over_4 = SQRT_2_OVER_2 / 2.0f;

    //自转力矩分配部分：Mz / (4 * r_center)
    float mz_part = target_force->Mz / (4.0f * config->r_center);

    //计算各车轮所需的地面摩擦力 (单位: N)
    //符号矩阵与逆运动学雅可比矩阵完全对称对应
    const float wheel_dir = -1.0f;
    float f_LF = wheel_dir * (-sqrt2_over_4 * target_force->Fx - sqrt2_over_4 * target_force->Fy + mz_part);
    float f_LB = wheel_dir * ( sqrt2_over_4 * target_force->Fx - sqrt2_over_4 * target_force->Fy + mz_part);
    float f_RB = wheel_dir * ( sqrt2_over_4 * target_force->Fx + sqrt2_over_4 * target_force->Fy + mz_part);
    float f_RF = wheel_dir * (-sqrt2_over_4 * target_force->Fx + sqrt2_over_4 * target_force->Fy + mz_part);

    //地面摩擦力转换为电机扭矩：τ = F * R (单位: N·m)
    output_torque->LF = f_LF * config->R;
    output_torque->LB = f_LB * config->R;
    output_torque->RB = f_RB * config->R;
    output_torque->RF = f_RF * config->R;

    //关键安全防护：等比例缩放防饱和限幅
    //如果直接截断（Clamp）会导致合力方向发生偏转，采用等比例缩放(Scale)能保持底盘运动轨迹不形变
    float max_calc_torque = fabs(output_torque->LF);
    if (fabs(output_torque->LB) > max_calc_torque)
    {
        max_calc_torque = fabs(output_torque->LB);
    }
    if (fabs(output_torque->RB) > max_calc_torque)
    {
        max_calc_torque = fabs(output_torque->RB);
    }
    if (fabs(output_torque->RF) > max_calc_torque)
    {
        max_calc_torque = fabs(output_torque->RF);
    }

    //防饱和处理
    if (max_calc_torque > config->max_torque)
    {
        float scale = config->max_torque / max_calc_torque;
        output_torque->LF *= scale;
        output_torque->LB *= scale;
        output_torque->RB *= scale;
        output_torque->RF *= scale;
    }
}

