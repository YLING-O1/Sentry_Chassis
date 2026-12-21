/**
 * @file alg_torque_compensation.h
 * @brief 四轮底盘的上坡前馈和运动阻力补偿接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 上坡补偿使用底盘姿态及整车质量，阻力补偿使用各轮目标角速度。
 * 角速度单位为 rad/s，质量单位为 kg，四轮补偿扭矩单位为 N·m。
 *
 * @note 原文件由 34285 于 2026/07/16 创建。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TORQUE_COMPENSATION_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TORQUE_COMPENSATION_H

#include "alg_omni_wheel_chassis.h"
#include "alg_rotation_matrix.h"

//重力加速度常量
#define GRAVITY_CONSTANT 9.81f

/**
 * @brief 恒定阻力扭矩模型的幅值与低速过渡参数。
 *
 * 根据目标轮速确定扭矩方向，零速附近按轮速线性增加补偿幅值，超过过渡区后取恒定值。
 */
typedef struct
{
    float t;                    /**< 标定得到的单轮阻力补偿扭矩幅值，单位为 N·m。 */
    float continuous_threshold; /**< 低速线性过渡区的角速度上限，单位为 rad/s，设为非正值时跳过过渡段。 */
} Struct_Resistance_Config_Low;

/**
 * @brief 带低速过渡和高速限幅的二次阻力补偿模型。
 *
 * 以目标角速度的绝对值 w 计算幅值 T = a0 + a1·w + a2·w²，方向取目标轮速的符号。
 * 标定时 w 用 rad/s，T 用 N·m，低速过渡阈值应小于高速限幅阈值。
 */
typedef struct
{
    float a0;                   /**< 拟合曲线的常数项，单位为 N·m，参与过渡区边界扭矩的计算。 */
    float a1;                   /**< 角速度一次项系数，决定补偿扭矩随轮速幅值线性变化的部分。 */
    float a2;                   /**< 角速度平方项系数，决定阻力补偿曲线的弯曲程度。 */
    float continuous_threshold; /**< 低速阈值，单位为 rad/s，区间内从零线性过渡到该阈值对应的曲线值。 */
    float limit_threshold;      /**< 高速阈值，单位为 rad/s，达到后以该阈值对应的扭矩幅值进行补偿。 */
} Struct_Resistance_Config_High;

/**
 * @brief 根据坡面倾角和底盘朝向计算四轮上坡前馈扭矩。
 *
 * 将沿坡面方向的重力补偿力分解到底盘两轴，偏航力矩取零，再调用逆动力学接口分配到四轮。
 */
void Calculate_Uphill_Feedforward_Torque(const Struct_Chassis_Config* config,
                                         Struct_IMU_Data* imu_data,
                                         float total_mass,
                                         Struct_Wheel_Torque* feedforward_torque);
/**
 * @brief 按重心投影位置调整四轮上坡补偿扭矩。
 *
 * 先用 max_f 限制补偿力，再按重心投影到各轮距离的倒数加权分配逆动力学输出。
 */
void Calculate_Uphill_Feedforward_Torque_High_End(const Struct_Chassis_Config* config,
                                                  Struct_IMU_Data* imu_data,
                                                  float total_mass,
                                                  float cog_height,
                                                  float max_f,
                                                  Struct_Wheel_Torque* feedforward_torque);

/**
 * @brief 按恒定阻力模型生成四轮补偿扭矩。
 *
 * 分别根据各轮目标角速度的方向和低速过渡阈值计算扭矩，结果以 N·m 写入对应轮位。
 */
void Calculate_Resistance_Compensation_Low_End(const Struct_Resistance_Config_Low* config,
                                               const Struct_Wheel_Velocity* target_omega,
                                               Struct_Wheel_Torque* comp_torque);
/**
 * @brief 按二次阻力模型生成四轮补偿扭矩。
 *
 * 四轮分别使用各自的目标角速度，共用拟合系数、低速过渡阈值和高速限幅阈值。
 */
void Calculate_Resistance_Compensation_High_End(const Struct_Resistance_Config_High* config,
                                                const Struct_Wheel_Velocity* target_omega,
                                                Struct_Wheel_Torque* comp_torque);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_TORQUE_COMPENSATION_H
