/**
 * @file alg_omni_wheel_chassis.h
 * @brief 四轮 X 型全向底盘的几何参数、运动目标和轮端输出接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 底盘坐标系以向右、向前和逆时针为正方向，轮位依次为左前、左后、右后、右前。
 * 车轮半径和轮心距用 m 表示，轮速用 rad/s 表示，扭矩用 N·m 表示。
 *
 * @note 原文件由 34285 于 2026/07/07 创建。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_OMNI_WHEEL_CHASSIS_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_OMNI_WHEEL_CHASSIS_H


//定义 sqrt(2)/2 常量，对应全向轮 45 度的安装夹角
#define SQRT_2_OVER_2 0.70710678f

/**
 * @brief 四轮 X 型全向底盘的几何尺寸和轮端输出上限。
 *
 * 速度逆解与力矩分配共用这组参数。某一轮超过对应上限时，按同一比例缩小四轮结果。
 */
typedef struct
{
    float r_center;   /**< 底盘中心到车轮中心的距离，单位为 m，用于换算自转速度及分配偏航力矩。 */
    float R;          /**< 车轮有效滚动半径，单位为 m，须大于零，用于轮速和扭矩换算。 */
    float max_omega;  /**< 单轮角速度绝对值上限，单位为 rad/s，用于四轮速度限幅。 */
    float max_torque; /**< 单轮扭矩绝对值上限，单位为 N·m，用于四轮扭矩限幅。 */
}Struct_Chassis_Config;

/**
 * @brief 同一坐标系中的平移速度和偏航角速度目标。
 *
 * 可分别保存云台或底盘坐标系下的指令。送入逆运动学前，应先将平移分量转换到底盘坐标系。
 */
typedef struct
{
    float v_vector;  /**< 平移合速度大小，单位为 m/s，由 vx 和 vy 的平方和开方得到。 */
    float vx;        /**< 横向目标速度，单位为 m/s，沿当前坐标系的右方为正。 */
    float vy;        /**< 纵向目标速度，单位为 m/s，沿当前坐标系的前方为正。 */
    float omega;     /**< 绕竖直轴的目标角速度，单位为 rad/s，逆时针为正。 */
}Struct_Target_Velocity;

/**
 * @brief 底盘平面内的目标合力与绕中心的偏航力矩。
 *
 * 逆动力学将两个力分量投影到各轮驱动方向，并叠加偏航力矩对应的切向力。
 */
typedef struct
{
    float Fx;        /**< 底盘横向合力，单位为 N，向右为正。 */
    float Fy;        /**< 底盘纵向合力，单位为 N，向前为正。 */
    float Mz;        /**< 绕底盘中心竖直轴的偏航力矩，单位为 N·m，逆时针为正。 */
}Struct_Target_Force;

/**
 * @brief 全向轮逆运动学输出的四轮目标角速度。
 *
 * 各分量以 rad/s 表示，正负号按对应轮的驱动方向定义，应用层按轮位写入速度环。
 */
typedef struct
{
    float LF;        /**< 左前轮目标角速度，对应 LF_M3508 的速度环给定值。 */
    float LB;        /**< 左后轮目标角速度，对应 LB_M3508 的速度环给定值。 */
    float RB;        /**< 右后轮目标角速度，对应 RB_M3508 的速度环给定值。 */
    float RF;        /**< 右前轮目标角速度，对应 RF_M3508 的速度环给定值。 */
}Struct_Wheel_Velocity;

/**
 * @brief 按轮位排列的四轮目标扭矩或前馈补偿扭矩。
 *
 * 逆动力学、上坡前馈和阻力补偿共用此结构。合并各项时应保持轮位、符号和单位一致。
 */
typedef struct
{
    float LF;        /**< 左前轮扭矩，单位为 N·m，符号对应左前轮的驱动方向。 */
    float LB;        /**< 左后轮扭矩，单位为 N·m，符号对应左后轮的驱动方向。 */
    float RB;        /**< 右后轮扭矩，单位为 N·m，符号对应右后轮的驱动方向。 */
    float RF;        /**< 右前轮扭矩，单位为 N·m，符号对应右前轮的驱动方向。 */
} Struct_Wheel_Torque;

/**
 * @brief 由底盘平移速度和自转角速度求四轮目标角速度。
 *
 * 将各轮切向速度除以轮半径 R，得到 rad/s。若最大绝对轮速超过 max_omega，等比例缩小四轮轮速。
 */
void Omni_Wheel_Inverse_Kinematics(const Struct_Chassis_Config* config, const Struct_Target_Velocity* target,
                                   Struct_Wheel_Velocity* output);
/**
 * @brief 将底盘合力和偏航力矩分配为四轮扭矩。
 *
 * 按轮心距分配偏航力矩，再用轮半径将切向力换算为 N·m。四轮共用同一限幅比例。
 */
void Omni_Wheel_Inverse_Dynamics(const Struct_Chassis_Config* config, const Struct_Target_Force* target_force,
                                 Struct_Wheel_Torque* output_torque);


#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_OMNI_WHEEL_CHASSIS_H
