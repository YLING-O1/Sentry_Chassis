/**
 * @file app_chassis.h
 * @brief 底盘控制参数、传感器状态和运动模式接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 控制对象保存云台与底盘坐标系的速度目标、四轮目标角速度及偏航角和陀螺仪有效标志。
 * 平移速度用 m/s 表示，角度用 rad 表示，角速度用 rad/s 表示。
 */

#ifndef SENTRY_CHASSIS_APP_CHASSIS_H
#define SENTRY_CHASSIS_APP_CHASSIS_H

#include "alg_rotation_matrix.h"
#include "alg_chassis_following.h"
#include "alg_omni_wheel_chassis.h"
#include "alg_spin_top.h"
#include <stdbool.h>

//底盘物理参数
#define CHASSIS_R_CENTER          0.25495f    //底盘中心到车轮中心距离，m
#define CHASSIS_WHEEL_RADIUS      0.07674f    //全向轮半径，m
#define CHASSIS_MAX_OMEGA         45.0f       //车轮最大角速度，rad/s
#define CHASSIS_MAX_TORQUE        2.5f        //车轮最大扭矩，N·m

//底盘跟随参数
#define CHASSIS_FOLLOW_KP         6.5f        //跟随比例系数
#define CHASSIS_FOLLOW_KI         2.0f        //跟随外环积分系数（调试期先测内环极性时可暂置 0.0f，建议 1.5~3.0）
#define CHASSIS_FOLLOW_I_MAX      1.5f        //跟随外环积分输出限幅，rad/s
#define CHASSIS_FOLLOW_I_SEP      0.35f       //跟随外环积分分离阈值（约 20°，大角度切入时防过冲），rad
#define CHASSIS_FOLLOW_OUT_MAX    6.0f        //跟随最大角速度，rad/s
#define CHASSIS_FOLLOW_DT         0.001f      //跟随控制周期，s
#define CHASSIS_FOLLOW_DEAD_ZONE  0.02f       //跟随连续死区，约 1.1°

//底盘小陀螺参数
#define CHASSIS_SPIN_OMEGA        7.0f        //小陀螺目标角速度，rad/s（调试期先用 4.0，平移正常后再逐步提高）
#define CHASSIS_FEEDFORWARD_K     0.0f        //相位前馈补偿系数，s

//底盘自转角速度闭环参数（基于底盘 IMU Gyro_Z，补偿全向轮打滑）
#define CHASSIS_YAW_OMEGA_GYRO_DIR  ( 1.0f)   //先看 Live Watch：chassis_imu.Gyro_Z 与 follow_omega 异号则改 -1.0f
#define CHASSIS_YAW_OMEGA_KP        0.4f      //速度内环比例系数（调试建议 0.3~0.6）
#define CHASSIS_YAW_OMEGA_KI        4.0f      //速度内环积分系数（吃掉打滑稳态误差，建议 3.0~6.0）
#define CHASSIS_YAW_OMEGA_I_MAX     2.0f      //积分补偿上限，rad/s
#define CHASSIS_YAW_OMEGA_OUT_MAX   3.0f      //内环总补偿上限，rad/s
#define CHASSIS_YAW_OMEGA_DEAD_ZONE 0.02f     //速度内环连续死区（抑制底盘 IMU Gyro_Z 静态噪声积分），rad/s
#define CHASSIS_YAW_OMEGA_CMD_MAX   8.0f      //叠加速度内环后送给逆运动学的最终角速度上限，rad/s

/**
 * @brief 汇总底盘运动控制使用的传感器数据、控制参数和各级速度目标。
 *
 * 跟随和小陀螺模式将云台坐标系的平移指令转换到底盘坐标系，再通过逆运动学求四轮角速度。
 * 偏航机械角与底盘角速度分别维护有效标志，两者在模式控制中的用途不同。
 */
typedef struct
{
    Struct_IMU_Data *gimbal_imu;                    /**< 预留的云台 IMU 数据指针。当前底盘初始化不绑定此指针 */
    Struct_IMU_Data *chassis_imu;                   /**< 指向底盘 IMU 数据，初始化时绑定 chassis_imu 对象，供采样处理与自转补偿使用 */

    Struct_Gimbal_Encoder_Data gimbal_encoder;      /**< 云台关节相对机械角，单位为 rad，跟随和自转模式使用其中的 Yaw */

    Struct_Chassis_Config physical_config;          /**< 底盘轮心距、轮半径和轮端速度与扭矩上限，供全向轮解算使用 */

    Struct_Chassis_Follow follow;                   /**< 保存跟随控制器的归一化角度、PID 状态和角速度输出，锁定时复位 */

    Struct_PID yaw_omega_pid;                       /**< 跟随模式下的底盘自转角速度 PI 内环（反馈为 chassis_imu->Gyro_Z） */

    Struct_Spin_Top_Config spin;                    /**< 小陀螺模式的自转角速度目标及相位前馈时间系数 */

    Struct_Target_Velocity gimbal_target_velocity;  /**< 云台坐标系下的运动指令，模式计算读取其中的横向和纵向平移速度 */

    Struct_Target_Velocity chassis_target_velocity; /**< 模式处理后的底盘速度目标，锁定时清零，作为四轮速度逆解的输入 */

    Struct_Wheel_Velocity wheel_velocity;           /**< 四轮目标角速度，单位为 rad/s，解算后按轮位写入各 M3508 的速度目标 */

    bool yaw_valid;                                 /**< 云台相对偏航角是否有效。标志为假或角度非有限时，跟随和自转模式转入锁定 */
    bool gyro_valid;                                /**< 底盘角速度是否可用于前馈。标志为假时，小陀螺模式按零角速度计算补偿 */
} Struct_Chassis_Control_Config;

extern Struct_IMU_Data chassis_imu;
extern Struct_Chassis_Control_Config Chassis_Config;

/**
 * @brief 初始化底盘通信、IMU 和运动控制参数。
 *
 * 注册 FDCAN3 遥控接收回调，绑定底盘 IMU，配置跟随与自转参数并清零目标。四轮电机由 App_Chassis_Motor_Init 单独初始化。
 */
void App_Chassis_Init(void);

/**
 * @brief 将底盘平移和自转目标清零，复位跟随控制器。
 *
 * 此处只更新底盘目标与跟随状态。调用 App_Chassis_Velocity_Resolution 后，零速目标才会写入四轮电机。
 */
void App_Chassis_Lock(void);

/**
 * @brief 整车失能或遥控失联时清零目标并将四轮电机切为零转矩卸力。
 *
 * 在临界区内复位四轮速度环 PID 并切换为 Control_Method_TORQUE（目标转矩 0），避免主动刹车顶手与积分累积。
 */
void App_Chassis_Disable(void);

/**
 * @brief 根据云台相对偏航角生成底盘跟随速度。
 *
 * 将相对偏航角取反后用于跟随控制，原角度用于转换平移指令。偏航角无效时执行底盘锁定。
 */
void App_Chassis_Follow(void);

/**
 * @brief 生成小陀螺模式的平移和自转目标。
 *
 * 相对偏航角无效时锁定底盘。若底盘 Z 轴角速度不可用，前馈补偿按零角速度计算。
 */
void App_Chassis_Spin(void);

/**
 * @brief 解算四轮目标角速度并写入各轮 M3508 对象。
 *
 * 以当前底盘速度为输入，按左前、左后、右后、右前的轮位更新速度目标，单位为 rad/s。电机控制和报文发送另行执行。
 */
void App_Chassis_Velocity_Resolution(void);

#endif
