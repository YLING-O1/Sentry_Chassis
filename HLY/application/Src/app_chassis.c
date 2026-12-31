/**
 * @file app_chassis.c
 * @brief 底盘控制初始化、运动模式处理和四轮速度解算
 * @author YLING
 * @date 2026/12/20
 *
 * 锁定、跟随和小陀螺模式先更新底盘速度目标，逆运动学解算再将目标分配给四个 M3508 电机
 * 跟随和小陀螺模式均依赖有效的云台相对偏航角
 */

#include "app_chassis.h"
#include "app_data_exchange.h"
#include "app_IMU.h"
#include "app_motor.h"
#include "dvc_DJI_M3508.h"
#include <math.h>

Struct_IMU_Data chassis_imu = {0};
Struct_Chassis_Control_Config Chassis_Config = {0};

/**
 * @brief 初始化底盘通信、IMU 和运动控制参数
 *
 * 注册 FDCAN3 遥控接收回调，绑定底盘 IMU，配置跟随与自转参数并清零目标。四轮电机由 App_Chassis_Motor_Init 单独初始化
 */
void App_Chassis_Init(void)
{
    App_IMU_Init(80.0f, 20.0f, 0.0f, 40.0f);

    //绑定底盘IMU数据指针
    Chassis_Config.chassis_imu = &chassis_imu;

    //初始化底盘物理参数
    Chassis_Config.physical_config.r_center = CHASSIS_R_CENTER;
    Chassis_Config.physical_config.R = CHASSIS_WHEEL_RADIUS;
    Chassis_Config.physical_config.max_omega = CHASSIS_MAX_OMEGA;
    Chassis_Config.physical_config.max_torque = CHASSIS_MAX_TORQUE;

    //初始化底盘跟随控制器
    Init_Chassis_Follow(&Chassis_Config.follow,
                        CHASSIS_FOLLOW_KP,
                        CHASSIS_FOLLOW_OUT_MAX,
                        CHASSIS_FOLLOW_DT,
                        CHASSIS_FOLLOW_DEAD_ZONE);
    PID_Set_K_I(&Chassis_Config.follow.PID, CHASSIS_FOLLOW_KI);
    PID_Set_I_Out_Max(&Chassis_Config.follow.PID, CHASSIS_FOLLOW_I_MAX);
    PID_Set_I_Separate_Threshold(&Chassis_Config.follow.PID, CHASSIS_FOLLOW_I_SEP);

    //初始化底盘自转角速度内环 PI 控制器
    PID_Init(&Chassis_Config.yaw_omega_pid,
             CHASSIS_YAW_OMEGA_KP,
             CHASSIS_YAW_OMEGA_KI,
             0.0f,
             0.0f,
             CHASSIS_YAW_OMEGA_I_MAX,
             CHASSIS_YAW_OMEGA_OUT_MAX,
             CHASSIS_FOLLOW_DT,
             CHASSIS_YAW_OMEGA_DEAD_ZONE,
             PID_Dead_Zone_Continuous_Enable,
             0.0f,
             0.0f,
             0.0f,
             PID_D_First_Disable);

    //初始化小陀螺控制参数
    Chassis_Config.spin.spin_omega = CHASSIS_SPIN_OMEGA;
    Chassis_Config.spin.feedforward_k = CHASSIS_FEEDFORWARD_K;

    //初始化云台编码器数据
    Chassis_Config.gimbal_encoder = (Struct_Gimbal_Encoder_Data){0};

    //初始化云台坐标系目标速度
    Chassis_Config.gimbal_target_velocity = (Struct_Target_Velocity){0};

    //初始化底盘坐标系目标速度
    Chassis_Config.chassis_target_velocity = (Struct_Target_Velocity){0};

    //初始化四轮目标角速度
    Chassis_Config.wheel_velocity = (Struct_Wheel_Velocity){0};

    //初始化传感器数据有效标志
    Chassis_Config.yaw_valid = false;
    Chassis_Config.gyro_valid = false;
}

/**
 * @brief 将底盘平移和自转目标清零，复位跟随控制器
 *
 * 此处只更新底盘目标与跟随状态。调用 App_Chassis_Velocity_Resolution 后，零速目标才会写入四轮电机
 */
void App_Chassis_Lock(void)
{
    //清零底盘目标速度
    Chassis_Config.chassis_target_velocity.vx = 0.0f;
    Chassis_Config.chassis_target_velocity.vy = 0.0f;
    Chassis_Config.chassis_target_velocity.omega = 0.0f;
    Chassis_Config.chassis_target_velocity.v_vector = 0.0f;

    //复位底盘跟随控制器及角速度内环
    PID_Reset(&Chassis_Config.follow.PID);
    PID_Reset(&Chassis_Config.yaw_omega_pid);

    Chassis_Config.follow.Out = 0.0f;
    Chassis_Config.follow.Normalized_Angle = 0.0f;
}

/**
 * @brief 整车失能或遥控失联时清零目标并将四轮电机切为零转矩卸力
 *
 * 在临界区内复位四轮速度环 PID 并切换为 Control_Method_TORQUE（目标转矩 0），避免主动刹车顶手与积分累积
 */
void App_Chassis_Disable(void)
{
    Chassis_Config.gimbal_target_velocity = (Struct_Target_Velocity){0};
    Chassis_Config.wheel_velocity = (Struct_Wheel_Velocity){0};
    App_Chassis_Lock();

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    DJI_M3508_Set_Target_Omega(&LF_M3508, 0.0f);
    DJI_M3508_Set_Target_Torque(&LF_M3508, 0.0f);
    DJI_M3508_Set_Control_Method(&LF_M3508, Control_Method_TORQUE);
    PID_Reset(&LF_M3508.PID_Omega);

    DJI_M3508_Set_Target_Omega(&LB_M3508, 0.0f);
    DJI_M3508_Set_Target_Torque(&LB_M3508, 0.0f);
    DJI_M3508_Set_Control_Method(&LB_M3508, Control_Method_TORQUE);
    PID_Reset(&LB_M3508.PID_Omega);

    DJI_M3508_Set_Target_Omega(&RB_M3508, 0.0f);
    DJI_M3508_Set_Target_Torque(&RB_M3508, 0.0f);
    DJI_M3508_Set_Control_Method(&RB_M3508, Control_Method_TORQUE);
    PID_Reset(&RB_M3508.PID_Omega);

    DJI_M3508_Set_Target_Omega(&RF_M3508, 0.0f);
    DJI_M3508_Set_Target_Torque(&RF_M3508, 0.0f);
    DJI_M3508_Set_Control_Method(&RF_M3508, Control_Method_TORQUE);
    PID_Reset(&RF_M3508.PID_Omega);

    __set_PRIMASK(primask);
}

/**
 * @brief 根据云台相对偏航角生成底盘跟随速度
 *
 * 将相对偏航角取反后用于跟随控制，原角度用于转换平移指令。偏航角无效时执行底盘锁定
 */
void App_Chassis_Follow(void)
{
    //获取云台相对底盘的Yaw机械角，单位rad
    const float yaw_relative = Chassis_Config.gimbal_encoder.Yaw;

    //Yaw数据异常时锁死底盘
    if (!Chassis_Config.yaw_valid || !isfinite(yaw_relative))
    {
        App_Chassis_Lock();
        return;
    }

    //将相对偏航角归一化到 (-PI, PI]
    float normalized_yaw = fmodf(-yaw_relative, 2.0f * PI);
    if (normalized_yaw < -PI)
    {
        normalized_yaw += 2.0f * PI;
    }
    else if (normalized_yaw > PI)
    {
        normalized_yaw -= 2.0f * PI;
    }

    //外环在跟随死区内且无 CH4 旋转前馈时，复位外环和角速度内环积分，避免残余积分导致底盘慢漂
    float chassis_omega_cmd = 0.0f;
    if (fabsf(normalized_yaw) <= CHASSIS_FOLLOW_DEAD_ZONE &&
        fabsf(Chassis_Config.gimbal_target_velocity.omega) <= 1e-4f)
    {
        PID_Reset(&Chassis_Config.follow.PID);
        PID_Reset(&Chassis_Config.yaw_omega_pid);
        Chassis_Config.follow.Out = 0.0f;
        Chassis_Config.follow.Normalized_Angle = normalized_yaw;
        chassis_omega_cmd = 0.0f;
    }
    else
    {
        //1. 外环跟随角度纠偏 + CH4 旋转速度前馈，生成期望的底盘真实自转角速度
        Chassis_Follow_Calculate(&Chassis_Config.follow, -yaw_relative);
        float follow_omega = Get_Chassis_Follow_Out(&Chassis_Config.follow)
                           + Chassis_Config.gimbal_target_velocity.omega;
        if (follow_omega >  CHASSIS_FOLLOW_OUT_MAX)
        {
            follow_omega =  CHASSIS_FOLLOW_OUT_MAX;
        }
        else if (follow_omega < -CHASSIS_FOLLOW_OUT_MAX)
        {
            follow_omega = -CHASSIS_FOLLOW_OUT_MAX;
        }

        //2. 内环：用底盘 IMU Gyro_Z 对自转角速度做闭环补偿（IMU 无效时自动退回开环并清积分）
        chassis_omega_cmd = follow_omega;
        if (Chassis_Config.gyro_valid &&
            Chassis_Config.chassis_imu != NULL &&
            isfinite(Chassis_Config.chassis_imu->Gyro_Z))
        {
            const float actual_omega = CHASSIS_YAW_OMEGA_GYRO_DIR * Chassis_Config.chassis_imu->Gyro_Z;
            PID_Set_Target(&Chassis_Config.yaw_omega_pid, follow_omega);
            PID_Set_Now(&Chassis_Config.yaw_omega_pid, actual_omega);
            PID_TIM_Adjust_PeriodElapsedCallback(&Chassis_Config.yaw_omega_pid);

            chassis_omega_cmd = follow_omega + PID_Get_Out(&Chassis_Config.yaw_omega_pid);
            if (chassis_omega_cmd >  CHASSIS_YAW_OMEGA_CMD_MAX)
            {
                chassis_omega_cmd =  CHASSIS_YAW_OMEGA_CMD_MAX;
            }
            else if (chassis_omega_cmd < -CHASSIS_YAW_OMEGA_CMD_MAX)
            {
                chassis_omega_cmd = -CHASSIS_YAW_OMEGA_CMD_MAX;
            }
        }
        else
        {
            PID_Reset(&Chassis_Config.yaw_omega_pid);
        }
    }

    //跟随模式关闭相位前馈补偿
    const Struct_Spin_Top_Config follow_config =
    {
        .spin_omega = chassis_omega_cmd,
        .feedforward_k = 0.0f
    };

    //将云台坐标系下的目标速度转换至底盘坐标系
    Calculate_Spin_Top_Target_Velocity(&follow_config, &Chassis_Config.gimbal_target_velocity,
                                       yaw_relative, 0.0f,
                                       &Chassis_Config.chassis_target_velocity);
}

/**
 * @brief 生成小陀螺模式的平移和自转目标
 *
 * 相对偏航角无效时锁定底盘。若底盘 Z 轴角速度不可用，前馈补偿按零角速度计算
 */
void App_Chassis_Spin(void)
{
    //切入小陀螺时复位跟随外环和角速度内环，防止切回跟随时残留旧积分
    PID_Reset(&Chassis_Config.follow.PID);
    PID_Reset(&Chassis_Config.yaw_omega_pid);
    Chassis_Config.follow.Out = 0.0f;
    Chassis_Config.follow.Normalized_Angle = 0.0f;

    //获取云台相对底盘的Yaw机械角，单位rad
    const float yaw_relative = Chassis_Config.gimbal_encoder.Yaw;

    //底盘实际自转角速度，单位rad/s
    float chassis_omega = 0.0f;

    //Yaw数据异常时锁死底盘
    if (!Chassis_Config.yaw_valid || !isfinite(yaw_relative))
    {
        App_Chassis_Lock();
        return;
    }

    //获取底盘实际自转角速度
    if (Chassis_Config.gyro_valid && Chassis_Config.chassis_imu != NULL)
    {
        const float gyro_z = Chassis_Config.chassis_imu->Gyro_Z;

        if (isfinite(gyro_z))
        {
            chassis_omega = gyro_z;
        }
    }

    //小陀螺目标速度解算
    Calculate_Spin_Top_Target_Velocity(&Chassis_Config.spin, &Chassis_Config.gimbal_target_velocity,
                                       yaw_relative, chassis_omega,
                                       &Chassis_Config.chassis_target_velocity);
}

/**
 * @brief 更新单个车轮的速度目标；当目标为零且车轮已静止时切为零转矩并复位速度环积分
 */
static void Chassis_Set_Wheel_Target(Struct_RM_Motor_M3508 *motor, float target_omega)
{
    DJI_M3508_Set_Target_Omega(motor, target_omega);
    if (fabsf(target_omega) <= 1e-4f && fabsf(DJI_M3508_Get_Now_Omega(motor)) < 0.05f)
    {
        DJI_M3508_Set_Target_Torque(motor, 0.0f);
        DJI_M3508_Set_Control_Method(motor, Control_Method_TORQUE);
        PID_Reset(&motor->PID_Omega);
    }
    else
    {
        DJI_M3508_Set_Control_Method(motor, Control_Method_OMEGA);
    }
}

/**
 * @brief 解算四轮目标角速度并写入各轮 M3508 对象
 *
 * 以当前底盘速度为输入，按左前、左后、右后、右前的轮位更新速度目标，单位为 rad/s。电机控制和报文发送另行执行
 */
void App_Chassis_Velocity_Resolution(void)
{
    //四轮全向底盘逆运动学解算
    Omni_Wheel_Inverse_Kinematics(&Chassis_Config.physical_config,
                                  &Chassis_Config.chassis_target_velocity,
                                  &Chassis_Config.wheel_velocity);

    //临界区内更新四轮控制模式与目标，避免与 1 kHz 速度环中断竞争 PID_Reset
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    Chassis_Set_Wheel_Target(&LF_M3508, Chassis_Config.wheel_velocity.LF);
    Chassis_Set_Wheel_Target(&LB_M3508, Chassis_Config.wheel_velocity.LB);
    Chassis_Set_Wheel_Target(&RB_M3508, Chassis_Config.wheel_velocity.RB);
    Chassis_Set_Wheel_Target(&RF_M3508, Chassis_Config.wheel_velocity.RF);

    __set_PRIMASK(primask);
}
