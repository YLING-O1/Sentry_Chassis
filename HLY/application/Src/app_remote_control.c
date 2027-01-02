/**
 * @file app_remote_control.c
 * @brief 检查遥控数据时效，解析四个开关并选择底盘运动模式
 * @author YLING
 * @date 2026/12/20
 *
 * 在同一临界区检查两组时间戳并复制八路脉宽，恢复中断后解析第 5 至第 8 通道
 * 任一组无效时恢复开关初值并返回，机器人使能时按所选模式解算四轮目标
 */

#include "app_remote_control.h"
#include "app_chassis.h"
#include "app_data_exchange.h"
#include "stm32g4xx_hal.h"
#include <stddef.h>
#include <math.h>

/* 安全默认初值：千万别让 SA_State 默认为 0（Robot_Enable），否则上电未连遥控就会使能！ */
Enum_Remote_Control_State SA_State = Robot_Disable;
Enum_Remote_Control_State SB_State = CHASSIS_LOCK;
Enum_Remote_Control_State SC_State = SHOOT_STOP;
Enum_Remote_Control_State SD_State = GIMBAL_MANUAL;

/**
 * @brief 在同一临界区检查两组遥控数据并按需复制八路脉宽
 *
 * 任一组超时即清除该组有效标志。us 为空时仅检查状态，只有两组均有效时才返回 true
 */
static bool Remote_Read_Snapshot(uint16_t us[8])
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now = HAL_GetTick();

    if (now - last_ch1_4_ms >= REMOTE_TIMEOUT_MS)
    {
        received_ch1_4 = false;
    }

    if (now - last_ch5_8_ms >= REMOTE_TIMEOUT_MS)
    {
        received_ch5_8 = false;
    }

    const bool valid = received_ch1_4 && received_ch5_8;
    if (valid && us != NULL)
    {
        us[0] = ch1;
        us[1] = ch2;
        us[2] = ch3;
        us[3] = ch4;
        us[4] = ch5;
        us[5] = ch6;
        us[6] = ch7;
        us[7] = ch8;
    }

    __set_PRIMASK(primask);
    return valid;
}

/** @brief 将 1000~2000 µs 摇杆脉宽去死区并归一化到 [-1.0, 1.0] */
static float Remote_Stick_To_Norm(uint16_t us)
{
    const int32_t offset   = (int32_t)us - (int32_t)RC_CH_MID_US;
    const int32_t deadband = (int32_t)RC_CH_DEADBAND_US;
    const float   span     = (float)((int32_t)RC_CH_HALF_RANGE_US - deadband);

    if (offset > -deadband && offset < deadband)
    {
        return 0.0f;
    }

    float norm = (offset > 0)
               ? ((float)(offset - deadband) / span)
               : ((float)(offset + deadband) / span);

    if (norm >  1.0f) norm =  1.0f;
    if (norm < -1.0f) norm = -1.0f;
    return norm;
}

/** @brief 按与云台完全一致的死区与增益，由 CH4 计算底盘跟随速度前馈（rad/s） */
static float Remote_Follow_FF_Omega(uint16_t ch4_us)
{
    int32_t offset = (int32_t)ch4_us - (int32_t)RC_CH_MID_US;
    if (offset > (int32_t)RC_CH_HALF_RANGE_US)
    {
        offset = (int32_t)RC_CH_HALF_RANGE_US;
    }
    else if (offset < -(int32_t)RC_CH_HALF_RANGE_US)
    {
        offset = -(int32_t)RC_CH_HALF_RANGE_US;
    }

    if ((offset >= -(int32_t)RC_CH_DEADBAND_US) && (offset <= (int32_t)RC_CH_DEADBAND_US))
    {
        return 0.0f;
    }

    return (float)offset * CHASSIS_FOLLOW_FF_KX;
}

/** @brief 用右摇杆 CH1/CH2 更新云台坐标系下的平移速度，并在跟随模式下由左摇杆 CH4 生成自转前馈 */
static void Remote_Update_Chassis_Velocity(uint16_t ch1_us, uint16_t ch2_us, uint16_t ch4_us)
{
    const float max_speed_mps = (SB_State == CHASSIS_FOLLOW)
                              ? CHASSIS_FOLLOW_MAX_SPEED_MPS
                              : CHASSIS_RC_MAX_SPEED_MPS;
    float vx = CHASSIS_RC_VX_DIR * Remote_Stick_To_Norm(ch1_us) * max_speed_mps;
    float vy = CHASSIS_RC_VY_DIR * Remote_Stick_To_Norm(ch2_us) * max_speed_mps;
    float omega_ff = (SB_State == CHASSIS_FOLLOW) ? Remote_Follow_FF_Omega(ch4_us) : 0.0f;

    /* 圆形合速度限幅，避免斜向打满时速度变成 √2 倍 */
    float v_vec = sqrtf(vx * vx + vy * vy);
    if (v_vec > max_speed_mps)
    {
        const float scale = max_speed_mps / v_vec;
        vx   *= scale;
        vy   *= scale;
        v_vec = max_speed_mps;
    }

    Chassis_Config.gimbal_target_velocity.vx       = vx;
    Chassis_Config.gimbal_target_velocity.vy       = vy;
    Chassis_Config.gimbal_target_velocity.v_vector = v_vec;
    Chassis_Config.gimbal_target_velocity.omega    = omega_ff;
}

/**
 * @brief 查询遥控数据是否已失效
 *
 * 任一组尚未收到、脉宽越界或达到超时阈值时返回 true。检查过程中会更新超时组的有效标志
 */
bool App_Data_Exchange_IsFailsafe(void)
{
    return !Remote_Read_Snapshot(NULL);
}

/**
 * @brief 从第 5 至第 8 通道解析开关并执行底盘模式控制
 *
 * 遥控数据无效时恢复四个开关初值并返回。未使能时清零底盘目标，使能后按 SB 档位选择模式并解算轮速
 */
void App_Remote_Control(void)
{
    Struct_Gimbal_Yaw_Motor_Data yaw_snap = {0};
    Struct_Gimbal_To_Chassis_Status gimbal_st = {0};
    const bool gimbal_ok = App_Data_Exchange_Get_Gimbal_Snapshot(&yaw_snap, NULL, &gimbal_st);
    Chassis_Config.gimbal_encoder.Yaw = yaw_snap.yaw_angle;
    Chassis_Config.yaw_valid = gimbal_ok && gimbal_st.yaw_motor_valid;

    /* 1. 遥控失联保护 */
    uint16_t us[8];
    if (!Remote_Read_Snapshot(us))
    {
        SA_State = Robot_Disable;
        SB_State = CHASSIS_LOCK;
        SC_State = SHOOT_STOP;
        SD_State = GIMBAL_MANUAL;

        App_Chassis_Disable();
        return;
    }

    /* 2. 只使用本次复制的通道值，解析期间不再读取中断共享变量 */
    const uint16_t sa_us = us[4];
    const uint16_t sb_us = us[5];
    const uint16_t sc_us = us[6];
    const uint16_t sd_us = us[7];

    /* SA（两段，ch5）：只有明确拨到上档才使能，其余一律失能更安全 */
    if (sa_us < 1250U)
    {
        SA_State = Robot_Enable;
    }
    else
    {
        SA_State = Robot_Disable;
    }

    /* SB（三段，ch6）：上锁死 / 中跟随 / 下小陀螺 */
    if (sb_us < 1250U)
    {
        SB_State = CHASSIS_LOCK;
    }
    else if (sb_us <= 1750U)
    {
        SB_State = CHASSIS_FOLLOW;
    }
    else
    {
        SB_State = CHASSIS_SPIN;
    }

    /* SC（三段，ch7）：上关闭 / 中预热 / 下开火 */
    if (sc_us < 1250U)
    {
        SC_State = SHOOT_STOP;
    }
    else if (sc_us <= 1750U)
    {
        SC_State = SHOOT_READY;
    }
    else
    {
        SC_State = SHOOT_FIRE;
    }

    /* SD（两段，ch8）：上自稳 / 下手动 */
    if (sd_us < 1250U)
    {
        SD_State = GIMBAL_STABILIZATION;
    }
    else if (sd_us > 1750U)
    {
        SD_State = GIMBAL_MANUAL;
    }

    /* 总使能开关为关：统一安全卸力停机 */
    if (SA_State != Robot_Enable)
    {
        App_Chassis_Disable();
        return;
    }

    Remote_Update_Chassis_Velocity(us[0], us[1], us[3]);

    switch (SB_State)
    {
    case CHASSIS_LOCK:
        Chassis_Config.gimbal_target_velocity = (Struct_Target_Velocity){0};
        App_Chassis_Lock();
        break;
    case CHASSIS_FOLLOW:
        App_Chassis_Follow();
        break;
    case CHASSIS_SPIN:
        App_Chassis_Spin();
        break;
    default:
        Chassis_Config.gimbal_target_velocity = (Struct_Target_Velocity){0};
        App_Chassis_Lock();
        break;
    }

    //统一进行四轮逆运动学解算
    App_Chassis_Velocity_Resolution();
}
