/**
 * @file app_remote_control.h
 * @brief 底盘遥控开关状态、失联查询和运动模式处理接口
 * @author YLING
 * @date 2026/12/20
 *
 * 遥控数据由两组报文组成，只有两组数据均有效且未超时才会解析开关
 * 前台周期调用 App_Remote_Control，根据使能开关和模式开关更新底盘控制目标
 */

#ifndef APP_REMOTE_CONTROL_H
#define APP_REMOTE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define RC_CH_MID_US              1500U      /* 摇杆中位脉宽（µs） */
#define RC_CH_HALF_RANGE_US       500U       /* 单边满行程（2000 - 1500 µs） */
#define RC_CH_DEADBAND_US         20U        /* 摇杆中位死区（µs） */

#define CHASSIS_RC_MAX_SPEED_MPS      1.5f       /* 小陀螺等模式下右摇杆满打的最大平移速度（m/s） */
#define CHASSIS_FOLLOW_MAX_SPEED_MPS  3.0f       /* 底盘跟随模式下右摇杆满打的最大平移速度（m/s） */
#define CHASSIS_RC_VX_DIR         ( 1.0f)    /* CH1 左右方向反了就改 -1.0f */
#define CHASSIS_RC_VY_DIR         ( 1.0f)    /* CH2 前后方向反了就改 -1.0f */
#define CHASSIS_FOLLOW_FF_KX      (-0.006f)  /* 跟随模式左摇杆 CH4 角速度前馈系数（与云台 kx1 一致，反了改正号） */

/**
 * @brief 遥控器 SA、SB、SC、SD 四个开关共用的状态值
 *
 * 四个开关依次取自第 5 至第 8 通道的脉宽，各自只使用对应的一组枚举值
 * 遥控数据无效时，开关状态恢复为整机禁用、底盘锁定、停止发射和云台手动
 */
typedef enum
{
    Robot_Enable = 0,     /**< SA 使能，第 5 通道小于 1250 µs 时允许执行底盘模式控制 */
    Robot_Disable,        /**< SA 禁用，第 5 通道不小于 1250 µs 时清零底盘目标并返回 */

    CHASSIS_LOCK,         /**< SB 锁定，第 6 通道小于 1250 µs 时选择零速目标 */
    CHASSIS_FOLLOW,       /**< SB 跟随，第 6 通道在 1250 至 1750 µs 之间时选择跟随云台，含两端 */
    CHASSIS_SPIN,         /**< SB 自转，第 6 通道大于 1750 µs 时选择小陀螺模式 */

    SHOOT_STOP,           /**< SC 停止，第 7 通道小于 1250 µs 时记录停止发射状态 */
    SHOOT_READY,          /**< SC 准备，第 7 通道在 1250 至 1750 µs 之间时记录准备状态，含两端 */
    SHOOT_FIRE,           /**< SC 发射，第 7 通道大于 1750 µs 时记录发射请求 */

    GIMBAL_STABILIZATION, /**< SD 自稳，第 8 通道小于 1250 µs 时选择云台自稳 */
    GIMBAL_MANUAL         /**< SD 手动，第 8 通道大于 1750 µs 时选择手动，中间区间沿用上次 SD 状态 */
} Enum_Remote_Control_State;

extern Enum_Remote_Control_State SA_State;
extern Enum_Remote_Control_State SB_State;
extern Enum_Remote_Control_State SC_State;
extern Enum_Remote_Control_State SD_State;

/**
 * @brief 查询遥控数据是否已失效
 *
 * 任一组尚未收到、脉宽越界或达到超时阈值时返回 true。检查过程中会更新超时组的有效标志
 */
bool App_Data_Exchange_IsFailsafe(void);

/**
 * @brief 从第 5 至第 8 通道解析开关并执行底盘模式控制
 *
 * 遥控数据无效时恢复四个开关初值并返回。未使能时清零底盘目标，使能后按 SB 档位选择模式并解算轮速
 */
void App_Remote_Control(void);

#endif
