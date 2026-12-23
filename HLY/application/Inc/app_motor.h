/**
 * @file app_motor.h
 * @brief 底盘四个 M3508 电机的对象、反馈变量和应用接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 按左前、左后、右后、右前四个轮位声明电机对象及角速度和转矩反馈变量。
 * 应用层通过初始化接口配置速度环，通过接收回调更新对应轮位的反馈。
 */

#ifndef GIMBAL_G4_APP_MOTOR_H
#define GIMBAL_G4_APP_MOTOR_H

#include "drv_can.h"
#include "dvc_DJI_M3508.h"
#include "alg_PID.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS05_HOST_CAN_ID  0xFD

/**
 * @brief 为 RS05 云台电机预留的控制器、反馈和在线状态。
 *
 * 本类型将角度环、速度环和电机反馈集中保存。当前底盘四轮使用独立的 Struct_RM_Motor_M3508 类型。
 * 本模块未实现该类型的反馈解码，物理量单位和比例由接入的云台驱动约定。
 */
typedef struct
{
    Struct_PID PID_Angle;               /**< 角度环参数及历史状态，串级控制时用于由角度偏差生成速度目标。 */
    Struct_PID PID_Omega;               /**< 速度环参数及历史状态，使用角速度反馈计算控制量。 */
    Enum_Control_Method Control_Method; /**< 当前选用的电机控制方式，供控制逻辑选择相应的调节环路。 */
    Enum_Motor_Status RS05_Status;      /**< 保存 RS05 电机的在线标志，供上层判断能否使用当前反馈。 */

    float Now_Torque;                   /**< 最近一次解码得到的转矩反馈，数值尺度由电机协议约定。 */
    float Now_Omega;                    /**< 角速度反馈，接入速度环时应与速度目标使用相同的单位和方向。 */
    float Now_Angle;                    /**< 机械角度反馈，接入角度环时应与目标角采用相同的零点和方向。 */

    uint32_t Flag;                      /**< 当前反馈更新标记，供在线检测时判断是否有新数据。 */
    uint32_t Pre_Flag;                  /**< 上次检测保存的反馈标记，可与 Flag 比较判断反馈是否更新。 */
} Struct_Gimbal_Motor;

extern Struct_RM_Motor_M3508 LF_M3508;
extern Struct_RM_Motor_M3508 LB_M3508;
extern Struct_RM_Motor_M3508 RB_M3508;
extern Struct_RM_Motor_M3508 RF_M3508;

extern float LF_M3508_Torque;
extern float LB_M3508_Torque;
extern float RB_M3508_Torque;
extern float RF_M3508_Torque;

extern float LF_M3508_Omega;
extern float LB_M3508_Omega;
extern float RB_M3508_Omega;
extern float RF_M3508_Omega;

/**
 * @brief 在 FDCAN2 上初始化四个 M3508 轮电机。
 *
 * 按左前、左后、右后、右前的顺序绑定 0x201 至 0x204，分别配置速度环增益，PID 周期设为 1 ms。
 */
void App_Chassis_Motor_Init(void);
/**
 * @brief 按接收帧标识符更新对应轮电机的反馈。
 *
 * 将数据交给 M3508 驱动解析，再同步该轮的角速度和原始转矩反馈。忽略 0x201 至 0x204 以外的标识符。
 */
void App_Chassis_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer);

#ifdef __cplusplus
}
#endif
#endif /* GIMBAL_G4_APP_MOTOR_H */
