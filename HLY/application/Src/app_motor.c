/**
 * @file app_motor.c
 * @brief 底盘四轮 M3508 电机初始化和 FDCAN2 反馈分发。
 * @author YLING
 * @date 2026/12/20
 *
 * 为各轮配置减速比和速度环 PID，按 0x201 至 0x204 将反馈帧分发给对应的电机对象。
 * 角速度单位为 rad/s，转矩反馈保留电调的原始数值。
 */

#include "stm32g4xx_hal.h"
#include "app_motor.h"
#include "dvc_power_meter.h"
#include "drv_can.h"

Struct_RM_Motor_M3508 LF_M3508;
Struct_RM_Motor_M3508 LB_M3508;
Struct_RM_Motor_M3508 RB_M3508;
Struct_RM_Motor_M3508 RF_M3508;

//以下定义的参数用于调电机PID
float LF_M3508_Torque = 0.0f;
float LB_M3508_Torque = 0.0f;
float RB_M3508_Torque = 0.0f;
float RF_M3508_Torque = 0.0f;

float LF_M3508_Omega = 0.0f;
float LB_M3508_Omega = 0.0f;
float RB_M3508_Omega = 0.0f;
float RF_M3508_Omega = 0.0f;

/**
 * @brief 在 FDCAN2 上初始化四个 M3508 轮电机。
 *
 * 按左前、左后、右后、右前的顺序绑定 0x201 至 0x204，分别配置速度环增益，PID 周期设为 1 ms。
 */
void App_Chassis_Motor_Init(void)
{
    DVC_Power_Meter_Init(&chassis_power_meter, &hfdcan2); 
    CAN_Init(&hfdcan2, App_Chassis_Motor_Callback);

    DJI_M3508_Init(&hfdcan2, &LF_M3508, RM_Motor_ID_0x201, Control_Method_OMEGA,
        3591.0f/187.0f, 2.5f);
    DJI_M3508_Init(&hfdcan2, &LB_M3508, RM_Motor_ID_0x202, Control_Method_OMEGA,
        3591.0f/187.0f, 2.5f);
    DJI_M3508_Init(&hfdcan2, &RB_M3508, RM_Motor_ID_0x203, Control_Method_OMEGA,
        3591.0f/187.0f, 2.5f);
    DJI_M3508_Init(&hfdcan2, &RF_M3508, RM_Motor_ID_0x204, Control_Method_OMEGA,
        3591.0f/187.0f, 2.5f);

    PID_Init(&LF_M3508.PID_Omega, 1500.0f, 13000.0f, 0.0f, 0.0f, 5000.0f, 10000.0f,
             0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             1.0f, 3.0f, 0.0f, 1);
    PID_Init(&LB_M3508.PID_Omega, 1650.0f, 15000.0f, 0.0f, 0.0f, 5000.0f, 10000.0f,
             0.001f, 0.0f,  PID_Dead_Zone_Continuous_Disable,
             1.0f, 3.0f, 0.0f, 1);
    PID_Init(&RB_M3508.PID_Omega, 1800.0f, 15000.0f, 0.0f, 0.0f, 5000.0f, 10000.0f,
             0.001f, 0.0f,  PID_Dead_Zone_Continuous_Disable,
             1.0f, 3.0f, 0.0f, 1);
    PID_Init(&RF_M3508.PID_Omega, 2000.0f, 16000.0f, 0.0f, 0.0f, 5000.0f, 10000.0f,
             0.001f, 0.0f, PID_Dead_Zone_Continuous_Disable,
             1.0f, 3.0f, 0.0f, 1);
}

/**
 * @brief 按接收帧标识符更新对应轮电机的反馈。
 *
 * 将数据交给 M3508 驱动解析，再同步该轮的角速度和原始转矩反馈。忽略 0x201 至 0x204 以外的标识符。
 */
void App_Chassis_Motor_Callback(Struct_FDCAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.Identifier)
    {
        case 0x201:
            {
                DJI_M3508_CAN_RxCpltCallback(&LF_M3508, Rx_Buffer->Rx_Data);
                LF_M3508_Omega = DJI_M3508_Get_Now_Omega(&LF_M3508);
                LF_M3508_Torque = DJI_M3508_Get_Now_Torque(&LF_M3508);
            }
            break;
        case 0x202:
            {
                DJI_M3508_CAN_RxCpltCallback(&LB_M3508, Rx_Buffer->Rx_Data);
                LB_M3508_Omega = DJI_M3508_Get_Now_Omega(&LB_M3508);
                LB_M3508_Torque = DJI_M3508_Get_Now_Torque(&LB_M3508);
            }
            break;
        case 0x203:
            {
                DJI_M3508_CAN_RxCpltCallback(&RB_M3508, Rx_Buffer->Rx_Data);
                RB_M3508_Omega = DJI_M3508_Get_Now_Omega(&RB_M3508);
                RB_M3508_Torque = DJI_M3508_Get_Now_Torque(&RB_M3508);
            }
            break;
        case 0x204:
            {
                DJI_M3508_CAN_RxCpltCallback(&RF_M3508, Rx_Buffer->Rx_Data);
                RF_M3508_Omega = DJI_M3508_Get_Now_Omega(&RF_M3508);
                RF_M3508_Torque = DJI_M3508_Get_Now_Torque(&RF_M3508);
            }
            break;
    default:
        DVC_Power_Meter_CAN_RxCallback(&chassis_power_meter, Rx_Buffer);
            break;
    }
}
