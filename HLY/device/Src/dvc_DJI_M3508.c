/**
 * @file dvc_DJI_M3508.c
 * @brief 解析 M3508 电机反馈并生成 C620 电调控制指令。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过编码器跨圈计数计算输出轴角度，比较接收计数判断电机是否在线。
 * 控制回调按所选模式计算输出并写入分组缓冲区，帧发送由 FDCAN 驱动负责。
 */

#include "dvc_DJI_M3508.h"

/**
 * @brief 绑定 M3508 电机的总线、报文标识符和控制参数。
 *
 * 取得对应的两字节发送位置，初始化编码器状态、反馈和控制目标。闭环控制所需的 PID 参数由上层单独配置。
 *
 * @param hfdcan CAN 句柄
 * @param motor M3508 电机对象指针
 * @param motor_id 电机ID
 * @param control_method 控制方式
 * @param gearbox_rate 减速比，原装减速箱为 3591/187，直连时取 1。
 * @param torque_max 转矩模式下满量程指令对应的转矩，须与目标转矩使用同一单位。
 */
void DJI_M3508_Init(FDCAN_HandleTypeDef *hfdcan, Struct_RM_Motor_M3508 *motor, Enum_RM_Motor_ID motor_id,
                    Enum_Control_Method control_method, float gearbox_rate, float torque_max)
{
    if (hfdcan->Instance==FDCAN1)
    {
        motor->CAN_Manage_Object = &FDCAN1_Manage_Object;
    }
    else if (hfdcan->Instance==FDCAN2)
    {
        motor->CAN_Manage_Object = &FDCAN2_Manage_Object;
    }
    else if (hfdcan->Instance==FDCAN3)
    {
        motor->CAN_Manage_Object = &FDCAN3_Manage_Object;
    }

    motor->RM_Motor_ID = motor_id;
    motor->Control_Method = control_method;
    motor->Gearbox_Rate = gearbox_rate;
    motor->Torque_Max = torque_max;
    motor->CAN_Tx_Data = Allocate_Tx_Data(hfdcan, motor_id);

    motor->Encoder_Num_Per_Round = 8192;
    motor->Output_Max = 16384;

    motor->Flag = 0;
    motor->Pre_Flag = 0;
    motor->Rx_Encoder = 0;
    motor->Rx_Omega = 0;
    motor->Rx_Torque = 0;
    motor->Rx_Temperature = 0;
    motor->Pre_Encoder = 0;
    motor->Encoder_Initialized = 0U;
    motor->Total_Encoder = 0;
    motor->Total_Round = 0;
    motor->RM_Motor_Status = Motor_Status_Disable;
    motor->Now_Angle = 0.0f;
    motor->Now_Omega = 0.0f;
    motor->Now_Torque = 0.0f;
    motor->Now_Temperature = 0;
    motor->Target_Angle = 0.0f;
    motor->Target_Omega = 0.0f;
    motor->Target_Torque = 0.0f;
    motor->Out = 0.0f;
}

/**
 * @brief 将 M3508 输出指令写入分组发送缓冲区。
 *
 * 将 Out 转为 16 位有符号数，高字节在前。调用前应确保输出在有效范围内，报文由总线驱动另行发送。
 *
 * @param motor M3508 电机对象指针
 */
void DJI_M3508_Output(Struct_RM_Motor_M3508 *motor)
{
    if (motor->CAN_Tx_Data)
    {
        motor->CAN_Tx_Data[0] = (int16_t)motor->Out >> 8;
        motor->CAN_Tx_Data[1] = (int16_t)motor->Out;
    }
}

/**
 * @brief 读取电调指令的满量程数值。
 *
 * 初始化时设为 16384，转矩模式使用该值将目标转矩比例换算为电调指令。
 *
 * @param motor M3508 电机对象指针
 * @return 最大输出值
 */
uint16_t DJI_M3508_Get_Output_Max(Struct_RM_Motor_M3508 *motor)
{
    return motor->Output_Max;
}

/**
 * @brief 读取最近一次在线检测得到的电机状态。
 *
 * 状态由周期检测回调根据接收计数更新，初始化时为 Motor_Status_Disable。
 *
 * @param motor M3508 电机对象指针
 * @return 电机状态
 */
Enum_Motor_Status DJI_M3508_Get_CAN_Motor_Status(Struct_RM_Motor_M3508 *motor)
{
    return motor->RM_Motor_Status;
}

/**
 * @brief 读取输出轴累计转角。
 *
 * 返回由跨圈编码器计数和减速比换算的角度，单位为 rad。首帧的单圈位置计入累计角度。
 *
 * @param motor M3508 电机对象指针
 * @return 当前角度, rad
 */
float DJI_M3508_Get_Now_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Angle;
}

/**
 * @brief 读取输出轴当前角速度。
 *
 * 反馈转速由 r/min 换算为 rad/s 后再除以减速比，保留转动方向。
 *
 * @param motor M3508 电机对象指针
 * @return 当前角速度, rad/s
 */
float DJI_M3508_Get_Now_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Omega;
}

/**
 * @brief 读取电调反馈的原始转矩字段。
 *
 * Now_Torque 直接取自接收帧的有符号 16 位数值，驱动未将其换算为 N·m。
 *
 * @param motor M3508 电机对象指针
 * @return 未经物理量换算的原始转矩反馈值。
 */
float DJI_M3508_Get_Now_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Torque;
}

/**
 * @brief 读取 M3508 最近一次反馈的温度。
 *
 * 温度取自接收数据的第 7 个字节，单位为 ℃。读取时应结合在线状态判断数据是否有效。
 *
 * @param motor M3508 电机对象指针
 * @return 当前温度, ℃
 */
uint8_t DJI_M3508_Get_Now_Temperature(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Temperature;
}

/**
 * @brief 查询 M3508 当前选择的控制方式。
 *
 * 周期控制回调根据该设置选择开环、转矩、速度或角度控制分支。
 *
 * @param motor M3508 电机对象指针
 * @return 电机控制方式
 */
Enum_Control_Method DJI_M3508_Get_Control_Method(Struct_RM_Motor_M3508 *motor)
{
    return motor->Control_Method;
}

/**
 * @brief 读取输出轴目标角度。
 *
 * 返回角度环使用的目标值，单位为 rad，与累计角度反馈使用相同的角度基准。
 *
 * @param motor M3508 电机对象指针
 * @return 目标角度, rad
 */
float DJI_M3508_Get_Target_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Angle;
}

/**
 * @brief 读取输出轴目标角速度。
 *
 * 结果单位为 rad/s。角度控制模式下，该目标会由角度环输出更新。
 *
 * @param motor M3508 电机对象指针
 * @return 目标角速度, rad/s
 */
float DJI_M3508_Get_Target_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Omega;
}

/**
 * @brief 读取 M3508 的目标转矩。
 *
 * 转矩模式以该值与 Torque_Max 的比值计算电调指令，两者应使用相同单位。
 *
 * @param motor M3508 电机对象指针
 * @return 目标转矩，单位与 Torque_Max 一致。
 */
float DJI_M3508_Get_Target_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Torque;
}

/**
 * @brief 读取当前保存的电调控制指令。
 *
 * 返回写入发送缓冲区前的浮点值，实际写入时会转换为有符号 16 位整数。
 *
 * @param motor M3508 电机对象指针
 * @return 输出值
 */
float DJI_M3508_Get_Out(Struct_RM_Motor_M3508 *motor)
{
    return motor->Out;
}

/**
 * @brief 选择 M3508 下一控制周期的工作模式。
 *
 * 此接口只更新模式字段。切换前应准备相应的目标值和 PID 状态。
 *
 * @param motor M3508 电机对象指针
 * @param control_method 控制方式
 */
void DJI_M3508_Set_Control_Method(Struct_RM_Motor_M3508 *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

/**
 * @brief 设置角度环的输出轴目标角度。
 *
 * 目标值用 rad 表示。角度模式下，外环根据该目标与累计角度的偏差生成速度目标。
 *
 * @param motor M3508 电机对象指针
 * @param target_angle 目标角度, rad
 */
void DJI_M3508_Set_Target_Angle(Struct_RM_Motor_M3508 *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

/**
 * @brief 设置速度环的输出轴目标角速度。
 *
 * 目标单位为 rad/s。速度模式直接使用此值，角度模式会在周期计算中用外环输出覆盖它。
 *
 * @param motor M3508 电机对象指针
 * @param target_omega 目标角速度, rad/s
 */
void DJI_M3508_Set_Target_Omega(Struct_RM_Motor_M3508 *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

/**
 * @brief 设置转矩模式下的目标转矩。
 *
 * 目标与 Torque_Max 应使用相同单位。调用方应保证 Torque_Max 非零并约束目标幅值。
 *
 * @param motor M3508 电机对象指针
 * @param target_torque 目标转矩，单位与 Torque_Max 一致。
 */
void DJI_M3508_Set_Target_Torque(Struct_RM_Motor_M3508 *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

/**
 * @brief 直接设置电调控制指令。
 *
 * 仅更新 Out 字段。开环模式保留该值，其他控制模式可在下一次周期计算时覆盖它。
 *
 * @param motor M3508 电机对象指针
 * @param out 输出值
 */
void DJI_M3508_Set_Out(Struct_RM_Motor_M3508 *motor, float out)
{
    motor->Out = out;
}

/**
 * @brief 解析一帧 M3508 反馈并累计编码器圈数。
 *
 * 首帧建立编码器基准。后续相邻读数相差超过半圈时修正圈数，并更新角度、角速度、原始转矩和温度。
 *
 * @param motor M3508 电机对象指针
 * @param Rx_Data 接收到的CAN 数据帧
 */
void DJI_M3508_CAN_RxCpltCallback(Struct_RM_Motor_M3508 *motor, uint8_t *Rx_Data)
{
    int16_t delta_encoder;

    motor->Flag++;
    motor->Pre_Encoder = motor->Rx_Encoder;

    motor->Rx_Encoder = (Rx_Data[0] << 8) | Rx_Data[1];
    motor->Rx_Omega = (Rx_Data[2] << 8) | Rx_Data[3];
    motor->Rx_Torque = (Rx_Data[4] << 8) | Rx_Data[5];
    motor->Rx_Temperature = Rx_Data[6];

    if (motor->Encoder_Initialized == 0U)
    {
        motor->Pre_Encoder = motor->Rx_Encoder;
        motor->Encoder_Initialized = 1U;
    }

    delta_encoder = motor->Rx_Encoder - motor->Pre_Encoder;
    if (delta_encoder < -4096)
    {
        //正方向转过了一圈
        motor->Total_Round++;
    }
    else if (delta_encoder > 4096)
    {
        //反方向转过了一圈
        motor->Total_Round--;
    }

    motor->Total_Encoder = motor->Total_Round * motor->Encoder_Num_Per_Round + motor->Rx_Encoder;

    motor->Now_Angle = (float)motor->Total_Encoder / (float)motor->Encoder_Num_Per_Round * 2.0f * 3.1415926535f /
                        motor->Gearbox_Rate;
    motor->Now_Omega = (float)motor->Rx_Omega * RPM_TO_RADPS / motor->Gearbox_Rate;
    motor->Now_Torque = motor->Rx_Torque;
    motor->Now_Temperature = motor->Rx_Temperature;
}

/**
 * @brief 根据相邻检测周期的收帧计数判断电机是否在线。
 *
 * 计数未变化时将电机标为离线并清零角度环和速度环的积分误差，有新帧时标为在线。
 *
 * @param motor M3508 电机对象指针
 */
void DJI_M3508_TIM_Alive_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor)
{
    //判断该时间段内是否接收过电机数据
    if (motor->Flag == motor->Pre_Flag)
    {
        //电机断开连接
        motor->RM_Motor_Status = Motor_Status_Disable;
        PID_Set_I_Error(&motor->PID_Angle, 0.0f);
        PID_Set_I_Error(&motor->PID_Omega, 0.0f);
    }
    else
    {
        //电机保持连接
        motor->RM_Motor_Status = Motor_Status_Enable;
    }
    motor->Pre_Flag = motor->Flag;
}

/**
 * @brief 按电机在线状态和控制模式更新电调指令。
 *
 * 离线时向缓冲区写零。在线时按模式保留开环指令、换算转矩或执行速度环及角度串级控制。
 *
 * @param motor M3508 电机对象指针
 */
void DJI_M3508_TIM_PID_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor)
{
    if (motor->RM_Motor_Status != Motor_Status_Enable)
    {
        DJI_M3508_Set_Out(motor, 0.0f);
        DJI_M3508_Output(motor);
        return;
    }

    switch (motor->Control_Method)
    {
        case Control_Method_OPENLOOP:
            {

            }
            break;
        //默认闭环扭矩控制
        case Control_Method_TORQUE:
            {
                DJI_M3508_Set_Out(motor, motor->Target_Torque / motor->Torque_Max * motor->Output_Max);
            }
            break;
        case Control_Method_OMEGA:
            {
                PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
                PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
                DJI_M3508_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
            }
            break;
        case Control_Method_ANGLE:
            {
                PID_Set_Target(&motor->PID_Angle, motor->Target_Angle);
                PID_Set_Now(&motor->PID_Angle, motor->Now_Angle);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Angle);
                motor->Target_Omega = PID_Get_Out(&motor->PID_Angle);
                PID_Set_Target(&motor->PID_Omega, motor->Target_Omega);
                PID_Set_Now(&motor->PID_Omega, motor->Now_Omega);
                PID_TIM_Adjust_PeriodElapsedCallback(&motor->PID_Omega);
                DJI_M3508_Set_Out(motor, PID_Get_Out(&motor->PID_Omega));
            }
            break;
        default:
            {
                DJI_M3508_Set_Out(motor, 0.0f);
            }
            break;
    }
    DJI_M3508_Output(motor);
}