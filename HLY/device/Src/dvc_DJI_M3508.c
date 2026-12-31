/**
 * @file dvc_DJI_M3508.c
 * @brief DJI M3508 电机反馈解析与 C620 电调控制实现
 * @author YLING
 * @date 2026/12/20
 *
 * 解析反馈并累计编码器圈数，按配置的减速比换算角度与角速度
 * 执行所选控制模式、检测在线状态，并将输出写入 CAN 发送缓冲区
 */

#include "dvc_DJI_M3508.h"

/**
 * @brief 初始化 M3508 电机对象并分配 CAN 发送槽
 *
 * 按总线和电机 ID 绑定发送缓冲区，保存减速比与扭矩量程，清零反馈和目标值
 *
 * @param hfdcan 电机所在总线的 FDCAN 句柄
 * @param motor M3508 电机对象
 * @param motor_id 电机ID
 * @param control_method 控制方式
 * @param gearbox_rate 减速箱减速比, 默认为原装减速箱3591/187, 如拆去减速箱则该值设为1
 * @param torque_max 扭矩模式的满量程参考值，须与目标值使用相同单位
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
 * @brief 将 M3508 的控制输出写入 CAN 发送缓冲区
 *
 * 将 Out 转为有符号 16 位数并按高字节在前的顺序写入，分组报文由 CAN 驱动发送
 *
 * @param motor M3508 电机对象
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
 * @brief 读取 M3508 的输出量程
 *
 * 初始化时设为 16384，供扭矩指令换算为电调控制量
 *
 * @param motor M3508 电机对象
 * @return 最大输出值
 */
uint16_t DJI_M3508_Get_Output_Max(Struct_RM_Motor_M3508 *motor)
{
    return motor->Output_Max;
}

/**
 * @brief 查询 M3508 的在线状态
 *
 * 返回周期检测保存的状态，初始化后需等待反馈计数更新并执行在线检测
 *
 * @param motor M3508 电机对象
 * @return 电机状态
 */
Enum_Motor_Status DJI_M3508_Get_CAN_Motor_Status(Struct_RM_Motor_M3508 *motor)
{
    return motor->RM_Motor_Status;
}

/**
 * @brief 读取 M3508 的累计角度
 *
 * 根据编码器累计圈数与当前读数换算，返回已除以减速比的输出轴角度（rad）
 *
 * @param motor M3508 电机对象
 * @return 当前角度, rad
 */
float DJI_M3508_Get_Now_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Angle;
}

/**
 * @brief 读取 M3508 的角速度反馈
 *
 * 将反馈转速由 r/min 换算为 rad/s，并按减速比折算到输出轴
 *
 * @param motor M3508 电机对象
 * @return 当前角速度, rad/s
 */
float DJI_M3508_Get_Now_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Omega;
}

/**
 * @brief 读取 M3508 的原始电流反馈
 *
 * Now_Torque 直接保存反馈帧第 4、5 字节组成的有符号数，尚未换算为 N·m
 *
 * @param motor M3508 电机对象
 * @return 电调反馈的原始电流值
 */
float DJI_M3508_Get_Now_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Torque;
}

/**
 * @brief 读取 M3508 的温度字段
 *
 * 返回最近一次接收的反馈帧中下标为 6 的字节，含义取决于电调协议
 *
 * @param motor M3508 电机对象
 * @return 当前温度, ℃
 */
uint8_t DJI_M3508_Get_Now_Temperature(Struct_RM_Motor_M3508 *motor)
{
    return motor->Now_Temperature;
}

/**
 * @brief 查询 M3508 的控制方式
 *
 * 返回本地保存的控制模式，周期计算据此选择开环或相应的闭环控制分支
 *
 * @param motor M3508 电机对象
 * @return 电机控制方式
 */
Enum_Control_Method DJI_M3508_Get_Control_Method(Struct_RM_Motor_M3508 *motor)
{
    return motor->Control_Method;
}

/**
 * @brief 读取 M3508 的目标角度
 *
 * 返回角度环使用的参考值（rad），与累计角度反馈采用相同的坐标基准
 *
 * @param motor M3508 电机对象
 * @return 目标角度, rad
 */
float DJI_M3508_Get_Target_Angle(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Angle;
}

/**
 * @brief 读取 M3508 的目标角速度
 *
 * 单位为 rad/s。角度模式下该值由角度环在周期计算时更新
 *
 * @param motor M3508 电机对象
 * @return 目标角速度, rad/s
 */
float DJI_M3508_Get_Target_Omega(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Omega;
}

/**
 * @brief 读取 M3508 的扭矩目标
 *
 * 扭矩模式将此值与 Torque_Max 的比值用于计算电调指令
 *
 * @param motor M3508 电机对象
 * @return 目标扭矩, N·m
 */
float DJI_M3508_Get_Target_Torque(Struct_RM_Motor_M3508 *motor)
{
    return motor->Target_Torque;
}

/**
 * @brief 读取 M3508 的控制输出
 *
 * 返回对象中的 Out，写入 CAN 缓冲区时才会转换为 16 位整数
 *
 * @param motor M3508 电机对象
 * @return 输出值
 */
float DJI_M3508_Get_Out(Struct_RM_Motor_M3508 *motor)
{
    return motor->Out;
}

/**
 * @brief 设置 M3508 的控制方式
 *
 * 更新本地模式字段，切换时保留已有的控制目标和 PID 状态
 *
 * @param motor M3508 电机对象
 * @param control_method 控制方式
 */
void DJI_M3508_Set_Control_Method(Struct_RM_Motor_M3508 *motor, Enum_Control_Method control_method)
{
    motor->Control_Method = control_method;
}

/**
 * @brief 设置 M3508 的目标角度
 *
 * 角度模式下使用该参考值（rad），其零点应与输出轴累计角度一致
 *
 * @param motor M3508 电机对象
 * @param target_angle 目标角度, rad
 */
void DJI_M3508_Set_Target_Angle(Struct_RM_Motor_M3508 *motor, float target_angle)
{
    motor->Target_Angle = target_angle;
}

/**
 * @brief 设置 M3508 的目标角速度
 *
 * 单位为 rad/s。角度模式下，下一次周期计算将用角度环输出覆盖该值
 *
 * @param motor M3508 电机对象
 * @param target_omega 目标角速度, rad/s
 */
void DJI_M3508_Set_Target_Omega(Struct_RM_Motor_M3508 *motor, float target_omega)
{
    motor->Target_Omega = target_omega;
}

/**
 * @brief 设置 M3508 的扭矩目标
 *
 * 扭矩模式下按 Torque_Max 换算输出，目标与量程应使用相同单位且量程须非零
 *
 * @param motor M3508 电机对象
 * @param target_torque 目标扭矩, N·m
 */
void DJI_M3508_Set_Target_Torque(Struct_RM_Motor_M3508 *motor, float target_torque)
{
    motor->Target_Torque = target_torque;
}

/**
 * @brief 写入 M3508 的控制输出
 *
 * 只更新 Out，直接输出时还需调用 DJI_M3508_Output 将其写入发送槽
 *
 * @param motor M3508 电机对象
 * @param out 输出值
 */
void DJI_M3508_Set_Out(Struct_RM_Motor_M3508 *motor, float out)
{
    motor->Out = out;
}

/**
 * @brief 解析 M3508 的 CAN 反馈帧
 *
 * 按相邻编码器读数的差值判断跨圈，更新累计角度、角速度、电流、温度与接收计数
 *
 * @param motor M3508 电机对象
 * @param Rx_Data 接收到的CAN数据帧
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
 * @brief 按反馈计数检查 M3508 是否在线
 *
 * 连续两次检查的接收计数相同时标记离线，并清零角度环和速度环的积分误差
 *
 * @param motor M3508 电机对象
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
 * @brief 按控制方式更新 M3508 的电调指令
 *
 * 扭矩模式按量程换算输出，速度模式使用速度环，角度模式串联角度环和速度环
 * 离线时将零输出写入发送槽并返回
 *
 * @param motor M3508 电机对象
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