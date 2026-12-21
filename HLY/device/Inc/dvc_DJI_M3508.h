/**
 * @file dvc_DJI_M3508.h
 * @brief DJI M3508 电机与 C620 电调的反馈数据及控制接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义编码器累计值、减速比、控制目标和双环 PID 状态，提供反馈解析、在线检测和周期控制接口。
 * 角度与角速度按减速比换算为 rad 和 rad/s，转矩反馈沿用报文原始值。
 */

#ifndef MOTOR_DJI_M3508_H
#define MOTOR_DJI_M3508_H

#include "stm32g4xx_hal.h"
#include "drv_can.h"
#include "alg_PID.h"

/**
 * @brief 单个 M3508 电机及其 C620 电调的通信、反馈和控制状态。
 *
 * 接收回调维护编码器圈数和物理量，在线检测根据收帧计数更新状态，控制回调将指令写入分组发送缓冲区。
 * 角度和角速度按减速比折算到输出轴，转矩反馈保留报文原始值。
 */
typedef struct
{
    Struct_PID PID_Angle;                          /**< 角度模式的外环控制器，输入累计角度与目标角度，输出目标角速度。 */
    Struct_PID PID_Omega;                          /**< 速度环控制器，速度模式和角度串级模式都使用它计算电调指令。 */

    Struct_FDCAN_Manage_Object *CAN_Manage_Object; /**< 指向电机所接 FDCAN 总线的管理对象，初始化时按外设实例绑定。 */
    Enum_RM_Motor_ID RM_Motor_ID;                  /**< 电机反馈标识符对应的枚举值，用于选择分组发送缓冲区和字节位置。 */
    uint8_t *CAN_Tx_Data;                          /**< 指向本电机占用的两字节发送位置，高字节在前，未匹配到位置时为 NULL。 */
    float Gearbox_Rate;                            /**< 电机轴转速与输出轴转速之比，原装减速箱为 3591/187，直连时取 1。 */
    float Torque_Max;                              /**< 满量程指令对应的转矩，转矩模式下作为换算分母，须非零且与目标同单位。 */

    uint16_t Encoder_Num_Per_Round;                /**< 电机转子每转一圈对应的编码器计数，初始化为 8192。 */
    uint16_t Output_Max;                           /**< 电调指令的满量程幅值，初始化为 16384，供目标转矩按比例换算。 */

    uint32_t Flag;                                 /**< 累计收到的反馈帧数，每次执行本电机的接收回调时加 1。 */
    uint32_t Pre_Flag;                             /**< 上次在线检测保存的帧计数，与 Flag 相等表示本次检测间隔内没有新反馈。 */
    uint16_t Rx_Encoder;                           /**< 反馈帧第 0、1 字节组成的单圈编码器读数，正常范围为 0 至 8191。 */
    int16_t Rx_Omega;                              /**< 反馈帧第 2、3 字节组成的有符号电机轴转速，单位为 r/min。 */
    int16_t Rx_Torque;                             /**< 反馈帧第 4、5 字节组成的有符号原始转矩反馈，尚未换算为 N·m。 */
    uint16_t Rx_Temperature;                       /**< 反馈帧第 6 字节携带的电机温度，单位为 ℃。 */
    uint16_t Pre_Encoder;                          /**< 上一帧的单圈编码器读数，首帧时与当前读数同步，避免误判跨圈。 */
    uint8_t Encoder_Initialized;                   /**< 是否已建立编码器初值，接收到第一帧后置 1。 */
    int64_t Total_Encoder;                         /**< 累计编码器计数，等于跨圈数乘以每圈计数再加当前单圈读数。 */
    int64_t Total_Round;                           /**< 有符号跨圈计数，相邻编码器读数差小于 −4096 时加 1，大于 4096 时减 1。 */

    Enum_Motor_Status RM_Motor_Status;             /**< 周期检测得到的在线状态，离线时控制回调写入零指令。 */
    float Now_Angle;                               /**< 减速后输出轴的累计角度，单位为 rad，保留首帧的单圈位置。 */
    float Now_Omega;                               /**< 输出轴角速度，单位为 rad/s，由 Rx_Omega 换算单位后除以减速比。 */
    float Now_Torque;                              /**< 由 Rx_Torque 直接赋值的浮点反馈，仍沿用电调的原始数值尺度。 */
    uint8_t Now_Temperature;                       /**< 接收回调更新的电机温度，单位为 ℃，读取时需结合在线状态。 */

    Enum_Control_Method Control_Method;            /**< 决定周期回调采用开环、转矩、速度或角度串级控制。 */
    float Target_Angle;                            /**< 角度环的输出轴目标角度，单位为 rad，与 Now_Angle 共用角度基准。 */
    float Target_Omega;                            /**< 速度环目标角速度，单位为 rad/s，角度模式下由外环输出覆盖。 */
    float Target_Torque;                           /**< 转矩模式给定值，与 Torque_Max 的比值决定电调指令占满量程的比例。 */
    float Out;                                     /**< 待写入发送缓冲区的浮点指令，输出时转换为有符号 16 位整数。 */
}Struct_RM_Motor_M3508;

/**
 * @brief 绑定 M3508 电机的总线、报文标识符和控制参数。
 *
 * 取得对应的两字节发送位置，初始化编码器状态、反馈和控制目标。闭环控制所需的 PID 参数由上层单独配置。
 */
void DJI_M3508_Init(FDCAN_HandleTypeDef *hcan, Struct_RM_Motor_M3508 *motor, Enum_RM_Motor_ID motor_id,
                    Enum_Control_Method control_method, float gearbox_rate, float torque_max);
/**
 * @brief 将 M3508 输出指令写入分组发送缓冲区。
 *
 * 将 Out 转为 16 位有符号数，高字节在前。调用前应确保输出在有效范围内，报文由总线驱动另行发送。
 */
void DJI_M3508_Output(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取电调指令的满量程数值。
 *
 * 初始化时设为 16384，转矩模式使用该值将目标转矩比例换算为电调指令。
 */
uint16_t DJI_M3508_Get_Output_Max(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取最近一次在线检测得到的电机状态。
 *
 * 状态由周期检测回调根据接收计数更新，初始化时为 Motor_Status_Disable。
 */
Enum_Motor_Status DJI_M3508_Get_CAN_Motor_Status(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取输出轴累计转角。
 *
 * 返回由跨圈编码器计数和减速比换算的角度，单位为 rad。首帧的单圈位置计入累计角度。
 */
float DJI_M3508_Get_Now_Angle(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取输出轴当前角速度。
 *
 * 反馈转速由 r/min 换算为 rad/s 后再除以减速比，保留转动方向。
 */
float DJI_M3508_Get_Now_Omega(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取电调反馈的原始转矩字段。
 *
 * Now_Torque 直接取自接收帧的有符号 16 位数值，驱动未将其换算为 N·m。
 */
float DJI_M3508_Get_Now_Torque(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取 M3508 最近一次反馈的温度。
 *
 * 温度取自接收数据的第 7 个字节，单位为 ℃。读取时应结合在线状态判断数据是否有效。
 */
uint8_t DJI_M3508_Get_Now_Temperature(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 查询 M3508 当前选择的控制方式。
 *
 * 周期控制回调根据该设置选择开环、转矩、速度或角度控制分支。
 */
Enum_Control_Method DJI_M3508_Get_Control_Method(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取输出轴目标角度。
 *
 * 返回角度环使用的目标值，单位为 rad，与累计角度反馈使用相同的角度基准。
 */
float DJI_M3508_Get_Target_Angle(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取输出轴目标角速度。
 *
 * 结果单位为 rad/s。角度控制模式下，该目标会由角度环输出更新。
 */
float DJI_M3508_Get_Target_Omega(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取 M3508 的目标转矩。
 *
 * 转矩模式以该值与 Torque_Max 的比值计算电调指令，两者应使用相同单位。
 */
float DJI_M3508_Get_Target_Torque(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 读取当前保存的电调控制指令。
 *
 * 返回写入发送缓冲区前的浮点值，实际写入时会转换为有符号 16 位整数。
 */
float DJI_M3508_Get_Out(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 选择 M3508 下一控制周期的工作模式。
 *
 * 此接口只更新模式字段。切换前应准备相应的目标值和 PID 状态。
 */
void DJI_M3508_Set_Control_Method(Struct_RM_Motor_M3508 *motor, Enum_Control_Method control_method);
/**
 * @brief 设置角度环的输出轴目标角度。
 *
 * 目标值用 rad 表示。角度模式下，外环根据该目标与累计角度的偏差生成速度目标。
 */
void DJI_M3508_Set_Target_Angle(Struct_RM_Motor_M3508 *motor, float target_angle);
/**
 * @brief 设置速度环的输出轴目标角速度。
 *
 * 目标单位为 rad/s。速度模式直接使用此值，角度模式会在周期计算中用外环输出覆盖它。
 */
void DJI_M3508_Set_Target_Omega(Struct_RM_Motor_M3508 *motor, float target_omega);
/**
 * @brief 设置转矩模式下的目标转矩。
 *
 * 目标与 Torque_Max 应使用相同单位。调用方应保证 Torque_Max 非零并约束目标幅值。
 */
void DJI_M3508_Set_Target_Torque(Struct_RM_Motor_M3508 *motor, float target_torque);
/**
 * @brief 直接设置电调控制指令。
 *
 * 仅更新 Out 字段。开环模式保留该值，其他控制模式可在下一次周期计算时覆盖它。
 */
void DJI_M3508_Set_Out(Struct_RM_Motor_M3508 *motor, float out);

/**
 * @brief 解析一帧 M3508 反馈并累计编码器圈数。
 *
 * 首帧建立编码器基准。后续相邻读数相差超过半圈时修正圈数，并更新角度、角速度、原始转矩和温度。
 */
void DJI_M3508_CAN_RxCpltCallback(Struct_RM_Motor_M3508 *motor, uint8_t *Rx_Data);
/**
 * @brief 根据相邻检测周期的收帧计数判断电机是否在线。
 *
 * 计数未变化时将电机标为离线并清零角度环和速度环的积分误差，有新帧时标为在线。
 */
void DJI_M3508_TIM_Alive_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor);
/**
 * @brief 按电机在线状态和控制模式更新电调指令。
 *
 * 离线时向缓冲区写零。在线时按模式保留开环指令、换算转矩或执行速度环及角度串级控制。
 */
void DJI_M3508_TIM_PID_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor);

#endif //MOTOR_DJI_M3508_H
