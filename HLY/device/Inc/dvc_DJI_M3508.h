/**
 * @file dvc_DJI_M3508.h
 * @brief DJI M3508 电机与 C620 电调的数据及控制接口
 * @author YLING
 * @date 2026/12/20
 *
 * 定义反馈、减速比、控制目标和 PID 状态，供摩擦轮等上层机构绑定使用
 * 提供初始化、参数读写、CAN 反馈解析、在线检测及周期控制接口
 */

#ifndef DVC_DJI_M3508_H
#define DVC_DJI_M3508_H

#include "alg_PID.h"
#include "drv_can.h"

/**
 * @brief M3508 电机与 C620 电调的控制参数与反馈状态
 *
 * 按减速比将累计角度和转速折算到输出轴。电流反馈保留电调原始数值，控制输出写入分组发送缓冲区
 */
typedef struct
{
    Struct_PID PID_Angle;                           /**< 角度环 PID，输出目标角速度 */
    Struct_PID PID_Omega;                           /**< 速度环 PID，输出电调控制量 */

    Struct_FDCAN_Manage_Object *CAN_Manage_Object;  /**< 电机所在 FDCAN 总线的管理对象 */
    Enum_RM_Motor_ID RM_Motor_ID;                   /**< 电机反馈 ID 对应的枚举项，用于分配发送槽 */
    uint8_t *CAN_Tx_Data;                           /**< 分组发送缓冲区中本电机占用的两个字节，高字节在前 */
    float Gearbox_Rate;                             /**< 电机轴转角与输出轴转角的比值，无减速机构时取 1 */
    float Torque_Max;                               /**< 扭矩模式的满量程参考值，应与目标扭矩同单位且非零 */

    uint16_t Encoder_Num_Per_Round;                 /**< 电机轴每转一圈对应的编码器刻度数，初始化为 8192 */
    uint16_t Output_Max;                            /**< 电调控制指令的满量程数值，初始化为 16384 */

    uint32_t Flag;                                  /**< 收到的电机反馈帧累计计数 */
    uint32_t Pre_Flag;                              /**< 上次在线检测时保存的接收计数 */
    uint16_t Rx_Encoder;                            /**< 反馈帧中的单圈编码器原始刻度 */
    int16_t Rx_Omega;                               /**< 电调反馈的电机轴转速（r/min） */
    int16_t Rx_Torque;                              /**< 电调反馈的有符号原始转矩电流值 */
    uint16_t Rx_Temperature;                        /**< 反馈帧中下标为 6 的原始字节 */
    uint16_t Pre_Encoder;                           /**< 上一次反馈的编码器刻度，用于判断是否跨圈 */
    uint8_t Encoder_Initialized;                    /**< 非零表示已收到首帧并建立编码器初值 */
    int64_t Total_Encoder;                          /**< 结合跨圈计数得到的累计编码器刻度 */
    int64_t Total_Round;                            /**< 根据相邻读数跨越编码器零点的方向累计的整圈数 */

    Enum_Motor_Status RM_Motor_Status;              /**< 根据相邻两次检测的反馈计数判断的在线状态 */
    float Now_Angle;                                /**< 经减速比换算的输出轴累计角度（rad） */
    float Now_Omega;                                /**< 经减速比换算的输出轴角速度（rad/s） */
    float Now_Torque;                               /**< 浮点形式的原始电流反馈，尚未换算为物理扭矩 */
    uint8_t Now_Temperature;                        /**< 电调反馈的电机温度（℃） */

    Enum_Control_Method Control_Method;             /**< 本次周期计算选用的电机控制方式 */
    float Target_Angle;                             /**< 输出轴目标角度（rad），与当前累计角度使用相同基准 */
    float Target_Omega;                             /**< 目标角速度（rad/s），角度模式下由角度环更新 */
    float Target_Torque;                            /**< 扭矩模式目标值，按 Torque_Max 换算为电调指令 */
    float Out;                                      /**< 写入 CAN 发送槽前的浮点控制量 */
} Struct_RM_Motor_M3508;

/**
 * @brief 初始化 M3508 电机对象并分配 CAN 发送槽
 *
 * 按总线和电机 ID 绑定发送缓冲区，保存减速比与扭矩量程，清零反馈和目标值
 */
void DJI_M3508_Init(FDCAN_HandleTypeDef *hcan, Struct_RM_Motor_M3508 *motor, Enum_RM_Motor_ID motor_id,
                    Enum_Control_Method control_method, float gearbox_rate, float torque_max);

/**
 * @brief 将 M3508 的控制输出写入 CAN 发送缓冲
 *
 * 将 Out 转为有符号 16 位数并按高字节在前的顺序写入，分组报文由 CAN 驱动发送
 */
void DJI_M3508_Output(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的输出量程
 *
 * 初始化时设为 16384，供扭矩指令换算为电调控制量
 */
uint16_t DJI_M3508_Get_Output_Max(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 查询 M3508 的在线状态
 *
 * 返回周期检测保存的状态，初始化后需等待反馈计数更新并执行在线检测
 */
Enum_Motor_Status DJI_M3508_Get_CAN_Motor_Status(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的累计角度
 *
 * 根据编码器累计圈数与当前读数换算，返回已除以减速比的输出轴角度（rad）
 */
float DJI_M3508_Get_Now_Angle(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的角速度反馈
 *
 * 将反馈转速由 r/min 换算为 rad/s，并按减速比折算到输出轴
 */
float DJI_M3508_Get_Now_Omega(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的原始电流反馈
 *
 * Now_Torque 直接保存反馈帧第 4、5 字节组成的有符号数，尚未换算为 N·m
 */
float DJI_M3508_Get_Now_Torque(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的温度字段
 *
 * 返回最近一次接收的反馈帧中下标为 6 的字节，含义取决于电调协议
 */
uint8_t DJI_M3508_Get_Now_Temperature(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 查询 M3508 的控制方式
 *
 * 返回本地保存的控制模式，周期计算据此选择开环或相应的闭环控制分支
 */
Enum_Control_Method DJI_M3508_Get_Control_Method(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的目标角度
 *
 * 返回角度环使用的参考值（rad），与累计角度反馈采用相同的坐标基准
 */
float DJI_M3508_Get_Target_Angle(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的目标角速度
 *
 * 单位为 rad/s。角度模式下该值由角度环在周期计算时更新
 */
float DJI_M3508_Get_Target_Omega(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的扭矩目标
 *
 * 扭矩模式将此值与 Torque_Max 的比值用于计算电调指令
 */
float DJI_M3508_Get_Target_Torque(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 读取 M3508 的控制输出
 *
 * 返回对象中的 Out，写入 CAN 缓冲区时才会转换为 16 位整数
 */
float DJI_M3508_Get_Out(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 设置 M3508 的控制方式
 *
 * 更新本地模式字段，切换时保留已有的控制目标和 PID 状态
 */
void DJI_M3508_Set_Control_Method(Struct_RM_Motor_M3508 *motor, Enum_Control_Method control_method);

/**
 * @brief 设置 M3508 的目标角度
 *
 * 角度模式下使用该参考值（rad），其零点应与输出轴累计角度一致
 */
void DJI_M3508_Set_Target_Angle(Struct_RM_Motor_M3508 *motor, float target_angle);

/**
 * @brief 设置 M3508 的目标角速度
 *
 * 单位为 rad/s。角度模式下，下一次周期计算将用角度环输出覆盖该值
 */
void DJI_M3508_Set_Target_Omega(Struct_RM_Motor_M3508 *motor, float target_omega);

/**
 * @brief 设置 M3508 的扭矩目标
 *
 * 扭矩模式下按 Torque_Max 换算输出，目标与量程应使用相同单位且量程须非零
 */
void DJI_M3508_Set_Target_Torque(Struct_RM_Motor_M3508 *motor, float target_torque);

/**
 * @brief 写入 M3508 的控制输出
 *
 * 只更新 Out，直接输出时还需调用 DJI_M3508_Output 将其写入发送槽
 */
void DJI_M3508_Set_Out(Struct_RM_Motor_M3508 *motor, float out);

/**
 * @brief 解析 M3508 的 CAN 反馈帧
 *
 * 按相邻编码器读数的差值判断跨圈，更新累计角度、角速度、电流、温度与接收计数
 */
void DJI_M3508_CAN_RxCpltCallback(Struct_RM_Motor_M3508 *motor, uint8_t *Rx_Data);

/**
 * @brief 按反馈计数检查 M3508 是否在线
 *
 * 连续两次检查的接收计数相同时标记离线，并清零角度环和速度环的积分误差
 */
void DJI_M3508_TIM_Alive_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor);

/**
 * @brief 按控制方式更新 M3508 的电调指令
 *
 * 扭矩模式按量程换算输出，速度模式使用速度环，角度模式串联角度环和速度环
 * 离线时将零输出写入发送槽并返回
 */
void DJI_M3508_TIM_PID_PeriodElapsedCallback(Struct_RM_Motor_M3508 *motor);

#endif
