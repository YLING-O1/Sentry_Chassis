/**
 * @file drv_can.h
 * @brief STM32G4 标准帧、扩展帧及电机分组收发接口
 * @author YLING
 * @date 2026/12/20
 *
 * 定义总线管理对象、接收回调、电机标识和控制方式
 * 提供通信初始化、数据发送、电机发送槽分配及周期发送接口
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

#include "stm32g4xx_hal.h"
#include "drv_math.h"

#define RPM_TO_RADPS (2.0f * PI / 60.0f)

//浮点数与无符号整数转换联合体
typedef union
{
    float f;
    uint32_t u;
    uint8_t b[4];
} Float_Uint_TypeDef;

/**
 * @brief 电机通信在线状态
 *
 * 根据反馈帧接收情况判断，电机是否已使能运行还需查看对应协议的运行状态
 */
typedef enum
{
    Motor_Status_Disable = 0,  /**< 未收到有效反馈或检测周期内没有新反馈 */
    Motor_Status_Enable        /**< 已收到电机反馈，通信在线 */
} Enum_Motor_Status;

/**
 * @brief RM 电机反馈标识符对应的发送槽索引
 *
 * 枚举值从零顺序编号，名称中的十六进制数表示反馈帧 ID。Allocate_Tx_Data 按总线和枚举项选择控制帧中的两个字节
 * 当前工程使用 0x205、0x206 对应两侧摩擦轮，0x207 对应拨弹盘
 */
typedef enum
{
    RM_Motor_ID_UNDEFINED = 0,  /**< 尚未指定电机，不分配发送槽 */
    RM_Motor_ID_0x201,          /**< 对应 0x200 控制帧的字节 0 和 1 */
    RM_Motor_ID_0x202,          /**< 对应 0x200 控制帧的字节 2 和 3 */
    RM_Motor_ID_0x203,          /**< 对应 0x200 控制帧的字节 4 和 5 */
    RM_Motor_ID_0x204,          /**< 对应 0x200 控制帧的字节 6 和 7 */
    RM_Motor_ID_0x205,          /**< 对应 0x1FF 控制帧的字节 0 和 1 */
    RM_Motor_ID_0x206,          /**< 对应 0x1FF 控制帧的字节 2 和 3 */
    RM_Motor_ID_0x207,          /**< 对应 0x1FF 控制帧的字节 4 和 5 */
    RM_Motor_ID_0x208,          /**< 对应 0x1FF 控制帧的字节 6 和 7 */
    RM_Motor_ID_0x209,          /**< 对应 0x1FE 控制帧的字节 0 和 1 */
    RM_Motor_ID_0x20A,          /**< 对应 0x1FE 控制帧的字节 2 和 3 */
    RM_Motor_ID_0x20B           /**< 对应 0x1FE 控制帧的字节 4 和 5 */
} Enum_RM_Motor_ID;

/**
 * @brief CAN 层的 RS05 协议类型标识
 *
 * 用于区分通信协议，实际帧格式由相应电机驱动决定
 */
typedef enum
{
    RS05_PROTOCOL_PRIVATE,  /**< 私有协议，使用 29 位扩展帧 */
    RS05_PROTOCOL_CANOPEN,  /**< CANOPEN 通信协议 */
    RS05_PROTOCOL_MIT       /**< MIT 控制协议，标识 11 位标准帧方式 */
} Motor_Protocol;

/**
 * @brief RM 电机控制帧发送槽的分配状态
 *
 * 每个电机占用分组报文中的两个字节，一帧最多容纳四个电机的指令
 */
typedef enum
{
    RM_Motor_ID_Status_FREE = 0,  /**< 该电机 ID 对应的发送槽空闲 */
    RM_Motor_ID_Status_ALLOCATED  /**< 该电机 ID 对应的发送槽已分配 */
} Enum_RM_Motor_ID_Allocated_Status;

/**
 * @brief 电机驱动共用的控制方式(PID的工作由主控完成，而不是电机内环)
 *
 * 周期控制回调按此值选择计算分支，各电机支持的模式以对应驱动实现为准
 */
typedef enum
{
    Control_Method_OPENLOOP = 0,  /**< 开环控制，具体输出方式由电机驱动决定 */
    Control_Method_VOLTAGE,       /**< 电压控制模式标识 */
    Control_Method_CURRENT,       /**< 电流控制模式标识 */
    Control_Method_TORQUE,        /**< 扭矩控制模式标识，目标值的使用方式由电机驱动决定 */
    Control_Method_OMEGA,         /**< 角速度控制，以目标角速度作为速度环输入 */
    Control_Method_ANGLE          /**< 角度控制，由角度环输出生成速度环目标 */
} Enum_Control_Method;

/**
 * @brief 一帧经典 CAN 接收数据
 *
 * 接收回调根据帧头识别帧类型、标识符和有效数据长度，再读取对应的数据字节
 */
typedef struct
{
    FDCAN_RxHeaderTypeDef Header;  /**< HAL 填写的接收帧头，包含标识符、帧类型和长度等信息 */
    uint8_t Rx_Data[8];            /**< 经典 CAN 帧的接收数据区，最多 8 字节 */
} Struct_FDCAN_Rx_Buffer;

/**
 * @brief FDCAN 接收回调函数类型
 *
 * 驱动在接收中断中传入该总线的帧头和数据缓冲区，需长期保留的内容应在回调返回前复制
 */
typedef void (*FDCAN_Call_Back)(Struct_FDCAN_Rx_Buffer *);

/**
 * @brief 单条 FDCAN 总线的接收管理对象
 *
 * 接收中断按外设实例选择对象，读取帧头和数据后调用该总线注册的回调
 */
typedef struct
{
    FDCAN_HandleTypeDef *FDCAN_Handler;  /**< 已绑定的 FDCAN 外设句柄 */
    Struct_FDCAN_Rx_Buffer Rx_Buffer;    /**< 供接收中断和回调共用的单帧缓冲区 */
    FDCAN_Call_Back Callback_Function;   /**< 收帧成功后调用的上层处理函数，空指针表示未注册 */
} Struct_FDCAN_Manage_Object;

//extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

extern Struct_FDCAN_Manage_Object FDCAN1_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN2_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN3_Manage_Object;

/**
 * @brief 定位RM电机在分组 CAN 报文中的发送槽
 *
 * 按总线和电机 ID 返回静态缓冲区中对应的两个字节，未匹配时返回空指针
 */
uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hfdcan, Enum_RM_Motor_ID Motor_ID);

/**
 * @brief 启动 FDCAN 并启用接收通知
 *
 * 为 FDCAN2 或 FDCAN3 保存接收回调、设置过滤规则，并开启 FIFO0 和 FIFO1 新消息中断
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, FDCAN_Call_Back Callback_Function);

/**
 * @brief 配置 FDCAN 标准帧掩码过滤器
 *
 * 按指定索引写入匹配 ID 和掩码，接收去向由 filter_config 选择
 */
void FDCAN_Filter_Mask_Config(FDCAN_HandleTypeDef *hfdcan,
                              uint32_t filter_index,
                              uint32_t filter_config,
                              uint32_t Filter_ID,
                              uint32_t Mask_ID);

/**
 * @brief 发送 8 字节经典 CAN 标准帧或扩展帧
 *
 * 校验标识符类型和取值范围后将数据加入发送队列，调用方须提供至少 8 字节的有效数据
 *
 * @param hfdcan 已初始化并启动的 FDCAN 句柄
 * @param ID 标准帧范围 0~0x7FF，扩展帧范围 0~0x1FFFFFFF
 * @param IdType FDCAN_STANDARD_ID 或 FDCAN_EXTENDED_ID
 * @param Data 指向至少 8 字节数据的缓冲区
 * @return HAL_OK 表示成功加入发送队列，其他值表示失败
 */
HAL_StatusTypeDef FDCAN_Send_Data(FDCAN_HandleTypeDef *hfdcan,
                                  uint32_t ID,
                                  uint32_t IdType,
                                  const uint8_t *Data);

/**
 * @brief 周期发送 FDCAN2 的 0x1FF 电机控制帧
 *
 * 将 CAN2_0x1FF_Tx_Data 中的 8 字节作为标准帧提交，调用前应先更新对应电机的发送槽
 */
void FDCAN_TIM_PeriodElapsedCallback(void);

#endif
