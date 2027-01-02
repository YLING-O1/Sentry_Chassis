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

#include "drv_math.h"
#include "stm32g4xx_hal.h"

#define RPM_TO_RADPS (2.0f * PI / 60.0f)

/**
 * @brief 以浮点数、无符号整数或字节数组访问同一块存储
 *
 * 三个成员共享内存，写入任一成员都会改变其余视图所见的位模式。字节顺序取决于处理器的原生字节序
 */
typedef union
{
    float f;      /**< 单精度浮点视图，便于访问同一组字节所表示的 float 值 */
    uint32_t u;   /**< 32 位无符号整数视图，用于读取或设置浮点数的原始位模式 */
    uint8_t b[4]; /**< 按内存地址从低到高排列的四个字节，b[0] 对应最低地址 */
} Float_Uint_TypeDef;

/**
 * @brief 电机反馈的在线检测结果
 *
 * M3508 驱动比较本次与上次检测的收帧计数，再由周期控制回调决定是否允许输出
 */
typedef enum
{
    Motor_Status_Disable = 0, /**< 初始化后或检测期间无新反馈时的离线状态，M3508 控制回调输出零指令 */
    Motor_Status_Enable       /**< 检测期间收到新反馈，允许按当前控制方式计算电机输出 */
} Enum_Motor_Status;

/**
 * @brief RM 电机反馈标识符与分组控制指令位置的对应关系
 *
 * 枚举值从 0 开始顺序编号，名称中的十六进制数才是反馈帧 ID。Allocate_Tx_Data 按枚举项查找发送位置
 * 原分配约定为 M3508 使用 0x201 至 0x206，M2006 使用 0x207 至 0x208，GM6020 使用 0x209 至 0x20B
 */
typedef enum
{
    RM_Motor_ID_UNDEFINED = 0, /**< 未指定电机，查找发送位置时返回 NULL */
    RM_Motor_ID_0x201,         /**< 反馈 ID 为 0x201，使用 0x200 帧的字节 0、1，底盘对应左前轮 */
    RM_Motor_ID_0x202,         /**< 反馈 ID 为 0x202，使用 0x200 帧的字节 2、3，底盘对应左后轮 */
    RM_Motor_ID_0x203,         /**< 反馈 ID 为 0x203，使用 0x200 帧的字节 4、5，底盘对应右后轮 */
    RM_Motor_ID_0x204,         /**< 反馈 ID 为 0x204，使用 0x200 帧的字节 6、7，底盘对应右前轮 */
    RM_Motor_ID_0x205,         /**< 反馈 ID 为 0x205，使用 0x1FF 帧的字节 0、1 */
    RM_Motor_ID_0x206,         /**< 反馈 ID 为 0x206，使用 0x1FF 帧的字节 2、3 */
    RM_Motor_ID_0x207,         /**< 反馈 ID 为 0x207，使用 0x1FF 帧的字节 4、5 */
    RM_Motor_ID_0x208,         /**< 反馈 ID 为 0x208，使用 0x1FF 帧的字节 6、7 */
    RM_Motor_ID_0x209,         /**< 反馈 ID 为 0x209，使用 0x1FE 帧的字节 0、1 */
    RM_Motor_ID_0x20A,         /**< 反馈 ID 为 0x20A，使用 0x1FE 帧的字节 2、3 */
    RM_Motor_ID_0x20B          /**< 反馈 ID 为 0x20B，使用 0x1FE 帧的字节 4、5 */
} Enum_RM_Motor_ID;

/**
 * @brief 预留给 RS05 云台电机的逻辑编号
 *
 * 按原工程约定区分偏航轴与俯仰轴。枚举底层值按声明顺序递增，组帧时需映射到实际设备 ID
 */
typedef enum
{
    RS05_Motor_ID_UNDEFINED = 0, /**< 尚未指定 RS05 电机或所属关节 */
    RS05_Motor_ID_0x11,          /**< 偏航轴电机的逻辑编号，约定设备 ID 为 0x11 */
    RS05_Motor_ID_0x12           /**< 俯仰轴电机的逻辑编号，约定设备 ID 为 0x12 */
} Enum_RS05_Motor_ID;

/**
 * @brief 区分 RS05 电机可选的通信协议
 *
 * 本枚举只描述协议选项。具体的标识符编码和数据格式应由对应设备驱动处理
 */
typedef enum
{
    RS05_PROTOCOL_PRIVATE, /**< 私有协议选项，约定使用 29 位扩展帧标识符 */
    RS05_PROTOCOL_CANOPEN, /**< CANopen 协议选项，供上层区分相应的报文格式 */
    RS05_PROTOCOL_MIT      /**< MIT 协议选项，约定使用 11 位标准帧标识符 */
} Motor_Protocol;

/**
 * @brief 描述 RM 电机分组报文中指令位置的占用状态
 *
 * 一个八字节分组帧最多容纳四个两字节指令。当前查找接口按电机编号直接返回地址，未自动维护此状态
 */
typedef enum
{
    RM_Motor_ID_Status_FREE = 0, /**< 该指令位置尚未分配给电机，可供后续绑定 */
    RM_Motor_ID_Status_ALLOCATED /**< 该指令位置已分配，应避免其他电机写入同一对字节 */
} Enum_RM_Motor_ID_Allocated_Status;

/**
 * @brief 电机周期控制回调使用的控制模式
 *
 * M3508 驱动实现开环、转矩、速度和角度模式。未单独处理的模式进入默认分支并清零输出
 */
typedef enum
{
    Control_Method_OPENLOOP = 0, /**< 开环模式，电机在线时保留已写入的 Out 指令 */
    Control_Method_VOLTAGE,      /**< 电压控制选项，当前 M3508 回调未实现此模式，输出为零 */
    Control_Method_CURRENT,      /**< 电流控制选项，当前 M3508 回调未实现此模式，输出为零 */
    Control_Method_TORQUE,       /**< 转矩模式，将目标转矩与最大转矩的比值换算为电调指令 */
    Control_Method_OMEGA,        /**< 速度闭环，以目标角速度和当前角速度计算速度环输出 */
    Control_Method_ANGLE         /**< 角度串级闭环，角度环先生成速度目标，速度环再计算电调指令 */
} Enum_Control_Method;

/**
 * @brief 保存一帧经典 CAN 报文的接收头和数据区
 *
 * 接收中断将帧头与负载写入同一总线的缓冲区，随后调用上层回调。延后处理时需在下一帧到来前复制数据
 */
typedef struct
{
    FDCAN_RxHeaderTypeDef Header; /**< HAL 接收帧头，包含标识符、帧类型和数据长度，解析负载前应核对这些字段 */
    uint8_t Rx_Data[8];           /**< 最多容纳 8 字节的经典 CAN 负载，有效字节数由 Header 中的数据长度决定 */
} Struct_FDCAN_Rx_Buffer;

/**
 * @brief 定义 FDCAN 接收回调的函数指针类型
 *
 * 回调在接收中断中获得当前帧缓冲区。若需延后处理，应在缓冲区复用前复制数据
 */
typedef void (*FDCAN_Call_Back)(Struct_FDCAN_Rx_Buffer *);

/**
 * @brief 单路 FDCAN 外设的句柄、接收缓冲区及回调入口
 *
 * 同一实例的 FIFO0 和 FIFO1 共用接收缓冲区。成功读出一帧后，驱动将缓冲区地址传给已注册的回调
 */
typedef struct
{
    FDCAN_HandleTypeDef *FDCAN_Handler; /**< 指向该总线的 HAL 外设句柄，注册时与实际使用的 FDCAN 实例绑定 */
    Struct_FDCAN_Rx_Buffer Rx_Buffer;   /**< 该总线最近读出的帧头和数据，下一次接收成功时会被覆盖 */
    FDCAN_Call_Back Callback_Function;  /**< 帧接收成功后在中断中调用的处理函数，未注册时为 NULL，驱动跳过分发 */
} Struct_FDCAN_Manage_Object;

//extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

extern Struct_FDCAN_Manage_Object FDCAN1_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN2_Manage_Object;
extern Struct_FDCAN_Manage_Object FDCAN3_Manage_Object;

/**
 * @brief 查找指定电机在分组发送缓冲区中的指令位置
 *
 * 根据 FDCAN 实例和电机 ID 返回对应两字节区域的首地址，无匹配项时返回 NULL。缓冲区由驱动持有
 */
uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hcan, Enum_RM_Motor_ID Motor_ID);

/**
 * @brief 启动 FDCAN 并开启两个接收 FIFO 的新消息通知
 *
 * 对 FDCAN2 和 FDCAN3，启动前注册接收回调，配置标准帧掩码过滤器和全局过滤规则
 */
void CAN_Init(FDCAN_HandleTypeDef *hcan, FDCAN_Call_Back Callback_Function);

/**
 * @brief 配置一条标准 CAN 标识符掩码过滤规则
 *
 * 使用 Filter_ID 和 Mask_ID 匹配标准帧，filter_index 指定过滤器编号，filter_config 指定匹配后的处理方式
 */
void FDCAN_Filter_Mask_Config(FDCAN_HandleTypeDef *hfdcan, uint32_t filter_index, uint32_t filter_config,
                              uint32_t Filter_ID, uint32_t Mask_ID);

/**
 * @brief 提交一帧 8 字节的经典 CAN 数据
 *
 * 按标准帧或扩展帧类型校验标识符。HAL_OK 表示报文已加入硬件发送队列，实际发送由外设完成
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
 * @brief 检测并启动 FDCAN Bus-Off 硬件自动恢复
 *
 * 当总线进入 Bus-Off（PSR.BO 置位、CCCR.INIT 自动置 1）时，取消积压发送请求并清除 INIT 位
 */
void FDCAN_Recover_BusOff(FDCAN_HandleTypeDef *hfdcan);

/**
 * @brief 周期提交底盘四轮电机的分组控制报文
 *
 * 通过 FDCAN2 发送标识符为 0x200 的标准帧。调用前应将本周期四个电机的指令写入对应位置
 */
void FDCAN_TIM_PeriodElapsedCallback(void);

#endif