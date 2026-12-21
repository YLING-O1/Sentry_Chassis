/**
 * @file drv_can.c
 * @brief STM32G4 FDCAN 经典帧收发与底盘电机指令管理。
 * @author YLING
 * @date 2026/12/20
 *
 * 按总线实例分发接收回调，按电机标识符定位分组发送缓冲区中的两字节指令。
 * 周期发送回调将 FDCAN2 的 0x200 标准帧提交到发送队列。
 */

#include "drv_can.h"
#include "app_motor.h"
#include <string.h>

Struct_FDCAN_Manage_Object FDCAN1_Manage_Object = {0};
Struct_FDCAN_Manage_Object FDCAN2_Manage_Object = {0};
Struct_FDCAN_Manage_Object FDCAN3_Manage_Object = {0};

//CAN通信发送缓冲区(RM电机)
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x1FF_Tx_Data[8];
uint8_t CAN1_0x2FF_Tx_Data[8];
uint8_t CAN1_0x1FE_Tx_Data[8];
uint8_t CAN1_0x2FE_Tx_Data[8];

uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x1FF_Tx_Data[8];
uint8_t CAN2_0x2FF_Tx_Data[8];
uint8_t CAN2_0x1FE_Tx_Data[8];
uint8_t CAN2_0x2FE_Tx_Data[8];

uint8_t CAN3_0x200_Tx_Data[8];
uint8_t CAN3_0x1FF_Tx_Data[8];
uint8_t CAN3_0x2FF_Tx_Data[8];
uint8_t CAN3_0x1FE_Tx_Data[8];
uint8_t CAN3_0x2FE_Tx_Data[8];

/**
 * @brief 查找指定电机在分组发送缓冲区中的指令位置。
 *
 * 根据 FDCAN 实例和电机 ID 返回对应两字节区域的首地址，无匹配项时返回 NULL。缓冲区由驱动持有。
 *
 * @param hfdcan FDCAN 外设句柄
 * @param Motor_ID CAN ID
 * @return 缓冲区指针
 */
uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hfdcan, Enum_RM_Motor_ID Motor_ID)
{
    uint8_t *tmp_tx_data_ptr = NULL;
    if (hfdcan->Instance == FDCAN1)
    {
        switch (Motor_ID)
        {
            case RM_Motor_ID_0x201:
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x202:
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x203:
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[4]);
                }
                break;
            case RM_Motor_ID_0x204:
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[6]);
                }
                break;
            case RM_Motor_ID_0x205:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x206:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x207:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[4]);
                }
                break;
            case RM_Motor_ID_0x208:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[6]);
                }
                break;
            case RM_Motor_ID_0x209:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x20A:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x20B:
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[4]);
                }
                break;
            default:
                break;
        }
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        switch (Motor_ID)
        {
            case RM_Motor_ID_0x201:
                {
                    tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x202:
                {
                    tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x203:
                {
                    tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[4]);
                }
                break;
            case RM_Motor_ID_0x204:
                {
                    tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[6]);
                }
                break;
            case RM_Motor_ID_0x205:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x206:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x207:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[4]);
                }
                break;
            case RM_Motor_ID_0x208:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[6]);
                }
                break;
            case RM_Motor_ID_0x209:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[0]);
                }
                break;
            case RM_Motor_ID_0x20A:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[2]);
                }
                break;
            case RM_Motor_ID_0x20B:
                {
                    tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[4]);
                }
                break;
            default:
                break;
        }
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        switch (Motor_ID)
        {
        case RM_Motor_ID_0x201:
            {
                tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[0]);
            }
            break;
        case RM_Motor_ID_0x202:
            {
                tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[2]);
            }
            break;
        case RM_Motor_ID_0x203:
            {
                tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[4]);
            }
            break;
        case RM_Motor_ID_0x204:
            {
                tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[6]);
            }
            break;
        case RM_Motor_ID_0x205:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[0]);
            }
            break;
        case RM_Motor_ID_0x206:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[2]);
            }
            break;
        case RM_Motor_ID_0x207:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[4]);
            }
            break;
        case RM_Motor_ID_0x208:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[6]);
            }
            break;
        case RM_Motor_ID_0x209:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[0]);
            }
            break;
        case RM_Motor_ID_0x20A:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[2]);
            }
            break;
        case RM_Motor_ID_0x20B:
            {
                tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[4]);
            }
            break;
        default:
            break;
        }
    }
    return tmp_tx_data_ptr;
}

/**
 * @brief 启动 FDCAN 并开启两个接收 FIFO 的新消息通知。
 *
 * 对 FDCAN2 和 FDCAN3，启动前注册接收回调，配置标准帧掩码过滤器和全局过滤规则。
 *
 * @param hfdcan FDCAN 句柄
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, FDCAN_Call_Back Callback_Function)
{
    // if (hfdcan->Instance == FDCAN1)
    // {
    //     FDCAN1_Manage_Object.FDCAN_Handler = hfdcan;
    //     FDCAN1_Manage_Object.Callback_Function = Callback_Function;
    //     FDCAN_Filter_Mask_Config(&hfacan1, 0, FDCAN_FILTER_TO_RXFIFO0, 0x200, 0x7F0);
    //     FDCAN_Filter_Mask_Config(&hfacan1, 1, FDCAN_FILTER_TO_RXFIFO1, 0x10, 0xFC);
    //     HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0,
    //                                  FDCAN_ACCEPT_IN_RX_FIFO1,
    //                                  FDCAN_REJECT_REMOTE,
    //                                  FDCAN_REJECT_REMOTE);
    // }
    // else
    if (hfdcan->Instance == FDCAN2)
    {
        FDCAN2_Manage_Object.FDCAN_Handler = hfdcan;
        FDCAN2_Manage_Object.Callback_Function = Callback_Function;
        FDCAN_Filter_Mask_Config(&hfdcan2, 0, FDCAN_FILTER_TO_RXFIFO0, 0x200, 0x7F0);
        FDCAN_Filter_Mask_Config(&hfdcan2, 1, FDCAN_FILTER_TO_RXFIFO1, 0x10, 0xFC);
        HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO1,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE);
    }
    else
    if (hfdcan->Instance == FDCAN3)
    {
        FDCAN3_Manage_Object.FDCAN_Handler = hfdcan;
        FDCAN3_Manage_Object.Callback_Function = Callback_Function;
        FDCAN_Filter_Mask_Config(&hfdcan3, 0, FDCAN_FILTER_TO_RXFIFO0, 0x200, 0x7F0);
        FDCAN_Filter_Mask_Config(&hfdcan3, 1, FDCAN_FILTER_TO_RXFIFO1, 0x10, 0xFC);
        HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO1,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE);
    }

    HAL_FDCAN_Start(hfdcan);

    // 激活 FIFO0 和 FIFO1 的新消息接收中断
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

}

/**
 * @brief 配置一条标准 CAN 标识符掩码过滤规则。
 *
 * 使用 Filter_ID 和 Mask_ID 匹配标准帧，filter_index 指定过滤器编号，filter_config 指定匹配后的处理方式。
 *
 * @param hfdcan FDCAN 句柄
 * @param filter_index 滤波器编号
 * @param filter_config 滤波器FIFO
 * @param Filter_ID ID
 * @param Mask_ID 屏蔽位
 */
void FDCAN_Filter_Mask_Config(FDCAN_HandleTypeDef *hfdcan, uint32_t filter_index, uint32_t filter_config,
                              uint32_t Filter_ID, uint32_t Mask_ID)
{
    //自定义滤波器结构体名称
    FDCAN_FilterTypeDef FDCAN_filter_mask_structure;

    FDCAN_filter_mask_structure.IdType = FDCAN_STANDARD_ID;
    FDCAN_filter_mask_structure.FilterIndex = filter_index;
    FDCAN_filter_mask_structure.FilterType = FDCAN_FILTER_MASK;
    FDCAN_filter_mask_structure.FilterConfig = filter_config;
    FDCAN_filter_mask_structure.FilterID1 = Filter_ID;
    FDCAN_filter_mask_structure.FilterID2 = Mask_ID;

    HAL_FDCAN_ConfigFilter(hfdcan, &FDCAN_filter_mask_structure);

}

/**
 * @brief 提交一帧 8 字节的经典 CAN 数据。
 *
 * 按标准帧或扩展帧类型校验标识符。HAL_OK 表示报文已加入硬件发送队列，实际发送由外设完成。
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
                                  const uint8_t *Data)
{
    FDCAN_TxHeaderTypeDef tx_header;

    if (hfdcan == NULL || Data == NULL)
    {
        return HAL_ERROR;
    }

    /* 检查标识符类型及对应的 ID 范围。 */
    if (IdType == FDCAN_STANDARD_ID)
    {
        if (ID > 0x7FFU)
        {
            return HAL_ERROR;
        }
    }
    else if (IdType == FDCAN_EXTENDED_ID)
    {
        if (ID > 0x1FFFFFFFU)
        {
            return HAL_ERROR;
        }
    }
    else
    {
        return HAL_ERROR;
    }

    tx_header.Identifier = ID;
    tx_header.IdType = IdType;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, Data);
}

/**
 * @brief 周期提交底盘四轮电机的分组控制报文。
 *
 * 通过 FDCAN2 发送标识符为 0x200 的标准帧。调用前应将本周期四个电机的指令写入对应位置。
 */
void FDCAN_TIM_PeriodElapsedCallback(void)
{
    FDCAN_Send_Data(&hfdcan2, 0x200, FDCAN_STANDARD_ID, CAN2_0x200_Tx_Data);
}

/**
 * @brief 处理 FDCAN 接收 FIFO0 的新消息中断。
 *
 * 检查新消息标志后，从对应总线的 FIFO0 读取一帧。读取成功且已注册回调时，将接收缓冲区传给上层。
 *
 * @param hfdcan 触发中断的 FDCAN 句柄。
 * @param RxFifo0ITs FIFO0 的中断标志位。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }

    if (hfdcan->Instance == FDCAN1)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN1_Manage_Object.Rx_Buffer.Header,
                                   FDCAN1_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }
        if (FDCAN1_Manage_Object.Callback_Function != NULL)
        {
            FDCAN1_Manage_Object.Callback_Function(&FDCAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN2_Manage_Object.Rx_Buffer.Header,
                                   FDCAN2_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }
        if (FDCAN2_Manage_Object.Callback_Function != NULL)
        {
            FDCAN2_Manage_Object.Callback_Function(&FDCAN2_Manage_Object.Rx_Buffer);
        }
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN3_Manage_Object.Rx_Buffer.Header,
                                   FDCAN3_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }
        if (FDCAN3_Manage_Object.Callback_Function != NULL)
        {
            FDCAN3_Manage_Object.Callback_Function(&FDCAN3_Manage_Object.Rx_Buffer);
        }
    }
}

/**
 * @brief 处理 FDCAN 接收 FIFO1 的新消息中断。
 *
 * 按总线实例从 FIFO1 读取一帧并调用已注册的接收回调。未检测到新消息或读取失败时直接返回。
 *
 * @param hfdcan 触发中断的 FDCAN 句柄。
 * @param RxFifo1ITs FIFO1 的中断标志位。
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U)
    {
        return;
    }

    if (hfdcan->Instance == FDCAN1)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN1_Manage_Object.Rx_Buffer.Header,
                                   FDCAN1_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }
        if (FDCAN1_Manage_Object.Callback_Function != NULL)
        {
            FDCAN1_Manage_Object.Callback_Function(&FDCAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN2_Manage_Object.Rx_Buffer.Header,
                                   FDCAN2_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }

        if (FDCAN2_Manage_Object.Callback_Function != NULL)
        {
            FDCAN2_Manage_Object.Callback_Function(&FDCAN2_Manage_Object.Rx_Buffer);
        }
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN3_Manage_Object.Rx_Buffer.Header,
                                   FDCAN3_Manage_Object.Rx_Buffer.Rx_Data) != HAL_OK)
        {
            return;
        }

        if (FDCAN3_Manage_Object.Callback_Function != NULL)
        {
            FDCAN3_Manage_Object.Callback_Function(&FDCAN3_Manage_Object.Rx_Buffer);
        }
    }
}

