/**
 * @file drv_spi.h
 * @brief 带低有效软件片选的阻塞与 DMA 非阻塞 SPI 事务接口
 * @author YLING
 * @date 2026/12/20
 *
 * 初始化阶段可使用阻塞接口；运行阶段可通过 DMA 接口在中断/回调中串行发起非阻塞传输
 * 每次事务同时发送和接收指定数量的 8 位数据
 */

#ifndef DRV_SPI_H
#define DRV_SPI_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 使用低有效软件片选的 SPI 设备
 *
 * 同一总线上的设备通过独立片选区分，传输前拉低片选，传输结束后释放
 */
typedef struct
{
    SPI_HandleTypeDef *SPI_Handler;  /**< 已配置为 8 位数据宽度的 SPI 总线句柄 */
    GPIO_TypeDef *cs_port;           /**< 片选引脚所在的 GPIO 端口 */
    uint16_t cs_pin;                 /**< 片选引脚对应的 GPIO 位掩码 */
} Struct_SPI_Device;

/**
 * @brief SPI DMA 传输完成或出错后的回调函数类型
 *
 * 在 DMA/SPI 中断上下文中、片选已经拉高释放后被调用
 */
typedef void (*Drv_SPI_DMA_Callback)(HAL_StatusTypeDef status);

/**
 * @brief 在软件片选控制下执行一次阻塞式 SPI 收发
 *
 * 在允许系统节拍运行的前台调用，length 以字节计，timeout_ms 为有限正值
 * 8 位总线就绪后拉低片选，传输结束或超时后释放片选并返回 HAL 状态
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Struct_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms);

/**
 * @brief 在软件片选控制下启动一次非阻塞 DMA SPI 全双工收发
 *
 * 可在中断上下文调用。tx/rx 必须指向周期覆盖整个 DMA 传输的静态或全局缓冲区
 * 启动成功后立即返回 HAL_OK；传输完成或错误时由中断回调自动释放片选并触发回调函数
 */
HAL_StatusTypeDef Drv_SPI_Transfer_DMA(const Struct_SPI_Device *device,
                                       const uint8_t *tx, uint8_t *rx,
                                       uint16_t length, Drv_SPI_DMA_Callback cb);

/**
 * @brief 在前台强制中止正在进行的 SPI DMA 传输并释放当前片选
 *
 * 供异常超时恢复使用，须在允许系统节拍运行的前台调用
 */
void Drv_SPI_Abort_DMA(SPI_HandleTypeDef *hspi);

#ifdef __cplusplus
}
#endif

#endif
