/**
 * @file drv_spi.h
 * @brief 带低有效软件片选的阻塞 SPI 事务接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 在 GPIO、SPI 初始化后，由同一前台任务独占总线调用。
 * 每次事务同时发送和接收指定数量的 8 位数据。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DRV_SPI_H
#define GIMBAL_MAIN_CONTROLLER_DRV_SPI_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 阻塞式 SPI 事务使用的总线与低电平有效片选配置。
 *
 * 同一总线上的多个器件可共用 SPI 句柄，通过各自的 GPIO 端口和引脚选择通信对象。
 * 传输开始时拉低片选，传输结束后恢复高电平。调用者应串行访问共享总线。
 */
typedef struct {
    SPI_HandleTypeDef *bus; /**< 指向已初始化的 HAL SPI 句柄，当前传输接口要求总线就绪且数据宽度为 8 位。 */
    GPIO_TypeDef *cs_port;  /**< 器件片选信号所在的 GPIO 端口，和 cs_pin 一起传给 HAL_GPIO_WritePin。 */
    uint16_t cs_pin;        /**< 片选引脚的非零位掩码，按 GPIO_PIN_x 形式指定，由驱动在事务前后控制电平。 */
} Drv_SPI_Device;

/**
 * @brief 在一次低电平片选期间完成阻塞式 SPI 全双工传输。
 *
 * 收发缓冲区各需容纳 length 字节，timeout_ms 须为有限的非零毫秒数。应在允许中断的前台使用 8 位 SPI 总线。
 * 总线忙时返回 HAL_BUSY。选中器件后，无论传输成功与否都会释放片选。
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Drv_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
