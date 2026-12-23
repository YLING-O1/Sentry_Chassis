/**
 * @file drv_spi.c
 * @brief 管理一次 SPI 全双工交换的片选和超时。
 * @author YLING
 * @date 2026/12/20
 *
 * 仅在总线就绪后选中器件，传输退出时立即释放片选。
 * 调用方须串行使用同一 SPI 总线，并允许 SysTick 运行。
 */

#include "drv_spi.h"

/**
 * @brief 在一次低电平片选期间完成阻塞式 SPI 全双工传输。
 *
 * 收发缓冲区各需容纳 length 字节，timeout_ms 须为有限的非零毫秒数。应在允许中断的前台使用 8 位 SPI 总线。
 * 总线忙时返回 HAL_BUSY。选中器件后，无论传输成功与否都会释放片选。
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Drv_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms)
{
    if (device == NULL || device->bus == NULL || device->cs_port == NULL ||
        device->cs_pin == 0U || tx == NULL || rx == NULL || length == 0U ||
        timeout_ms == 0U || timeout_ms == HAL_MAX_DELAY ||
        __get_IPSR() != 0U || __get_PRIMASK() != 0U) {
        return HAL_ERROR;
    }
    if (HAL_SPI_GetState(device->bus) != HAL_SPI_STATE_READY) {
        return HAL_BUSY;
    }
    if (device->bus->Init.DataSize != SPI_DATASIZE_8BIT) {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(device->bus, tx, rx, length, timeout_ms);
    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
    return status;
}
