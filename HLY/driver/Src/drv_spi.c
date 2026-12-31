/**
 * @file drv_spi.c
 * @brief 管理 SPI 全双工交换的阻塞与 DMA 非阻塞片选事务
 * @author YLING
 * @date 2026/12/20
 *
 * 仅在总线就绪后选中器件，传输退出或 DMA 完成回调时立即释放片选
 * 阻塞接口仅限前台调用；DMA 接口可在中断及回调链中串行调用
 */

#include "drv_spi.h"

static const Struct_SPI_Device *volatile spi1_active_device = NULL;
static volatile Drv_SPI_DMA_Callback spi1_active_callback = NULL;

static void Drv_SPI1_Finish_DMA(HAL_StatusTypeDef status)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const Struct_SPI_Device *device = spi1_active_device;
    Drv_SPI_DMA_Callback callback = spi1_active_callback;
    spi1_active_device = NULL;
    spi1_active_callback = NULL;
    __set_PRIMASK(primask);

    if (device != NULL)
    {
        HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
    }

    if (callback != NULL)
    {
        callback(status);
    }
}

/**
 * @brief 在软件片选控制下执行一次阻塞式 SPI 收发
 *
 * 在允许系统节拍运行的前台调用，length 以字节计，timeout_ms 为有限正值
 * 8 位总线就绪后拉低片选，传输结束或超时后释放片选并返回 HAL 状态
 */
HAL_StatusTypeDef Drv_SPI_Transfer(const Struct_SPI_Device *device,
                                   const uint8_t *tx, uint8_t *rx,
                                   uint16_t length, uint32_t timeout_ms)
{
    if (device == NULL || device->SPI_Handler == NULL || device->cs_port == NULL ||
        device->cs_pin == 0U || tx == NULL || rx == NULL || length == 0U ||
        timeout_ms == 0U || timeout_ms == HAL_MAX_DELAY ||
        __get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return HAL_ERROR;
    }
    if ((device->SPI_Handler->Instance == SPI1 && spi1_active_device != NULL) ||
        HAL_SPI_GetState(device->SPI_Handler) != HAL_SPI_STATE_READY)
    {
        return HAL_BUSY;
    }
    if (device->SPI_Handler->Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(device->SPI_Handler, tx, rx, length, timeout_ms);
    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
    return status;
}

/**
 * @brief 在软件片选控制下启动一次非阻塞 DMA SPI 全双工收发
 */
HAL_StatusTypeDef Drv_SPI_Transfer_DMA(const Struct_SPI_Device *device,
                                       const uint8_t *tx, uint8_t *rx,
                                       uint16_t length, Drv_SPI_DMA_Callback cb)
{
    if (device == NULL || device->SPI_Handler == NULL || device->cs_port == NULL ||
        device->cs_pin == 0U || tx == NULL || rx == NULL || length == 0U ||
        device->SPI_Handler->Instance != SPI1 ||
        device->SPI_Handler->hdmarx == NULL || device->SPI_Handler->hdmatx == NULL)
    {
        return HAL_ERROR;
    }
    if (device->SPI_Handler->Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return HAL_ERROR;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (spi1_active_device != NULL || HAL_SPI_GetState(device->SPI_Handler) != HAL_SPI_STATE_READY)
    {
        __set_PRIMASK(primask);
        return HAL_BUSY;
    }
    spi1_active_device = device;
    spi1_active_callback = cb;
    __set_PRIMASK(primask);

    HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(device->SPI_Handler, tx, rx, length);
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
        const uint32_t err_primask = __get_PRIMASK();
        __disable_irq();
        spi1_active_device = NULL;
        spi1_active_callback = NULL;
        __set_PRIMASK(err_primask);
    }
    return status;
}

/**
 * @brief 在前台强制中止正在进行的 SPI1 DMA 传输并释放片选
 */
void Drv_SPI_Abort_DMA(SPI_HandleTypeDef *hspi)
{
    if (hspi == NULL || hspi->Instance != SPI1 ||
        __get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const Struct_SPI_Device *device = spi1_active_device;
    spi1_active_device = NULL;
    spi1_active_callback = NULL;
    __set_PRIMASK(primask);

    (void)HAL_SPI_Abort(hspi);

    if (device != NULL)
    {
        HAL_GPIO_WritePin(device->cs_port, device->cs_pin, GPIO_PIN_SET);
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != NULL && hspi->Instance == SPI1)
    {
        Drv_SPI1_Finish_DMA(HAL_OK);
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != NULL && hspi->Instance == SPI1)
    {
        Drv_SPI1_Finish_DMA(HAL_ERROR);
    }
}
