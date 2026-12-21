/**
 * @file drv_pwm.h
 * @brief 板载 HRTIM1 Timer C 单路 PWM 输出接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 由单个前台任务在 MX_HRTIM1_Init() 后调用，占空比以千分比表示。
 * TC1 从 PB12 输出，频率沿用 CubeMX 配置。
 */

#ifndef GIMBAL_MAIN_CONTROLLER_DRV_PWM_H
#define GIMBAL_MAIN_CONTROLLER_DRV_PWM_H

#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 HRTIM1 Timer C 的 PWM 计数与比较值。
 *
 * 在 MX_HRTIM1_Init 后调用。先关闭 TC1，再将比较值清零并启动计数，成功后才能设置占空比。
 */
HAL_StatusTypeDef Drv_PWM_Init(void);

/**
 * @brief 按千分比设置 TC1 的 PWM 占空比。
 *
 * 0 立即关闭输出，1000 对应满占空比。未就绪、参数超出范围或周期值无效时关闭输出并返回 HAL_ERROR。
 */
HAL_StatusTypeDef Drv_PWM_SetDuty(uint16_t duty_permille);

/**
 * @brief 立即禁止 HRTIM1 的 TC1 输出。
 *
 * 外设实例和时钟有效时写入输出禁止寄存器。此操作保留 Timer C 的计数状态，可重复调用。
 */
void Drv_PWM_Stop(void);

#ifdef __cplusplus
}
#endif

#endif
