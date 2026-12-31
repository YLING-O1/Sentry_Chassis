/**
 * @file drv_pwm.h
 * @brief 板载 HRTIM1 Timer C 单路 PWM 输出接口
 * @author YLING
 * @date 2026/12/20
 *
 * 由单个前台任务在 MX_HRTIM1_Init() 后调用，占空比以千分比表示
 */

#ifndef DRV_PWM_H
#define DRV_PWM_H

#include "stm32g4xx_hal.h"

/**
 * @brief 立即关闭 HRTIM1 的 TC1 输出
 *
 * 外设实例和时钟有效时禁止输出，保留 Timer C 计数，可重复调用
 */
void Drv_PWM_Stop(void);

/**
 * @brief 初始化 Timer C 的 PWM 计数
 *
 * 先禁止 TC1 输出并清零比较值，完成软件更新后启动计数器，成功后才允许设置占空比
 */
HAL_StatusTypeDef Drv_PWM_Init(void);

/**
 * @brief 设置 TC1 的 PWM 占空比
 *
 * 输入单位为千分之一，零表示关闭，1000 表示满占空比。未就绪或输入超范围时关闭输出并返回错误
 */
HAL_StatusTypeDef Drv_PWM_SetDuty(uint16_t duty_permille);

#endif
