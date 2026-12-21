/**
 * @file drv_wdg.h
 * @brief 独立看门狗刷新接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 使用 CubeMX 初始化的 hiwdg 句柄，在主循环或任务确认系统正常运行后调用。
 * 刷新间隔应小于当前配置的看门狗超时时间。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H

#include "iwdg.h"


/**
 * @brief 刷新独立看门狗计数器。
 *
 * 通过 HAL_IWDG_Refresh 刷新 hiwdg。应在主循环或任务确认运行正常后调用，避免在定时中断中无条件刷新。
 */
void IWDG_Independent_Feed(void);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_DRV_WDG_H
