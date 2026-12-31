/**
 * @file drv_wdg.h
 * @brief 独立看门狗句柄与计数器刷新接口
 * @author YLING
 * @date 2026/12/20
 *
 * 使用 CubeMX 生成的 hiwdg 句柄，供主循环或任务在健康检查通过后调用
 */

#ifndef DRV_WDG_H
#define DRV_WDG_H

/**
 * @brief 刷新独立看门狗计数器
 *
 * 由主循环或任务在确认运行正常后调用，避免在定时中断中无条件刷新
 */
void IWDG_Independent_Feed(void);

#endif
