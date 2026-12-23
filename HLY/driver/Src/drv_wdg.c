/**
 * @file drv_wdg.c
 * @brief 独立看门狗刷新操作实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过 HAL 接口刷新 hiwdg 对应的独立看门狗计数器。
 * 喂狗操作应由正常运行的主循环或任务执行，避免在定时中断中无条件刷新。
 */

#include "drv_wdg.h"
#include "iwdg.h"

/**
 * @brief 刷新独立看门狗计数器。
 *
 * 通过 HAL_IWDG_Refresh 刷新 hiwdg。应在主循环或任务确认运行正常后调用，避免在定时中断中无条件刷新。
 */
void IWDG_Independent_Feed(void)
{
    HAL_IWDG_Refresh(&hiwdg);
}
