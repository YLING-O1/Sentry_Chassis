/**
 * @file alg_timer.c
 * @brief 软件定时器计数、延时设置与状态更新实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 通过周期回调递增计数，并根据延时阈值切换复位、等待、触发和超时状态。
 * 设置延时会重置计数，调用方须按 1 ms 周期执行更新函数。
 */

#include "alg_timer.h"

/**
 * @brief 初始化软件定时器并保存延时值。
 *
 * 将计数清零并置于 RESET 状态。按 1 ms 周期更新时，delay 表示延时毫秒数。
 *
 * @param timer 目标定时器结构体指针
 * @param delay 延时毫秒数。
 */
void Init_Timer(Struct_Timer *timer, uint32_t delay)
{
    if (timer == NULL)
    {
        return;
    }

    timer->Delay = delay;
    timer->Tick = 0;
    timer->Now_Status = Timer_Status_RESET;
}

/**
 * @brief 读取自上次初始化或设置延时以来的计数。
 *
 * 计数随周期调用递增，达到延时阈值后仍会继续计数。传入空指针时返回 0。
 *
 * @param timer 目标定时器结构体指针
 * @return uint32_t 时钟计数
 */
uint32_t Get_Timer_Tick(Struct_Timer *timer)
{
    if (timer == NULL)
    {
        return 0;
    }
    return timer->Tick;
}

/**
 * @brief 查询软件定时器的当前状态。
 *
 * 读取操作不改变计数或状态。传入空指针时返回 Timer_Status_RESET。
 *
 * @param timer 目标定时器结构体指针
 * @return Enum_Timer_Status 当前状态
 */
Enum_Timer_Status Get_Timer_Now_Status(Struct_Timer *timer)
{
    if (timer == NULL)
    {
        return Timer_Status_RESET;
    }
    return timer->Now_Status;
}

/**
 * @brief 设置延时时长并重新开始计数。
 *
 * 非零延时使定时器进入等待状态，延时为零时进入复位状态。两种情况均清零计数。
 *
 * @param timer 目标定时器结构体指针
 * @param delay 延迟时间单元数
 */
void Set_Timer_Delay(Struct_Timer *timer, uint32_t delay)
{
    if (timer == NULL)
    {
        return;
    }

    timer->Delay = delay;
    timer->Tick = 0;

    if (timer->Delay != 0)
    {
        timer->Now_Status = Timer_Status_WAIT;
    }
    else
    {
        timer->Now_Status = Timer_Status_RESET;
    }
}

/**
 * @brief 按 1 ms 周期推进计数并更新定时器状态。
 *
 * 计数恰好等于非零延时值时进入 TRIGGER，下一周期转为 TIMEOUT。延时为零时保持 RESET。
 *
 * @param timer 目标定时器结构体指针
 */
void Timer_TIM_1ms_Calculate_PeriodElapsedCallback(Struct_Timer *timer)
{
    if (timer == NULL)
    {
        return;
    }

    timer->Tick++;

    if (timer->Delay == 0)
    {
        timer->Now_Status = Timer_Status_RESET;
    }
    else if (timer->Tick < timer->Delay)
    {
        timer->Now_Status = Timer_Status_WAIT;
    }
    else if (timer->Tick == timer->Delay)
    {
        timer->Now_Status = Timer_Status_TRIGGER;
    }
    else if (timer->Tick > timer->Delay)
    {
        timer->Now_Status = Timer_Status_TIMEOUT;
    }
}

