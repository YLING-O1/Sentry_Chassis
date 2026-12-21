/**
 * @file alg_timer.h
 * @brief 基于周期调用的软件定时器状态与操作接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义计数、延时及复位、等待、触发和超时状态，提供初始化与查询接口。
 * 周期更新函数应每 1 ms 调用一次，此时计数和延时参数的单位为 ms。
 */

#ifndef CHASSIS_ALG_TIMER_H
#define CHASSIS_ALG_TIMER_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 软件定时器的复位、等待、触发和超时状态。
 *
 * 每次周期回调先递增计数再判断状态。非零延时到达时只触发一个更新周期，随后进入超时状态。
 */
typedef enum
{
    Timer_Status_RESET = 0, /**< 初始化后的状态，或延时设为零时的状态。周期调用仍会递增计数。 */
    Timer_Status_WAIT,      /**< 已设置非零延时，当前计数尚未达到该延时值。 */
    Timer_Status_TRIGGER,   /**< 本次计数恰好等于非零延时值，可用于一次性触发操作。 */
    Timer_Status_TIMEOUT,   /**< 当前计数已大于非零延时值，触发周期已过。 */
} Enum_Timer_Status;

/**
 * @brief 通过固定周期回调推进的软件定时器。
 *
 * 按 1 ms 周期调用时，计数和延时均以 ms 表示。重新设置延时会清零计数并更新状态。
 */
typedef struct
{
    uint32_t Tick;                /**< 自初始化或上次设置延时以来的回调次数，到达延时值后仍继续累加。 */

    uint32_t Delay;               /**< 触发所需的计数值，设为零时保持复位状态。 */

    Enum_Timer_Status Now_Status; /**< 由 Tick 与 Delay 的关系确定，查询此字段不会清除触发状态。 */
} Struct_Timer;

/**
 * @brief 初始化软件定时器并保存延时值。
 *
 * 将计数清零并置于 RESET 状态。按 1 ms 周期更新时，delay 表示延时毫秒数。
 */
void Init_Timer(Struct_Timer *timer, uint32_t delay);
/**
 * @brief 读取自上次初始化或设置延时以来的计数。
 *
 * 计数随周期调用递增，达到延时阈值后仍会继续计数。传入空指针时返回 0。
 */
uint32_t Get_Timer_Tick(Struct_Timer *timer);
/**
 * @brief 查询软件定时器的当前状态。
 *
 * 读取操作不改变计数或状态。传入空指针时返回 Timer_Status_RESET。
 */
Enum_Timer_Status Get_Timer_Now_Status(Struct_Timer *timer);
/**
 * @brief 设置延时时长并重新开始计数。
 *
 * 非零延时使定时器进入等待状态，延时为零时进入复位状态。两种情况均清零计数。
 */
void Set_Timer_Delay(Struct_Timer *timer, uint32_t delay);
/**
 * @brief 按 1 ms 周期推进计数并更新定时器状态。
 *
 * 计数恰好等于非零延时值时进入 TRIGGER，下一周期转为 TIMEOUT。延时为零时保持 RESET。
 */
void Timer_TIM_1ms_Calculate_PeriodElapsedCallback(Struct_Timer *timer);

#endif
