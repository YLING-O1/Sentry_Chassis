/**
 * @file alg_timer.h
 * @brief 基于周期调用的软件定时器状态与操作接口
 * @author YLING
 * @date 2026/12/20
 *
 * 定义计数、延时及复位、等待、触发和超时状态，提供初始化与查询接口
 * 周期更新函数应每 1 ms 调用一次，此时计数和延时参数的单位为 ms
 */

#ifndef ALG_TIMER_H
#define ALG_TIMER_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 软件定时器的计时状态
 *
 * 延时非零时，只有计数刚好达到设定值的那个周期为触发状态
 */
typedef enum
{
    Timer_Status_RESET = 0,  /**< 定时器刚初始化，或延时为零 */
    Timer_Status_WAIT,       /**< 正在计时，尚未达到延时值 */
    Timer_Status_TRIGGER,    /**< 计数等于设定延时，本周期触发 */
    Timer_Status_TIMEOUT,    /**< 计数已超过设定延时 */
} Enum_Timer_Status;

/**
 * @brief 软件定时器的计数、延时与状态
 *
 * 按 1 ms 周期调用更新接口时，计数和延时均按毫秒解释。重新设置延时会清零计数
 */
typedef struct
{
    uint32_t Tick;                 /**< 初始化或重新设置延时后的累计调用次数 */

    uint32_t Delay;                /**< 延时所需的计数值，设为零时保持复位状态 */

    Enum_Timer_Status Now_Status;  /**< 最近一次更新得到的定时器状态 */
} Struct_Timer;

/**
 * @brief 初始化软件定时器
 *
 * 保存延时（ms）并清零计数，初始状态为复位
 */
void Init_Timer(Struct_Timer *timer, uint32_t delay);

/**
 * @brief 读取软件定时器计数
 *
 * 按 1 ms 周期更新时，计数表示初始化或上次设置延时以来经过的毫秒数
 */
uint32_t Get_Timer_Tick(Struct_Timer *timer);

/**
 * @brief 读取定时器当前状态
 *
 * 返回复位、等待、触发或超时状态，传入空指针时返回复位状态
 */
Enum_Timer_Status Get_Timer_Now_Status(Struct_Timer *timer);

/**
 * @brief 重新设置延时并清零计数
 *
 * 延时以 ms 为单位，非零时进入等待状态，零延时使定时器复位
 */
void Set_Timer_Delay(Struct_Timer *timer, uint32_t delay);

/**
 * @brief 按 1 ms 周期更新计数与定时状态
 *
 * 延时非零时，计数等于延时的那一拍处于触发状态，超过延时后进入超时状态
 */
void Timer_TIM_1ms_Calculate_PeriodElapsedCallback(Struct_Timer *timer);

#endif
