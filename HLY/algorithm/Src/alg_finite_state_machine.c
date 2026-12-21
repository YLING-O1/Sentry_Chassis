/**
 * @file alg_finite_state_machine.c
 * @brief 有限状态机初始化、状态切换与驻留计数实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 维护当前状态及各状态的使能标志，在状态切换时更新对应计数。
 * 周期回调累计使能状态的驻留次数，调用方负责状态转换条件与调度周期。
 */

#include "alg_finite_state_machine.h"

/**
 * @brief 初始化有限状态机并启用指定的初始状态。
 *
 * 清零各有效状态的驻留计数。状态数应在 1 到 STATUS_MAX 之间，初始编号从 0 开始且须小于状态数。
 *
 * @param fsm               状态机结构体指针
 * @param status_number     状态总数（不能超过 STATUS_MAX）
 * @param now_status_serial 初始使能的状态序号（从0开始）
 */
void Init_FSM(Struct_FSM *fsm, uint8_t status_number, uint8_t now_status_serial)
{
    if (fsm == NULL || status_number > STATUS_MAX) return;

    fsm->Status_Number = status_number;
    fsm->Now_Status_Serial = now_status_serial;

    // 所有状态全刷0
    for (int i = 0; i < fsm->Status_Number; i++)
    {
        fsm->Status[i].Status_Stage = Status_Stage_DISABLE;
        fsm->Status[i].Count_Time = 0;
    }

    // 使能初始状态
    fsm->Status[now_status_serial].Status_Stage = Status_Stage_ENABLE;
}

/**
 * @brief 读取当前启用状态的编号。
 *
 * 状态编号从 0 开始。传入空指针也会返回 0，调用方应先确认状态机有效。
 *
 * @param fsm 状态机结构体指针
 * @return uint8_t 当前使能状态的序号，fsm 为空时返回 0
 */
uint8_t Get_FSM_Now_Status_Serial(Struct_FSM *fsm)
{
    return (fsm != NULL) ? fsm->Now_Status_Serial : 0;
}

/**
 * @brief 切换当前状态并清零原状态的驻留计数。
 *
 * 忽略超出状态总数范围的编号。再次指定当前状态时，其驻留计数会重新开始。
 *
 * @param fsm                 状态机结构体指针
 * @param next_status_serial  要切换到的目标状态序号（从0开始，必须小于 Status_Number）
 */
void Set_FSM_Status(Struct_FSM *fsm, uint8_t next_status_serial)
{
    if (fsm == NULL || next_status_serial >= fsm->Status_Number) return;

    // 失能当前状态, 计数器清零
    fsm->Status[fsm->Now_Status_Serial].Status_Stage = Status_Stage_DISABLE;
    fsm->Status[fsm->Now_Status_Serial].Count_Time = 0;

    // 转到下一个状态
    fsm->Status[next_status_serial].Status_Stage = Status_Stage_ENABLE;
    fsm->Now_Status_Serial = next_status_serial;
}

/**
 * @brief 累计当前状态的驻留周期数。
 *
 * 每调用一次，当前状态的 Count_Time 加 1。驻留时间等于该计数乘以调用周期。
 *
 * @param fsm 状态机结构体指针
 */
void FSM_TIM_Calculate_PeriodElapsedCallback(Struct_FSM *fsm)
{
    if (fsm == NULL) return;

    fsm->Status[fsm->Now_Status_Serial].Count_Time++;
    // 具体的业务状态转移逻辑在此函数外扩展调用或接着编写
}
