/**
 * @file alg_finite_state_machine.h
 * @brief 有限状态机的状态数据与切换接口
 * @author YLING
 * @date 2026/12/20
 *
 * 定义状态使能标志、驻留计数和当前状态编号，状态数量受 STATUS_MAX 限制
 * 提供初始化、状态切换和周期计数接口，计数单位由调用周期决定
 */

#ifndef ALG_FINITE_STATE_MACHINE_H
#define ALG_FINITE_STATE_MACHINE_H

#include <stdint.h>

#define STATUS_MAX 10

/**
 * @brief 有限状态机中单个状态的使能标志
 *
 * 状态切换时停用原状态并启用目标状态
 */
typedef enum
{
    Status_Stage_DISABLE = 0,  /**< 该状态当前未激活 */
    Status_Stage_ENABLE,       /**< 该状态当前已激活 */
} Enum_Status_Stage;

/**
 * @brief 单个状态的使能标记与驻留计数
 *
 * 计数单位为一次周期回调，离开此状态时清零
 */
typedef struct
{
    Enum_Status_Stage Status_Stage;  /**< 当前状态的使能标志 */
    uint32_t Count_Time;             /**< 本次进入该状态后累计的周期数 */
} Struct_Status;

/**
 * @brief 有限状态机的状态表与当前状态
 *
 * 状态序号从零开始，初始序号与切换目标均应小于有效状态数
 */
typedef struct
{
    Struct_Status Status[STATUS_MAX];  /**< 固定容量的状态表，每项保存使能标志与计数 */
    uint8_t Status_Number;             /**< 参与状态机运行的状态数，最大为 STATUS_MAX */
    uint8_t Now_Status_Serial;         /**< 当前激活状态在状态表中的下标 */
} Struct_FSM;

/**
 * @brief 初始化有限状态机
 *
 * 复位状态数组中的使能标志和计数，再启用指定的初始状态
 * 状态数不得超过 STATUS_MAX，初始序号须小于状态数
 */
void FSM_Init(Struct_FSM *fsm, uint8_t status_number, uint8_t now_status_serial);

/**
 * @brief 获取状态机当前激活的状态序号
 *
 * 读取 Now_Status_Serial，传入空指针时返回零
 */
uint8_t Get_FSM_Now_Status_Serial(Struct_FSM *fsm);

/**
 * @brief 切换状态机的当前状态
 *
 * 停用原状态并清零其计时，再启用目标状态。目标序号越界时保持原状态
 */
void Set_FSM_Status(Struct_FSM *fsm, uint8_t next_status_serial);

/**
 * @brief 累加当前状态的驻留计数
 *
 * 每次调用使当前状态的 Count_Time 加一，实际驻留时间取决于调用周期
 */
void FSM_TIM_Calculate_PeriodElapsedCallback(Struct_FSM *fsm);

#endif
