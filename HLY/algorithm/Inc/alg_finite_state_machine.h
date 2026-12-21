/**
 * @file alg_finite_state_machine.h
 * @brief 有限状态机的状态数据与切换接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 定义状态使能标志、驻留计数和当前状态编号，状态数量受 STATUS_MAX 限制。
 * 提供初始化、状态切换和周期计数接口，计数单位由调用周期决定。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FINITE_STATE_MACHINE_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FINITE_STATE_MACHINE_H

#include <stdint.h>
#include <stddef.h>

#define STATUS_MAX (10)

/**
 * @brief 标记有限状态机中单个状态是否处于激活阶段。
 *
 * 初始化和切换状态时同步更新该标志，当前状态编号由状态机单独保存。
 */
typedef enum
{
    Status_Stage_DISABLE = 0, /**< 状态未激活，离开该状态时其驻留计数清零。 */
    Status_Stage_ENABLE,      /**< 状态已激活，对应状态机当前选中的状态编号。 */
} Enum_Status_Stage;

/**
 * @brief 单个状态的激活标志与驻留计数。
 *
 * 状态切换时清零原状态的计数。若要换算驻留时间，应乘以状态机的实际更新周期。
 */
typedef struct
{
    Enum_Status_Stage Status_Stage; /**< 记录该状态是否激活，由初始化和状态切换接口维护。 */
    uint32_t Count_Time;            /**< 当前状态累计驻留的周期数，每执行一次周期回调加 1。 */
} Struct_Status;

/**
 * @brief 有限状态机的状态表与当前状态索引。
 *
 * 状态从 0 开始编号，初始编号须小于配置的状态数。周期回调只累计驻留次数，切换条件由调用方判断。
 */
typedef struct
{
    Struct_Status Status[STATUS_MAX]; /**< 固定容量的状态表，前 Status_Number 个元素保存有效状态。 */
    uint8_t Status_Number;            /**< 本实例使用的状态总数，应在 1 到 STATUS_MAX 之间。 */
    uint8_t Now_Status_Serial;        /**< 当前激活状态在 Status 数组中的下标，决定周期计数的更新位置。 */
} Struct_FSM;

/**
 * @brief 初始化有限状态机并启用指定的初始状态。
 *
 * 清零各有效状态的驻留计数。状态数应在 1 到 STATUS_MAX 之间，初始编号从 0 开始且须小于状态数。
 */
void Init_FSM(Struct_FSM *fsm, uint8_t status_number, uint8_t now_status_serial);
/**
 * @brief 读取当前启用状态的编号。
 *
 * 状态编号从 0 开始。传入空指针也会返回 0，调用方应先确认状态机有效。
 */
uint8_t Get_FSM_Now_Status_Serial(Struct_FSM *fsm);
/**
 * @brief 切换当前状态并清零原状态的驻留计数。
 *
 * 忽略超出状态总数范围的编号。再次指定当前状态时，其驻留计数会重新开始。
 */
void Set_FSM_Status(Struct_FSM *fsm, uint8_t next_status_serial);
/**
 * @brief 累计当前状态的驻留周期数。
 *
 * 每调用一次，当前状态的 Count_Time 加 1。驻留时间等于该计数乘以调用周期。
 */
void FSM_TIM_Calculate_PeriodElapsedCallback(Struct_FSM *fsm);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_FINITE_STATE_MACHINE_H
