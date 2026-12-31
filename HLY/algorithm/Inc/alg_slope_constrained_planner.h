/**
 * @file alg_slope_constrained_planner.h
 * @brief 斜坡规划器的状态、优先模式及调用接口
 * @author YLING
 * @date 2026/12/20
 *
 * 声明目标值、实测值、每周期增减步长和规划输出的设置与读取接口
 * 增量与减量均为单次更新的变化量，实际变化速率取决于调用周期
 */

#ifndef ALG_SLOPE_CONSTRAINED_PLANNER_H
#define ALG_SLOPE_CONSTRAINED_PLANNER_H

/**
 * @brief 斜坡规划的起点选择
 *
 * 实测值优先模式允许从已向目标推进的反馈值继续规划，目标值优先模式沿用原规划轨迹
 */
typedef enum
{
    Slope_First_REAL = 0,  /**< 实测值位于规划值和目标之间时，从实测值继续更新 */
    Slope_First_TARGET,    /**< 从上次规划值继续向目标推进，不依据实测值调整起点 */
} Enum_Slope_First;

/**
 * @brief 斜坡规划的输入、步长和输出状态
 *
 * 步长按单次周期计算，实际变化速率还取决于调用周期
 */
typedef struct
{
    float Out;                     /**< 最近一次更新得到的斜坡输出 */
    Enum_Slope_First Slope_First;  /**< 实测值优先或目标值优先的规划模式 */
    float Now_Planning;            /**< 当前规划位置，用作下次计算的起点 */
    float Now_Real;                /**< 外部提供的实测值，供实测值优先模式使用 */
    float Increase_Value;          /**< 从零起步或沿当前方向增大幅值时的单次步长 */
    float Decrease_Value;          /**< 朝零或反方向目标移动时的单次步长 */
    float Target;                  /**< 希望斜坡输出最终达到的目标值 */
} Struct_Slope;

/**
 * @brief 初始化斜坡规划器
 *
 * 设置每周期增量、减量及优先模式，清零目标、实测值、规划值与输出
 */
void Init_Slope(Struct_Slope* slope, float increase_value, float decrease_value, Enum_Slope_First slope_first);

/**
 * @brief 读取当前斜坡输出
 *
 * 返回最近一次周期更新得到的规划值，传入空指针时返回零
 */
float Get_Slope_Out(Struct_Slope* slope);

/**
 * @brief 写入斜坡规划使用的实测值
 *
 * 实测值优先模式下，反馈位于规划值与目标之间时可作为本周期起点
 */
void Set_Slope_Now_Real(Struct_Slope* slope, float now_real);

/**
 * @brief 设置斜坡增大幅值时的步长
 *
 * 从零起步或沿当前方向增大幅值时使用，参数表示每次更新的变化量
 */
void Set_Slope_Increase_Value(Struct_Slope* slope, float increase_value);

/**
 * @brief 设置斜坡减小幅值时的步长
 *
 * 规划值向零或反方向目标移动时使用，参数表示每次更新的变化量
 */
void Set_Slope_Decrease_Value(Struct_Slope* slope, float decrease_value);

/**
 * @brief 设置斜坡规划目标
 *
 * 目标与反馈使用相同单位，调用周期更新函数后输出才向目标移动
 */
void Set_Slope_Target(Struct_Slope* slope, float target);

/**
 * @brief 执行一次斜坡规划
 *
 * 按当前方向选择增量或减量，剩余差值不超过步长时直接到达目标
 * 实际变化速率由步长和调用周期共同决定
 */
void Slope_TIM_Calculate_PeriodElapsedCallback(Struct_Slope* slope);

#endif
