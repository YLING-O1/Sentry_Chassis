/**
 * @file alg_slope_constrained_planner.h
 * @brief 斜坡规划器的状态、步长及优先模式接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 分别设置加速与减速步长，可选择按规划值推进或参考实测值。
 * 步长表示每次调用的变化量，调用周期决定实际变化速率。
 *
 * @note 原文件由 34285 于 2026/07/16 创建。
 */

#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_SLOPE_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_SLOPE_H

#include <math.h>

/**
 * @brief 选择斜坡规划时是否参考实测值。
 *
 * 当实测值位于当前规划值与目标值之间时，该选项决定是否先用实测值修正本次输出的起点。
 */
typedef enum
{
    Slope_First_REAL = 0, /**< 实测值优先，满足区间条件时先将输出同步到实测值，再执行本周期调整。 */
    Slope_First_TARGET,   /**< 规划值优先，沿用上周期输出向目标推进，不用实测值修正起点。 */
}Enum_Slope_First;

/**
 * @brief 斜坡规划的目标、反馈、步长和周期状态。
 *
 * 增长与减小步长按每次调用的变化量配置，实际变化速率取决于调用周期。目标、反馈和输出使用同一单位。
 */
typedef struct
{
    float Out;                    /**< 本次斜坡更新的输出，可作为后续控制器的平滑目标值。 */

    Enum_Slope_First Slope_First; /**< 决定是否允许用处于规划值和目标值之间的实测反馈修正输出。 */

    float Now_Planning;           /**< 上次保存的规划值，用于判断本周期变化方向、选择步长并计算剩余差值。 */

    float Now_Real;               /**< 由外部写入的实测值，实测值优先模式下参与起点修正。 */

    float Increase_Value;         /**< 从零起步或沿原方向增大幅值时采用的单周期步长。 */

    float Decrease_Value;         /**< 从当前值向零或反向目标移动时采用的单周期步长。 */

    float Target;                 /**< 期望最终达到的值，剩余差值不超过所选步长时直接取该目标。 */
}Struct_Slope;

/**
 * @brief 初始化斜坡规划器的步长与优先模式。
 *
 * 保存每周期的增长和减小步长，将目标值、实测值、规划值及输出全部清零。
 */
void Init_Slope(Struct_Slope* slope, float increase_value, float decrease_value, Enum_Slope_First slope_first);
/**
 * @brief 读取最近一次斜坡规划的输出值。
 *
 * 读取操作不推进规划。传入空指针时返回 0。
 */
float Get_Slope_Out(Struct_Slope* slope);
/**
 * @brief 更新斜坡规划器的实测值。
 *
 * 实测值优先模式下，位于当前规划值与目标值之间的反馈可作为本周期调整的起点。
 */
void Set_Slope_Now_Real(Struct_Slope* slope, float now_real);
/**
 * @brief 设置斜坡规划器的加速步长。
 *
 * 从零起步或沿当前方向增大幅值时使用该步长，单位为每个调用周期的变化量。
 */
void Set_Slope_Increase_Value(Struct_Slope* slope, float increase_value);
/**
 * @brief 设置斜坡规划器的减速步长。
 *
 * 当前规划值向零或相反方向变化时使用该步长，单位为每个调用周期的变化量。
 */
void Set_Slope_Decrease_Value(Struct_Slope* slope, float decrease_value);
/**
 * @brief 设置斜坡规划的目标值。
 *
 * 目标与反馈应使用相同单位，新的目标在下一次周期计算时参与规划。
 */
void Set_Slope_Target(Struct_Slope* slope, float target);
/**
 * @brief 将斜坡规划向目标推进一个周期。
 *
 * 根据当前规划值和目标方向选取增减步长，将本次输出保存为下一次计算的规划值。
 */
void Slope_TIM_Calculate_PeriodElapsedCallback(Struct_Slope* slope);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ALG_SLOPE_H
