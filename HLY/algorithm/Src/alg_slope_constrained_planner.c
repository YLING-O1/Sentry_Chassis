/**
 * @file alg_slope_constrained_planner.c
 * @brief 按给定步长逐周期调整斜坡规划输出。
 * @author YLING
 * @date 2026/12/20
 *
 * 根据当前规划值的符号及目标方向选择步长，余量不足一步时直接到达目标。
 * 实测值优先模式下，位于规划值和目标值之间的反馈可作为本次输出的起点。
 *
 * @note 原文件由 34285 于 2026/07/16 创建。
 */
#include "alg_slope_constrained_planner.h"

/**
 * @brief 初始化斜坡规划器的步长与优先模式。
 *
 * 保存每周期的增长和减小步长，将目标值、实测值、规划值及输出全部清零。
 *
 * @param slope          斜坡结构体指针
 * @param increase_value 增长最大幅度
 * @param decrease_value 降低最大幅度
 * @param slope_first    规划优先类型
 */
void Init_Slope(Struct_Slope* slope, float increase_value, float decrease_value, Enum_Slope_First slope_first)
{
    if (slope == NULL)
    {
        return;
    }
    slope->Increase_Value = increase_value;
    slope->Decrease_Value = decrease_value;
    slope->Slope_First = slope_first;

    // 初始化内部变量
    slope->Out = 0.0f;
    slope->Now_Planning = 0.0f;
    slope->Now_Real = 0.0f;
    slope->Target = 0.0f;
}

/**
 * @brief 读取最近一次斜坡规划的输出值。
 *
 * 读取操作不推进规划。传入空指针时返回 0。
 *
 * @param slope 斜坡结构体指针
 * @return float 输出值
 */
float Get_Slope_Out(Struct_Slope* slope)
{
    if (slope == NULL)
    {
        return 0.0f;
    }
    return slope->Out;
}

/**
 * @brief 更新斜坡规划器的实测值。
 *
 * 实测值优先模式下，位于当前规划值与目标值之间的反馈可作为本周期调整的起点。
 *
 * @param slope    斜坡结构体指针
 * @param now_real 当前真实值
 */
void Set_Slope_Now_Real(Struct_Slope* slope, float now_real)
{
    if (slope == NULL)
    {
        return;
    }
    slope->Now_Real = now_real;
}

/**
 * @brief 设置斜坡规划器的加速步长。
 *
 * 从零起步或沿当前方向增大幅值时使用该步长，单位为每个调用周期的变化量。
 *
 * @param slope          斜坡结构体指针
 * @param increase_value 绝对值增量
 */
void Set_Slope_Increase_Value(Struct_Slope* slope, float increase_value)
{
    if (slope == NULL)
    {
        return;
    }
    slope->Increase_Value = increase_value;
}

/**
 * @brief 设置斜坡规划器的减速步长。
 *
 * 当前规划值向零或相反方向变化时使用该步长，单位为每个调用周期的变化量。
 *
 * @param slope          斜坡结构体指针
 * @param decrease_value 绝对值减量
 */
void Set_Slope_Decrease_Value(Struct_Slope* slope, float decrease_value)
{
    if (slope == NULL)
    {
        return;
    }
    slope->Decrease_Value = decrease_value;
}

/**
 * @brief 设置斜坡规划的目标值。
 *
 * 目标与反馈应使用相同单位，新的目标在下一次周期计算时参与规划。
 *
 * @param slope  斜坡结构体指针
 * @param target 目标值
 */
void Set_Slope_Target(Struct_Slope* slope, float target)
{
    if (slope == NULL)
    {
        return;
    }
    slope->Target = target;
}

/**
 * @brief 将斜坡规划向目标推进一个周期。
 *
 * 根据当前规划值和目标方向选取增减步长，将本次输出保存为下一次计算的规划值。
 *
 * @param slope 斜坡结构体指针
 */
void Slope_TIM_Calculate_PeriodElapsedCallback(Struct_Slope* slope)
{
    if (slope == NULL)
    {
        return;
    }

    // 规划为当前真实值优先的额外逻辑
    if (slope->Slope_First == Slope_First_REAL)
    {
        if ((slope->Target >= slope->Now_Real && slope->Now_Real >= slope->Now_Planning) ||
            (slope->Target <= slope->Now_Real && slope->Now_Real <= slope->Now_Planning))
        {
            slope->Out = slope->Now_Real;
        }
    }
    if (slope->Now_Planning > 0.0f)
    {
        if (slope->Target > slope->Now_Planning)
        {
            // 正向加速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Increase_Value)
            {
                slope->Out += slope->Increase_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
        else if (slope->Target < slope->Now_Planning)
        {
            // 正向减速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Decrease_Value)
            {
                slope->Out -= slope->Decrease_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
    }
    else if (slope->Now_Planning < 0.0f)
    {
        if (slope->Target < slope->Now_Planning)
        {
            // 反向加速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Increase_Value)
            {
                slope->Out -= slope->Increase_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
        else if (slope->Target > slope->Now_Planning)
        {
            // 反向减速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Decrease_Value)
            {
                slope->Out += slope->Decrease_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
    }
    else
    {
        if (slope->Target > slope->Now_Planning)
        {
            // 0值正加速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Increase_Value)
            {
                slope->Out += slope->Increase_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
        else if (slope->Target < slope->Now_Planning)
        {
            // 0值负加速
            if (fabsf(slope->Now_Planning - slope->Target) > slope->Increase_Value)
            {
                slope->Out -= slope->Increase_Value;
            }
            else
            {
                slope->Out = slope->Target;
            }
        }
    }

    slope->Now_Planning = slope->Out;
}

