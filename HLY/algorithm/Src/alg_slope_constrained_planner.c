/**
 * @file alg_slope_constrained_planner.c
 * @brief 按增量和减量约束逐周期更新斜坡输出
 * @author YLING
 * @date 2026/12/20
 *
 * 根据规划值与目标值的相对方向选择步长，剩余差值不超过步长时直接到达目标
 * 实测值优先模式下，可用当前规划值与目标之间的实测值作为本次更新的起点
 */

#include "alg_slope_constrained_planner.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 初始化斜坡规划器
 *
 * 设置每周期增量、减量及优先模式，清零目标、实测值、规划值与输出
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
 * @brief 读取当前斜坡输出
 *
 * 返回最近一次周期更新得到的规划值，传入空指针时返回零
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
 * @brief 写入斜坡规划使用的实测值
 *
 * 实测值优先模式下，反馈位于规划值与目标之间时可作为本周期起点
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
 * @brief 设置斜坡增大幅值时的步长
 *
 * 从零起步或沿当前方向增大幅值时使用，参数表示每次更新的变化量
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
 * @brief 设置斜坡减小幅值时的步长
 *
 * 规划值向零或反方向目标移动时使用，参数表示每次更新的变化量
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
 * @brief 设置斜坡规划目标
 *
 * 目标与反馈使用相同单位，调用周期更新函数后输出才向目标移动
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
 * @brief 执行一次斜坡规划
 *
 * 按当前方向选择增量或减量，剩余差值不超过步长时直接到达目标
 * 实际变化速率由步长和调用周期共同决定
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
            slope->Now_Planning = slope->Now_Real;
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
