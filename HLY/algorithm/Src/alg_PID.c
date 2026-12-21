/**
 * @file alg_PID.c
 * @brief 带前馈、连续死区和积分管理功能的 PID 控制实现。
 * @author YLING
 * @date 2026/12/20
 *
 * 完成比例、积分、微分和前馈计算，支持普通或连续死区、变速积分、积分分离及限幅。
 * 调用方设置目标值与测量值后按固定周期执行计算，实际调用间隔应与 D_T 配置一致。
 */

#include "alg_PID.h"

/**
 * @brief 初始化 PID 增益、周期、限幅和误差处理选项。
 *
 * 清零目标、反馈、积分及历史输出。d_t 为正数，单位为 s，应与实际计算周期一致。
 *
 * @param pid PID 结构体指针
 * @param k_p 比例系数
 * @param k_i 积分系数
 * @param k_d 微分系数
 * @param k_f 前馈系数
 * @param i_out_max 积分限幅（0为不限）
 * @param out_max 输出限幅（0为不限）
 * @param d_t PID 周期（秒）
 * @param dead_zone 死区，误差绝对值低于此值视为0
 * @param dead_zone_continuous 是否开启连续死区
 * @param i_variable_a 变速积分的全速区间上限 A。
 * @param i_variable_b 积分倍率从 1 降至 0 的过渡区间宽度 B。
 * @param i_separate_threshold 积分分离阈值（0为不启用）
 * @param d_first 是否微分先行（Enum_PID_D_First）
 */
void PID_Init(Struct_PID *pid, float k_p, float k_i, float k_d, float k_f, float i_out_max,float out_max,
              float d_t,float dead_zone, Enum_PID_Dead_Zone_Continuous dead_zone_continuous,
              float i_variable_a, float i_variable_b, float i_separate_threshold, Enum_PID_D_First d_first)
{
    //初始化内部变量为0
    pid->Pre_Now = 0.0f;
    pid->Pre_Target = 0.0f;
    pid->Pre_Out = 0.0f;
    pid->Pre_Error = 0.0f;
    pid->Out = 0.0f;
    pid->I_Error = 0.0f;
    pid->Target = 0.0f;
    pid->Now = 0.0f;

    //赋值配置参数
    pid->K_P = k_p;
    pid->K_I = k_i;
    pid->K_D = k_d;
    pid->K_F = k_f;
    pid->I_Out_Max = i_out_max;
    pid->Out_Max = out_max;
    pid->D_T = d_t;
    pid->Dead_Zone = dead_zone;
    pid->Dead_Zone_Continuous = dead_zone_continuous;
    pid->I_Variable_Speed_A = i_variable_a;
    pid->I_Variable_Speed_B = i_variable_b;
    pid->I_Separate_Threshold = i_separate_threshold;
    pid->D_First = d_first;
}

/**
 * @brief 读取 PID 累积的积分误差。
 *
 * 返回积分状态 I_Error，乘以 K_I 后才是积分项对输出的贡献。
 *
 * @param pid PID 结构体指针
 * @return 积分值
 */
float PID_Get_I_Error(Struct_PID *pid)
{
    return pid->I_Error;
}

/**
 * @brief 读取 PID 最近一次计算的控制量。
 *
 * 返回经过输出限幅处理的 Out。修改目标或反馈后，需执行周期计算才能得到新结果。
 *
 * @param pid PID 结构体指针
 * @return 输出值
 */
float PID_Get_Out(Struct_PID *pid)
{
    return pid->Out;
}

/**
 * @brief 设置 PID 比例增益。
 *
 * 下一周期将该增益乘以经过死区处理的误差，得到比例输出。
 *
 * @param pid PID 结构体指针
 * @param k_p 比例系数
 */
void PID_Set_K_P(Struct_PID *pid, float k_p)
{
    pid->K_P = k_p;
}

/**
 * @brief 设置 PID 积分增益。
 *
 * 下一周期若增益绝对值不超过 FLT_EPSILON，控制器会清零积分状态和积分输出。
 *
 * @param pid PID 结构体指针
 * @param k_i 积分系数
 */
void PID_Set_K_I(Struct_PID *pid, float k_i)
{
    pid->K_I = k_i;
}

/**
 * @brief 设置 PID 微分增益。
 *
 * 普通模式使用误差变化率，微分先行模式使用测量值变化率的相反数。
 *
 * @param pid PID 结构体指针
 * @param k_d 微分系数
 */
void PID_Set_K_D(Struct_PID *pid, float k_d)
{
    pid->K_D = k_d;
}

/**
 * @brief 设置 PID 的目标变化率前馈增益。
 *
 * 前馈量由相邻两次目标值之差除以周期后乘以该增益得到。
 *
 * @param pid PID 结构体指针
 * @param k_f 前馈系数
 */
void PID_Set_K_F(Struct_PID *pid, float k_f)
{
    pid->K_F = k_f;
}

/**
 * @brief 设置积分项输出的绝对值上限。
 *
 * 正数限制积分输出幅值，0 关闭积分限幅。计算时控制器按积分增益换算积分误差上限。
 *
 * @param pid PID 结构体指针
 * @param i_out_max 积分限幅（0为不限）
 */
void PID_Set_I_Out_Max(Struct_PID *pid, float i_out_max)
{
    pid->I_Out_Max = i_out_max;
}

/**
 * @brief 设置 PID 总输出的绝对值上限。
 *
 * 正数对各项之和施加对称限幅，0 关闭总输出限幅。
 *
 * @param pid PID 结构体指针
 * @param out_max 输出限幅（0为不限）
 */
void PID_Set_Out_Max(Struct_PID *pid, float out_max)
{
    pid->Out_Max = out_max;
}

/**
 * @brief 设置变速积分的全速区间上限 A。
 *
 * 误差绝对值不超过 A 时积分倍率为 1。A 和 B 均不大于零时关闭变速积分。
 *
 * @param pid PID 结构体指针
 * @param i_variable_a 变速积分的全速区间上限 A。
 */
void PID_Set_I_Variable_Speed_A(Struct_PID *pid, float i_variable_a)
{
    pid->I_Variable_Speed_A = i_variable_a;
}

/**
 * @brief 设置变速积分的过渡区间宽度 B。
 *
 * B 为正时，误差绝对值从 A 增至 A + B 的过程中，积分倍率由 1 线性降至 0。
 *
 * @param pid PID 结构体指针
 * @param i_variable_b 积分倍率从 1 降至 0 的过渡区间宽度 B。
 */
void PID_Set_I_Variable_Speed_B(Struct_PID *pid, float i_variable_b)
{
    pid->I_Variable_Speed_B = i_variable_b;
}

/**
 * @brief 设置积分分离阈值。
 *
 * 阈值为正且误差绝对值超过阈值时清零积分，阈值不大于零时关闭积分分离。
 *
 * @param pid PID 结构体指针
 * @param i_separate_threshold 积分分离阈值（>=0，0为不启用）
 */
void PID_Set_I_Separate_Threshold(Struct_PID *pid, float i_separate_threshold)
{
    pid->I_Separate_Threshold = i_separate_threshold;
}

/**
 * @brief 写入 PID 本周期的目标值。
 *
 * 目标值应与测量值使用相同单位。周期计算还会用相邻目标之差求前馈量。
 *
 * @param pid PID 结构体指针
 * @param target 目标值
 */
void PID_Set_Target(Struct_PID *pid, float target)
{
    pid->Target = target;
}

/**
 * @brief 写入 PID 本周期的测量值。
 *
 * 周期计算以目标值减去测量值得到原始误差，微分先行模式还会使用测量值的变化量。
 *
 * @param pid PID 结构体指针
 * @param now 当前值
 */
void PID_Set_Now(Struct_PID *pid, float now)
{
    pid->Now = now;
}

/**
 * @brief 直接写入 PID 的积分误差。
 *
 * 写入的是乘以积分增益前的累积量，可单独将其置零并保留其他历史状态。
 *
 * @param pid PID 结构体指针
 * @param error 积分误差值
 */
void PID_Set_I_Error(Struct_PID *pid, float error)
{
    pid->I_Error = error;
}

/**
 * @brief 清除 PID 的积分、输出与误差历史。
 *
 * 用当前目标和反馈同步各自的历史值，非有限值按零处理。原有增益和限幅配置保持不变。
 */
void PID_Reset(Struct_PID *pid)
{
    if (pid == NULL) return;
    pid->I_Error = pid->Out = pid->Pre_Out = pid->Pre_Error = 0.0f;
    pid->Pre_Target = isfinite(pid->Target) ? pid->Target : 0.0f;
    pid->Pre_Now = isfinite(pid->Now) ? pid->Now : 0.0f;
}

/**
 * @brief 执行一次 PID 调节并保存控制输出。
 *
 * 按 D_T 周期更新比例、积分、微分和前馈项。成功返回 1，空指针、参数校验失败或计算结果异常时返回 0。
 *
 * @param pid PID 结构体指针
 * @return 1 表示输出已更新，0 表示本次调节失败。
 */
uint8_t PID_TIM_Adjust_PeriodElapsedCallback(Struct_PID *pid)
{
    //P输出
    float p_out = 0.0f;
    //I输出
    float i_out = 0.0f;
    //D输出
    float d_out = 0.0f;
    //F输出
    float f_out = 0.0f;
    //原始误差
    float raw_error = 0.0f;
    //误差
    float error = 0.0f;
    //绝对值误差
    float abs_error = 0.0f;
    //线性变速积分
    float speed_ratio = 0.0f;

    if (pid == NULL) return 0U;
    if (!isfinite(pid->D_T) || pid->D_T <= 0.0f || !isfinite(pid->Target) || !isfinite(pid->Now) ||
        !isfinite(pid->K_P) || !isfinite(pid->K_I) || !isfinite(pid->K_D) || !isfinite(pid->K_F) ||
        !isfinite(pid->Dead_Zone) || !isfinite(pid->Out_Max) || pid->Out_Max < 0.0f ||
        !isfinite(pid->I_Out_Max) || pid->I_Out_Max < 0.0f || !isfinite(pid->I_Variable_Speed_A) ||
        !isfinite(pid->I_Variable_Speed_B) || !isfinite(pid->I_Separate_Threshold))
    {
        PID_Reset(pid);
        return 0U;
    }

    raw_error = pid->Target - pid->Now;
    error = raw_error;
    abs_error = MATH_ABS(error);

    //判断死区
    if (pid->Dead_Zone_Continuous == PID_Dead_Zone_Continuous_Disable)
    {
        if (abs_error < pid->Dead_Zone)
        {
            error = 0.0f;
            abs_error = 0.0f;
        }
    }
    else
    {
        if (raw_error > pid->Dead_Zone)
        {
            error = raw_error - pid->Dead_Zone;
        }
        else if (raw_error < -pid->Dead_Zone)
        {
            error = raw_error + pid->Dead_Zone;
        }
        else
        {
            error = 0.0f;
        }

        abs_error = fabsf(error);
    }

    //——————————————————————————————————————————计算P————————————————————————————————————————————————————
    p_out = pid->K_P * error;

    //——————————————————————————————————————————计算I————————————————————————————————————————————————————
    //计算变速积分比例
    if (pid->I_Variable_Speed_A <= 0.0f && pid->I_Variable_Speed_B <= 0.0f)
    {
        //非变速积分
        speed_ratio = 1.0f;
    }
    else if (abs_error <= pid->I_Variable_Speed_A)
    {
        // 小误差，正常积分
        speed_ratio = 1.0f;
    }
    else if (pid->I_Variable_Speed_B > 0.0f && abs_error < pid->I_Variable_Speed_A + pid->I_Variable_Speed_B)
    {
        // A～A+B 之间，积分速度线性减小
        speed_ratio = 1.0f - (abs_error - pid->I_Variable_Speed_A) / pid->I_Variable_Speed_B;
    }
    else
    {
        // 误差大于A+B，停止积分
        speed_ratio = 0.0f;
    }

    // 防止异常参数使比例超出 0～1
    MATH_CONSTRAIN(&speed_ratio, 0.0f, 1.0f);

    //积分限幅
    // Ki 为 0 时不计算积分，避免积分限幅除零
    if (fabsf(pid->K_I) <= FLT_EPSILON)
    {
        pid->I_Error = 0.0f;
        i_out = 0.0f;
    }
    else
    {
        // 判断是否允许累加积分
        if (pid->I_Separate_Threshold <= 0.0f)
        {
            // 未启用积分分离
            pid->I_Error += speed_ratio * pid->D_T * error;
        }
        else if (abs_error <= pid->I_Separate_Threshold)
        {
            // 小误差区间允许积分
            pid->I_Error += speed_ratio * pid->D_T * error;
        }
        else
        {
            // 大误差时清除历史积分，保证积分项不再参与输出
            pid->I_Error = 0.0f;
        }

        // 必须在积分累加之后限幅
        if (pid->I_Out_Max > 0.0f)
        {
            float i_error_max = pid->I_Out_Max / fabsf(pid->K_I);

            MATH_CONSTRAIN(&pid->I_Error, -i_error_max, i_error_max);
        }

        i_out = pid->K_I * pid->I_Error;
    }

    //——————————————————————————————————————————计算D项——————————————————————————————————————————————————
    if (pid->D_First == PID_D_First_Disable)
    {
        //微分先行失能，对误差进行微分
        d_out = pid->K_D * (error - pid->Pre_Error) / pid->D_T;
    }
    else
    {
        //微分先行使能，对测量值进行微分
        d_out = -pid->K_D * (pid->Now - pid->Pre_Now) / pid->D_T;
    }

    //计算前馈
    f_out = (pid->Target - pid->Pre_Target) / pid->D_T * pid->K_F;

    //计算总共的输出
    pid->Out = p_out + i_out + d_out + f_out;
    if (!isfinite(pid->Out) || !isfinite(pid->I_Error))
    {
        PID_Reset(pid);
        return 0U;
    }

    //输出限幅
    if (pid->Out_Max != 0.0f)
    {
        MATH_CONSTRAIN(&(pid->Out), -pid->Out_Max, pid->Out_Max);
    }

    //为下一次的循环准备
    pid->Pre_Now = pid->Now;
    pid->Pre_Target = pid->Target;
    pid->Pre_Out = pid->Out;
    pid->Pre_Error = error;
    return 1U;
}
