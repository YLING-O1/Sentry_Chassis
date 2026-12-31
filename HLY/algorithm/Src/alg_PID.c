/**
 * @file alg_PID.c
 * @brief 带前馈、连续死区和积分管理功能的 PID 控制实现
 * @author YLING
 * @date 2026/12/20
 *
 * 完成比例、积分、微分和前馈计算，支持普通或连续死区、变速积分、积分分离及限幅
 * 调用方设置目标值与测量值后按固定周期执行计算，实际调用间隔应与 D_T 配置一致
 */

#include "alg_PID.h"

/**
 * @brief 限制积分输出并反算累计误差
 *
 * 调用时 K_I 须非零。按限幅后的输出同步 I_Error，必要时通过指针返回实际积分输出
 *
 * @param pid PID结构体指针（需保证非 NULL 且 pid->K_I 有限且非零）
 * @param target_i_out 目标积分输出值
 * @param actual_i_out 输出参数，返回最终生效的积分输出值（允许为 NULL）
 */
static void PID_Clamp_I_Out_And_Sync_Error(Struct_PID *pid, float target_i_out, float *actual_i_out)
{
    float clamped_i_out = target_i_out;

    if (isnan(clamped_i_out))
    {
        if (actual_i_out != NULL)
        {
            *actual_i_out = clamped_i_out;
        }
        return;
    }

    if (isfinite(pid->I_Out_Max) && pid->I_Out_Max > 0.0f)
    {
        MATH_CONSTRAIN(&clamped_i_out, -pid->I_Out_Max, pid->I_Out_Max);
    }

    float synced_i_error = clamped_i_out / pid->K_I;
    if (!isfinite(synced_i_error))
    {
        uint8_t positive_error = ((clamped_i_out >= 0.0f) == (pid->K_I > 0.0f)) ? 1U : 0U;
        synced_i_error = positive_error ? FLT_MAX : -FLT_MAX;
        clamped_i_out = pid->K_I * synced_i_error;
    }

    pid->I_Error = synced_i_error;
    if (actual_i_out != NULL)
    {
        *actual_i_out = clamped_i_out;
    }
}

/**
 * @brief 初始化 PID 参数与控制状态
 *
 * 计算周期 d_t 以秒为单位，应与实际调度周期一致
 * 清空积分与历史值，默认关闭微分和前馈滤波
 *
 * @param pid PID结构体指针
 * @param k_p 比例系数
 * @param k_i 积分系数
 * @param k_d 微分系数
 * @param k_f 目标值微分（速度）前馈系数，f_out = K_F * (Target - Pre_Target) / D_T
 * @param i_out_max 积分限幅（>=0，0为不限）
 * @param out_max 输出限幅（>=0，0为不限；启用时自动开启条件积分抗饱和）
 * @param d_t PID周期（秒，必须 > 0）
 * @param dead_zone 死区（>=0），原始误差绝对值不大于此值时视为 0
 * @param dead_zone_continuous 是否开启连续死区
 * @param i_variable_a 变速积分定速内段阈值A（>=0，仅在 B > 0 时生效）
 * @param i_variable_b 变速积分变速区间B（>=0，0为不启用变速积分）
 * @param i_separate_threshold 积分分离阈值（>=0，0为不启用；大误差冻结同向积分并允许反向消积分）
 * @param d_first 是否微分先行（Enum_PID_D_First）
 */
void PID_Init(Struct_PID *pid, float k_p, float k_i, float k_d, float k_f, float i_out_max,float out_max,
              float d_t,float dead_zone, Enum_PID_Dead_Zone_Continuous dead_zone_continuous,
              float i_variable_a, float i_variable_b, float i_separate_threshold, Enum_PID_D_First d_first)
{
    if (pid == NULL)
    {
        return;
    }

    //初始化内部变量为0
    pid->Pre_Now = 0.0f;
    pid->Pre_Target = 0.0f;
    pid->Pre_Out = 0.0f;
    pid->Pre_Error = 0.0f;
    pid->Pre_D_Out = 0.0f;
    pid->Pre_F_Out = 0.0f;
    pid->History_Valid = 0U;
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
    pid->D_Filter_Tau = 0.0f;
    pid->F_Filter_Tau = 0.0f;
}

/**
 * @brief 读取 PID 累计积分误差
 *
 * 返回尚未乘以 K_I 的 I_Error，空指针时返回零
 *
 * @param pid PID结构体指针
 * @return 积分值（pid 为 NULL 时返回 0.0f）
 */
float PID_Get_I_Error(Struct_PID *pid)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    return pid->I_Error;
}

/**
 * @brief 读取 PID 控制输出
 *
 * 返回上次计算保存在 Out 中的结果，复位后或传入空指针时返回零
 *
 * @param pid PID结构体指针
 * @return 输出值（pid 为 NULL 时返回 0.0f）
 */
float PID_Get_Out(Struct_PID *pid)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    return pid->Out;
}

/**
 * @brief 设置 PID 比例系数
 *
 * 下次计算时，比例项使用经过死区处理的误差
 *
 * @param pid PID结构体指针
 * @param k_p 比例系数
 */
void PID_Set_K_P(Struct_PID *pid, float k_p)
{
    if (pid == NULL)
    {
        return;
    }
    pid->K_P = k_p;
}

/**
 * @brief 更新 PID 积分系数
 *
 * 当新旧系数均为有限非零值且原积分输出有效时，按新系数反算积分误差并应用限幅
 *
 * @param pid PID结构体指针
 * @param k_i 积分系数
 */
void PID_Set_K_I(Struct_PID *pid, float k_i)
{
    if (pid == NULL)
    {
        return;
    }

    float old_ki = pid->K_I;
    pid->K_I = k_i;

    if (isfinite(old_ki) && isfinite(k_i) && isfinite(pid->I_Error) &&
        old_ki != 0.0f && k_i != 0.0f)
    {
        float old_i_out = old_ki * pid->I_Error;
        if (isfinite(old_i_out))
        {
            PID_Clamp_I_Out_And_Sync_Error(pid, old_i_out, NULL);
        }
    }
}

/**
 * @brief 设置 PID 微分系数
 *
 * 普通模式使用误差变化率，启用微分先行后使用测量值变化率的相反数
 *
 * @param pid PID结构体指针
 * @param k_d 微分系数
 */
void PID_Set_K_D(Struct_PID *pid, float k_d)
{
    if (pid == NULL)
    {
        return;
    }
    pid->K_D = k_d;
}

/**
 * @brief 设置目标变化率的前馈系数
 *
 * 前馈项由相邻两次目标值之差与计算周期求得，系数为零时关闭
 *
 * @param pid PID结构体指针
 * @param k_f 前馈系数，f_out = K_F * (Target - Pre_Target) / D_T
 */
void PID_Set_K_F(Struct_PID *pid, float k_f)
{
    if (pid == NULL)
    {
        return;
    }
    pid->K_F = k_f;
}

/**
 * @brief 设置积分输出的幅值上限
 *
 * 正值对积分项做对称限幅，设为零时关闭该项限幅
 *
 * @param pid PID结构体指针
 * @param i_out_max 积分限幅（>=0，0为不限）
 */
void PID_Set_I_Out_Max(Struct_PID *pid, float i_out_max)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Out_Max = i_out_max;
}

/**
 * @brief 设置 PID 总输出的幅值上限
 *
 * 正值限制最终输出并约束使饱和加重的积分增量，设为零时关闭
 *
 * @param pid PID结构体指针
 * @param out_max 输出限幅（>=0，0为不限）
 */
void PID_Set_Out_Max(Struct_PID *pid, float out_max)
{
    if (pid == NULL)
    {
        return;
    }
    pid->Out_Max = out_max;
}

/**
 * @brief 设置变速积分的全速区间阈值 A
 *
 * 启用变速积分时，原始误差绝对值不大于 A 的区间使用完整积分增量
 *
 * @param pid PID结构体指针
 * @param i_variable_a 阈值A（>=0）
 */
void PID_Set_I_Variable_Speed_A(Struct_PID *pid, float i_variable_a)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Variable_Speed_A = i_variable_a;
}

/**
 * @brief 设置变速积分的过渡区间宽度 B
 *
 * B 为正时，积分比例从误差幅值 A 到 A + B 线性降至零。B 为零时关闭变速积分
 *
 * @param pid PID结构体指针
 * @param i_variable_b 变速区间B（>=0，0为不启用）
 */
void PID_Set_I_Variable_Speed_B(Struct_PID *pid, float i_variable_b)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Variable_Speed_B = i_variable_b;
}

/**
 * @brief 设置积分分离阈值
 *
 * 误差幅值超过正阈值时只允许消减已有积分，设为零时关闭积分分离
 *
 * @param pid PID结构体指针
 * @param i_separate_threshold 积分分离阈值（>=0，0为不启用）
 */
void PID_Set_I_Separate_Threshold(Struct_PID *pid, float i_separate_threshold)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Separate_Threshold = i_separate_threshold;
}

/**
 * @brief 设置微分项低通滤波时间常数
 *
 * 单位为 s。正值与 D_T 共同决定一阶滤波权重，零表示直接使用本周期微分值
 *
 * @param pid PID结构体指针
 * @param d_filter_tau 滤波时间常数（>=0，单位：秒）
 */
void PID_Set_D_Filter_Tau(Struct_PID *pid, float d_filter_tau)
{
    if (pid == NULL)
    {
        return;
    }
    pid->D_Filter_Tau = d_filter_tau;
}

/**
 * @brief 设置前馈项低通滤波时间常数
 *
 * 单位为 s。正值用于平滑目标变化率产生的前馈，零表示关闭滤波
 *
 * @param pid PID结构体指针
 * @param f_filter_tau 滤波时间常数（>=0，单位：秒）
 */
void PID_Set_F_Filter_Tau(Struct_PID *pid, float f_filter_tau)
{
    if (pid == NULL)
    {
        return;
    }
    pid->F_Filter_Tau = f_filter_tau;
}

/**
 * @brief 写入 PID 目标值
 *
 * 在周期计算前更新，目标与测量值应使用同一单位
 *
 * @param pid PID结构体指针
 * @param target 目标值
 */
void PID_Set_Target(Struct_PID *pid, float target)
{
    if (pid == NULL)
    {
        return;
    }
    pid->Target = target;
}

/**
 * @brief 写入 PID 当前测量值
 *
 * 在周期计算前更新，启用微分先行时还会使用相邻采样值之差
 *
 * @param pid PID结构体指针
 * @param now 当前值
 */
void PID_Set_Now(Struct_PID *pid, float now)
{
    if (pid == NULL)
    {
        return;
    }
    pid->Now = now;
}

/**
 * @brief 手动设置累计积分误差
 *
 * 直接写入 I_Error，可传入零清除累计误差。积分输出在下次计算时更新
 *
 * @param pid PID结构体指针
 * @param error 积分误差值
 */
void PID_Set_I_Error(Struct_PID *pid, float error)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Error = error;
}

/**
 * @brief 复位 PID 积分、输出和历史状态
 *
 * 保留控制参数和当前输入，恢复后的首个周期跳过微分项与前馈项
 */
void PID_Reset(Struct_PID *pid)
{
    if (pid == NULL)
    {
        return;
    }
    pid->I_Error = 0.0f;
    pid->Out = 0.0f;
    pid->Pre_Out = 0.0f;
    pid->Pre_Error = 0.0f;
    pid->Pre_D_Out = 0.0f;
    pid->Pre_F_Out = 0.0f;
    pid->History_Valid = 0U;
    pid->Pre_Target = isfinite(pid->Target) ? pid->Target : 0.0f;
    pid->Pre_Now = isfinite(pid->Now) ? pid->Now : 0.0f;
}

/**
 * @brief 按设定周期计算 PID 和前馈输出
 *
 * 按 D_T 设定的周期更新控制量，首次调用和复位后的首个周期跳过微分项与前馈项
 * 变速积分与积分分离均以原始误差绝对值 |Target - Now| 为判断依据
 *
 * @param pid PID结构体指针
 * @return uint8_t 参数合法且运算未溢出返回 1，非法输入或溢出清零后返回 0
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
    //原始误差绝对值
    float abs_raw_error = 0.0f;
    //经死区处理后的误差
    float error = 0.0f;
    //线性变速积分比例
    float speed_ratio = 1.0f;

    if (pid == NULL)
    {
        return 0U;
    }
    if (!isfinite(pid->D_T) || pid->D_T <= 0.0f ||
        !isfinite(pid->Target) || !isfinite(pid->Now) ||
        !isfinite(pid->K_P) || !isfinite(pid->K_I) || !isfinite(pid->K_D) || !isfinite(pid->K_F) ||
        !isfinite(pid->Dead_Zone) || pid->Dead_Zone < 0.0f ||
        !isfinite(pid->Out_Max) || pid->Out_Max < 0.0f ||
        !isfinite(pid->I_Out_Max) || pid->I_Out_Max < 0.0f ||
        !isfinite(pid->I_Variable_Speed_A) || pid->I_Variable_Speed_A < 0.0f ||
        !isfinite(pid->I_Variable_Speed_B) || pid->I_Variable_Speed_B < 0.0f ||
        !isfinite(pid->I_Separate_Threshold) || pid->I_Separate_Threshold < 0.0f ||
        !isfinite(pid->D_Filter_Tau) || pid->D_Filter_Tau < 0.0f ||
        !isfinite(pid->F_Filter_Tau) || pid->F_Filter_Tau < 0.0f ||
        !isfinite(pid->I_Error) ||
        (pid->Dead_Zone_Continuous != PID_Dead_Zone_Continuous_Disable &&
         pid->Dead_Zone_Continuous != PID_Dead_Zone_Continuous_Enable) ||
        (pid->D_First != PID_D_First_Disable &&
         pid->D_First != PID_D_First_Enable) ||
        (pid->History_Valid != 0U && pid->History_Valid != 1U) ||
        (pid->History_Valid != 0U &&
        (!isfinite(pid->Pre_Now) || !isfinite(pid->Pre_Target) ||
         !isfinite(pid->Pre_Error) || !isfinite(pid->Pre_D_Out) || !isfinite(pid->Pre_F_Out))))
    {
        PID_Reset(pid);
        return 0U;
    }

    raw_error = pid->Target - pid->Now;
    if (!isfinite(raw_error))
    {
        PID_Reset(pid);
        return 0U;
    }

    abs_raw_error = fabsf(raw_error);
    error = raw_error;

    //判断死区（普通与连续死区边界统一为 |raw_error| <= Dead_Zone）
    if (pid->Dead_Zone > 0.0f)
    {
        if (abs_raw_error <= pid->Dead_Zone)
        {
            error = 0.0f;
        }
        else if (pid->Dead_Zone_Continuous == PID_Dead_Zone_Continuous_Enable)
        {
            error = (raw_error > 0.0f) ? (raw_error - pid->Dead_Zone) : (raw_error + pid->Dead_Zone);
        }
    }

    //——————————————————————————————————————————计算P项——————————————————————————————————————————————————
    p_out = pid->K_P * error;

    //——————————————————————————————————————————计算D项——————————————————————————————————————————————————
    if (pid->History_Valid == 0U || pid->K_D == 0.0f)
    {
        d_out = 0.0f;
    }
    else
    {
        float raw_d_out = 0.0f;
        if (pid->D_First == PID_D_First_Disable)
        {
            //微分先行失能：使用原始误差求导避免普通死区边界跳变，死区内不输出误差微分
            if (!(pid->Dead_Zone > 0.0f && abs_raw_error <= pid->Dead_Zone))
            {
                raw_d_out = pid->K_D * (raw_error - pid->Pre_Error) / pid->D_T;
            }
        }
        else
        {
            //微分先行使能：对测量值进行微分
            raw_d_out = -pid->K_D * (pid->Now - pid->Pre_Now) / pid->D_T;
        }

        if (pid->D_Filter_Tau > 0.0f)
        {
            float alpha = pid->D_T / (pid->D_Filter_Tau + pid->D_T);
            d_out = pid->Pre_D_Out + alpha * (raw_d_out - pid->Pre_D_Out);
        }
        else
        {
            d_out = raw_d_out;
        }
    }

    //——————————————————————————————————————————计算前馈F项——————————————————————————————————————————————
    if (pid->History_Valid == 0U || pid->K_F == 0.0f)
    {
        f_out = 0.0f;
    }
    else
    {
        float raw_f_out = (pid->Target - pid->Pre_Target) / pid->D_T * pid->K_F;
        if (pid->F_Filter_Tau > 0.0f)
        {
            float alpha = pid->D_T / (pid->F_Filter_Tau + pid->D_T);
            f_out = pid->Pre_F_Out + alpha * (raw_f_out - pid->Pre_F_Out);
        }
        else
        {
            f_out = raw_f_out;
        }
    }

    //——————————————————————————————————————————计算I项——————————————————————————————————————————————————
    //计算变速积分比例（按原始误差绝对值判断；I_Variable_Speed_B == 0 时不启用变速积分）
    if (pid->I_Variable_Speed_B == 0.0f)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_raw_error <= pid->I_Variable_Speed_A)
    {
        //小误差，正常积分
        speed_ratio = 1.0f;
    }
    else if ((abs_raw_error - pid->I_Variable_Speed_A) < pid->I_Variable_Speed_B)
    {
        //A ~ A+B 之间，积分速度线性减小
        speed_ratio = 1.0f - (abs_raw_error - pid->I_Variable_Speed_A) / pid->I_Variable_Speed_B;
    }
    else
    {
        //误差大于等于 A+B，停止积分
        speed_ratio = 0.0f;
    }
    MATH_CONSTRAIN(&speed_ratio, 0.0f, 1.0f);

    if (pid->K_I == 0.0f)
    {
        pid->I_Error = 0.0f;
        i_out = 0.0f;
    }
    else
    {
        float prev_i_error = pid->I_Error;
        float prev_i_out = pid->K_I * prev_i_error;
        if (pid->I_Out_Max > 0.0f && (!isfinite(prev_i_out) || fabsf(prev_i_out) > pid->I_Out_Max))
        {
            PID_Clamp_I_Out_And_Sync_Error(pid, prev_i_out, &prev_i_out);
            prev_i_error = pid->I_Error;
        }

        float i_delta = speed_ratio * pid->D_T * error;
        float next_i_error = prev_i_error;

        if (pid->I_Separate_Threshold == 0.0f || abs_raw_error <= pid->I_Separate_Threshold)
        {
            //未启用积分分离或小误差区间：正常积分
            next_i_error = prev_i_error + i_delta;
        }
        else
        {
            //大误差区间：冻结同方向积分，允许反向消积分（不越过 0 形成新的同向积分）
            if (prev_i_error > 0.0f && i_delta < 0.0f)
            {
                next_i_error = prev_i_error + i_delta;
                if (next_i_error < 0.0f)
                {
                    next_i_error = 0.0f;
                }
            }
            else if (prev_i_error < 0.0f && i_delta > 0.0f)
            {
                next_i_error = prev_i_error + i_delta;
                if (next_i_error > 0.0f)
                {
                    next_i_error = 0.0f;
                }
            }
        }

        //积分限幅（先计算积分输出再限幅，避免小 K_I 误清零及除法溢出）
        float candidate_i_out = pid->K_I * next_i_error;
        if (pid->I_Out_Max > 0.0f && (!isfinite(candidate_i_out) || fabsf(candidate_i_out) > pid->I_Out_Max))
        {
            PID_Clamp_I_Out_And_Sync_Error(pid, candidate_i_out, &candidate_i_out);
            next_i_error = pid->I_Error;
        }

        //输出饱和抗积分饱和（条件积分：仅阻止继续推向饱和方向的积分累加）
        float non_i_out = p_out + d_out + f_out;
        if (pid->Out_Max > 0.0f && isfinite(non_i_out) && isfinite(prev_i_out) && isfinite(candidate_i_out))
        {
            float raw_out = non_i_out + candidate_i_out;
            float delta_i_out = candidate_i_out - prev_i_out;

            if (raw_out > pid->Out_Max && delta_i_out > 0.0f)
            {
                float max_allowed_i_out = pid->Out_Max - non_i_out;
                if (prev_i_out >= max_allowed_i_out)
                {
                    pid->I_Error = prev_i_error;
                    i_out = prev_i_out;
                }
                else
                {
                    PID_Clamp_I_Out_And_Sync_Error(pid, max_allowed_i_out, &i_out);
                }
            }
            else if (raw_out < -pid->Out_Max && delta_i_out < 0.0f)
            {
                float min_allowed_i_out = -pid->Out_Max - non_i_out;
                if (prev_i_out <= min_allowed_i_out)
                {
                    pid->I_Error = prev_i_error;
                    i_out = prev_i_out;
                }
                else
                {
                    PID_Clamp_I_Out_And_Sync_Error(pid, min_allowed_i_out, &i_out);
                }
            }
            else
            {
                pid->I_Error = next_i_error;
                i_out = candidate_i_out;
            }
        }
        else
        {
            pid->I_Error = next_i_error;
            i_out = candidate_i_out;
        }
    }

    //计算总共的输出
    pid->Out = p_out + i_out + d_out + f_out;
    if (!isfinite(pid->Out) || !isfinite(pid->I_Error))
    {
        PID_Reset(pid);
        return 0U;
    }

    //输出限幅
    if (pid->Out_Max > 0.0f)
    {
        MATH_CONSTRAIN(&(pid->Out), -pid->Out_Max, pid->Out_Max);
    }

    //为下一次的循环准备
    pid->Pre_Now = pid->Now;
    pid->Pre_Target = pid->Target;
    pid->Pre_Out = pid->Out;
    pid->Pre_Error = raw_error;
    pid->Pre_D_Out = d_out;
    pid->Pre_F_Out = f_out;
    pid->History_Valid = 1U;
    return 1U;
}
