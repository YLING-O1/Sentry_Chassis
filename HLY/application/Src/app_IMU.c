/**
 * @file app_IMU.c
 * @brief 底盘 BMI088 温控调度、陀螺仪零偏校正与六轴姿态解算
 * @author YLING
 * @date 2026/12/20
 *
 * 采样成功后将加速度、校正后的角速度和温度写入底盘 IMU 对象，再用 Mahony 算法更新姿态
 * 角速度用 rad/s 表示，欧拉角用 rad 表示，偏航角连续累计圈数
 */

#include "app_chassis.h"
#include "app_IMU.h"
#include <math.h>
#include "stm32g4xx_hal.h"

/* app_IMU.h 注释中实测的三轴角速度静止零偏（单位 rad/s） */
#define BMI088_GYRO_BIAS_X   (-0.002448f)
#define BMI088_GYRO_BIAS_Y   (-0.001605f)
#define BMI088_GYRO_BIAS_Z   ( 0.001793f)

/* Mahony 六轴互补滤波增益 */
#define MAHONY_TWO_KP        (2.0f * 0.5f)
#define MAHONY_TWO_KI        (2.0f * 0.005f)

Struct_BMI088_Data Chassis_BMI088_Data = {0};
bool chassis_attitude_ready = false;

bool imu_ready = false;     /* BMI088 是否初始化成功 */
bool heater_running = false;
uint32_t last_read_ms = 0U; /* 上次读取时间，单位 ms */
Enum_BMI088_Status imu_read_status = BMI088_NOT_INITIALIZED;

/* 四元数与多圈 Yaw 解缠状态 */
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;
static uint8_t ahrs_inited = 0U;
static float prev_single_yaw = 0.0f;
static int32_t yaw_round_count = 0;

/**
 * @brief 根据底盘六轴数据更新姿态四元数和欧拉角
 *
 * dt 的单位为 s。加速度模长在 6 至 14 m/s² 之间时使用重力方向修正角速度
 * 跨越 ±π 时调整偏航圈数，将连续偏航角、俯仰角和横滚角以 rad 写回 imu
 */
static bool App_IMU_Solve_Attitude(Struct_IMU_Data *imu, float dt)
{
    float gx = imu->Gyro_X,  gy = imu->Gyro_Y,  gz = imu->Gyro_Z;
    float ax = imu->Accel_X, ay = imu->Accel_Y, az = imu->Accel_Z;
    float norm = sqrtf(ax * ax + ay * ay + az * az);

    /* 首帧必须等待有效 ~1g 重力矢量才对齐初始 Roll / Pitch，避免上电瞬态锁入错误姿态 */
    if (ahrs_inited == 0U)
    {
        if ((norm <= 6.0f) || (norm >= 14.0f))
        {
            return false;
        }

        float roll0  = atan2f(ay, az);
        float pitch0 = atan2f(-ax, sqrtf(ay * ay + az * az));
        float cr = cosf(0.5f * roll0),  sr = sinf(0.5f * roll0);
        float cp = cosf(0.5f * pitch0), sp = sinf(0.5f * pitch0);
        q0 =  cp * cr;
        q1 =  cp * sr;
        q2 =  sp * cr;
        q3 = -sp * sr;
        prev_single_yaw = 0.0f;
        yaw_round_count = 0;
        ahrs_inited = 1U;
    }

    /* 加速度幅值接近 1g 时修正水平姿态误差 */
    if ((norm > 6.0f) && (norm < 14.0f))
    {
        float inv_norm = 1.0f / norm;
        ax *= inv_norm;
        ay *= inv_norm;
        az *= inv_norm;

        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        integralFBx += MAHONY_TWO_KI * ex * dt;
        integralFBy += MAHONY_TWO_KI * ey * dt;
        integralFBz += MAHONY_TWO_KI * ez * dt;

        gx += MAHONY_TWO_KP * ex + integralFBx;
        gy += MAHONY_TWO_KP * ey + integralFBy;
        gz += MAHONY_TWO_KP * ez + integralFBz;
    }

    /* 四元数更新与归一化 */
    float half_dt = 0.5f * dt;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz) * half_dt;
    q1 += ( qa * gx + qc * gz - q3 * gy) * half_dt;
    q2 += ( qa * gy - qb * gz + q3 * gx) * half_dt;
    q3 += ( qa * gz + qb * gy - qc * gx) * half_dt;

    float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (q_norm > 0.0f)
    {
        float inv_q = 1.0f / q_norm;
        q0 *= inv_q;
        q1 *= inv_q;
        q2 *= inv_q;
        q3 *= inv_q;
    }

    /* 提取欧拉角 */
    float sin_p = 2.0f * (q0 * q2 - q1 * q3);
    if (sin_p > 1.0f)  sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;

    imu->Pitch = asinf(sin_p);
    imu->Roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

    /* 单圈 [-pi, pi] 解缠为连续多圈绝对 Yaw 角 */
    float single_yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);
    float delta_yaw = single_yaw - prev_single_yaw;
    if (delta_yaw > 3.14159265f)
    {
        yaw_round_count--;
    }
    else if (delta_yaw < -3.14159265f)
    {
        yaw_round_count++;
    }
    prev_single_yaw = single_yaw;

    imu->Yaw = single_yaw + (float)yaw_round_count * 6.28318531f;
    return true;
}

/**
 * @brief 初始化 BMI088 恒温控制并重置姿态解算状态
 *
 * 将温控初始化结果写入 imu_ready 和 heater_running，重置四元数、积分反馈、偏航圈数和采样时间基准
 *
 * @param[in] kp 比例增益（‰/℃），按当前温差（目标温度减去实测温度）调节加热占空比
 * @param[in] ki 积分增益（‰/(℃·s)），按温差的时间积分调节占空比，取 0 时关闭积分项
 * @param[in] kd 微分增益（‰·s/℃），按温差的变化率调节占空比，取 0 时关闭微分项
 * @param[in] target_c 目标温度（℃），有效范围为 -40 至 84，含两端点
 * @note GPIO、SPI1 和 HRTIM1 须先初始化；从允许系统节拍运行的前台调用
 */
void App_IMU_Init(float kp, float ki, float kd, float target_c)
{
    imu_ready = BMI088_Heater_Init(kp, ki, kd, target_c);
    heater_running = imu_ready;
    last_read_ms = HAL_GetTick();

    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    integralFBx = 0.0f; integralFBy = 0.0f; integralFBz = 0.0f;
    ahrs_inited = 0U;
    prev_single_yaw = 0.0f;
    yaw_round_count = 0;
    chassis_attitude_ready = false;
}

/**
 * @brief 在前台执行一次 BMI088 温控更新检查
 *
 * 驱动按 1.5 s 间隔测温调节，未到采样时间时返回上次状态。未启动或调节失败时返回 false
 *
 * @return 控制正常返回 true，未启动或本次更新失败返回 false
 */
bool App_IMU_Update(void)
{
    return BMI088_Heater_Update();
}

/**
 * @brief 停止 BMI088 温控并关闭加热输出
 *
 * 调用设备层停止接口清除温控 PID 状态。需要恢复温控时重新初始化
 */
void App_IMU_Stop(void)
{
    BMI088_Heater_Stop();
}

/**
 * @brief 维护温控状态并按采样间隔更新底盘 IMU 数据
 *
 * 绑定底盘 IMU 后在前台周期调用。设备就绪且距上次读取至少 2 ms 时尝试采样，成功后扣除陀螺仪零偏并解算姿态
 * 读取间隔超过 50 ms 时，本次姿态积分步长改用 2 ms
 */
void App_IMU_Data_Processing(void)
{
    if (Chassis_Config.chassis_imu == NULL)
    {
        return;
    }

    /* 维护恒温,温控故障时停止加热,但仍可继续读取传感器 */
    if (heater_running && !App_IMU_Update())
    {
        App_IMU_Stop();
        heater_running = false;
    }

    /* 每 1 ms 读取一次并更新姿态解算 */
    uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms = now_ms - last_read_ms;

    if (imu_ready && (elapsed_ms >= 1U))
    {
        last_read_ms = now_ms;
        imu_read_status = BMI088_Read(&Chassis_BMI088_Data);

        if (imu_read_status == BMI088_OK)
        {
            Struct_IMU_Data next_imu = {0};
            next_imu.Gyro_X = Chassis_BMI088_Data.gyro_x_rad_s - BMI088_GYRO_BIAS_X;
            next_imu.Gyro_Y = Chassis_BMI088_Data.gyro_y_rad_s - BMI088_GYRO_BIAS_Y;
            next_imu.Gyro_Z = Chassis_BMI088_Data.gyro_z_rad_s - BMI088_GYRO_BIAS_Z;
            next_imu.Accel_X = Chassis_BMI088_Data.accel_x_m_s2;
            next_imu.Accel_Y = Chassis_BMI088_Data.accel_y_m_s2;
            next_imu.Accel_Z = Chassis_BMI088_Data.accel_z_m_s2;
            next_imu.temperature = Chassis_BMI088_Data.temperature_c;

            float dt = (float)elapsed_ms * 0.001f;
            if (dt > 0.05f)
            {
                dt = 0.001f;
            }
            const bool solved = App_IMU_Solve_Attitude(&next_imu, dt);

            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (solved)
            {
                *Chassis_Config.chassis_imu = next_imu;
                Chassis_Config.gyro_valid = isfinite(next_imu.Gyro_Z);
                chassis_attitude_ready = true;
            }
            __set_PRIMASK(primask);
        }
        else
        {
            Chassis_Config.gyro_valid = false;
            chassis_attitude_ready = false;
        }
    }
    else if (!imu_ready)
    {
        Chassis_Config.gyro_valid = false;
    }
}
