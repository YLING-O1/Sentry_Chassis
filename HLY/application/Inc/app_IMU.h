/**
 * @file app_IMU.h
 * @brief 底盘 BMI088 温控、采样状态与姿态更新接口。
 * @author YLING
 * @date 2026/12/20
 *
 * 在 GPIO、SPI1 和 HRTIM1 初始化后，由同一前台任务维护温控与采样。目标温度单位为 ℃。
 * 静止时 X、Y、Z 轴的角速度均值依次为 −0.002448、−0.001605、+0.001793 rad/s。
 */

#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_rotation_matrix.h"
#include "dvc_BMI088.h"

#ifdef __cplusplus
extern "C" {
#endif

extern Struct_BMI088_Data Chassis_BMI088_Data;
extern bool chassis_attitude_ready;

extern bool imu_ready;     /* BMI088 是否初始化成功 */
extern bool heater_running;
extern uint32_t last_read_ms; /* 上次读取时间，单位 ms */
extern Enum_BMI088_Status imu_read_status;

/**
 * @brief 初始化 BMI088 恒温控制并重置姿态解算状态。
 *
 * 将温控初始化结果写入 imu_ready 和 heater_running，重置四元数、积分反馈、偏航圈数和采样时间基准。
 */
void App_IMU_Init(float kp, float ki, float kd, float target_c);

/**
 * @brief 在前台执行一次 BMI088 温控更新检查。
 *
 * 驱动按 1.5 s 间隔测温调节，未到采样时间时返回上次状态。未启动或调节失败时返回 false。
 */
bool App_IMU_Update(void);

/**
 * @brief 停止 BMI088 温控并关闭加热输出。
 *
 * 调用设备层停止接口清除温控 PID 状态。需要恢复温控时重新初始化。
 */
void App_IMU_Stop(void);

/**
 * @brief 维护温控状态并按采样间隔更新底盘 IMU 数据。
 *
 * 绑定底盘 IMU 后在前台周期调用。设备就绪且距上次读取至少 2 ms 时尝试采样，成功后扣除陀螺仪零偏并解算姿态。
 * 读取间隔超过 50 ms 时，本次姿态积分步长改用 2 ms。
 */
void App_IMU_Data_Processing(void);

#ifdef __cplusplus
}
#endif

#endif

