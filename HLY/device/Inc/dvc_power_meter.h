/**
 * @file dvc_power_meter.h
 * @brief CAN 功率计（power_meter_V3.0，INA228）底盘侧接收解码与控制接口。
 * @author YLING
 * @date 2026/12/21
 *
 * 协议约定（8 字节经典 CAN 标准数据帧，1 Mbps）：
 * 功率计每个发送周期（默认 200 Hz）按 0x401 → 0x402 → 0x403 → 0x404 顺序发送：
 *   - 0x401：D0~D3 为母线电压 bus_voltage（V），D4~D7 为电流 current（A）；
 *   - 0x402：D0~D3 为瞬时功率 power（W），D4~D7 为累计能量 energy（J）；
 *   - 0x403：D0~D3 为累计电荷 charge（C），D4~D7 为 INA228 芯片温度 die_temp（℃）；
 *   - 0x404：D0 为协议版本（当前 1）；D1 为发送序号（0~255 回绕）；
 *            D2 的 bit0=VI有效，bit1=PE有效，bit2=QT有效，bit3=ALERT告警，bit4~7保留；
 *            D3~D6 为功率计运行时间（uint32_t，ms，大端）；D7 为诊断/告警摘要字节。
 * 数据帧中的 float 为 IEEE-754 单精度小端字节序（与 STM32 内存序一致）。
 *
 * 主机 → 功率计控制帧：
 *   - 0x410：D0 为协议版本（当前 1）；D1 为命令码（0x01=清零能量/电荷累计值）；D2~D7 保留填 0。
 */

#ifndef SENTRY_CHASSIS_DVC_POWER_METER_H
#define SENTRY_CHASSIS_DVC_POWER_METER_H

#include <stdbool.h>
#include <stdint.h>
#include "drv_can.h"
#include "stm32g4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------- CAN ID 与协议常量 ------------------------------- */

#define POWER_METER_VI_ID               0x401U  /**< 电压 (V) + 电流 (A) */
#define POWER_METER_PE_ID               0x402U  /**< 功率 (W) + 能量 (J) */
#define POWER_METER_QT_ID               0x403U  /**< 电荷 (C) + 芯片温度 (℃) */
#define POWER_METER_STATUS_ID           0x404U  /**< 协议版本、序号、有效位、运行时间与诊断摘要 */
#define POWER_METER_CMD_ID              0x410U  /**< 底盘主控 → 功率计控制帧 */

#define POWER_METER_FRAME_SIZE          8U
#define POWER_METER_PROTOCOL_VERSION    1U
#define POWER_METER_TIMEOUT_MS          100U    /**< 超过此时间未收到完整帧组则判定离线 */

/* 状态帧 0x404 的 flags (D2) 位定义 */
#define POWER_METER_FLAG_VI_VALID       (1U << 0)  /**< bit0: 电压与电流有效 */
#define POWER_METER_FLAG_PE_VALID       (1U << 1)  /**< bit1: 功率与能量有效 */
#define POWER_METER_FLAG_QT_VALID       (1U << 2)  /**< bit2: 电荷与温度有效 */
#define POWER_METER_FLAG_ALERT_ACTIVE   (1U << 3)  /**< bit3: INA228 ALERT 告警有效 */

/* 状态帧 0x404 的 diag_flags (D7) 摘要位定义（与 power_meter_V3.0 dvc_ina228.h 对齐） */
#define POWER_METER_DIAG_POL            (1U << 0)  /**< 过功率告警 */
#define POWER_METER_DIAG_SHNTOL         (1U << 1)  /**< 过流(分流超限)告警 */
#define POWER_METER_DIAG_BUSOL          (1U << 2)  /**< 母线过压告警 */
#define POWER_METER_DIAG_BUSUL          (1U << 3)  /**< 母线欠压告警 */
#define POWER_METER_DIAG_TMPOL          (1U << 4)  /**< 芯片过温告警 */
#define POWER_METER_DIAG_MATHOF         (1U << 5)  /**< 算术溢出 */
#define POWER_METER_DIAG_ACCUMOF        (1U << 6)  /**< 能量或电荷累加器溢出 */
#define POWER_METER_DIAG_MEMERR         (1U << 7)  /**< 芯片内部存储校验异常 */

/* 主机控制帧 0x410 的命令码 (D1) 定义 */
#define POWER_METER_CMD_NONE            0x00U
#define POWER_METER_CMD_CLEAR_ACCUM     0x01U      /**< 清零能量与电荷累计值 */

/* ------------------------------- 数据与对象结构体 ------------------------------- */

/**
 * @brief 功率计 0x401 ~ 0x403 解码后的物理量数据。
 */
typedef struct
{
    float bus_voltage;      /**< 母线电压（V）。 */
    float current;          /**< 母线电流（A）。 */
    float power;            /**< 瞬时功率（W）。 */
    float energy;           /**< 累计能量（J）。 */
    float charge;           /**< 累计电荷（C）。 */
    float die_temp;         /**< INA228 芯片温度（℃）。 */
} Struct_Power_Meter_Data;

/**
 * @brief 功率计 0x404 状态帧解码结果。
 */
typedef struct
{
    uint32_t uptime_ms;     /**< 功率计发送状态帧时的 HAL 毫秒计数（ms）。 */
    uint8_t  version;       /**< 功率计协议版本，当前约定为 1。 */
    uint8_t  sequence;      /**< 状态帧序号，0~255 回绕。 */
    bool     vi_valid;      /**< flags bit0：电压与电流数据有效。 */
    bool     pe_valid;      /**< flags bit1：功率与能量数据有效。 */
    bool     qt_valid;      /**< flags bit2：电荷与芯片温度有效。 */
    bool     alert_active;  /**< flags bit3：INA228 ALERT 告警有效。 */
    uint8_t  diag_flags;    /**< D7 诊断/告警摘要字节。 */
} Struct_Power_Meter_Status;

/**
 * @brief 单个功率计器件的接收管理对象。
 *
 * 0x401~0x403 在接收中断中按顺序写入 staging，收齐并在 0x404 校验通过后整块提交到 data 和 status。
 */
typedef struct
{
    FDCAN_HandleTypeDef      *hfdcan;          /**< 功率计所接的 FDCAN 句柄（供下发 0x410 控制帧使用）。 */
    Struct_Power_Meter_Data   staging;         /**< 接收中断暂存区，防止跨周期拼包。 */
    uint8_t                   frame_mask;      /**< 接收顺序位图：bit0~2 依次对应 0x401~0x403。 */
    Struct_Power_Meter_Data   data;            /**< 已整块提交的测量数据。 */
    Struct_Power_Meter_Status status;          /**< 已整块提交的状态信息。 */
    volatile uint32_t         last_rx_ms;      /**< 最近一次整块提交时的本地 HAL 毫秒计数。 */
    volatile bool             rx_valid;        /**< CAN 链路是否已收到完整帧组且未超时。 */
    bool                      seq_initialized; /**< 是否已收到首包用于丢包计数统计。 */
    uint8_t                   last_seq;        /**< 上一次提交的报文序号。 */
    volatile uint32_t         rx_packet_cnt;   /**< 累计成功提交的完整帧组数。 */
    volatile uint32_t         rx_drop_cnt;     /**< 依据 sequence 跳变统计的丢失帧组数。 */
} Struct_Power_Meter;

/** 底盘默认功率计实例，供各应用模块共享使用。 */
extern Struct_Power_Meter chassis_power_meter;

/* ------------------------------- 对外接口 ------------------------------- */

/**
 * @brief 初始化功率计对象并绑定其所在的 FDCAN 总线句柄。
 * @param pm     功率计管理对象指针。
 * @param hfdcan 所接 FDCAN 外设句柄（例如 &hfdcan2 或 &hfdcan3，仅接收不发命令时可传 NULL）。
 */
void Dvc_Power_Meter_Init(Struct_Power_Meter *pm, FDCAN_HandleTypeDef *hfdcan);

/**
 * @brief 复位功率计接收缓存与在线状态（保留已绑定的 hfdcan 句柄）。
 * @param pm 功率计管理对象指针。
 */
void Dvc_Power_Meter_Reset(Struct_Power_Meter *pm);

/**
 * @brief 解析功率计回传的 0x401 ~ 0x404 标准数据帧。
 *
 * 在对应 FDCAN 总线的接收回调中调用；非 0x401~0x404 或帧头格式不符时直接忽略。
 * 0x401~0x403 严格按顺序写入暂存区，校验所有 float 有限性；收到 0x404 且版本与位图匹配后整块提交。
 *
 * @param pm 功率计管理对象指针。
 * @param rx drv_can 接收回调传入的帧头和数据区。
 */
void Dvc_Power_Meter_CAN_RxCallback(Struct_Power_Meter *pm, const Struct_FDCAN_Rx_Buffer *rx);

/**
 * @brief 在短临界区内原子读取功率计数据与状态快照，并自动检查超时。
 *
 * @param pm         功率计管理对象指针。
 * @param data_out   输出测量数据快照，可传 NULL。
 * @param status_out 输出状态快照，可传 NULL。
 * @retval true  CAN 链路正常，已收到完整帧组且未超过 POWER_METER_TIMEOUT_MS
 *               （各物理量是否有效仍应检查 status_out->vi_valid / pe_valid / qt_valid）。
 * @retval false 未收到完整帧组、参数无效或已超时（输出结构体已清零）。
 */
bool Dvc_Power_Meter_Get_Snapshot(Struct_Power_Meter *pm,
                                  Struct_Power_Meter_Data *data_out,
                                  Struct_Power_Meter_Status *status_out);

/**
 * @brief 判断功率计 CAN 链路是否在线（未超时）。
 */
bool Dvc_Power_Meter_Is_Online(Struct_Power_Meter *pm);

/**
 * @brief 判断功率计 CAN 链路是否失联/超时。
 */
bool Dvc_Power_Meter_Is_Timeout(Struct_Power_Meter *pm);

/**
 * @brief 便捷获取实时功率（W），直接适配 alg_power_management 的 current_power 输入。
 *
 * 若功率计在线且 pe_valid 为真，返回实测瞬时功率；否则安全返回 fallback_power，避免断线导致功率 PID 异常。
 *
 * @param pm             功率计管理对象指针。
 * @param fallback_power 离线或数据无效时的降级返回值（例如 referee_limit_power）。
 * @return 实测功率或降级功率（W）。
 */
float Dvc_Power_Meter_Get_Power(Struct_Power_Meter *pm, float fallback_power);

/**
 * @brief 便捷获取母线电压（V）。
 * @return true 表示在线且 vi_valid 有效，false 表示无效（*voltage_out 置 0）。
 */
bool Dvc_Power_Meter_Get_Voltage(Struct_Power_Meter *pm, float *voltage_out);

/**
 * @brief 便捷获取母线电流（A）。
 * @return true 表示在线且 vi_valid 有效，false 表示无效（*current_out 置 0）。
 */
bool Dvc_Power_Meter_Get_Current(Struct_Power_Meter *pm, float *current_out);

/**
 * @brief 通过绑定的 FDCAN 发送 0x410 控制帧，通知功率计清零 INA228 能量与电荷累计值。
 * @param pm 功率计管理对象指针。
 * @retval HAL_OK    控制帧已入队。
 * @retval HAL_BUSY  发送队列已满。
 * @retval HAL_ERROR 未绑定 FDCAN 句柄、总线未启动或发送失败。
 */
HAL_StatusTypeDef Dvc_Power_Meter_Send_Clear_Accum(Struct_Power_Meter *pm);

#ifdef __cplusplus
}
#endif

#endif /* SENTRY_CHASSIS_DVC_POWER_METER_H */
