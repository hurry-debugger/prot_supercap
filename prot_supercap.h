/**
 * @file prot_supercap.h
 * @brief 超电向底盘发送的标准 CAN/FDCAN 遥测协议（单帧 0x100，固定 8 字节，小端序）。
 * @details 定义 SUPERCAP_BOARD 宏时编译超电功控板发送端，未定义时默认编译底盘/测试架接收端。
 *          64 bit 帧布局：
 *          - Byte 0～1：bit 0～10 为 11 位故障位，bit 11 保留为零，bit 12～15 为 4 位芯片温度档位（×10 为 °C）；
 *          - Byte 2：8 位累计故障恢复重启次数；
 *          - Byte 3～4：16 位有符号定点底盘实测功率（int16_t，小端序，0.05 W/LSB，范围 -1638.35～+1638.35 W）；
 *          - Byte 5～7：bit 0～11 为 12 位无符号定点电容实测电压（0.00～40.95 V，0.01 V/LSB），
 *            bit 12～23 为 12 位无符号定点可用总功率（0.0～1000.0 W，1000/4095 ≈ 0.2442 W/LSB；
 *            正常无故障运行态为电容放电可用功率加裁判系统目标功率，保护态或故障态为裁判系统目标功率）。
 */
#ifndef SUPERCAP_PROT_SUPERCAP_H
#define SUPERCAP_PROT_SUPERCAP_H

#include <stdint.h>

/* ==================== 宏定义 ==================== */

/** @brief 总线模式定义：经典 CAN，固定 1 Mbps。 */
#define CHASSIS_CAN (0U)
/** @brief 总线模式定义：FDCAN（BRS），固定仲裁段 1 Mbps / 数据段 2 Mbps。 */
#define FD_CAN (1U)

/**
 * @brief 超电 CAN 总线模式（CHASSIS_CAN 或 FD_CAN）。
 * @note 允许通过编译器预定义宏覆盖，默认使用 CHASSIS_CAN。
 */
#ifndef SUPERCAP_CAN_MODE
#define SUPERCAP_CAN_MODE CHASSIS_CAN
#endif

#if (SUPERCAP_CAN_MODE != CHASSIS_CAN) && (SUPERCAP_CAN_MODE != FD_CAN)
#error "SUPERCAP_CAN_MODE must be CHASSIS_CAN or FD_CAN"
#endif

/** @brief 协议约定的标准帧 ID。 */
#define SUPERCAP_CAN_TX_ID (0x100U)
/** @brief 遥测帧固定长度，单位字节。 */
#define SUPERCAP_CAN_FRAME_LEN (8U)
/** @brief Byte 0～1 的故障字段掩码，bit 0～10 有效，bit 11 保留为零。 */
#define SUPERCAP_CAN_FAULT_MASK (0x07FFU)
/** @brief 4 位芯片温度档位在 Byte 0～1 中的右移位偏置。 */
#define SUPERCAP_CAN_TEMP_SHIFT (12U)
/** @brief 4 位芯片温度档位掩码（范围 0～15）。 */
#define SUPERCAP_CAN_TEMP_MASK (0x0FU)
/** @brief 温度档位换算比例，单位 °C/档（读取档位乘 10 得当前温度）。 */
#define SUPERCAP_CAN_TEMP_SCALE_C (10U)
/** @brief 16 位有符号定点满码绝对值，对称映射 ±1638.35 W 并保留 0x0000 精确零点。 */
#define SUPERCAP_CAN_INT16_MAX_CODE (32767)
/** @brief 底盘功率定点分辨率，单位 W/LSB。 */
#define SUPERCAP_CAN_CHASSIS_POWER_LSB_W (0.05f)
/** @brief 底盘功率发送端乘法缩放系数（1 / 0.05），编译期折算避免运行期除法。 */
#define SUPERCAP_CAN_CHASSIS_POWER_SCALE (1.0f / SUPERCAP_CAN_CHASSIS_POWER_LSB_W)
/** @brief 协议约定的底盘功率量程上限，单位 W。 */
#define SUPERCAP_CAN_CHASSIS_POWER_MAX_W \
    ((float)SUPERCAP_CAN_INT16_MAX_CODE * SUPERCAP_CAN_CHASSIS_POWER_LSB_W)
/** @brief 协议约定的底盘功率量程下限，单位 W。 */
#define SUPERCAP_CAN_CHASSIS_POWER_MIN_W (-SUPERCAP_CAN_CHASSIS_POWER_MAX_W)
/** @brief 12 位无符号定点满码（范围 0～4095）。 */
#define SUPERCAP_CAN_UINT12_MAX (0x0FFFU)
/** @brief 12 位电容电压码掩码，位于 Byte 5～7 的 bit 0～11。 */
#define SUPERCAP_CAN_CAP_VOLTAGE_MASK (0x0FFFUL)
/** @brief 协议约定的电容电压量程上限，单位 V（12 bit 对应 0.01 V/LSB）。 */
#define SUPERCAP_CAN_CAP_VOLTAGE_MAX_V (40.95f)
/** @brief 电容电压接收端分辨率，单位 V/LSB。 */
#define SUPERCAP_CAN_CAP_VOLTAGE_LSB_V \
    (SUPERCAP_CAN_CAP_VOLTAGE_MAX_V / (float)SUPERCAP_CAN_UINT12_MAX)
/** @brief 电容电压发送端乘法缩放系数，编译期折算避免运行期除法。 */
#define SUPERCAP_CAN_CAP_VOLTAGE_SCALE \
    ((float)SUPERCAP_CAN_UINT12_MAX / SUPERCAP_CAN_CAP_VOLTAGE_MAX_V)
/** @brief 12 位可用功率码在 Byte 5～7 24 位字中的位偏置。 */
#define SUPERCAP_CAN_POWER_SHIFT (12U)
/** @brief 12 位可用功率码掩码（范围 0～4095）。 */
#define SUPERCAP_CAN_POWER_MASK (0x0FFFUL)
/** @brief 协议约定的可用总功率量程上限，单位 W（0.0～1000.0 W）。 */
#define SUPERCAP_CAN_POWER_MAX_W (1000.0f)
/** @brief 可用放电功率接收端分辨率，单位 W/LSB。 */
#define SUPERCAP_CAN_POWER_LSB_W (SUPERCAP_CAN_POWER_MAX_W / (float)SUPERCAP_CAN_UINT12_MAX)
/** @brief 可用放电功率发送端乘法缩放系数，编译期折算避免运行期除法。 */
#define SUPERCAP_CAN_POWER_SCALE ((float)SUPERCAP_CAN_UINT12_MAX / SUPERCAP_CAN_POWER_MAX_W)

/* ==================== 结构体定义 ==================== */

/**
 * @brief 底盘侧解码后的超电遥测。
 * @note 11 位故障位顺序与 error_t 一致；位域访问要求目标编译器从低位向高位布局。
 */
typedef struct
{
    union
    {
        uint16_t all; /**< Byte 0～1 的 bit 0～10，11 位完整故障字。 */
        struct
        {
            uint16_t chassis_overcurrent : 1; /**< bit 0，FLT1，底盘侧过流。 */
            uint16_t battery_overcurrent : 1; /**< bit 1，FLT2，电池入口过流。 */
            uint16_t chassis_voltage_fault : 1; /**< bit 2，FLT3，底盘侧电压异常（硬件直锁）。 */
            uint16_t cap_overcurrent : 1; /**< bit 3，FLT4，电容侧过流。 */
            uint16_t cap_voltage_fault : 1; /**< bit 4，FLT5，电容侧电压异常（硬件直锁）。 */
            uint16_t chassis_overvoltage : 1; /**< bit 5，底盘侧过压明细。 */
            uint16_t chassis_undervoltage : 1; /**< bit 6，底盘侧欠压明细。 */
            uint16_t cap_overvoltage : 1; /**< bit 7，电容侧过压明细。 */
            uint16_t cap_undervoltage : 1; /**< bit 8，电容侧欠压明细。 */
            uint16_t chassis_output_loss : 1; /**< bit 9，底盘输出许可丢失。 */
            uint16_t mcu_overtemp : 1; /**< bit 10，MCU 芯片过温保护。 */
            uint16_t reserved : 5; /**< bit 11～15，保留为零。 */
        } bits;
    } error_flags;
    uint8_t mcu_temp_c; /**< 芯片温度，单位 °C（由 4 bit 档位乘 10 还原，范围 0～150 °C）。 */
    uint8_t restart_count; /**< Byte 2，超电板故障恢复累计重启次数。 */
    float chassis_power_w; /**< Byte 3～4，功控板计算的底盘实测功率，单位 W，范围 -1638.35～+1638.35 W。 */
    float cap_voltage_v; /**< Byte 5～7 低 12 位，电容实测电压，单位 V，范围 0.00～40.95 V。 */
    float discharge_power_max_w; /**< Byte 5～7 高 12 位，当前可用总功率（正常为电容可放电加裁判目标功率，保护/故障为裁判目标功率），单位 W，范围 0.0～1000.0 W。 */
} SupercapCanRxData_t;

#ifdef SUPERCAP_BOARD
/* ==================== 全局函数声明 ==================== */

/**
 * @brief 配置 FDCAN2 硬件全局拒绝所有接收帧并启动 FDCAN2。
 * @pre FDCAN2 已完成外设初始化，尚未启动。
 */
void SupercapCan_Init(void);

/**
 * @brief 直接读取故障字、芯片温度档位、重启次数与反馈，打包 0x100 遥测并经 FDCAN2 发送。
 * @pre 仅由 Timer A 的 1 ms 回调调用，FDCAN2 已启动；未入队时舍弃本帧，不重试。
 */
void SupercapCan_Send1ms(void);
#else
/* ==================== 外部变量声明 ==================== */

/** @brief 底盘侧最近一次解码的遥测数据。 */
extern SupercapCanRxData_t g_supercap_can_rx;

/* ==================== 全局函数声明 ==================== */

/**
 * @brief 底盘侧解码 0x100 超电遥测，忽略不匹配的 ID 或空指针。
 * @param[in] rx_id 接收到的标准 CAN 帧 ID。
 * @param[in] data 指向 8 字节的遥测帧数据，不保留指针。
 * @pre 调用方已确认帧长为 8 字节。
 */
void SupercapCan_RxCallback(uint32_t rx_id, const uint8_t *data);
#endif

#endif /* SUPERCAP_PROT_SUPERCAP_H */
