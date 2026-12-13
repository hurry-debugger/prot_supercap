/**
 * @file prot_supercap.c
 * @brief 超电遥测（单帧 0x100）的 CAN/FDCAN 打包与解包，按板卡角色编译。
 */
#include "prot_supercap.h"

#if (SUPERCAP_BOARD_ROLE == SUPERCAP_BOARD_POWER_CTRL)

#include "bsp_analog.h"
#include "bsp_can.h"
#include "power_ctrl.h"

/* ==================== 静态函数声明 ==================== */

static uint16_t SupercapCan_FloatToUint(float value, float min_val, float max_val, uint8_t bits);

/* ==================== 全局函数实现 ==================== */

void SupercapCan_Init(void)
{
    /* 超电仅发送 0x100 遥测，硬件全局拒绝所有接收帧并启动 FDCAN2。 */
    if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK
       || HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        Error_Handler();
    }
}

void SupercapCan_Send1ms(void)
{
    /* FDCAN 发送接口要求连续 8 字节缓冲区，此处仅保留单帧打包数组与复用的位拼接工作字。 */
    uint8_t tx_data[SUPERCAP_CAN_FRAME_LEN];
    uint32_t raw;

    /* Byte 0～1：低 11 位为故障字，bit 11 保留为零，高 4 位为芯片温度档位（×10 °C）。 */
    raw = (s_error.faults.all & SUPERCAP_CAN_FAULT_MASK)
        | ((uint32_t)(BspAnalog_GetMcuTempLevel() & SUPERCAP_CAN_TEMP_MASK)
           << SUPERCAP_CAN_TEMP_SHIFT);
    tx_data[0] = (uint8_t)raw;
    tx_data[1] = (uint8_t)(raw >> 8U);

    /* Byte 2：累计重启次数前移至电流之前。 */
    tx_data[2] = PowerCtrl_GetRestartCount();

    /* Byte 3～4：16 位底盘侧电流（I_BAT - I_A），供底盘直接计算底盘功率。 */
    raw = SupercapCan_FloatToUint(adc_fdb.ref.I - adc_fdb.A.I, SUPERCAP_CAN_CURRENT_MIN_A,
                                  SUPERCAP_CAN_CURRENT_MAX_A, SUPERCAP_CAN_CURRENT_BITS);
    tx_data[3] = (uint8_t)raw;
    tx_data[4] = (uint8_t)(raw >> 8U);

    /* Byte 5～7：24 位紧凑打包 14 位电压（低 14 位）与 10 位可放电功率（高 10 位）。
     * 可放电功率 = 电容电压 × 当前放电电流下限幅值。 */
    raw = (uint32_t)SupercapCan_FloatToUint(adc_fdb.ref.V, SUPERCAP_CAN_VOLTAGE_MIN_V,
                                            SUPERCAP_CAN_VOLTAGE_MAX_V, SUPERCAP_CAN_VOLTAGE_BITS)
        | ((uint32_t)SupercapCan_FloatToUint(
               adc_fdb.B.V * (-g_power_ctrl.inductor_current_lower_limit_a),
               SUPERCAP_CAN_POWER_MIN_W, SUPERCAP_CAN_POWER_MAX_W, SUPERCAP_CAN_POWER_BITS)
           << SUPERCAP_CAN_POWER_SHIFT);
    tx_data[5] = (uint8_t)raw;
    tx_data[6] = (uint8_t)(raw >> 8U);
    tx_data[7] = (uint8_t)(raw >> 16U);

    /* 未入队时舍弃本帧，不重试，避免阻塞 1 ms 任务。 */
    (void)Fdcanx_Transmit(&hfdcan2, SUPERCAP_CAN_TX_ID, tx_data);
}

/* ==================== 静态函数实现 ==================== */

/**
 * @brief 将物理值线性量化到无符号整数，四舍五入，越界饱和，NaN 映射到零码。
 * @param[in] value 待量化的物理值，与上下界单位一致。
 * @param[in] min_val 零码对应的物理值。
 * @param[in] max_val 满码对应的物理值。
 * @param[in] bits 量化位数，范围 1～16 bit。
 * @pre max_val 大于 min_val，量程为协议定义的固定常量。
 * @return 范围为 0 到 (2^bits - 1) 的量化码。
 */
static uint16_t SupercapCan_FloatToUint(float value, float min_val, float max_val, uint8_t bits)
{
    if(!(value >= min_val))
        value = min_val;
    else if(value > max_val)
        value = max_val;

    return (uint16_t)((value - min_val) / (max_val - min_val) * (float)((1UL << bits) - 1UL)
                      + 0.5f);
}

#elif (SUPERCAP_BOARD_ROLE == SUPERCAP_BOARD_CHASSIS)

#include <math.h>
#include <stddef.h>

SupercapCanRxData_t g_supercap_can_rx;

/* ==================== 静态函数声明 ==================== */

static float SupercapCan_UintToFloat(uint16_t raw, float min_val, float max_val, uint8_t bits);
static void SupercapCan_UpdateCapVoltage(void);

/* ==================== 全局函数实现 ==================== */

void SupercapCan_RxCallback(uint32_t rx_id, const uint8_t *data)
{
    if(rx_id == SUPERCAP_CAN_TX_ID && data != NULL)
    {
        /* 按小端序直接从 8 字节报文解包：
         * Byte 0～1 低 11 位为故障字，bit 11 保留为零，高 4 位档位乘 10 还原芯片温度（°C）；
         * Byte 2 为累计重启次数，Byte 3～4 为 16 位底盘侧电流（I_BAT - I_A）；
         * Byte 5～7 拼成 24 位无符号字，低 14 位还原裁判端电压，高 10 位还原最大可放电功率。 */
        g_supercap_can_rx.error_flags.all =
            (uint16_t)(((uint16_t)data[0] | ((uint16_t)data[1] << 8U)) & SUPERCAP_CAN_FAULT_MASK);
        g_supercap_can_rx.mcu_temp_c =
            (uint8_t)(((((uint16_t)data[0] | ((uint16_t)data[1] << 8U)) >> SUPERCAP_CAN_TEMP_SHIFT)
                       & SUPERCAP_CAN_TEMP_MASK)
                      * SUPERCAP_CAN_TEMP_SCALE_C);
        g_supercap_can_rx.restart_count = data[2];
        g_supercap_can_rx.chassis_current_a = SupercapCan_UintToFloat(
            (uint16_t)((uint16_t)data[3] | ((uint16_t)data[4] << 8U)), SUPERCAP_CAN_CURRENT_MIN_A,
            SUPERCAP_CAN_CURRENT_MAX_A, SUPERCAP_CAN_CURRENT_BITS);
        g_supercap_can_rx.ref_voltage_v = SupercapCan_UintToFloat(
            (uint16_t)(((uint32_t)data[5] | ((uint32_t)data[6] << 8U) | ((uint32_t)data[7] << 16U))
                       & SUPERCAP_CAN_VOLTAGE_MASK),
            SUPERCAP_CAN_VOLTAGE_MIN_V, SUPERCAP_CAN_VOLTAGE_MAX_V, SUPERCAP_CAN_VOLTAGE_BITS);
        g_supercap_can_rx.discharge_power_max_w = SupercapCan_UintToFloat(
            (uint16_t)((((uint32_t)data[5] | ((uint32_t)data[6] << 8U)
                         | ((uint32_t)data[7] << 16U))
                        >> SUPERCAP_CAN_POWER_SHIFT)
                       & SUPERCAP_CAN_POWER_MASK),
            SUPERCAP_CAN_POWER_MIN_W, SUPERCAP_CAN_POWER_MAX_W, SUPERCAP_CAN_POWER_BITS);
        SupercapCan_UpdateCapVoltage();
    }
}

/* ==================== 静态函数实现 ==================== */

/**
 * @brief 按功控板分段放电限流曲线由最大可放电功率反推电容电压，并写入全局接收结构体。
 * @details 功控板发送功率 P = V * I_dis(V)：
 *          - 高压段（V >= 10 V，P >= 131.5 W）：I_dis = I_peak，直接按 V = P / I_peak 求解；
 *          - 低压线性段（5 V < V < 10 V，15 W <= P < 131.5 W）：I_dis = k * V + b，
 *            P = k * V^2 + b * V 在该区间严格单调递增，取求根公式正根；
 *          - 截止/保护段（P < 15 W，含 V <= 5 V 或保护态 P = 0 W）：无法唯一反推，置 0 V。
 */
static void SupercapCan_UpdateCapVoltage(void)
{
    if(g_supercap_can_rx.discharge_power_max_w >= SUPERCAP_CAN_CAP_POWER_HIGH_W)
    {
        /* 高压恒流段：放电电流上限恒为峰值电流，直接乘倒数反推电容电压。 */
        g_supercap_can_rx.cap_voltage_v =
            g_supercap_can_rx.discharge_power_max_w * SUPERCAP_CAN_CAP_INV_CURRENT_PEAK;
    }
    else if(g_supercap_can_rx.discharge_power_max_w >= SUPERCAP_CAN_CAP_POWER_KNEE_W)
    {
        /* 低压线性限流段：解一元二次方程 k * V^2 + b * V - P = 0 的正根
         * V = (-b + sqrtf(b^2 + 4 * k * P)) / (2 * k)。 */
        g_supercap_can_rx.cap_voltage_v =
            (-SUPERCAP_CAN_CAP_CURRENT_INTERCEPT_A
             + sqrtf(SUPERCAP_CAN_CAP_CURRENT_INTERCEPT_A * SUPERCAP_CAN_CAP_CURRENT_INTERCEPT_A
                     + 4.0f * SUPERCAP_CAN_CAP_CURRENT_SLOPE_A_PER_V
                           * g_supercap_can_rx.discharge_power_max_w))
            * SUPERCAP_CAN_CAP_INV_TWO_SLOPE;
    }
    else
    {
        /* 低于拐点功率（低于 5 V 放电截止或功控板处于保护态）置 0 V。 */
        g_supercap_can_rx.cap_voltage_v = 0.0f;
    }
}

/**
 * @brief 将无符号量化码按对应量程线性还原。
 * @param[in] raw 协议量化码，范围 0 到 (2^bits - 1)。
 * @param[in] min_val 零码对应的物理值。
 * @param[in] max_val 满码对应的物理值。
 * @param[in] bits 量化位数，范围 1～16 bit。
 * @return 还原的物理值，单位与上下界一致。
 */
static float SupercapCan_UintToFloat(uint16_t raw, float min_val, float max_val, uint8_t bits)
{
    return (float)raw / (float)((1UL << bits) - 1UL) * (max_val - min_val) + min_val;
}

#endif
