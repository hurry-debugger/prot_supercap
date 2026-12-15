/**
 * @file prot_supercap.c
 * @brief 超电遥测（单帧 0x100）的 CAN/FDCAN 打包与解包，通过是否定义 SUPERCAP_BOARD 区分功控板与默认底盘/测试架。
 */
#include "prot_supercap.h"

#ifdef SUPERCAP_BOARD

#include "bsp_analog.h"
#include "bsp_can.h"
#include "power_ctrl.h"

/* ==================== 静态函数声明 ==================== */

static int16_t SupercapCan_FloatToInt16(float value, float min_val, float max_val, float scale);
static uint16_t SupercapCan_FloatToUint12(float value, float max_val, float scale);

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

    /* Byte 2：累计重启次数。 */
    tx_data[2] = PowerCtrl_GetRestartCount();

    /* Byte 3～4：16 位有符号定点底盘实测功率（V_A * (I_BAT - I_A)，0.05 W/LSB）。 */
    raw = (uint32_t)(uint16_t)SupercapCan_FloatToInt16(
        adc_fdb.A.V * (adc_fdb.ref.I - adc_fdb.A.I),
        SUPERCAP_CAN_CHASSIS_POWER_MIN_W,
        SUPERCAP_CAN_CHASSIS_POWER_MAX_W,
        SUPERCAP_CAN_CHASSIS_POWER_SCALE);
    tx_data[3] = (uint8_t)raw;
    tx_data[4] = (uint8_t)(raw >> 8U);

    /* Byte 5～7：24 位紧凑打包 12 位电容实测电压（低 12 位，0.01 V/LSB）
     * 与 12 位可用总功率（高 12 位，0.0～1000.0 W）。
     * 正常无故障运行态发送（电容放电可用功率 + 裁判系统目标功率）；
     * 保护态或故障态时电容放电贡献按 0 W 处理，仅发送裁判系统目标功率。 */
    raw = (uint32_t)SupercapCan_FloatToUint12(adc_fdb.B.V, SUPERCAP_CAN_CAP_VOLTAGE_MAX_V,
                                              SUPERCAP_CAN_CAP_VOLTAGE_SCALE)
        | ((uint32_t)SupercapCan_FloatToUint12(
               (g_power_ctrl.state == CTRL_MODE && s_error.faults.all == 0U)
                   ? (adc_fdb.B.V * (-g_power_ctrl.inductor_current_lower_limit_a)
                      + g_power_ctrl.ref_power_target_w)
                   : g_power_ctrl.ref_power_target_w,
               SUPERCAP_CAN_POWER_MAX_W, SUPERCAP_CAN_POWER_SCALE)
           << SUPERCAP_CAN_POWER_SHIFT);
    tx_data[5] = (uint8_t)raw;
    tx_data[6] = (uint8_t)(raw >> 8U);
    tx_data[7] = (uint8_t)(raw >> 16U);

    /* 未入队时舍弃本帧，不重试，避免阻塞 1 ms 任务。 */
    (void)Fdcanx_Transmit(&hfdcan2, SUPERCAP_CAN_TX_ID, tx_data);
}

/* ==================== 静态函数实现 ==================== */

/**
 * @brief 将物理值按编译期比例缩放为 16 位有符号定点整数，对称四舍五入，越界饱和，NaN 归零。
 * @param[in] value 待量化的物理值，单位与量程一致。
 * @param[in] min_val 负满码对应的物理值下限。
 * @param[in] max_val 正满码对应的物理值上限。
 * @param[in] scale 缩放系数（1 / LSB）。
 * @pre min_val < 0 < max_val，scale > 0，且 max_val * scale <= 32767。
 * @return 范围为 -32767 到 +32767 的有符号量化码。
 */
static int16_t SupercapCan_FloatToInt16(float value, float min_val, float max_val, float scale)
{
    int16_t raw = 0;

    /* 先对有效区间限幅再按正负号四舍五入；NaN 不满足任何比较条件，安全落回零点 0。 */
    if(value >= max_val)
        raw = (int16_t)SUPERCAP_CAN_INT16_MAX_CODE;
    else if(value <= min_val)
        raw = (int16_t)(-SUPERCAP_CAN_INT16_MAX_CODE);
    else if(value > 0.0f)
        raw = (int16_t)(value * scale + 0.5f);
    else if(value < 0.0f)
        raw = (int16_t)(value * scale - 0.5f);

    return raw;
}

/**
 * @brief 将非负物理值按编译期比例缩放为 12 位无符号定点整数，四舍五入，越界饱和，负值与 NaN 归零。
 * @param[in] value 待量化的物理值，单位与量程一致。
 * @param[in] max_val 满码 4095 对应的物理值上限。
 * @param[in] scale 缩放系数（4095 / max_val）。
 * @pre max_val > 0，scale > 0。
 * @return 范围为 0 到 4095 的 12 位无符号量化码。
 */
static uint16_t SupercapCan_FloatToUint12(float value, float max_val, float scale)
{
    uint16_t raw = 0U;

    /* 仅正区间按比例四舍五入；负值与 NaN 统一钳位到 0U。 */
    if(value >= max_val)
        raw = (uint16_t)SUPERCAP_CAN_UINT12_MAX;
    else if(value > 0.0f)
        raw = (uint16_t)(value * scale + 0.5f);

    return raw;
}

#else

#include <stddef.h>

SupercapCanRxData_t g_supercap_can_rx;

/* ==================== 全局函数实现 ==================== */

void SupercapCan_RxCallback(uint32_t rx_id, const uint8_t *data)
{
    if(rx_id == SUPERCAP_CAN_TX_ID && data != NULL)
    {
        /* 按小端序直接从 8 字节报文解包：
         * Byte 0～1 低 11 位为故障字，bit 11 保留为零，高 4 位档位乘 10 还原芯片温度（°C）；
         * Byte 2 为累计重启次数；
         * Byte 3～4 为 16 位有符号底盘功率，直接乘分辨率还原（W）；
         * Byte 5～7 拼成 24 位无符号字，低 12 位还原电容实测电压（V），高 12 位还原最大可放电功率（W）。 */
        g_supercap_can_rx.error_flags.all =
            (uint16_t)(((uint16_t)data[0] | ((uint16_t)data[1] << 8U)) & SUPERCAP_CAN_FAULT_MASK);
        g_supercap_can_rx.mcu_temp_c =
            (uint8_t)(((((uint16_t)data[0] | ((uint16_t)data[1] << 8U)) >> SUPERCAP_CAN_TEMP_SHIFT)
                       & SUPERCAP_CAN_TEMP_MASK)
                      * SUPERCAP_CAN_TEMP_SCALE_C);
        g_supercap_can_rx.restart_count = data[2];
        g_supercap_can_rx.chassis_power_w =
            (float)(int16_t)((uint16_t)data[3] | ((uint16_t)data[4] << 8U))
            * SUPERCAP_CAN_CHASSIS_POWER_LSB_W;
        g_supercap_can_rx.cap_voltage_v =
            (float)(((uint32_t)data[5] | ((uint32_t)data[6] << 8U) | ((uint32_t)data[7] << 16U))
                    & SUPERCAP_CAN_CAP_VOLTAGE_MASK)
            * SUPERCAP_CAN_CAP_VOLTAGE_LSB_V;
        g_supercap_can_rx.discharge_power_max_w =
            (float)((((uint32_t)data[5] | ((uint32_t)data[6] << 8U) | ((uint32_t)data[7] << 16U))
                     >> SUPERCAP_CAN_POWER_SHIFT)
                    & SUPERCAP_CAN_POWER_MASK)
            * SUPERCAP_CAN_POWER_LSB_W;
    }
}

#endif
