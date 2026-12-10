/**
  ******************************************************************************
  * @file    flash_storage.c
  * @brief   主控板（STM32G474）系统运行参数 Flash 掉电存储实现（Layer 3 BSP）
  * @details 实现 STM32G474 Page 255 擦除、双字（64-bit）编程、CRC 校验与出厂默认值回退。
  * @note    用法说明：对外接口见 flash_storage.h；保存期间会短时关闭中断并执行 Flash 擦写，
  *          仅应在非实时任务上下文（如参数配置/空闲状态）调用。
  ******************************************************************************
  */
#include "flash_storage.h"
#include "admittance.h"
#include "protocol.h"
#include "sensor_conversion.h"
#include "fault_error.h"
#include "can_app.h"
#include <string.h>

/* ============================================================
 * 全局运行时参数定义与缺省初值
 * ============================================================ */
int16_t  g_joint_min_limit_0_01deg[5] = {-10000, -10000, -10000, -500, -500};
int16_t  g_joint_max_limit_0_01deg[5] = { 3000,   3000,   3000,  9000,  9000};
uint32_t g_bend_max_velocity          = 1000000;
uint16_t g_wave_pid_kp                = 120; /* 1.20 */

int16_t  g_strain_zero_offset[6]      = {0, 0, 0, 0, 0, 0};
uint16_t g_strain_scale_factor        = 671; /* 0.067127 N/ct (指尖物理标定) */ /* 0.070141 N/ct (实测标定: 指尖0.070141, 指中0.084891) */
uint16_t g_hall_zero_offset[5]        = {0, 0, 0, 0, 0};

uint8_t  g_filter_alpha_wave          = 35;   /* Alpha = 0.35 */
uint8_t  filter_alpha_kth             = 30;   /* Alpha = 0.30 */
uint8_t  g_filter_alpha_kth           = 30;
uint8_t  g_filter_alpha_temp          = 15;   /* Alpha = 0.15 */
uint16_t g_filter_ekf_q               = 50;   /* Q = 0.050 */
uint16_t g_filter_ekf_r               = 1012; /* R = 10.12 */

static uint32_t s_write_counter       = 0;

/* ============================================================
 * 软件 CRC-32 (IEEE 802.3 标准)
 * ============================================================ */
uint32_t FlashStorage_CalculateCRC32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < length; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1U) {
                crc = (crc >> 1) ^ 0xEDB88320U;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

/* ============================================================
 * STM32G474 Flash 页号与 Bank 计算
 * ============================================================ */
static uint32_t GetPage(uint32_t Addr)
{
    uint32_t page = 0;
    if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) == 0U) {
        /* 单 Bank 模式: 256 页 */
        page = (Addr - FLASH_BASE) / FLASH_PAGE_SIZE;
    } else {
        /* 双 Bank 模式: 每 Bank 128 页 */
        if (Addr < (FLASH_BASE + FLASH_BANK_SIZE)) {
            page = (Addr - FLASH_BASE) / FLASH_PAGE_SIZE;
        } else {
            page = (Addr - (FLASH_BASE + FLASH_BANK_SIZE)) / FLASH_PAGE_SIZE;
        }
    }
    return page;
}

static uint32_t GetBank(uint32_t Addr)
{
    uint32_t bank = FLASH_BANK_1;
    if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0U) {
        if (Addr >= (FLASH_BASE + FLASH_BANK_SIZE)) {
            bank = FLASH_BANK_2;
        }
    }
    return bank;
}

/* ============================================================
 * 恢复出厂缺省配置
 * ============================================================ */
void FlashStorage_RestoreDefault(void)
{
    g_telemetry_period_ms = 25;
    g_telemetry_mode = TELEMETRY_MODE_ALTERNATE;
    g_comm_timeout_limit_ms = 1000;
    g_comm_timeout_policy = TIMEOUT_POLICY_HOLD_POSE;
    g_strain_fault_policy = STRAIN_FAULT_POLICY_STOP_FORCE;

    g_joint_min_limit_0_01deg[0] = -10000;
    g_joint_min_limit_0_01deg[1] = -10000;
    g_joint_min_limit_0_01deg[2] = -10000;
    g_joint_min_limit_0_01deg[3] = -500;
    g_joint_min_limit_0_01deg[4] = -500;

    g_joint_max_limit_0_01deg[0] =  3000;
    g_joint_max_limit_0_01deg[1] =  3000;
    g_joint_max_limit_0_01deg[2] =  3000;
    g_joint_max_limit_0_01deg[3] =  9000;
    g_joint_max_limit_0_01deg[4] =  9000;

    g_bend_max_velocity = 1000000;
    g_wave_pid_kp = 120;

    for (int i = 0; i < 3; i++) {
        g_joint_force_cfg[i].max_force_N   = 5.0f;
        g_joint_force_cfg[i].stiffness_Kp  = 0.50f;
        g_joint_force_cfg[i].sensitivity_N = 0.50f;
        g_joint_force_cfg[i].adm_damp_B    = ADM_DEFAULT_DAMP_B;
        g_joint_force_cfg[i].adm_mass_M    = ADM_DEFAULT_MASS_M;
        g_joint_force_cfg[i].adm_enable    = 1;
    }
    g_adm_max_offset_deg = ADM_DEFAULT_MAX_OFFSET;

    for (int i = 0; i < 6; i++) {
        g_strain_zero_offset[i] = 0;
    }
    g_strain_scale_factor = 85;

    for (int i = 0; i < 5; i++) {
        if (!g_node_version_table[i + 1].valid) {
            g_hall_zero_offset[i] = 0;
        }
    }

    g_filter_alpha_wave = 35;
    g_filter_alpha_kth  = 30;
    g_filter_alpha_temp = 15;
    g_filter_ekf_q      = 50;
    g_filter_ekf_r      = 1012;

    SensorConv_UpdateConfig();
}

/* ============================================================
 * 初始化并加载 Flash 配置
 * ============================================================ */
void FlashStorage_Init(void)
{
    const Flash_Config_Block_t *cfg = (const Flash_Config_Block_t *)FLASH_STORAGE_ADDR;

    uint32_t payload_len = sizeof(Flash_Config_Block_t) - sizeof(uint32_t);
    uint32_t calc_crc = FlashStorage_CalculateCRC32((const uint8_t *)cfg, payload_len);

    if (cfg->magic == CONFIG_MAGIC_WORD &&
        cfg->struct_ver == CONFIG_STRUCT_VER &&
        cfg->crc32 == calc_crc) {

        /* 校验成功，加载参数 */
        s_write_counter = cfg->write_counter;

        g_telemetry_period_ms   = cfg->telemetry_period_ms;
        g_telemetry_mode        = cfg->telemetry_mode;
        g_comm_timeout_limit_ms = cfg->comm_timeout_ms;
        g_comm_timeout_policy   = cfg->comm_timeout_policy;
        g_strain_fault_policy   = cfg->strain_fault_policy;

        for (int i = 0; i < 5; i++) {
            g_joint_min_limit_0_01deg[i] = cfg->joint_min_limit[i];
            g_joint_max_limit_0_01deg[i] = cfg->joint_max_limit[i];
            if (!g_node_version_table[i + 1].valid && cfg->hall_zero_offset[i] != 0) {
                g_hall_zero_offset[i] = cfg->hall_zero_offset[i];
            }
        }
        /* 纠正历史 Flash 脏数据: 侧摆最小限位限制为 -500 (-5.00°), 弯曲最大限位不能 > 3000 (必须为 3000) */
        if (g_joint_min_limit_0_01deg[3] >= 0 || g_joint_min_limit_0_01deg[3] < -500) {
            g_joint_min_limit_0_01deg[3] = -500;
        }
        if (g_joint_min_limit_0_01deg[4] >= 0 || g_joint_min_limit_0_01deg[4] < -500) {
            g_joint_min_limit_0_01deg[4] = -500;
        }
        if (g_joint_max_limit_0_01deg[0] > 3000) {
            g_joint_max_limit_0_01deg[0] = 3000;
            g_joint_max_limit_0_01deg[1] = 3000;
            g_joint_max_limit_0_01deg[2] = 3000;
        }

        g_bend_max_velocity = cfg->bend_max_vel;
        g_wave_pid_kp       = cfg->wave_pid_kp;

        for (int i = 0; i < 3; i++) {
            g_joint_force_cfg[i].max_force_N   = (float)cfg->max_force_mN[i] / 1000.0f;
            g_joint_force_cfg[i].stiffness_Kp  = (float)cfg->stiffness_Kp[i] / 100.0f;
            g_joint_force_cfg[i].sensitivity_N = (float)cfg->sensitivity_mN[i] / 1000.0f;
            g_joint_force_cfg[i].adm_damp_B    = (cfg->adm_damp_B[i] > 0) ? ((float)cfg->adm_damp_B[i] / 10000.0f) : ADM_DEFAULT_DAMP_B;
            g_joint_force_cfg[i].adm_mass_M    = (cfg->adm_mass_M[i] > 0) ? ((float)cfg->adm_mass_M[i] / 1000000.0f) : ADM_DEFAULT_MASS_M;
            g_joint_force_cfg[i].adm_enable    = (cfg->adm_enable != 0 || cfg->adm_damp_B[i] == 0) ? 1 : 0;
        }
        g_adm_max_offset_deg = (cfg->adm_max_offset > 0) ? ((float)cfg->adm_max_offset / 100.0f) : ADM_DEFAULT_MAX_OFFSET;

        for (int i = 0; i < 6; i++) {
            g_strain_zero_offset[i] = cfg->strain_zero_offset[i];
        }
        g_strain_scale_factor = cfg->strain_scale;

        /* 滤波系数与 EKF 参数固定使用固件默认值 (Alpha: 35/30/15, EKF Q: 50, R: 1012) */
        g_filter_alpha_wave = 35;
        g_filter_alpha_kth  = 30;
        g_filter_alpha_temp = 15;
        g_filter_ekf_q      = 50;
        g_filter_ekf_r      = 1012;

        SensorConv_UpdateConfig();
    } else {
        /* Flash 为空或尚未固化：加载安全默认值，保持待机正常运行 */
        FlashStorage_RestoreDefault();
    }
}

/* ============================================================
 * 保存参数至 Flash
 * ============================================================ */
uint8_t FlashStorage_Save(void)
{
    Flash_Config_Block_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    cfg.magic          = CONFIG_MAGIC_WORD;
    cfg.struct_ver     = CONFIG_STRUCT_VER;
    cfg.write_counter  = ++s_write_counter;

    cfg.telemetry_period_ms = g_telemetry_period_ms;
    cfg.telemetry_mode      = g_telemetry_mode;
    cfg.comm_timeout_ms     = g_comm_timeout_limit_ms;
    cfg.comm_timeout_policy = g_comm_timeout_policy;
    cfg.strain_fault_policy = g_strain_fault_policy;

    for (int i = 0; i < 5; i++) {
        cfg.joint_min_limit[i] = g_joint_min_limit_0_01deg[i];
        cfg.joint_max_limit[i] = g_joint_max_limit_0_01deg[i];
        cfg.hall_zero_offset[i]= g_hall_zero_offset[i];
    }

    cfg.bend_max_vel = g_bend_max_velocity;
    cfg.wave_pid_kp  = g_wave_pid_kp;

    for (int i = 0; i < 3; i++) {
        cfg.max_force_mN[i]   = (uint16_t)(g_joint_force_cfg[i].max_force_N * 1000.0f);
        cfg.stiffness_Kp[i]   = (uint16_t)(g_joint_force_cfg[i].stiffness_Kp * 100.0f);
        cfg.sensitivity_mN[i] = (uint16_t)(g_joint_force_cfg[i].sensitivity_N * 1000.0f);
        cfg.adm_damp_B[i]     = (uint16_t)(g_joint_force_cfg[i].adm_damp_B * 10000.0f + 0.5f);
        cfg.adm_mass_M[i]     = (uint16_t)(g_joint_force_cfg[i].adm_mass_M * 1000000.0f + 0.5f);
    }
    cfg.adm_max_offset        = (uint16_t)(g_adm_max_offset_deg * 100.0f + 0.5f);
    cfg.adm_enable            = g_joint_force_cfg[0].adm_enable;

    for (int i = 0; i < 6; i++) {
        cfg.strain_zero_offset[i] = g_strain_zero_offset[i];
    }
    cfg.strain_scale = g_strain_scale_factor;

    cfg.filter_alpha_wave = g_filter_alpha_wave;
    cfg.filter_alpha_kth  = g_filter_alpha_kth;
    cfg.filter_alpha_temp = g_filter_alpha_temp;
    cfg.ekf_q             = g_filter_ekf_q;
    cfg.ekf_r             = g_filter_ekf_r;

    uint32_t payload_len = sizeof(Flash_Config_Block_t) - sizeof(uint32_t);
    cfg.crc32 = FlashStorage_CalculateCRC32((const uint8_t *)&cfg, payload_len);

    /* 执行 Flash 擦写 */
    HAL_FLASH_Unlock();

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError = 0;

    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Banks     = GetBank(FLASH_STORAGE_ADDR);
    EraseInitStruct.Page      = GetPage(FLASH_STORAGE_ADDR);
    EraseInitStruct.NbPages   = 1;

    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK) {
        HAL_FLASH_Lock();
        FaultError_ReportError(ERR_FLASH_READ_WRITE, 0U, 1U);
        return 1;
    }

    /* 64 位 (DoubleWord) 逐字写入 */
    const uint64_t *p_data = (const uint64_t *)&cfg;
    uint32_t num_doublewords = (sizeof(Flash_Config_Block_t) + 7) / 8;
    uint32_t write_addr = FLASH_STORAGE_ADDR;

    for (uint32_t i = 0; i < num_doublewords; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, write_addr, p_data[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            FaultError_ReportError(ERR_FLASH_READ_WRITE, 0U, 1U);
            return 1;
        }
        write_addr += 8;
    }

    HAL_FLASH_Lock();

    /* 读回自校验 */
    const Flash_Config_Block_t *check = (const Flash_Config_Block_t *)FLASH_STORAGE_ADDR;
    if (check->crc32 != cfg.crc32 || check->magic != CONFIG_MAGIC_WORD) {
        FaultError_ReportError(ERR_FLASH_READ_WRITE, 0U, 1U);
        return 1;
    }

    FaultError_AutoClearIfRecovered(ERR_CALIB_DATA_INVALID, FAULT_CALIB_CRC_INVALID, 0U);
    FaultError_AutoClearIfRecovered(ERR_FLASH_READ_WRITE, FAULT_NVM_RW_FAIL, 0U);
    return 0;
}
