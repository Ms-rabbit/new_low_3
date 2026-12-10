/**
  ******************************************************************************
  * @file    ota_shared.h
  * @brief   OTA 升级镜像头格式、Flash 分区地址表与通信指令定义（Layer 3 契约）
  * @details 架构职责：
  *          - 统一定义 .ota 镜像 64 字节头部结构（魔数 "OTAH"、目标板型、版本号、长度、CRC32）；
  *          - 定义 STM32G474（主控）与 STM32G431（手指板）的 Bootloader / App / Bank2 / Meta
  *            Flash 分区地址、SRAM 软复位标志地址以及 USB/CAN OTA 子命令码；
  *          - 必须与 target/ldscripts/ 下的链接脚本及 tools/pack_ota.py 打包脚本保持严格一致。
  * @note    用法说明：由 bootloader/、bsp/common/ota_flash.{h,c}、protocol/master/ota_master_gw.{h,c}
  *          及 protocol/{bend,wave}/can_app.c 共同包含。
  ******************************************************************************
  */
#ifndef __OTA_SHARED_H
#define __OTA_SHARED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ==================== 1. 魔数与硬件类型定义 ==================== */
#define OTA_IMAGE_MAGIC         0x4F544148U  /* "OTAH": .ota 固件头魔数 */
#define OTA_META_MAGIC          0x4F544D41U  /* "OTMA": Flash Meta 页魔数 */
#define OTA_SRAM_BOOT_MAGIC     0x424F4F54U  /* "BOOT": App 写此标志后软复位进 Bootloader */

/* 与现有工程版本上报 dev_type (1/2/3) 严格一致 */
#define HW_TYPE_MASTER_G474     0x01U
#define HW_TYPE_FINGER_BEND     0x02U
#define HW_TYPE_FINGER_WAVE     0x03U

/* Finger Page 62 节点配置魔数 (只读识别本机 ID 与硬件类型，严禁擦除) */
#define FINGER_CFG_MAGIC_BEND   0x42454E44U  /* "BEND" (bend_node_config.h) */
#define FINGER_CFG_MAGIC_WAVE   0x57415645U  /* "WAVE" (wave_node_config.h) */

/* ==================== 2. OTA 状态/错误码 (数值严格对齐 fault_error.h) ====================
 * 使用 OTA_ERR_* 前缀，避免与 low_master/Core/Inc/fault_error.h 中的枚举标识符发生宏展开冲突 */
#define OTA_ERR_OK              0x0000U
#define OTA_ERR_NOT_IN_MODE     0x0204U  /* 非 OTA 状态，拒绝升级指令 */
#define OTA_ERR_CMD_TIMEOUT     0x0602U  /* 从节点 CAN 应答超时 */
#define OTA_ERR_HW_MISMATCH     0x0701U  /* 固件与目标板硬件类型不匹配 */
#define OTA_ERR_CRC_FAIL        0x0702U  /* 固件镜像总 CRC32 校验失败 */
#define OTA_ERR_FLASH_WRITE     0x0703U  /* Flash 擦除或 64-bit 编程失败 */
#define OTA_ERR_BOOT_ROLLBACK   0x0704U  /* 新固件启动失败，Bootloader 已自动回滚旧版本 */
#define OTA_ERR_NOT_ALLOW       0x0705U  /* 当前状态不允许 OTA (如电机未失能、包序号错乱) */
#define OTA_ERR_SIZE_INVALID    0x0706U  /* 固件尺寸为 0 或超出分区容量上限 */

/* ==================== 3. OTA 通信命令字 (USB HID 与 CAN FD 统一复用) ==================== */
#define OTA_CMD_ENTER_BOOT      0x1FU    /* 内部网关握手：通知 Finger App 停机并软复位进 Boot */
#define OTA_CMD_START           0x20U    /* 开始升级：下发固件元信息并触发目标区擦除 */
#define OTA_CMD_DATA            0x21U    /* 固件数据分片：每包最大 48 字节 (8B 对齐) */
#define OTA_CMD_VERIFY          0x22U    /* 整包 CRC32 校验并提交 Meta */
#define OTA_CMD_REBOOT          0x23U    /* 复位生效 / 退出 Bootloader */
#define OTA_CMD_ACK             0x24U    /* 统一应答帧 */

#define OTA_DATA_CHUNK_SIZE     48U      /* 单包最大有效固件字节数 (6 组 64-bit DoubleWord) */

/* ==================== 4. Flash 与 SRAM 分区地址规划 ==================== */
#if defined(STM32G474xx)
  /* STM32G474RETx: 512 KB Flash (0x08000000 ~ 0x0807FFFF), 128 KB 连续映射 SRAM */
  #define BOOT_FLASH_ADDR       0x08000000U
  #define BOOT_FLASH_SIZE       0x00008000U  /* 32 KB: Master Bootloader */

  #define APP_FLASH_ADDR        0x08008000U
  #define APP_FLASH_SIZE        0x00038000U  /* 224 KB: Bank 1 剩余空间 (当前 App ~105KB) */

  #define DL_FLASH_ADDR         0x08040000U
  #define DL_FLASH_SIZE         0x00038000U  /* 224 KB: Bank 2 起始 Download/Backup 区 */

  /* 双页交替写 Meta (4KB 间隔，同时兼容 Dual-Bank 2KB/页 与 Single-Bank 4KB/页) */
  #define OTA_META_ADDR_A       0x08078000U
  #define OTA_META_ADDR_B       0x08079000U
  #define SYS_CFG_FLASH_ADDR    0x0807F800U  /* Page 255: 系统配置页 (flash_storage.h)，严禁擦除 */

  /* 128 KB 连续 SRAM 顶部保留 16 字节 (0x2001FFF0 ~ 0x2001FFFF)，避开 RW_IRAM1 (0x1FFF0) */
  #define OTA_SRAM_FLAG_ADDR    0x2001FFF0U
  #define SRAM_VALID_END_ADDR   0x20020000U

#elif defined(STM32G431xx)
  /* STM32G431CBUx: 128 KB Flash (64 Pages * 2KB), 32 KB SRAM
   * 关键避让：
   *   - Page 62 (0x0801F000) 已被 bend_node_config / wave_node_config 占用保存 CAN ID 与电机参数！
   *   - Page 63 (0x0801F800) 已被 kth7823 / hall 占用保存霍尔机械零点！
   *   - 因此将 OTA_META 放在 Page 61 (0x0801E800)，App 区为 Page 8 ~ 60 (106 KB)。 */
  #define BOOT_FLASH_ADDR       0x08000000U
  #define BOOT_FLASH_SIZE       0x00004000U  /* 16 KB (Page 0 ~ 7): Finger Bootloader */

  #define APP_FLASH_ADDR        0x08004000U
  #define APP_FLASH_SIZE        0x0001A800U  /* 106 KB (Page 8 ~ 60): Finger App (当前 25~37KB) */

  #define OTA_META_ADDR_A       0x0801E800U  /* 2 KB (Page 61): Finger OTA Meta 页 */
  #define NODE_CFG_FLASH_ADDR   0x0801F000U  /* 2 KB (Page 62): 节点 ID 与标定配置页，严禁擦除 */
  #define ZERO_CAL_FLASH_ADDR   0x0801F800U  /* 2 KB (Page 63): 霍尔零点标定页，严禁擦除 */

  /* 32 KB SRAM 顶部保留 16 字节 (0x20007FF0 ~ 0x20007FFF)，避开 RW_IRAM1 (0x7FF0) */
  #define OTA_SRAM_FLAG_ADDR    0x20007FF0U
  #define SRAM_VALID_END_ADDR   0x20008000U
#else
  #error "Please define STM32G474xx or STM32G431xx"
#endif

/* ==================== 5. 升级状态机枚举 ==================== */
typedef enum {
    OTA_STATE_IDLE            = 0, /* 正常运行，无待处理升级 */
    OTA_STATE_UPDATE_READY    = 1, /* 新固件已完整写入 Download 区，等待 Bootloader 搬运 */
    OTA_STATE_PENDING_CONFIRM = 2, /* 新固件已搬运至 App 区，等待新 App 启动自检确认 */
    OTA_STATE_ROLLBACK_DONE   = 3  /* 新固件连续启动失败，已自动回滚至旧版本 */
} Ota_State_t;

#pragma pack(push, 1)

/* ==================== 6. 固件镜像 64B 文件头 (.ota 文件首部) ==================== */
typedef struct {
    uint32_t magic;         /* 0x4F544148 ("OTAH") */
    uint16_t hw_type;       /* 0x01=Master, 0x02=Bend, 0x03=Wave */
    uint16_t hw_rev;        /* 硬件修订号 */
    uint32_t fw_version;    /* 固件版本号: (major<<16)|(minor<<8)|patch */
    uint32_t image_size;    /* 纯 bin 字节长度 */
    uint32_t image_crc32;   /* 纯 bin 的标准 IEEE 802.3 CRC32 */
    uint8_t  reserved[40];  /* 预留字段 (构建时间、Git 摘要等) */
    uint32_t header_crc32;  /* 前 60 字节的 CRC32 */
} Ota_ImageHeader_t;

/* USB HID / 内部协议载荷结构体 */
typedef struct {
    uint8_t  target_id;     /* 0=Master, 1~3=Bend, 4~5=Wave */
    uint32_t total_size;    /* 纯 bin 字节数 */
    uint16_t hw_type;       /* 目标硬件类型 */
    uint32_t fw_version;    /* 新固件版本号 */
    uint32_t image_crc32;   /* 纯 bin 的 CRC32 */
} Ota_CmdStartPayload_t;    /* 15 字节 */

typedef struct {
    uint8_t  target_id;     /* 0=Master, 1~5=Finger */
    uint16_t seq;           /* 分片包序号 (从 0 递增，每包偏移 seq * 48) */
    uint8_t  data_len;      /* 本包有效字节数 (1 ~ 48) */
    uint8_t  data[OTA_DATA_CHUNK_SIZE];
} Ota_CmdDataPayload_t;     /* 52 字节 (加上 6B 协议头尾 = 58B <= 64B HID 帧上限) */

typedef struct {
    uint8_t  target_id;     /* 0=Master, 1~5=Finger */
} Ota_CmdTargetPayload_t;   /* 1 字节 (用于 VERIFY / REBOOT) */

typedef struct {
    uint8_t  target_id;     /* 应答源节点 ID */
    uint8_t  cmd_echo;      /* 对应的请求命令字 (0x20~0x23) */
    uint16_t seq;           /* 对应的分片序号 (非 DATA 命令填 0) */
    uint16_t err_code;      /* OTA_ERR_OK 或具体错误码 */
} Ota_AckPayload_t;         /* 6 字节 */

#pragma pack(pop)

/* ==================== 7. Flash Meta 元数据 (严格 8 字节对齐，48 字节 = 6 DoubleWords) ==================== */
typedef struct __attribute__((aligned(8))) {
    uint32_t magic;         /* 0x4F544D41 ("OTMA") */
    uint32_t seq;           /* 递增序号，用于双页交替识别最新记录 */
    uint32_t state;         /* Ota_State_t */
    uint32_t boot_attempts; /* PENDING_CONFIRM 状态下的连续启动计数 */

    uint32_t app_size;      /* 当前 App 有效字节数 */
    uint32_t app_crc32;     /* 当前 App CRC32 */
    uint32_t app_version;   /* 当前 App 版本 */

    uint32_t dl_size;       /* Download/Backup 区固件字节数 */
    uint32_t dl_crc32;      /* Download/Backup 区固件 CRC32 */
    uint32_t dl_version;    /* Download/Backup 区固件版本 */

    uint8_t  dev_id;        /* 本节点 ID (Master=0, Finger=1~5) */
    uint8_t  hw_type;       /* 本板硬件类型 (1/2/3) */
    uint16_t last_error;    /* 最近一次 OTA 错误码 */
    uint32_t meta_crc32;    /* 前 44 字节的 CRC32 */
} Ota_Meta_t;

typedef char ota_header_size_assert[(sizeof(Ota_ImageHeader_t) == 64U) ? 1 : -1];
typedef char ota_meta_size_assert[(sizeof(Ota_Meta_t) == 48U) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* __OTA_SHARED_H */
