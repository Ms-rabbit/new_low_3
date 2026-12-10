/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_custom_hid_if.c
  * @version        : v3.0_Cube
  * @brief          : USB Device Custom HID interface file.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_custom_hid_if.h"

/* USER CODE BEGIN INCLUDE */
#include "stm32g4xx_hal.h"
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device.
  * @{
  */

/** @addtogroup USBD_CUSTOM_HID
  * @{
  */

/** @defgroup USBD_CUSTOM_HID_Private_TypesDefinitions USBD_CUSTOM_HID_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CUSTOM_HID_Private_Defines USBD_CUSTOM_HID_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */

/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CUSTOM_HID_Private_Macros USBD_CUSTOM_HID_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CUSTOM_HID_Private_Variables USBD_CUSTOM_HID_Private_Variables
  * @brief Private variables.
  * @{
  */

/** Usb HID report descriptor. */
__ALIGN_BEGIN static uint8_t CUSTOM_HID_ReportDesc_FS[USBD_CUSTOM_HID_REPORT_DESC_SIZE] __ALIGN_END =
{
  /* USER CODE BEGIN 0 */
  0x06, 0x00, 0xFF,      /* USAGE_PAGE (Vendor Page: 0xFF00) */
  0x09, 0x01,            /* USAGE (Vendor Usage 1) */
  0xA1, 0x01,            /* COLLECTION (Application) */
  /* 64-byte Input report */
  0x09, 0x01,            /*   USAGE (Vendor Usage 1) */
  0x15, 0x00,            /*   LOGICAL_MINIMUM (0) */
  0x26, 0xFF, 0x00,      /*   LOGICAL_MAXIMUM (255) */
  0x75, 0x08,            /*   REPORT_SIZE (8) */
  0x95, 0x40,            /*   REPORT_COUNT (64) */
  0x81, 0x02,            /*   INPUT (Data,Var,Abs) */
  /* 64-byte Output report */
  0x09, 0x01,            /*   USAGE (Vendor Usage 1) */
  0x15, 0x00,            /*   LOGICAL_MINIMUM (0) */
  0x26, 0xFF, 0x00,      /*   LOGICAL_MAXIMUM (255) */
  0x75, 0x08,            /*   REPORT_SIZE (8) */
  0x95, 0x40,            /*   REPORT_COUNT (64) */
  0x91, 0x02,            /*   OUTPUT (Data,Var,Abs) */
  /* USER CODE END 0 */
  0xC0    /*     END_COLLECTION	             */
};

/* USER CODE BEGIN PRIVATE_VARIABLES */

/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CUSTOM_HID_Exported_Variables USBD_CUSTOM_HID_Exported_Variables
  * @brief Public variables.
  * @{
  */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */
/**
  * @}
  */

/** @defgroup USBD_CUSTOM_HID_Private_FunctionPrototypes USBD_CUSTOM_HID_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CUSTOM_HID_Init_FS(void);
static int8_t CUSTOM_HID_DeInit_FS(void);
static int8_t CUSTOM_HID_OutEvent_FS(uint8_t event_idx, uint8_t state);

/**
  * @}
  */

USBD_CUSTOM_HID_ItfTypeDef USBD_CustomHID_fops_FS =
{
  CUSTOM_HID_ReportDesc_FS,
  CUSTOM_HID_Init_FS,
  CUSTOM_HID_DeInit_FS,
  CUSTOM_HID_OutEvent_FS
};

/** @defgroup USBD_CUSTOM_HID_Private_Functions USBD_CUSTOM_HID_Private_Functions
  * @brief Private functions.
  * @{
  */

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Initializes the CUSTOM HID media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CUSTOM_HID_Init_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  DeInitializes the CUSTOM HID media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CUSTOM_HID_DeInit_FS(void)
{
  /* USER CODE BEGIN 5 */
  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Manage the CUSTOM HID class events
  * @param  event_idx: Event index
  * @param  state: Event state
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CUSTOM_HID_OutEvent_FS(uint8_t event_idx, uint8_t state)
{
  /* USER CODE BEGIN 6 */
  USBD_CUSTOM_HID_HandleTypeDef *hhid = (USBD_CUSTOM_HID_HandleTypeDef*)hUsbDeviceFS.pClassData;
  UNUSED(event_idx);
  UNUSED(state);

  if (hhid != NULL) {
    UsbHidBus_OnRxReport_ISR(BspMaster_GetUsbHidBus(),
                             hhid->Report_buf,
                             USBD_CUSTOMHID_OUTREPORT_BUF_SIZE,
                             HAL_GetTick());
  }

  /* Start next USB packet transfer once data processing is completed */
  USBD_CUSTOM_HID_ReceivePacket(&hUsbDeviceFS);

  return (USBD_OK);
  /* USER CODE END 6 */
}

/* USER CODE BEGIN 7 */
/**
  * @brief  Send the report to the Host
  * @param  report: The report to be sent
  * @param  len: The report length
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t USBD_CUSTOM_HID_SendReport_FS(uint8_t *report, uint16_t len)
{
  return USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, report, len);
}

static bool s_usb_hid_hw_send_report(void *ctx, const uint8_t *report, uint16_t len)
{
  (void)ctx;
  /* STM32 USBD_CUSTOM_HID_SendReport 接受非 const 指针，此处仅做只读发送转发 */
  return USBD_CUSTOM_HID_SendReport_FS((uint8_t *)(uintptr_t)report, len) == (int8_t)USBD_OK;
}

static const UsbHidHwOps_t s_usb_hid_hw_ops = {
  .send_report = s_usb_hid_hw_send_report,
  .is_tx_ready = NULL,
};

static uint8_t s_master_usb_rx_buf[9U * USBD_CUSTOMHID_OUTREPORT_BUF_SIZE];
static UsbHidBus_SlotMeta_t s_master_usb_rx_meta[9U];
static UsbHidBus_t s_master_usb_hid_bus;

UsbHidBus_t *BspMaster_GetUsbHidBus(void)
{
  if (!UsbHidBus_IsInitialized(&s_master_usb_hid_bus)) {
    const UsbHidBus_Config_t cfg = {
      .hw_ops = &s_usb_hid_hw_ops,
      .hw_ctx = NULL,
      .report_size = USBD_CUSTOMHID_OUTREPORT_BUF_SIZE,
      .rx_storage_buf = s_master_usb_rx_buf,
      .rx_meta_buf = s_master_usb_rx_meta,
      .rx_slot_count = 9U,
    };
    (void)UsbHidBus_Init(&s_master_usb_hid_bus, &cfg);
    (void)UsbHidBus_Start(&s_master_usb_hid_bus);
  }
  return &s_master_usb_hid_bus;
}
/* USER CODE END 7 */

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */
/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

