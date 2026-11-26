/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : App/usbd_composite.c
  * @brief          : USB composite class: gs_usb plus CDC ACM.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "usbd_composite.h"
#include "usbd_ctlreq.h"
#include <string.h>

#define USB_COMPOSITE_CONFIG_DESC_SIZ        230U
#define USB_COMPOSITE_MAX_PACKET             64U

#define GS_USB_INTERFACE                     0U
#define CDC_MANAGEMENT_CMD_INTERFACE             1U
#define CDC_MANAGEMENT_DATA_INTERFACE            2U
#define CDC_RS485A_CMD_INTERFACE             3U
#define CDC_RS485A_DATA_INTERFACE            4U
#define CDC_RS485B_CMD_INTERFACE             5U
#define CDC_RS485B_DATA_INTERFACE            6U

#define CDC_MANAGEMENT_STRING_INDEX           USBD_IDX_INTERFACE_STR
#define CDC_RS485_STRING_INDEX                0x06U
#define CDC_RS485_INTERFACE_STRING            "SANPO USB2RS485 Port"
#define CDC_INTERFACE_STRING_BUFFER_SIZE      64U

/* Keep the management CDC endpoint addresses compatible with earlier firmware. */
#define CDC_CMD_INTERFACE                    CDC_MANAGEMENT_CMD_INTERFACE
#define CDC_DATA_INTERFACE                   CDC_MANAGEMENT_DATA_INTERFACE

#define CDC_RS485A_OUT_EP                    0x01U
#define CDC_RS485A_IN_EP                     0x82U
#define CDC_RS485A_CMD_EP                    0x86U
#define CDC_RS485B_OUT_EP                    0x05U
#define CDC_RS485B_IN_EP                     0x85U
#define CDC_RS485B_CMD_EP                    0x87U

#define CDC_NATIVE_TX_FIFO_DEPTH             8U
#define CDC_NATIVE_TX_PACKET_SIZE            96U

#define MS_OS_VENDOR_CODE                    0x20U
#define MS_OS_EXT_COMPAT_ID_INDEX            0x0004U
#define MS_OS_EXT_PROPERTIES_INDEX           0x0005U

#define GS_USB_BULK_OUT_EP                   0x02U
#define GS_USB_BULK_IN_EP                    0x81U
#define GS_USB_BULK_PACKET_SIZE              64U

#define GS_CAN_CHANNELS                      2U
#define GS_USB_HOST_TX_CONTEXTS_PER_CHANNEL  10U
#define GS_USB_TX_ECHO_RESERVE               (GS_CAN_CHANNELS * GS_USB_HOST_TX_CONTEXTS_PER_CHANNEL)
#define GS_USB_TX_FIFO_DEPTH                 48U
#define GS_USB_HOST_FRAME_DATA_SIZE          64U
#define GS_USB_CLASSIC_FRAME_DATA_SIZE       8U
#define GS_USB_CLASSIC_HOST_FRAME_SIZE       (sizeof(GS_HostFrameHeaderTypeDef) + \
                                             GS_USB_CLASSIC_FRAME_DATA_SIZE)
#define GS_USB_FD_HOST_FRAME_SIZE            (sizeof(GS_HostFrameHeaderTypeDef) + \
                                             GS_USB_HOST_FRAME_DATA_SIZE)
#define GS_HOST_FRAME_ECHO_ID_RX             0xFFFFFFFFU

#define GS_CAN_EFF_FLAG                      0x80000000UL
#define GS_CAN_RTR_FLAG                      0x40000000UL
#define GS_CAN_ERR_FLAG                      0x20000000UL
#define GS_CAN_ERR_CRTL                      0x00000004UL
#define GS_CAN_ERR_PROT                      0x00000008UL
#define GS_CAN_ERR_ACK                       0x00000020UL
#define GS_CAN_ERR_BUSOFF                    0x00000040UL
#define GS_CAN_ERR_BUSERROR                  0x00000080UL
#define GS_CAN_ERR_RESTARTED                 0x00000100UL
#define GS_CAN_ERR_CNT                       0x00000200UL
#define GS_CAN_FLAG_FD                       (1U << 1)
#define GS_CAN_FLAG_BRS                      (1U << 2)
#define GS_CAN_FLAG_ESI                      (1U << 3)

#define GS_USB_BREQ_HOST_FORMAT              0U
#define GS_USB_BREQ_BITTIMING                1U
#define GS_USB_BREQ_MODE                     2U
#define GS_USB_BREQ_BERR                     3U
#define GS_USB_BREQ_BT_CONST                 4U
#define GS_USB_BREQ_DEVICE_CONFIG            5U
#define GS_USB_BREQ_TIMESTAMP                6U
#define GS_USB_BREQ_IDENTIFY                 7U
#define GS_USB_BREQ_GET_USER_ID              8U
#define GS_USB_BREQ_SET_USER_ID              9U
#define GS_USB_BREQ_DATA_BITTIMING           10U
#define GS_USB_BREQ_BT_CONST_EXT             11U
#define GS_USB_BREQ_SET_TERMINATION          12U
#define GS_USB_BREQ_GET_TERMINATION          13U
#define GS_USB_BREQ_GET_STATE                14U
#define GS_USB_BREQ_BUS_OFF_RECOVERY         32U

#define GS_USB_FEATURE_FD                    (1UL << 8)
#define GS_USB_FEATURE_BT_CONST_EXT          (1UL << 10)
#define GS_USB_FEATURE_BERR_REPORTING        (1UL << 12)
#define GS_USB_FEATURE_GET_STATE             (1UL << 13)
#define GS_USB_FEATURE_BUS_OFF_RECOVERY      (1UL << 18)
#define GS_USB_SUPPORTED_FEATURES            (GS_USB_FEATURE_FD | \
                                             GS_USB_FEATURE_BT_CONST_EXT | \
                                             GS_USB_FEATURE_BERR_REPORTING | \
                                             GS_USB_FEATURE_GET_STATE | \
                                             GS_USB_FEATURE_BUS_OFF_RECOVERY)

#define GS_CAN_STATE_ERROR_ACTIVE            0U
#define GS_CAN_STATE_ERROR_WARNING           1U
#define GS_CAN_STATE_ERROR_PASSIVE           2U
#define GS_CAN_STATE_BUS_OFF                 3U
#define GS_CAN_STATE_STOPPED                 4U

#define GS_USB_MODE_RESET                    0U
#define GS_USB_MODE_START                    1U
#define GS_USB_MODE_FLAG_FD                  (1UL << 8)
#define GS_USB_MODE_FLAG_BERR_REPORTING      (1UL << 12)
#define GS_USB_MODE_FLAG_BUS_OFF_RECOVERY    (1UL << 18)

_Static_assert(GS_USB_TX_ECHO_RESERVE < GS_USB_TX_FIFO_DEPTH,
               "gs_usb TX queue must leave room for received frames");
_Static_assert(GS_USB_TX_FIFO_DEPTH <= 255U,
               "gs_usb TX queue indexes are uint8_t");

typedef struct __packed
{
  uint32_t byte_order;
} GS_HostConfigTypeDef;

typedef struct __packed
{
  uint32_t echo_id;
  uint32_t can_id;
  uint8_t can_dlc;
  uint8_t channel;
  uint8_t flags;
  uint8_t reserved;
} GS_HostFrameHeaderTypeDef;

typedef struct __packed
{
  GS_HostFrameHeaderTypeDef header;
  uint8_t data[GS_USB_HOST_FRAME_DATA_SIZE];
} GS_HostFrameTypeDef;

typedef struct __packed
{
  GS_HostFrameHeaderTypeDef header;
  uint8_t data[GS_USB_CLASSIC_FRAME_DATA_SIZE];
} GS_ClassicHostFrameTypeDef;

typedef struct
{
  GS_HostFrameTypeDef frame;
  uint16_t length;
} GS_TxFrameTypeDef;

typedef struct __packed
{
  uint8_t reserved1;
  uint8_t reserved2;
  uint8_t reserved3;
  uint8_t icount;
  uint32_t sw_version;
  uint32_t hw_version;
} GS_DeviceConfigTypeDef;

typedef struct __packed
{
  uint32_t prop_seg;
  uint32_t phase_seg1;
  uint32_t phase_seg2;
  uint32_t sjw;
  uint32_t brp;
} GS_DeviceBitTimingTypeDef;

typedef struct __packed
{
  uint32_t mode;
  uint32_t flags;
} GS_DeviceModeTypeDef;

typedef struct __packed
{
  uint32_t feature;
  uint32_t fclk_can;
  uint32_t tseg1_min;
  uint32_t tseg1_max;
  uint32_t tseg2_min;
  uint32_t tseg2_max;
  uint32_t sjw_max;
  uint32_t brp_min;
  uint32_t brp_max;
  uint32_t brp_inc;
} GS_DeviceBtConstTypeDef;

typedef struct __packed
{
  uint32_t feature;
  uint32_t fclk_can;
  uint32_t tseg1_min;
  uint32_t tseg1_max;
  uint32_t tseg2_min;
  uint32_t tseg2_max;
  uint32_t sjw_max;
  uint32_t brp_min;
  uint32_t brp_max;
  uint32_t brp_inc;
  uint32_t dtseg1_min;
  uint32_t dtseg1_max;
  uint32_t dtseg2_min;
  uint32_t dtseg2_max;
  uint32_t dsjw_max;
  uint32_t dbrp_min;
  uint32_t dbrp_max;
  uint32_t dbrp_inc;
} GS_DeviceBtConstExtTypeDef;

_Static_assert(GS_USB_BREQ_BT_CONST_EXT == 11U,
               "gs_usb BT_CONST_EXT request ABI mismatch");
_Static_assert(GS_USB_BREQ_GET_STATE == 14U,
               "gs_usb GET_STATE request ABI mismatch");
_Static_assert(GS_USB_BREQ_BUS_OFF_RECOVERY == 32U,
               "gs_usb BUS_OFF_RECOVERY request ABI mismatch");
_Static_assert(sizeof(GS_DeviceBtConstExtTypeDef) == 72U,
               "gs_usb extended bit timing constants must be 72 bytes");

typedef struct __packed
{
  uint32_t state;
  uint32_t rxerr;
  uint32_t txerr;
} GS_DeviceStateTypeDef;

typedef struct
{
  uint16_t length;
  uint8_t data[CDC_NATIVE_TX_PACKET_SIZE];
} CDC_NativeTxPacketTypeDef;

typedef struct
{
  /* cdc[0] must remain first: the ST CDC helpers used by the management path
   * cast pClassData directly to USBD_CDC_HandleTypeDef. */
  USBD_CDC_HandleTypeDef cdc[USBD_COMPOSITE_CDC_PORTS];
  CDC_NativeTxPacketTypeDef
      cdc_tx_fifo[2U][CDC_NATIVE_TX_FIFO_DEPTH];
  uint8_t cdc_tx_head[2U];
  uint8_t cdc_tx_tail[2U];
  uint8_t cdc_tx_count[2U];
  uint8_t cdc_pending_port;
  uint8_t cdc_rx_paused[2U];
  uint8_t gs_ctrl_data[64];
  uint8_t gs_rx_buffer[sizeof(GS_HostFrameTypeDef)];
  uint8_t gs_pending_request;
  uint8_t gs_pending_channel;
  uint16_t gs_pending_length;
  GS_TxFrameTypeDef gs_tx_fifo[GS_USB_TX_FIFO_DEPTH];
  GS_TxFrameTypeDef gs_tx_frame;
  uint8_t gs_tx_head;
  uint8_t gs_tx_tail;
  uint8_t gs_tx_count;
  uint8_t gs_tx_busy;
  uint8_t gs_fd_enabled[GS_CAN_CHANNELS];
  GS_HostConfigTypeDef host_config;
  GS_DeviceBitTimingTypeDef bit_timing[GS_CAN_CHANNELS];
  GS_DeviceBitTimingTypeDef data_bit_timing[GS_CAN_CHANNELS];
  GS_DeviceModeTypeDef mode[GS_CAN_CHANNELS];
  GS_DeviceStateTypeDef state[GS_CAN_CHANNELS];
} USBD_Composite_HandleTypeDef;

_Static_assert(sizeof(USBD_Composite_HandleTypeDef) <=
               (USBD_COMPOSITE_STATIC_POOL_WORDS * sizeof(uint32_t)),
               "USB composite class handle exceeds the static allocation pool");

extern int socketcan_enqueue_tx(uint8_t channel, uint32_t can_id,
                                uint8_t dlc, uint8_t flags,
                                const uint8_t *data);
extern int socketcan_configure_channel(uint8_t channel, uint32_t arb_bitrate);
extern int socketcan_configure_channel_timing(uint8_t channel,
                                              uint32_t prop_seg,
                                              uint32_t phase_seg1,
                                              uint32_t phase_seg2,
                                              uint32_t sjw,
                                              uint32_t brp);
extern int socketcan_configure_channel_data_timing(uint8_t channel,
                                                   uint32_t prop_seg,
                                                   uint32_t phase_seg1,
                                                   uint32_t phase_seg2,
                                                   uint32_t sjw,
                                                   uint32_t brp);
extern int socketcan_set_channel_fd_mode(uint8_t channel, uint8_t fd_enabled);
extern int socketcan_set_channel_features(uint8_t channel, uint32_t features);
extern int socketcan_set_channel_started(uint8_t channel, uint8_t start);
extern int socketcan_request_bus_off_recovery(uint8_t channel);
extern int socketcan_get_channel_state(uint8_t channel,
                                       uint32_t *state,
                                       uint32_t *rxerr,
                                       uint32_t *txerr);

static uint8_t USBD_Composite_Init(USBD_HandleTypeDef *pdev, uint8_t cfgidx);
static uint8_t USBD_Composite_DeInit(USBD_HandleTypeDef *pdev, uint8_t cfgidx);
static uint8_t USBD_Composite_Setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req);
static uint8_t USBD_Composite_EP0_RxReady(USBD_HandleTypeDef *pdev);
static uint8_t USBD_Composite_DataIn(USBD_HandleTypeDef *pdev, uint8_t epnum);
static uint8_t USBD_Composite_DataOut(USBD_HandleTypeDef *pdev, uint8_t epnum);
static uint8_t *USBD_Composite_GetCfgDesc(uint16_t *length);
static uint8_t *USBD_Composite_GetDeviceQualifierDesc(uint16_t *length);
#if (USBD_SUPPORT_USER_STRING_DESC == 1U)
static uint8_t *USBD_Composite_GetUsrStrDescriptor(USBD_HandleTypeDef *pdev,
                                                    uint8_t index,
                                                    uint16_t *length);
#endif
static uint8_t USBD_Composite_CDCSetup(USBD_HandleTypeDef *pdev,
                                       USBD_SetupReqTypedef *req,
                                       uint8_t port);
static uint8_t USBD_Composite_CDCInterfaceToPort(uint8_t interface);
static uint8_t USBD_Composite_CDCInEpToPort(uint8_t epnum);
static uint8_t USBD_Composite_CDCOutEpToPort(uint8_t epnum);
static uint8_t USBD_Composite_CDCInEndpoint(uint8_t port);
static uint8_t USBD_Composite_CDCOutEndpoint(uint8_t port);
static void USBD_Composite_CDCStartNextTx(USBD_HandleTypeDef *pdev,
                                          USBD_Composite_HandleTypeDef *hcomp,
                                          uint8_t port);
static uint8_t USBD_Composite_GSSetup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req);
static uint8_t USBD_Composite_GSNormalizeChannel(uint8_t channel);
static void USBD_Composite_SendStatusIfDeviceRequest(USBD_HandleTypeDef *pdev,
                                                     USBD_SetupReqTypedef *req);
static uint8_t USBD_Composite_GSDlcToBytes(uint32_t data_length);
static uint32_t USBD_Composite_GSBitrateFromTiming(const GS_DeviceBitTimingTypeDef *timing);
static uint8_t USBD_Composite_GSEnqueueTxFrame(USBD_Composite_HandleTypeDef *hcomp,
                                               const GS_HostFrameTypeDef *frame,
                                               uint16_t length);
static void USBD_Composite_GSApplyMode(USBD_Composite_HandleTypeDef *hcomp, uint8_t channel);
static void USBD_Composite_GSHandleOutFrame(USBD_HandleTypeDef *pdev,
                                            USBD_Composite_HandleTypeDef *hcomp,
                                            uint32_t rx_length);
static void USBD_Composite_GSStartNextTx(USBD_HandleTypeDef *pdev,
                                         USBD_Composite_HandleTypeDef *hcomp);
static void USBD_Composite_OpenCdcEndpoints(USBD_HandleTypeDef *pdev);
static void USBD_Composite_CloseCdcEndpoints(USBD_HandleTypeDef *pdev);
static void USBD_Composite_OpenGsEndpoints(USBD_HandleTypeDef *pdev);
static void USBD_Composite_CloseGsEndpoints(USBD_HandleTypeDef *pdev);

USBD_ClassTypeDef USBD_Composite =
{
  USBD_Composite_Init,
  USBD_Composite_DeInit,
  USBD_Composite_Setup,
  NULL,
  USBD_Composite_EP0_RxReady,
  USBD_Composite_DataIn,
  USBD_Composite_DataOut,
  NULL,
  NULL,
  NULL,
  USBD_Composite_GetCfgDesc,
  USBD_Composite_GetCfgDesc,
  USBD_Composite_GetCfgDesc,
  USBD_Composite_GetDeviceQualifierDesc,
#if (USBD_SUPPORT_USER_STRING_DESC == 1U)
  USBD_Composite_GetUsrStrDescriptor,
#endif
};

__ALIGN_BEGIN static uint8_t USBD_Composite_CfgDesc[USB_COMPOSITE_CONFIG_DESC_SIZ] __ALIGN_END =
{
  0x09,                                      /* bLength: Configuration Descriptor size */
  USB_DESC_TYPE_CONFIGURATION,               /* bDescriptorType: Configuration */
  LOBYTE(USB_COMPOSITE_CONFIG_DESC_SIZ),     /* wTotalLength */
  HIBYTE(USB_COMPOSITE_CONFIG_DESC_SIZ),
  0x07,                                      /* bNumInterfaces */
  0x01,                                      /* bConfigurationValue */
  0x00,                                      /* iConfiguration */
  0xC0,                                      /* bmAttributes: self powered */
  0x32,                                      /* bMaxPower 100 mA */

  /* Interface 0: gs_usb */
  0x09,                                      /* bLength */
  USB_DESC_TYPE_INTERFACE,                   /* bDescriptorType */
  GS_USB_INTERFACE,                          /* bInterfaceNumber */
  0x00,                                      /* bAlternateSetting */
  0x02,                                      /* bNumEndpoints */
  0xFF,                                      /* bInterfaceClass: vendor specific */
  0xFF,                                      /* bInterfaceSubClass */
  0xFF,                                      /* bInterfaceProtocol */
  0x00,                                      /* iInterface */

  0x07,                                      /* bLength */
  USB_DESC_TYPE_ENDPOINT,                    /* bDescriptorType */
  GS_USB_BULK_OUT_EP,                        /* bEndpointAddress */
  USBD_EP_TYPE_BULK,                         /* bmAttributes */
  LOBYTE(GS_USB_BULK_PACKET_SIZE),           /* wMaxPacketSize */
  HIBYTE(GS_USB_BULK_PACKET_SIZE),
  0x00,                                      /* bInterval */

  0x07,                                      /* bLength */
  USB_DESC_TYPE_ENDPOINT,                    /* bDescriptorType */
  GS_USB_BULK_IN_EP,                         /* bEndpointAddress */
  USBD_EP_TYPE_BULK,                         /* bmAttributes */
  LOBYTE(GS_USB_BULK_PACKET_SIZE),           /* wMaxPacketSize */
  HIBYTE(GS_USB_BULK_PACKET_SIZE),
  0x00,                                      /* bInterval */

  /* IAD: CDC ACM occupies interfaces 1 and 2 */
  0x08,                                      /* bLength */
  USB_DESC_TYPE_IAD,                         /* bDescriptorType */
  CDC_CMD_INTERFACE,                         /* bFirstInterface */
  0x02,                                      /* bInterfaceCount */
  0x02,                                      /* bFunctionClass: CDC */
  0x02,                                      /* bFunctionSubClass: ACM */
  0x01,                                      /* bFunctionProtocol: AT commands */
  CDC_MANAGEMENT_STRING_INDEX,               /* iFunction */

  /* Interface 1: CDC communication */
  0x09,                                      /* bLength */
  USB_DESC_TYPE_INTERFACE,                   /* bDescriptorType */
  CDC_CMD_INTERFACE,                         /* bInterfaceNumber */
  0x00,                                      /* bAlternateSetting */
  0x01,                                      /* bNumEndpoints */
  0x02,                                      /* bInterfaceClass: CDC */
  0x02,                                      /* bInterfaceSubClass: ACM */
  0x01,                                      /* bInterfaceProtocol */
  CDC_MANAGEMENT_STRING_INDEX,               /* iInterface */

  0x05,                                      /* bLength */
  0x24,                                      /* bDescriptorType: CS_INTERFACE */
  0x00,                                      /* bDescriptorSubtype: Header */
  0x10, 0x01,                                /* bcdCDC */

  0x05,                                      /* bFunctionLength */
  0x24,                                      /* bDescriptorType: CS_INTERFACE */
  0x01,                                      /* bDescriptorSubtype: Call Management */
  0x00,                                      /* bmCapabilities */
  CDC_DATA_INTERFACE,                        /* bDataInterface */

  0x04,                                      /* bFunctionLength */
  0x24,                                      /* bDescriptorType: CS_INTERFACE */
  0x02,                                      /* bDescriptorSubtype: ACM */
  0x02,                                      /* bmCapabilities */

  0x05,                                      /* bFunctionLength */
  0x24,                                      /* bDescriptorType: CS_INTERFACE */
  0x06,                                      /* bDescriptorSubtype: Union */
  CDC_CMD_INTERFACE,                         /* bMasterInterface */
  CDC_DATA_INTERFACE,                        /* bSlaveInterface0 */

  0x07,                                      /* bLength */
  USB_DESC_TYPE_ENDPOINT,                    /* bDescriptorType */
  CDC_CMD_EP,                                /* bEndpointAddress */
  USBD_EP_TYPE_INTR,                         /* bmAttributes */
  LOBYTE(CDC_CMD_PACKET_SIZE),               /* wMaxPacketSize */
  HIBYTE(CDC_CMD_PACKET_SIZE),
  CDC_FS_BINTERVAL,                          /* bInterval */

  /* Interface 2: CDC data */
  0x09,                                      /* bLength */
  USB_DESC_TYPE_INTERFACE,                   /* bDescriptorType */
  CDC_DATA_INTERFACE,                        /* bInterfaceNumber */
  0x00,                                      /* bAlternateSetting */
  0x02,                                      /* bNumEndpoints */
  0x0A,                                      /* bInterfaceClass: CDC Data */
  0x00,                                      /* bInterfaceSubClass */
  0x00,                                      /* bInterfaceProtocol */
  CDC_MANAGEMENT_STRING_INDEX,               /* iInterface */

  0x07,                                      /* bLength */
  USB_DESC_TYPE_ENDPOINT,                    /* bDescriptorType */
  CDC_OUT_EP,                                /* bEndpointAddress */
  USBD_EP_TYPE_BULK,                         /* bmAttributes */
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE),       /* wMaxPacketSize */
  HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE),
  0x00,                                      /* bInterval */

  0x07,                                      /* bLength */
  USB_DESC_TYPE_ENDPOINT,                    /* bDescriptorType */
  CDC_IN_EP,                                 /* bEndpointAddress */
  USBD_EP_TYPE_BULK,                         /* bmAttributes */
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE),       /* wMaxPacketSize */
  HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE),
  0x00,                                      /* bInterval */

  /* IAD: native RS485-A CDC ACM occupies interfaces 3 and 4. */
  0x08, USB_DESC_TYPE_IAD, CDC_RS485A_CMD_INTERFACE, 0x02,
  0x02, 0x02, 0x01, CDC_RS485_STRING_INDEX,
  0x09, USB_DESC_TYPE_INTERFACE, CDC_RS485A_CMD_INTERFACE, 0x00, 0x01,
  0x02, 0x02, 0x01, CDC_RS485_STRING_INDEX,
  0x05, 0x24, 0x00, 0x10, 0x01,
  0x05, 0x24, 0x01, 0x00, CDC_RS485A_DATA_INTERFACE,
  0x04, 0x24, 0x02, 0x02,
  0x05, 0x24, 0x06, CDC_RS485A_CMD_INTERFACE, CDC_RS485A_DATA_INTERFACE,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485A_CMD_EP, USBD_EP_TYPE_INTR,
  LOBYTE(CDC_CMD_PACKET_SIZE), HIBYTE(CDC_CMD_PACKET_SIZE), CDC_FS_BINTERVAL,
  0x09, USB_DESC_TYPE_INTERFACE, CDC_RS485A_DATA_INTERFACE, 0x00, 0x02,
  0x0A, 0x00, 0x00, CDC_RS485_STRING_INDEX,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485A_OUT_EP, USBD_EP_TYPE_BULK,
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), 0x00,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485A_IN_EP, USBD_EP_TYPE_BULK,
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), 0x00,

  /* IAD: native RS485-B CDC ACM occupies interfaces 5 and 6. */
  0x08, USB_DESC_TYPE_IAD, CDC_RS485B_CMD_INTERFACE, 0x02,
  0x02, 0x02, 0x01, CDC_RS485_STRING_INDEX,
  0x09, USB_DESC_TYPE_INTERFACE, CDC_RS485B_CMD_INTERFACE, 0x00, 0x01,
  0x02, 0x02, 0x01, CDC_RS485_STRING_INDEX,
  0x05, 0x24, 0x00, 0x10, 0x01,
  0x05, 0x24, 0x01, 0x00, CDC_RS485B_DATA_INTERFACE,
  0x04, 0x24, 0x02, 0x02,
  0x05, 0x24, 0x06, CDC_RS485B_CMD_INTERFACE, CDC_RS485B_DATA_INTERFACE,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485B_CMD_EP, USBD_EP_TYPE_INTR,
  LOBYTE(CDC_CMD_PACKET_SIZE), HIBYTE(CDC_CMD_PACKET_SIZE), CDC_FS_BINTERVAL,
  0x09, USB_DESC_TYPE_INTERFACE, CDC_RS485B_DATA_INTERFACE, 0x00, 0x02,
  0x0A, 0x00, 0x00, CDC_RS485_STRING_INDEX,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485B_OUT_EP, USBD_EP_TYPE_BULK,
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), 0x00,
  0x07, USB_DESC_TYPE_ENDPOINT, CDC_RS485B_IN_EP, USBD_EP_TYPE_BULK,
  LOBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), HIBYTE(CDC_DATA_FS_MAX_PACKET_SIZE), 0x00
};

/* WCID 1.0 extended compatible-ID descriptor. Only interface 0 is WinUSB;
 * the management and RS485 CDC functions remain on Windows inbox usbser. */
__ALIGN_BEGIN static const uint8_t USBD_Composite_WinUsbCompatId[40U] __ALIGN_END =
{
  40U, 0U, 0U, 0U, 0x00, 0x01, 0x04, 0x00,
  0x01, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
  GS_USB_INTERFACE, 0x01,
  'W', 'I', 'N', 'U', 'S', 'B', 0U, 0U,
  0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
  0U, 0U, 0U, 0U, 0U, 0U
};

/* WCID 1.0 extended-properties descriptor for the gs_usb interface.
 * WinUSB binding alone is not enough for applications that enumerate the
 * standard candleLight device-interface GUID (for example CANgaroo's
 * CandleAPI backend).  DeviceInterfaceGUIDs is a REG_MULTI_SZ, so both the
 * property name and data are UTF-16LE and the data ends with an empty string. */
__ALIGN_BEGIN static const uint8_t USBD_Composite_WinUsbProperties[] __ALIGN_END =
{
  /* Extended-properties header. */
  0x92U, 0x00U, 0x00U, 0x00U,             /* dwLength = 146 */
  0x00U, 0x01U,                           /* bcdVersion = 1.00 */
  0x05U, 0x00U,                           /* wIndex = extended properties */
  0x01U, 0x00U,                           /* wCount = 1 */

  /* Custom-property section. */
  0x88U, 0x00U, 0x00U, 0x00U,             /* dwSize = 136 */
  0x07U, 0x00U, 0x00U, 0x00U,             /* REG_MULTI_SZ */
  0x2AU, 0x00U,                           /* wPropertyNameLength = 42 */
  'D', 0U, 'e', 0U, 'v', 0U, 'i', 0U, 'c', 0U, 'e', 0U,
  'I', 0U, 'n', 0U, 't', 0U, 'e', 0U, 'r', 0U, 'f', 0U,
  'a', 0U, 'c', 0U, 'e', 0U, 'G', 0U, 'U', 0U, 'I', 0U,
  'D', 0U, 's', 0U, 0U, 0U,
  0x50U, 0x00U, 0x00U, 0x00U,             /* dwPropertyDataLength = 80 */
  '{', 0U, 'c', 0U, '1', 0U, '5', 0U, 'b', 0U, '4', 0U,
  '3', 0U, '0', 0U, '8', 0U, '-', 0U, '0', 0U, '4', 0U,
  'd', 0U, '3', 0U, '-', 0U, '1', 0U, '1', 0U, 'e', 0U,
  '6', 0U, '-', 0U, 'b', 0U, '3', 0U, 'e', 0U, 'a', 0U,
  '-', 0U, '6', 0U, '0', 0U, '5', 0U, '7', 0U, '1', 0U,
  '8', 0U, '9', 0U, 'e', 0U, '6', 0U, '4', 0U, '4', 0U,
  '3', 0U, '}', 0U, 0U, 0U, 0U, 0U
};

_Static_assert(sizeof(USBD_Composite_WinUsbProperties) == 146U,
               "WCID extended-properties descriptor size mismatch");

__ALIGN_BEGIN static uint8_t USBD_Composite_DeviceQualifierDesc[USB_LEN_DEV_QUALIFIER_DESC] __ALIGN_END =
{
  USB_LEN_DEV_QUALIFIER_DESC,
  USB_DESC_TYPE_DEVICE_QUALIFIER,
  0x00,
  0x02,
  0xEF,
  0x02,
  0x01,
  USB_COMPOSITE_MAX_PACKET,
  0x01,
  0x00,
};

static const GS_DeviceConfigTypeDef gs_device_config =
{
  0U,
  0U,
  0U,
  (uint8_t)(GS_CAN_CHANNELS - 1U),
  2U,
  1U,
};

static const GS_DeviceBtConstTypeDef gs_bt_const =
{
  GS_USB_SUPPORTED_FEATURES,
  60000000U,
  2U,
  256U,
  1U,
  128U,
  128U,
  1U,
  512U,
  1U,
};

static const GS_DeviceBtConstExtTypeDef gs_bt_const_ext =
{
  GS_USB_SUPPORTED_FEATURES,
  60000000U,
  2U,
  256U,
  1U,
  128U,
  128U,
  1U,
  512U,
  1U,
  2U,
  32U,
  1U,
  16U,
  16U,
  1U,
  32U,
  1U,
};

static const uint32_t gs_termination[GS_CAN_CHANNELS] =
{
  0U,
  0U,
};

static uint8_t USBD_Composite_Init(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  UNUSED(cfgidx);

  USBD_Composite_HandleTypeDef *hcomp;

  hcomp = (USBD_Composite_HandleTypeDef *)USBD_malloc(sizeof(USBD_Composite_HandleTypeDef));
  if (hcomp == NULL)
  {
    pdev->pClassData = NULL;
    return (uint8_t)USBD_EMEM;
  }

  (void)memset(hcomp, 0, sizeof(USBD_Composite_HandleTypeDef));
  for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
  {
    hcomp->cdc[port].CmdOpCode = 0xFFU;
  }
  hcomp->cdc_pending_port = 0xFFU;
  hcomp->gs_pending_request = 0xFFU;
  for (uint8_t channel = 0U; channel < GS_CAN_CHANNELS; channel++)
  {
    hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
  }
  pdev->pClassData = (void *)hcomp;
  pdev->pClassDataCmsit[pdev->classId] = (void *)hcomp;

  USBD_Composite_OpenGsEndpoints(pdev);
  USBD_Composite_OpenCdcEndpoints(pdev);

  if (pdev->pUserData[pdev->classId] != NULL)
  {
    for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
    {
      ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Init(port);
    }
  }

  for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
  {
    uint8_t out_ep = USBD_Composite_CDCOutEndpoint(port);
    hcomp->cdc[port].TxState = 0U;
    hcomp->cdc[port].RxState = 0U;
    if (hcomp->cdc[port].RxBuffer != NULL)
    {
      (void)USBD_LL_PrepareReceive(pdev, out_ep,
                                   hcomp->cdc[port].RxBuffer,
                                   CDC_DATA_FS_OUT_PACKET_SIZE);
    }
  }

  (void)USBD_LL_PrepareReceive(pdev, GS_USB_BULK_OUT_EP, hcomp->gs_rx_buffer,
                               sizeof(hcomp->gs_rx_buffer));

  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_DeInit(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  UNUSED(cfgidx);

  USBD_Composite_CloseGsEndpoints(pdev);
  USBD_Composite_CloseCdcEndpoints(pdev);

  if (pdev->pUserData[pdev->classId] != NULL)
  {
    for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
    {
      ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->DeInit(port);
    }
  }

  if (pdev->pClassData != NULL)
  {
    USBD_free(pdev->pClassData);
    pdev->pClassData = NULL;
    pdev->pClassDataCmsit[pdev->classId] = NULL;
  }

  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_Setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
  uint8_t request_type = req->bmRequest & USB_REQ_TYPE_MASK;
  uint8_t request_recipient = req->bmRequest & USB_REQ_RECIPIENT_MASK;
  uint8_t interface = (uint8_t)(req->wIndex & 0x00FFU);
  uint8_t port = USBD_Composite_CDCInterfaceToPort(interface);

  if (request_type == USB_REQ_TYPE_VENDOR)
  {
    if ((req->bRequest == MS_OS_VENDOR_CODE) &&
        (req->wIndex == MS_OS_EXT_COMPAT_ID_INDEX) &&
        (request_recipient == USB_REQ_RECIPIENT_DEVICE) &&
        ((req->bmRequest & 0x80U) != 0U))
    {
      uint16_t length = MIN(req->wLength,
                            sizeof(USBD_Composite_WinUsbCompatId));
      (void)USBD_CtlSendData(pdev,
                             (uint8_t *)USBD_Composite_WinUsbCompatId,
                             length);
      return (uint8_t)USBD_OK;
    }
    if ((req->bRequest == MS_OS_VENDOR_CODE) &&
        (req->wIndex == MS_OS_EXT_PROPERTIES_INDEX) &&
        (req->wValue == ((uint16_t)GS_USB_INTERFACE << 8U)) &&
        ((request_recipient == USB_REQ_RECIPIENT_INTERFACE) ||
         (request_recipient == USB_REQ_RECIPIENT_DEVICE)) &&
        ((req->bmRequest & 0x80U) != 0U))
    {
      /* Windows normally retrieves WCID 1.0 extended properties with an
       * interface-recipient request (bmRequestType 0xC1).  Accept the
       * device-recipient form (0xC0) too, matching candleLight firmware and
       * accommodating host-controller implementations that use that form. */
      uint16_t length = MIN(req->wLength,
                            sizeof(USBD_Composite_WinUsbProperties));
      (void)USBD_CtlSendData(pdev,
                             (uint8_t *)USBD_Composite_WinUsbProperties,
                             length);
      return (uint8_t)USBD_OK;
    }
    if (interface != GS_USB_INTERFACE)
    {
      USBD_CtlError(pdev, req);
      return (uint8_t)USBD_FAIL;
    }
    return USBD_Composite_GSSetup(pdev, req);
  }

  if (request_type == USB_REQ_TYPE_CLASS)
  {
    if (port < USBD_COMPOSITE_CDC_PORTS)
    {
      return USBD_Composite_CDCSetup(pdev, req, port);
    }
    USBD_CtlError(pdev, req);
    return (uint8_t)USBD_FAIL;
  }

  if (request_type == USB_REQ_TYPE_STANDARD)
  {
    switch (req->bRequest)
    {
      case USB_REQ_GET_INTERFACE:
      case USB_REQ_SET_INTERFACE:
      case USB_REQ_GET_STATUS:
      case USB_REQ_CLEAR_FEATURE:
        if (port < USBD_COMPOSITE_CDC_PORTS)
        {
          return USBD_Composite_CDCSetup(pdev, req, port);
        }
        if (interface == GS_USB_INTERFACE)
        {
          uint8_t alt = 0U;
          uint16_t status = 0U;
          if (req->bRequest == USB_REQ_GET_INTERFACE)
          {
            (void)USBD_CtlSendData(pdev, &alt, 1U);
          }
          else if (req->bRequest == USB_REQ_GET_STATUS)
          {
            (void)USBD_CtlSendData(pdev, (uint8_t *)&status, 2U);
          }
          return (uint8_t)USBD_OK;
        }
        break;

      default:
        if (req->wLength == 0U)
        {
          return (uint8_t)USBD_OK;
        }
        break;
    }
  }

  USBD_CtlError(pdev, req);
  return (uint8_t)USBD_FAIL;
}

static uint8_t USBD_Composite_EP0_RxReady(USBD_HandleTypeDef *pdev)
{
  USBD_Composite_HandleTypeDef *hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;

  if (hcomp == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  if (hcomp->gs_pending_request != 0xFFU)
  {
    if (hcomp->gs_pending_request == GS_USB_BREQ_HOST_FORMAT)
    {
      if (hcomp->gs_pending_length == sizeof(GS_HostConfigTypeDef))
      {
        (void)memcpy(&hcomp->host_config,
                     hcomp->gs_ctrl_data,
                     sizeof(GS_HostConfigTypeDef));
      }
    }
    else if (hcomp->gs_pending_channel < GS_CAN_CHANNELS)
    {
      if ((hcomp->gs_pending_request == GS_USB_BREQ_BITTIMING) &&
          (hcomp->gs_pending_length == sizeof(GS_DeviceBitTimingTypeDef)))
      {
        (void)memcpy(&hcomp->bit_timing[hcomp->gs_pending_channel],
                     hcomp->gs_ctrl_data,
                     sizeof(GS_DeviceBitTimingTypeDef));
      }
      else if ((hcomp->gs_pending_request == GS_USB_BREQ_DATA_BITTIMING) &&
               (hcomp->gs_pending_length == sizeof(GS_DeviceBitTimingTypeDef)))
      {
        (void)memcpy(&hcomp->data_bit_timing[hcomp->gs_pending_channel],
                     hcomp->gs_ctrl_data,
                     sizeof(GS_DeviceBitTimingTypeDef));
      }
      else if ((hcomp->gs_pending_request == GS_USB_BREQ_MODE) &&
               (hcomp->gs_pending_length == sizeof(GS_DeviceModeTypeDef)))
      {
        (void)memcpy(&hcomp->mode[hcomp->gs_pending_channel],
                     hcomp->gs_ctrl_data,
                     sizeof(GS_DeviceModeTypeDef));
        USBD_Composite_GSApplyMode(hcomp, hcomp->gs_pending_channel);
      }
      else if (hcomp->gs_pending_request == GS_USB_BREQ_BUS_OFF_RECOVERY)
      {
        (void)socketcan_request_bus_off_recovery(hcomp->gs_pending_channel);
      }
    }

    hcomp->gs_pending_request = 0xFFU;
    hcomp->gs_pending_channel = 0U;
    hcomp->gs_pending_length = 0U;
    return (uint8_t)USBD_OK;
  }

  if ((pdev->pUserData[pdev->classId] != NULL) &&
      (hcomp->cdc_pending_port < USBD_COMPOSITE_CDC_PORTS))
  {
    uint8_t port = hcomp->cdc_pending_port;
    ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Control(
        port, hcomp->cdc[port].CmdOpCode, (uint8_t *)hcomp->cdc[port].data,
        (uint16_t)hcomp->cdc[port].CmdLength);
    hcomp->cdc[port].CmdOpCode = 0xFFU;
    hcomp->cdc_pending_port = 0xFFU;
  }

  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_DataIn(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  USBD_Composite_HandleTypeDef *hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  uint8_t port;

  if (hcomp == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  port = USBD_Composite_CDCInEpToPort(epnum);
  if (port < USBD_COMPOSITE_CDC_PORTS)
  {
    PCD_HandleTypeDef *hpcd = (PCD_HandleTypeDef *)pdev->pData;

    if ((pdev->ep_in[epnum].total_length > 0U) &&
        ((pdev->ep_in[epnum].total_length % hpcd->IN_ep[epnum].maxpacket) == 0U))
    {
      pdev->ep_in[epnum].total_length = 0U;
      (void)USBD_LL_Transmit(pdev, epnum, NULL, 0U);
    }
    else
    {
      hcomp->cdc[port].TxState = 0U;

      if ((port != USBD_COMPOSITE_MANAGEMENT_PORT) &&
          (hcomp->cdc_tx_count[port - USBD_COMPOSITE_RS485A_PORT] > 0U))
      {
        uint8_t native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
        hcomp->cdc_tx_tail[native_port] =
            (uint8_t)((hcomp->cdc_tx_tail[native_port] + 1U) %
                      CDC_NATIVE_TX_FIFO_DEPTH);
        hcomp->cdc_tx_count[native_port]--;
      }

      if ((pdev->pUserData[pdev->classId] != NULL) &&
          (((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->TransmitCplt != NULL))
      {
        ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->TransmitCplt(
            port, hcomp->cdc[port].TxBuffer, &hcomp->cdc[port].TxLength,
            epnum);
      }

      if (port != USBD_COMPOSITE_MANAGEMENT_PORT)
      {
        USBD_Composite_CDCStartNextTx(pdev, hcomp, port);
      }
    }
  }
  else if (epnum == (GS_USB_BULK_IN_EP & 0x0FU))
  {
    hcomp->gs_tx_busy = 0U;
    USBD_Composite_GSStartNextTx(pdev, hcomp);
  }

  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_DataOut(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  USBD_Composite_HandleTypeDef *hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  uint8_t port;

  if (hcomp == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  port = USBD_Composite_CDCOutEpToPort(epnum);
  if (port < USBD_COMPOSITE_CDC_PORTS)
  {
    hcomp->cdc[port].RxLength = USBD_LL_GetRxDataSize(pdev, epnum);

    if ((pdev->pUserData[pdev->classId] != NULL) &&
        (((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Receive != NULL))
    {
      int8_t result =
          ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Receive(
              port, hcomp->cdc[port].RxBuffer, &hcomp->cdc[port].RxLength);

      if ((port != USBD_COMPOSITE_MANAGEMENT_PORT) &&
          (result != (int8_t)USBD_OK))
      {
        hcomp->cdc_rx_paused[port - USBD_COMPOSITE_RS485A_PORT] = 1U;
        return (uint8_t)USBD_OK;
      }
    }

    /* The management callback rearms EP3 through
     * USBD_CDC_ReceivePacket().  Native ports are rearmed here. */
    if (port != USBD_COMPOSITE_MANAGEMENT_PORT)
    {
      (void)USBD_LL_PrepareReceive(pdev, USBD_Composite_CDCOutEndpoint(port),
                                   hcomp->cdc[port].RxBuffer,
                                   CDC_DATA_FS_OUT_PACKET_SIZE);
    }
  }
  else if (epnum == (GS_USB_BULK_OUT_EP & 0x0FU))
  {
    uint32_t rx_length = USBD_LL_GetRxDataSize(pdev, epnum);
    USBD_Composite_GSHandleOutFrame(pdev, hcomp, rx_length);
    (void)USBD_LL_PrepareReceive(pdev, GS_USB_BULK_OUT_EP, hcomp->gs_rx_buffer,
                                 sizeof(hcomp->gs_rx_buffer));
  }

  return (uint8_t)USBD_OK;
}

static uint8_t *USBD_Composite_GetCfgDesc(uint16_t *length)
{
  *length = (uint16_t)sizeof(USBD_Composite_CfgDesc);
  return USBD_Composite_CfgDesc;
}

static uint8_t *USBD_Composite_GetDeviceQualifierDesc(uint16_t *length)
{
  *length = (uint16_t)sizeof(USBD_Composite_DeviceQualifierDesc);
  return USBD_Composite_DeviceQualifierDesc;
}

#if (USBD_SUPPORT_USER_STRING_DESC == 1U)
static uint8_t *USBD_Composite_GetUsrStrDescriptor(USBD_HandleTypeDef *pdev,
                                                    uint8_t index,
                                                    uint16_t *length)
{
  static uint8_t descriptor[CDC_INTERFACE_STRING_BUFFER_SIZE];

  UNUSED(pdev);
  if (index != CDC_RS485_STRING_INDEX)
  {
    *length = 0U;
    return NULL;
  }

  USBD_GetString((uint8_t *)CDC_RS485_INTERFACE_STRING, descriptor, length);
  return descriptor;
}
#endif

static uint8_t USBD_Composite_CDCSetup(USBD_HandleTypeDef *pdev,
                                       USBD_SetupReqTypedef *req,
                                       uint8_t port)
{
  USBD_Composite_HandleTypeDef *hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  uint16_t len;
  uint8_t ifalt = 0U;
  uint16_t status_info = 0U;
  USBD_StatusTypeDef ret = USBD_OK;

  if ((hcomp == NULL) || (port >= USBD_COMPOSITE_CDC_PORTS))
  {
    return (uint8_t)USBD_FAIL;
  }

  switch (req->bmRequest & USB_REQ_TYPE_MASK)
  {
    case USB_REQ_TYPE_CLASS:
      if (req->wLength != 0U)
      {
        if ((req->bmRequest & 0x80U) != 0U)
        {
          if (pdev->pUserData[pdev->classId] != NULL)
          {
            ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Control(
                port, req->bRequest, (uint8_t *)hcomp->cdc[port].data,
                req->wLength);
          }

          len = MIN(CDC_REQ_MAX_DATA_SIZE, req->wLength);
          (void)USBD_CtlSendData(pdev, (uint8_t *)hcomp->cdc[port].data, len);
        }
        else
        {
          hcomp->cdc[port].CmdOpCode = req->bRequest;
          hcomp->cdc[port].CmdLength =
              (uint8_t)MIN(CDC_REQ_MAX_DATA_SIZE, req->wLength);
          hcomp->cdc_pending_port = port;

          (void)USBD_CtlPrepareRx(pdev, (uint8_t *)hcomp->cdc[port].data,
                                  hcomp->cdc[port].CmdLength);
        }
      }
      else
      {
        if (pdev->pUserData[pdev->classId] != NULL)
        {
          ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Control(
              port, req->bRequest, (uint8_t *)req, 0U);
        }
      }
      break;

    case USB_REQ_TYPE_STANDARD:
      switch (req->bRequest)
      {
        case USB_REQ_GET_STATUS:
          if (pdev->dev_state == USBD_STATE_CONFIGURED)
          {
            (void)USBD_CtlSendData(pdev, (uint8_t *)&status_info, 2U);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_GET_INTERFACE:
          if (pdev->dev_state == USBD_STATE_CONFIGURED)
          {
            (void)USBD_CtlSendData(pdev, &ifalt, 1U);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_SET_INTERFACE:
          if (pdev->dev_state != USBD_STATE_CONFIGURED)
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_CLEAR_FEATURE:
          break;

        default:
          if (req->wLength != 0U)
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;
      }
      break;

    default:
      if (req->wLength != 0U)
      {
        USBD_CtlError(pdev, req);
        ret = USBD_FAIL;
      }
      break;
  }

  return (uint8_t)ret;
}

static uint8_t USBD_Composite_GSSetup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
  USBD_Composite_HandleTypeDef *hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  uint8_t channel = USBD_Composite_GSNormalizeChannel((uint8_t)(req->wValue & 0x00FFU));
  uint16_t length;

  if (hcomp == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  if ((req->bmRequest & 0x80U) != 0U)
  {
    switch (req->bRequest)
    {
      case GS_USB_BREQ_DEVICE_CONFIG:
        length = MIN(req->wLength, sizeof(gs_device_config));
        (void)USBD_CtlSendData(pdev, (uint8_t *)&gs_device_config, length);
        break;

      case GS_USB_BREQ_BT_CONST:
        length = MIN(req->wLength, sizeof(gs_bt_const));
        (void)USBD_CtlSendData(pdev, (uint8_t *)&gs_bt_const, length);
        break;

      case GS_USB_BREQ_BT_CONST_EXT:
        length = MIN(req->wLength, sizeof(gs_bt_const_ext));
        (void)USBD_CtlSendData(pdev, (uint8_t *)&gs_bt_const_ext, length);
        break;

      case GS_USB_BREQ_GET_STATE:
      {
        uint32_t state;
        uint32_t rxerr;
        uint32_t txerr;

        if (socketcan_get_channel_state(channel,
                                        &state,
                                        &rxerr,
                                        &txerr) != 0)
        {
          state = GS_CAN_STATE_STOPPED;
          rxerr = 0U;
          txerr = 0U;
        }
        hcomp->state[channel].state = state;
        hcomp->state[channel].rxerr = rxerr;
        hcomp->state[channel].txerr = txerr;
        length = MIN(req->wLength, sizeof(hcomp->state[channel]));
        (void)USBD_CtlSendData(pdev, (uint8_t *)&hcomp->state[channel], length);
        break;
      }

      case GS_USB_BREQ_GET_TERMINATION:
        length = MIN(req->wLength, sizeof(gs_termination[channel]));
        (void)USBD_CtlSendData(pdev, (uint8_t *)&gs_termination[channel], length);
        break;

      default:
        length = MIN(req->wLength, sizeof(hcomp->gs_ctrl_data));
        (void)memset(hcomp->gs_ctrl_data, 0, length);
        (void)USBD_CtlSendData(pdev, hcomp->gs_ctrl_data, length);
        break;
    }
  }
  else
  {
    switch (req->bRequest)
    {
      case GS_USB_BREQ_HOST_FORMAT:
        length = MIN(req->wLength, sizeof(hcomp->gs_ctrl_data));

        if (length > 0U)
        {
          hcomp->gs_pending_request = req->bRequest;
          hcomp->gs_pending_channel = 0U;
          hcomp->gs_pending_length = length;
          (void)USBD_CtlPrepareRx(pdev, hcomp->gs_ctrl_data, length);
        }
        break;

      case GS_USB_BREQ_BITTIMING:
      case GS_USB_BREQ_MODE:
      case GS_USB_BREQ_DATA_BITTIMING:
      case GS_USB_BREQ_BUS_OFF_RECOVERY:
        length = MIN(req->wLength, sizeof(hcomp->gs_ctrl_data));

        if (length > 0U)
        {
          hcomp->gs_pending_request = req->bRequest;
          hcomp->gs_pending_channel = channel;
          hcomp->gs_pending_length = length;
          (void)USBD_CtlPrepareRx(pdev, hcomp->gs_ctrl_data, length);
        }
        break;

      case GS_USB_BREQ_BERR:
      case GS_USB_BREQ_TIMESTAMP:
      case GS_USB_BREQ_IDENTIFY:
      case GS_USB_BREQ_SET_TERMINATION:
      default:
        length = MIN(req->wLength, sizeof(hcomp->gs_ctrl_data));

        if (length > 0U)
        {
          hcomp->gs_pending_request = req->bRequest;
          hcomp->gs_pending_channel = channel;
          hcomp->gs_pending_length = length;
          (void)USBD_CtlPrepareRx(pdev, hcomp->gs_ctrl_data, length);
        }
        else
        {
          USBD_Composite_SendStatusIfDeviceRequest(pdev, req);
        }
        break;
    }
  }

  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_GSNormalizeChannel(uint8_t channel)
{
  if (channel >= GS_CAN_CHANNELS)
  {
    return 0U;
  }

  return channel;
}

static uint8_t USBD_Composite_GSDlcToBytes(uint32_t data_length)
{
  static const uint8_t dlc_to_bytes[16] =
  {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
    8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
  };

  return dlc_to_bytes[data_length & 0x0FU];
}

static uint32_t USBD_Composite_GSBitrateFromTiming(const GS_DeviceBitTimingTypeDef *timing)
{
  uint32_t tq_count;
  uint64_t divider;

  if ((timing == NULL) || (timing->brp == 0U))
  {
    return 0U;
  }

  tq_count = 1U + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2;
  if (tq_count == 0U)
  {
    return 0U;
  }

  divider = (uint64_t)timing->brp * (uint64_t)tq_count;
  if (divider == 0U)
  {
    return 0U;
  }

  return (uint32_t)(60000000ULL / divider);
}

static uint8_t USBD_Composite_GSEnqueueTxFrame(USBD_Composite_HandleTypeDef *hcomp,
                                               const GS_HostFrameTypeDef *frame,
                                               uint16_t length)
{
  uint32_t primask;

  if ((hcomp == NULL) || (frame == NULL) ||
      (length < sizeof(GS_HostFrameHeaderTypeDef)) ||
      (length > sizeof(GS_HostFrameTypeDef)))
  {
    return (uint8_t)USBD_FAIL;
  }

  primask = __get_PRIMASK();
  __disable_irq();

  /* Keep all Linux per-channel TX contexts releasable under RX overload. */
  if (((frame->header.echo_id == GS_HOST_FRAME_ECHO_ID_RX) &&
       (hcomp->gs_tx_count >= (GS_USB_TX_FIFO_DEPTH - GS_USB_TX_ECHO_RESERVE))) ||
      (hcomp->gs_tx_count >= GS_USB_TX_FIFO_DEPTH))
  {
    if (primask == 0U)
    {
      __enable_irq();
    }
    return (uint8_t)USBD_BUSY;
  }

  hcomp->gs_tx_fifo[hcomp->gs_tx_head].frame = *frame;
  hcomp->gs_tx_fifo[hcomp->gs_tx_head].length = length;
  hcomp->gs_tx_head++;
  if (hcomp->gs_tx_head >= GS_USB_TX_FIFO_DEPTH)
  {
    hcomp->gs_tx_head = 0U;
  }
  hcomp->gs_tx_count++;

  if (primask == 0U)
  {
    __enable_irq();
  }

  return (uint8_t)USBD_OK;
}

static void USBD_Composite_SendStatusIfDeviceRequest(USBD_HandleTypeDef *pdev,
                                                     USBD_SetupReqTypedef *req)
{
  if (((req->bmRequest & USB_REQ_RECIPIENT_MASK) == USB_REQ_RECIPIENT_DEVICE) &&
      (req->wLength == 0U))
  {
    (void)USBD_CtlSendStatus(pdev);
  }
}

static void USBD_Composite_GSApplyMode(USBD_Composite_HandleTypeDef *hcomp, uint8_t channel)
{
  uint32_t arb_bitrate;
  uint8_t fd_enabled;

  if (channel >= GS_CAN_CHANNELS)
  {
    return;
  }

  if (hcomp->mode[channel].mode == GS_USB_MODE_START)
  {
    fd_enabled = ((hcomp->mode[channel].flags & GS_USB_MODE_FLAG_FD) != 0U) ? 1U : 0U;
    hcomp->gs_fd_enabled[channel] = fd_enabled;

    if (socketcan_set_channel_features(channel,
                                       hcomp->mode[channel].flags &
                                       (GS_USB_MODE_FLAG_BERR_REPORTING |
                                        GS_USB_MODE_FLAG_BUS_OFF_RECOVERY)) != 0)
    {
      hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
      return;
    }

    if ((hcomp->bit_timing[channel].brp != 0U) &&
        (socketcan_configure_channel_timing(channel,
                                            hcomp->bit_timing[channel].prop_seg,
                                            hcomp->bit_timing[channel].phase_seg1,
                                            hcomp->bit_timing[channel].phase_seg2,
                                            hcomp->bit_timing[channel].sjw,
                                            hcomp->bit_timing[channel].brp) != 0))
    {
      hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
      return;
    }

    arb_bitrate = USBD_Composite_GSBitrateFromTiming(&hcomp->bit_timing[channel]);
    if ((hcomp->bit_timing[channel].brp == 0U) &&
        (arb_bitrate != 0U) &&
        (socketcan_configure_channel(channel, arb_bitrate) != 0))
    {
      hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
      return;
    }

    if (fd_enabled != 0U)
    {
      if ((hcomp->data_bit_timing[channel].brp != 0U) &&
          (socketcan_configure_channel_data_timing(channel,
                                                   hcomp->data_bit_timing[channel].prop_seg,
                                                   hcomp->data_bit_timing[channel].phase_seg1,
                                                   hcomp->data_bit_timing[channel].phase_seg2,
                                                   hcomp->data_bit_timing[channel].sjw,
                                                   hcomp->data_bit_timing[channel].brp) != 0))
      {
        hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
        return;
      }
    }

    if (socketcan_set_channel_fd_mode(channel, fd_enabled) != 0)
    {
      hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
      return;
    }

    if (socketcan_set_channel_started(channel, 1U) != 0)
    {
      hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
      return;
    }

    hcomp->state[channel].state = GS_CAN_STATE_ERROR_ACTIVE;
  }
  else if (hcomp->mode[channel].mode == GS_USB_MODE_RESET)
  {
    (void)socketcan_set_channel_started(channel, 0U);
    (void)socketcan_set_channel_features(channel, 0U);
    hcomp->gs_fd_enabled[channel] = 0U;
    hcomp->state[channel].state = GS_CAN_STATE_STOPPED;
    hcomp->state[channel].rxerr = 0U;
    hcomp->state[channel].txerr = 0U;
  }
}

static void USBD_Composite_GSHandleOutFrame(USBD_HandleTypeDef *pdev,
                                            USBD_Composite_HandleTypeDef *hcomp,
                                            uint32_t rx_length)
{
  GS_HostFrameTypeDef frame;
  uint8_t is_fd;
  uint8_t data_len;
  uint16_t echo_length;
  uint16_t min_length;

  if (rx_length < sizeof(GS_HostFrameHeaderTypeDef))
  {
    return;
  }

  (void)memset(&frame, 0, sizeof(frame));
  (void)memcpy(&frame.header, hcomp->gs_rx_buffer, sizeof(frame.header));
  if (rx_length > sizeof(frame.header))
  {
    uint32_t copy_len = rx_length - sizeof(frame.header);
    if (copy_len > sizeof(frame.data))
    {
      copy_len = sizeof(frame.data);
    }
    (void)memcpy(frame.data, &hcomp->gs_rx_buffer[sizeof(frame.header)], copy_len);
  }

  is_fd = ((frame.header.flags & GS_CAN_FLAG_FD) != 0U) ? 1U : 0U;
  if (is_fd != 0U)
  {
    data_len = USBD_Composite_GSDlcToBytes(frame.header.can_dlc);
  }
  else
  {
    data_len = frame.header.can_dlc;
  }

  echo_length = (rx_length > sizeof(GS_HostFrameTypeDef)) ?
                (uint16_t)sizeof(GS_HostFrameTypeDef) :
                (uint16_t)rx_length;
  min_length = (uint16_t)(sizeof(GS_HostFrameHeaderTypeDef) + data_len);

  if ((frame.header.channel >= GS_CAN_CHANNELS) ||
      (frame.header.echo_id == GS_HOST_FRAME_ECHO_ID_RX) ||
      (frame.header.echo_id >= GS_USB_HOST_TX_CONTEXTS_PER_CHANNEL) ||
      ((is_fd == 0U) && (frame.header.can_dlc > GS_USB_CLASSIC_FRAME_DATA_SIZE)) ||
      ((is_fd != 0U) && (hcomp->gs_fd_enabled[frame.header.channel] == 0U)) ||
      ((is_fd != 0U) && ((frame.header.can_id & GS_CAN_RTR_FLAG) != 0U)) ||
      (frame.header.can_dlc > 0x0FU) ||
      (min_length > echo_length) ||
      (hcomp->state[frame.header.channel].state == GS_CAN_STATE_STOPPED))
  {
    return;
  }

  /* Always return the echo so a CAN-side fault cannot deadlock gs_usb. */
  (void)socketcan_enqueue_tx(frame.header.channel,
                             frame.header.can_id,
                             frame.header.can_dlc,
                             frame.header.flags,
                             frame.data);

  if (USBD_Composite_GSEnqueueTxFrame(hcomp, &frame, echo_length) == (uint8_t)USBD_OK)
  {
    USBD_Composite_GSStartNextTx(pdev, hcomp);
  }
}

static void USBD_Composite_GSStartNextTx(USBD_HandleTypeDef *pdev,
                                         USBD_Composite_HandleTypeDef *hcomp)
{
  uint8_t start_tx = 0U;
  uint32_t primask;

  if (hcomp == NULL)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();

  if ((hcomp->gs_tx_busy == 0U) && (hcomp->gs_tx_count > 0U))
  {
    hcomp->gs_tx_frame = hcomp->gs_tx_fifo[hcomp->gs_tx_tail];
    hcomp->gs_tx_tail++;
    if (hcomp->gs_tx_tail >= GS_USB_TX_FIFO_DEPTH)
    {
      hcomp->gs_tx_tail = 0U;
    }
    hcomp->gs_tx_count--;
    hcomp->gs_tx_busy = 1U;
    start_tx = 1U;
  }

  if (primask == 0U)
  {
    __enable_irq();
  }

  if (start_tx == 0U)
  {
    return;
  }

  pdev->ep_in[GS_USB_BULK_IN_EP & 0x0FU].total_length = hcomp->gs_tx_frame.length;
  if (USBD_LL_Transmit(pdev, GS_USB_BULK_IN_EP,
                       (uint8_t *)&hcomp->gs_tx_frame.frame,
                       hcomp->gs_tx_frame.length) != USBD_OK)
  {
    hcomp->gs_tx_busy = 0U;
  }
}

static uint8_t USBD_Composite_CDCInterfaceToPort(uint8_t interface)
{
  if ((interface == CDC_MANAGEMENT_CMD_INTERFACE) ||
      (interface == CDC_MANAGEMENT_DATA_INTERFACE))
  {
    return USBD_COMPOSITE_MANAGEMENT_PORT;
  }
  if ((interface == CDC_RS485A_CMD_INTERFACE) ||
      (interface == CDC_RS485A_DATA_INTERFACE))
  {
    return USBD_COMPOSITE_RS485A_PORT;
  }
  if ((interface == CDC_RS485B_CMD_INTERFACE) ||
      (interface == CDC_RS485B_DATA_INTERFACE))
  {
    return USBD_COMPOSITE_RS485B_PORT;
  }
  return 0xFFU;
}

static uint8_t USBD_Composite_CDCInEpToPort(uint8_t epnum)
{
  if (epnum == (CDC_IN_EP & 0x0FU)) return USBD_COMPOSITE_MANAGEMENT_PORT;
  if (epnum == (CDC_RS485A_IN_EP & 0x0FU)) return USBD_COMPOSITE_RS485A_PORT;
  if (epnum == (CDC_RS485B_IN_EP & 0x0FU)) return USBD_COMPOSITE_RS485B_PORT;
  return 0xFFU;
}

static uint8_t USBD_Composite_CDCOutEpToPort(uint8_t epnum)
{
  if (epnum == (CDC_OUT_EP & 0x0FU)) return USBD_COMPOSITE_MANAGEMENT_PORT;
  if (epnum == (CDC_RS485A_OUT_EP & 0x0FU)) return USBD_COMPOSITE_RS485A_PORT;
  if (epnum == (CDC_RS485B_OUT_EP & 0x0FU)) return USBD_COMPOSITE_RS485B_PORT;
  return 0xFFU;
}

static uint8_t USBD_Composite_CDCInEndpoint(uint8_t port)
{
  static const uint8_t endpoints[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_IN_EP, CDC_RS485A_IN_EP, CDC_RS485B_IN_EP};
  return (port < USBD_COMPOSITE_CDC_PORTS) ? endpoints[port] : 0U;
}

static uint8_t USBD_Composite_CDCOutEndpoint(uint8_t port)
{
  static const uint8_t endpoints[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_OUT_EP, CDC_RS485A_OUT_EP, CDC_RS485B_OUT_EP};
  return (port < USBD_COMPOSITE_CDC_PORTS) ? endpoints[port] : 0U;
}

static void USBD_Composite_OpenCdcEndpoints(USBD_HandleTypeDef *pdev)
{
  static const uint8_t in_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_IN_EP, CDC_RS485A_IN_EP, CDC_RS485B_IN_EP};
  static const uint8_t out_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_OUT_EP, CDC_RS485A_OUT_EP, CDC_RS485B_OUT_EP};
  static const uint8_t cmd_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_CMD_EP, CDC_RS485A_CMD_EP, CDC_RS485B_CMD_EP};

  for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
  {
    (void)USBD_LL_OpenEP(pdev, in_ep[port], USBD_EP_TYPE_BULK,
                         CDC_DATA_FS_IN_PACKET_SIZE);
    pdev->ep_in[in_ep[port] & 0x0FU].is_used = 1U;
    (void)USBD_LL_OpenEP(pdev, out_ep[port], USBD_EP_TYPE_BULK,
                         CDC_DATA_FS_OUT_PACKET_SIZE);
    pdev->ep_out[out_ep[port] & 0x0FU].is_used = 1U;
    pdev->ep_in[cmd_ep[port] & 0x0FU].bInterval = CDC_FS_BINTERVAL;
    (void)USBD_LL_OpenEP(pdev, cmd_ep[port], USBD_EP_TYPE_INTR,
                         CDC_CMD_PACKET_SIZE);
    pdev->ep_in[cmd_ep[port] & 0x0FU].is_used = 1U;
  }
}

static void USBD_Composite_CloseCdcEndpoints(USBD_HandleTypeDef *pdev)
{
  static const uint8_t in_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_IN_EP, CDC_RS485A_IN_EP, CDC_RS485B_IN_EP};
  static const uint8_t out_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_OUT_EP, CDC_RS485A_OUT_EP, CDC_RS485B_OUT_EP};
  static const uint8_t cmd_ep[USBD_COMPOSITE_CDC_PORTS] =
      {CDC_CMD_EP, CDC_RS485A_CMD_EP, CDC_RS485B_CMD_EP};

  for (uint8_t port = 0U; port < USBD_COMPOSITE_CDC_PORTS; port++)
  {
    (void)USBD_LL_CloseEP(pdev, in_ep[port]);
    pdev->ep_in[in_ep[port] & 0x0FU].is_used = 0U;
    (void)USBD_LL_CloseEP(pdev, out_ep[port]);
    pdev->ep_out[out_ep[port] & 0x0FU].is_used = 0U;
    (void)USBD_LL_CloseEP(pdev, cmd_ep[port]);
    pdev->ep_in[cmd_ep[port] & 0x0FU].is_used = 0U;
  }
}

static void USBD_Composite_OpenGsEndpoints(USBD_HandleTypeDef *pdev)
{
  (void)USBD_LL_OpenEP(pdev, GS_USB_BULK_IN_EP, USBD_EP_TYPE_BULK,
                       GS_USB_BULK_PACKET_SIZE);
  pdev->ep_in[GS_USB_BULK_IN_EP & 0x0FU].is_used = 1U;

  (void)USBD_LL_OpenEP(pdev, GS_USB_BULK_OUT_EP, USBD_EP_TYPE_BULK,
                       GS_USB_BULK_PACKET_SIZE);
  pdev->ep_out[GS_USB_BULK_OUT_EP & 0x0FU].is_used = 1U;
}

static void USBD_Composite_CloseGsEndpoints(USBD_HandleTypeDef *pdev)
{
  (void)USBD_LL_CloseEP(pdev, GS_USB_BULK_IN_EP);
  pdev->ep_in[GS_USB_BULK_IN_EP & 0x0FU].is_used = 0U;

  (void)USBD_LL_CloseEP(pdev, GS_USB_BULK_OUT_EP);
  pdev->ep_out[GS_USB_BULK_OUT_EP & 0x0FU].is_used = 0U;
}

uint8_t USBD_Composite_RegisterCDCInterface(USBD_HandleTypeDef *pdev,
                                            USBD_Composite_CDCItfTypeDef *fops)
{
  if (fops == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  pdev->pUserData[pdev->classId] = fops;
  return (uint8_t)USBD_OK;
}

uint8_t USBD_Composite_CDCSetRxBuffer(USBD_HandleTypeDef *pdev,
                                      uint8_t port, uint8_t *buffer)
{
  USBD_Composite_HandleTypeDef *hcomp;

  if ((pdev == NULL) || (pdev->pClassData == NULL) || (buffer == NULL) ||
      (port >= USBD_COMPOSITE_CDC_PORTS))
  {
    return (uint8_t)USBD_FAIL;
  }
  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  hcomp->cdc[port].RxBuffer = buffer;
  return (uint8_t)USBD_OK;
}

uint8_t USBD_Composite_CDCResumeRx(USBD_HandleTypeDef *pdev, uint8_t port)
{
  USBD_Composite_HandleTypeDef *hcomp;
  uint8_t native_port;
  int8_t result;

  if ((pdev == NULL) || (pdev->pClassData == NULL) ||
      (port < USBD_COMPOSITE_RS485A_PORT) ||
      (port >= USBD_COMPOSITE_CDC_PORTS))
  {
    return (uint8_t)USBD_FAIL;
  }
  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
  if (hcomp->cdc_rx_paused[native_port] == 0U)
  {
    return (uint8_t)USBD_OK;
  }
  if ((pdev->pUserData[pdev->classId] == NULL) ||
      (((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Receive == NULL))
  {
    return (uint8_t)USBD_FAIL;
  }

  result = ((USBD_Composite_CDCItfTypeDef *)pdev->pUserData[pdev->classId])->Receive(
      port, hcomp->cdc[port].RxBuffer, &hcomp->cdc[port].RxLength);
  if (result != (int8_t)USBD_OK)
  {
    return (uint8_t)USBD_BUSY;
  }
  hcomp->cdc_rx_paused[native_port] = 0U;
  (void)USBD_LL_PrepareReceive(pdev, USBD_Composite_CDCOutEndpoint(port),
                               hcomp->cdc[port].RxBuffer,
                               CDC_DATA_FS_OUT_PACKET_SIZE);
  return (uint8_t)USBD_OK;
}

static void USBD_Composite_CDCStartNextTx(USBD_HandleTypeDef *pdev,
                                          USBD_Composite_HandleTypeDef *hcomp,
                                          uint8_t port)
{
  uint8_t native_port;
  uint8_t in_ep;
  CDC_NativeTxPacketTypeDef *packet;

  if ((port < USBD_COMPOSITE_RS485A_PORT) ||
      (port >= USBD_COMPOSITE_CDC_PORTS))
  {
    return;
  }
  native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
  if ((hcomp->cdc[port].TxState != 0U) ||
      (hcomp->cdc_tx_count[native_port] == 0U))
  {
    return;
  }
  in_ep = USBD_Composite_CDCInEndpoint(port);
  packet = &hcomp->cdc_tx_fifo[native_port][hcomp->cdc_tx_tail[native_port]];
  hcomp->cdc[port].TxBuffer = packet->data;
  hcomp->cdc[port].TxLength = packet->length;
  hcomp->cdc[port].TxState = 1U;
  pdev->ep_in[in_ep & 0x0FU].total_length = packet->length;
  if (USBD_LL_Transmit(pdev, in_ep, packet->data, packet->length) != USBD_OK)
  {
    hcomp->cdc[port].TxState = 0U;
  }
}

uint8_t USBD_Composite_CDCEnqueueTx(USBD_HandleTypeDef *pdev, uint8_t port,
                                    const uint8_t *buffer, uint16_t length)
{
  USBD_Composite_HandleTypeDef *hcomp;
  uint8_t native_port;
  uint32_t primask;

  if ((pdev == NULL) || (pdev->pClassData == NULL) || (buffer == NULL) ||
      (port < USBD_COMPOSITE_RS485A_PORT) ||
      (port >= USBD_COMPOSITE_CDC_PORTS) || (length == 0U) ||
      (length > CDC_NATIVE_TX_PACKET_SIZE))
  {
    return (uint8_t)USBD_FAIL;
  }
  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);

  primask = __get_PRIMASK();
  __disable_irq();
  if (hcomp->cdc_tx_count[native_port] >= CDC_NATIVE_TX_FIFO_DEPTH)
  {
    if (primask == 0U) { __enable_irq(); }
    return (uint8_t)USBD_BUSY;
  }
  hcomp->cdc_tx_fifo[native_port][hcomp->cdc_tx_head[native_port]].length = length;
  (void)memcpy(
      hcomp->cdc_tx_fifo[native_port][hcomp->cdc_tx_head[native_port]].data,
      buffer, length);
  hcomp->cdc_tx_head[native_port] =
      (uint8_t)((hcomp->cdc_tx_head[native_port] + 1U) %
                CDC_NATIVE_TX_FIFO_DEPTH);
  hcomp->cdc_tx_count[native_port]++;
  if (primask == 0U) { __enable_irq(); }

  USBD_Composite_CDCStartNextTx(pdev, hcomp, port);
  return (uint8_t)USBD_OK;
}

uint8_t USBD_Composite_CDCDiscardTx(USBD_HandleTypeDef *pdev, uint8_t port)
{
  USBD_Composite_HandleTypeDef *hcomp;
  uint8_t native_port;
  uint8_t in_ep;
  uint32_t primask;

  if ((pdev == NULL) || (pdev->pClassData == NULL) ||
      (port < USBD_COMPOSITE_RS485A_PORT) ||
      (port >= USBD_COMPOSITE_CDC_PORTS))
  {
    return (uint8_t)USBD_FAIL;
  }

  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  native_port = (uint8_t)(port - USBD_COMPOSITE_RS485A_PORT);
  in_ep = USBD_Composite_CDCInEndpoint(port);
  (void)USBD_LL_FlushEP(pdev, in_ep);

  primask = __get_PRIMASK();
  __disable_irq();
  hcomp->cdc_tx_head[native_port] = 0U;
  hcomp->cdc_tx_tail[native_port] = 0U;
  hcomp->cdc_tx_count[native_port] = 0U;
  hcomp->cdc[port].TxState = 0U;
  hcomp->cdc[port].TxBuffer = NULL;
  hcomp->cdc[port].TxLength = 0U;
  pdev->ep_in[in_ep & 0x0FU].total_length = 0U;
  if (primask == 0U) { __enable_irq(); }
  return (uint8_t)USBD_OK;
}

uint8_t USBD_Composite_GSRxCanFrame(USBD_HandleTypeDef *pdev,
                                    uint8_t channel,
                                    const FDCAN_RxHeaderTypeDef *header,
                                    const uint8_t *data)
{
  USBD_Composite_HandleTypeDef *hcomp;
  GS_HostFrameTypeDef frame;
  uint8_t data_len;
  uint8_t len_code;
  uint8_t is_fd;
  uint16_t frame_length;

  if ((pdev == NULL) || (header == NULL) || (pdev->pClassData == NULL))
  {
    return (uint8_t)USBD_FAIL;
  }

  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  channel = USBD_Composite_GSNormalizeChannel(channel);

  if ((pdev->dev_state != USBD_STATE_CONFIGURED) ||
      (hcomp->state[channel].state == GS_CAN_STATE_STOPPED))
  {
    return (uint8_t)USBD_FAIL;
  }

  len_code = (uint8_t)(header->DataLength & 0x0FU);
  data_len = USBD_Composite_GSDlcToBytes(header->DataLength);
  is_fd = (header->FDFormat == FDCAN_FD_CAN) ? 1U : 0U;
  if (header->RxFrameType == FDCAN_REMOTE_FRAME)
  {
    data_len = 0U;
  }

  if ((data_len > GS_USB_HOST_FRAME_DATA_SIZE) ||
      ((is_fd == 0U) && (data_len > GS_USB_CLASSIC_FRAME_DATA_SIZE)) ||
      ((is_fd != 0U) && (hcomp->gs_fd_enabled[channel] == 0U)))
  {
    return (uint8_t)USBD_FAIL;
  }

  (void)memset(&frame, 0, sizeof(frame));
  frame.header.echo_id = GS_HOST_FRAME_ECHO_ID_RX;
  frame.header.can_id = header->Identifier;
  frame.header.can_dlc = len_code;
  frame.header.channel = channel;
  frame_length = (is_fd != 0U) ?
                 (uint16_t)GS_USB_FD_HOST_FRAME_SIZE :
                 (uint16_t)GS_USB_CLASSIC_HOST_FRAME_SIZE;

  if (header->IdType == FDCAN_EXTENDED_ID)
  {
    frame.header.can_id |= GS_CAN_EFF_FLAG;
  }

  if (is_fd != 0U)
  {
    frame.header.flags |= GS_CAN_FLAG_FD;
    if (header->BitRateSwitch == FDCAN_BRS_ON)
    {
      frame.header.flags |= GS_CAN_FLAG_BRS;
    }
    if (header->ErrorStateIndicator == FDCAN_ESI_PASSIVE)
    {
      frame.header.flags |= GS_CAN_FLAG_ESI;
    }
  }
  else if (header->RxFrameType == FDCAN_REMOTE_FRAME)
  {
    frame.header.can_id |= GS_CAN_RTR_FLAG;
  }

  if ((header->RxFrameType != FDCAN_REMOTE_FRAME) && (data_len > 0U) && (data != NULL))
  {
    (void)memcpy(frame.data, data, data_len);
  }

  if (USBD_Composite_GSEnqueueTxFrame(hcomp, &frame, frame_length) != (uint8_t)USBD_OK)
  {
    return (uint8_t)USBD_BUSY;
  }

  USBD_Composite_GSStartNextTx(pdev, hcomp);
  return (uint8_t)USBD_OK;
}

uint8_t USBD_Composite_GSReportError(USBD_HandleTypeDef *pdev,
                                    uint8_t channel,
                                    uint32_t error_mask,
                                    uint32_t state,
                                    const uint8_t data[8])
{
  USBD_Composite_HandleTypeDef *hcomp;
  GS_HostFrameTypeDef frame;

  if ((pdev == NULL) || (pdev->pClassData == NULL) || (data == NULL))
  {
    return (uint8_t)USBD_FAIL;
  }

  hcomp = (USBD_Composite_HandleTypeDef *)pdev->pClassData;
  if ((channel >= GS_CAN_CHANNELS) ||
      (hcomp->state[channel].state == GS_CAN_STATE_STOPPED))
  {
    return (uint8_t)USBD_FAIL;
  }

  hcomp->state[channel].state = state;
  hcomp->state[channel].txerr = data[6];
  hcomp->state[channel].rxerr = data[7];

  (void)memset(&frame, 0, sizeof(frame));
  frame.header.echo_id = GS_HOST_FRAME_ECHO_ID_RX;
  frame.header.can_id = GS_CAN_ERR_FLAG | error_mask;
  frame.header.can_dlc = GS_USB_CLASSIC_FRAME_DATA_SIZE;
  frame.header.channel = channel;
  (void)memcpy(frame.data, data, GS_USB_CLASSIC_FRAME_DATA_SIZE);

  if (USBD_Composite_GSEnqueueTxFrame(hcomp,
                                      &frame,
                                      (uint16_t)GS_USB_CLASSIC_HOST_FRAME_SIZE) !=
      (uint8_t)USBD_OK)
  {
    return (uint8_t)USBD_BUSY;
  }

  USBD_Composite_GSStartNextTx(pdev, hcomp);
  return (uint8_t)USBD_OK;
}

static uint8_t USBD_Composite_GSReportCanState(USBD_HandleTypeDef *pdev,
                                               uint8_t channel,
                                               uint32_t error_mask,
                                               uint32_t state,
                                               uint8_t txerr,
                                               uint8_t rxerr)
{
  uint8_t data[GS_USB_CLASSIC_FRAME_DATA_SIZE] = {0U};

  data[6] = txerr;
  data[7] = rxerr;
  return USBD_Composite_GSReportError(pdev,
                                      channel,
                                      GS_CAN_ERR_CNT | error_mask,
                                      state,
                                      data);
}

uint8_t USBD_Composite_GSReportBusOff(USBD_HandleTypeDef *pdev,
                                     uint8_t channel,
                                     uint8_t txerr,
                                     uint8_t rxerr)
{
  return USBD_Composite_GSReportCanState(pdev,
                                        channel,
                                        GS_CAN_ERR_BUSOFF,
                                        GS_CAN_STATE_BUS_OFF,
                                        txerr,
                                        rxerr);
}

uint8_t USBD_Composite_GSReportRestarted(USBD_HandleTypeDef *pdev,
                                        uint8_t channel,
                                        uint8_t txerr,
                                        uint8_t rxerr)
{
  return USBD_Composite_GSReportCanState(pdev,
                                        channel,
                                        GS_CAN_ERR_RESTARTED,
                                        GS_CAN_STATE_ERROR_ACTIVE,
                                        txerr,
                                        rxerr);
}
