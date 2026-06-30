/**
 * @file usb_cdc.c
 * @brief Минимальная реализация USB CDC ACM для STM32F072.
 *
 * ═══════════════════════════════════════════════════════════════════
 * Обзор USB CDC ACM
 * ═══════════════════════════════════════════════════════════════════
 *
 * CDC ACM (Communications Device Class, Abstract Control Model) — это
 * стандартный USB класс для виртуальных COM-портов. Windows 10+, Linux
 * и macOS распознают его без отдельного драйвера (используют usbserial/
 * cdc_acm/usbser.sys).
 *
 * Данная реализация не использует ST USB Device Middleware. Вместо
 * этого переопределяются weak-коллбэки HAL PCD.
 *
 * ═══════════════════════════════════════════════════════════════════
 * Поток данных
 * ═══════════════════════════════════════════════════════════════════
 *
 *  CAN ISR → CDC_TxRing_Write → g_cdc_tx_ring → usb_cdc_tx_pump (main loop)
 *                                                       │
 *                                               HAL_PCD_EP_Transmit (EP2 IN)
 *                                                       │
 *                                               DataInStageCallback(epnum=2)
 *                                               g_tx_in_progress = 0
 *
 *  USB RX (EP2 OUT) → DataOutStageCallback(epnum=2) → SLCAN_Feed → slcan.c
 *
 * ═══════════════════════════════════════════════════════════════════
 * PMA (Packet Memory Area) — STM32F072
 * ═══════════════════════════════════════════════════════════════════
 *
 * PMA: 512 байт, базовый адрес 0x40006000.
 * PMA_ACCESS = 1 (байтовые смещения в BTABLE), BTABLE = 0.
 *
 * Смещение  │ Размер │ Назначение
 * ──────────┼────────┼───────────────────────────────────────────────
 * 0x00–0x3F │  64 B  │ BTABLE (8 записей × 8 байт, EP0–EP7)
 * 0x40–0x7F │  64 B  │ EP0 TX буфер
 * 0x80–0xBF │  64 B  │ EP0 RX буфер
 * 0xC0–0xC7 │   8 B  │ EP1 TX буфер (CDC notification, не используется)
 * 0xD0–0x10F│  64 B  │ EP2 TX буфер (данные MCU→PC)
 * 0x110–0x14F  64 B  │ EP2 RX буфер (данные PC→MCU)
 * Итого: 0x150 = 336 байт из 512. Запас есть.
 *
 * ═══════════════════════════════════════════════════════════════════
 * Особенности EP0 на STM32F072 HAL
 * ═══════════════════════════════════════════════════════════════════
 *
 * Для EP0 IN ISR не уменьшает xfer_len (в отличие от EP1..EP7).
 * Поэтому многопакетная передача на EP0 управляется вручную через
 * счётчики g_ep0_tx_sent / g_ep0_tx_total в DataInStageCallback.
 *
 * Для EP2 IN HAL автоматически продолжает многопакетную передачу
 * и вызывает DataInStageCallback только по завершению всех пакетов.
 * Однако мы всегда шлём ≤64 байт за раз (один пакет), поэтому
 * управление полностью в usb_cdc_tx_pump.
 */

#include "usb_cdc.h"
#include "slcan.h"
#include <string.h>

/* ── Внешние HAL-дескрипторы (объявлены в main.c) ──────────────────────── */
extern PCD_HandleTypeDef hpcd_USB_FS;

/* ── PMA-адреса конечных точек ──────────────────────────────────────────── */
#define PMA_EP0_TX    0x40U   /**< EP0 IN (ответы на SETUP) */
#define PMA_EP0_RX    0x80U   /**< EP0 OUT (SETUP + данные запросов) */
#define PMA_EP1_TX    0xC0U   /**< EP1 IN (CDC notification) */
#define PMA_EP2_TX    0xD0U   /**< EP2 IN (данные MCU→PC) */
#define PMA_EP2_RX    0x110U  /**< EP2 OUT (данные PC→MCU) */

/* ── USB-дескрипторы ────────────────────────────────────────────────────── */

/**
 * Device Descriptor (18 байт).
 * bDeviceClass=0x02 (CDC) на уровне устройства — стандартный подход для
 * одиночного CDC интерфейса (использование IAD в конфигурации).
 * VID=0x0483 (STMicroelectronics), PID=0x5740 (VCP) — распознаётся
 * Windows 10+ и Linux без установки драйвера.
 */
static const uint8_t g_device_desc[18] = {
    0x12,       /* bLength = 18 */
    0x01,       /* bDescriptorType = Device */
    0x10, 0x01, /* bcdUSB = 1.10 */
    0x02,       /* bDeviceClass = CDC */
    0x00,       /* bDeviceSubClass = 0 */
    0x00,       /* bDeviceProtocol = 0 */
    0x40,       /* bMaxPacketSize0 = 64 байта */
    0x83, 0x04, /* idVendor = 0x0483 (STM) */
    0x40, 0x57, /* idProduct = 0x5740 (Virtual COM Port) */
    0x00, 0x02, /* bcdDevice = 2.00 */
    0x01,       /* iManufacturer = строковый дескриптор 1 */
    0x02,       /* iProduct = строковый дескриптор 2 */
    0x03,       /* iSerialNumber = строковый дескриптор 3 */
    0x01        /* bNumConfigurations = 1 */
};

/**
 * Configuration Descriptor, 75 байт.
 *
 * Структура (каждый блок — отдельный дескриптор):
 *   [9]  Configuration Descriptor
 *   [8]  Interface Association Descriptor (IAD) — для корректного
 *        распознавания составного устройства (CDC Comm + CDC Data)
 *   [9]  CDC Communication Interface (интерфейс 0)
 *   [5]  CDC Header Functional Descriptor
 *   [5]  CDC Call Management Functional Descriptor
 *   [4]  CDC ACM Functional Descriptor (bmCapabilities=0x02:
 *         поддержка GetLineCoding/SetLineCoding)
 *   [5]  CDC Union Functional Descriptor
 *   [7]  Endpoint 1 IN (Interrupt, 8 байт, 16 мс — уведомления)
 *   [9]  CDC Data Interface (интерфейс 1)
 *   [7]  Endpoint 2 OUT (Bulk, 64 байта — команды PC→MCU)
 *   [7]  Endpoint 2 IN  (Bulk, 64 байта — данные MCU→PC)
 *
 * wTotalLength = 9+8+9+5+5+4+5+7+9+7+7 = 75 = 0x4B
 */
static const uint8_t g_config_desc[75] = {
    /* ── Configuration Descriptor (9 байт) ── */
    0x09,       /* bLength */
    0x02,       /* bDescriptorType = Configuration */
    0x4B, 0x00, /* wTotalLength = 75 */
    0x02,       /* bNumInterfaces = 2 (Comm + Data) */
    0x01,       /* bConfigurationValue = 1 */
    0x00,       /* iConfiguration = 0 (нет строки) */
    0xC0,       /* bmAttributes = 0xC0: самопитание, без remote wakeup */
    0x32,       /* bMaxPower = 50 * 2 мА = 100 мА */

    /* ── Interface Association Descriptor (8 байт) ── */
    /* Указывает хосту, что интерфейсы 0 и 1 образуют одну функцию */
    0x08,       /* bLength */
    0x0B,       /* bDescriptorType = IAD */
    0x00,       /* bFirstInterface = 0 */
    0x02,       /* bInterfaceCount = 2 */
    0x02,       /* bFunctionClass = CDC */
    0x02,       /* bFunctionSubClass = ACM */
    0x01,       /* bFunctionProtocol = AT-команды (формальность) */
    0x00,       /* iFunction = 0 */

    /* ── CDC Communication Interface Descriptor (9 байт) ── */
    0x09,       /* bLength */
    0x04,       /* bDescriptorType = Interface */
    0x00,       /* bInterfaceNumber = 0 */
    0x00,       /* bAlternateSetting = 0 */
    0x01,       /* bNumEndpoints = 1 (только EP1 IN для уведомлений) */
    0x02,       /* bInterfaceClass = Communications */
    0x02,       /* bInterfaceSubClass = Abstract Control Model */
    0x01,       /* bInterfaceProtocol = AT-команды (формальность) */
    0x00,       /* iInterface = 0 */

    /* ── CDC Header Functional Descriptor (5 байт) ── */
    0x05,       /* bLength */
    0x24,       /* bDescriptorType = CS_INTERFACE */
    0x00,       /* bDescriptorSubtype = Header */
    0x10, 0x01, /* bcdCDC = CDC spec version 1.10 */

    /* ── CDC Call Management Functional Descriptor (5 байт) ── */
    /* Говорит хосту, что устройство не управляет звонками */
    0x05,       /* bLength */
    0x24,       /* bDescriptorType = CS_INTERFACE */
    0x01,       /* bDescriptorSubtype = Call Management */
    0x00,       /* bmCapabilities = 0: устройство не управляет звонками */
    0x01,       /* bDataInterface = 1 (Data Interface номер 1) */

    /* ── CDC ACM Functional Descriptor (4 байта) ── */
    /* bmCapabilities=0x02: поддерживает GetLineCoding/SetLineCoding
       и SetControlLineState. Это необходимо Windows для открытия порта. */
    0x04,       /* bLength */
    0x24,       /* bDescriptorType = CS_INTERFACE */
    0x02,       /* bDescriptorSubtype = Abstract Control Management */
    0x02,       /* bmCapabilities = 0x02 */

    /* ── CDC Union Functional Descriptor (5 байт) ── */
    /* Связывает управляющий и датовый интерфейсы */
    0x05,       /* bLength */
    0x24,       /* bDescriptorType = CS_INTERFACE */
    0x06,       /* bDescriptorSubtype = Union */
    0x00,       /* bMasterInterface = 0 (Comm Interface) */
    0x01,       /* bSlaveInterface0 = 1 (Data Interface) */

    /* ── Endpoint 1 IN — Interrupt (7 байт) ── */
    /* Обязателен по CDC спецификации для уведомлений (SERIAL_STATE).
       Мы его не используем активно, но он должен быть в дескрипторе. */
    0x07,       /* bLength */
    0x05,       /* bDescriptorType = Endpoint */
    0x81,       /* bEndpointAddress = EP1 IN (0x80 | 1) */
    0x03,       /* bmAttributes = Interrupt */
    0x08, 0x00, /* wMaxPacketSize = 8 */
    0x10,       /* bInterval = 16 мс (polling interval) */

    /* ── CDC Data Interface Descriptor (9 байт) ── */
    0x09,       /* bLength */
    0x04,       /* bDescriptorType = Interface */
    0x01,       /* bInterfaceNumber = 1 */
    0x00,       /* bAlternateSetting = 0 */
    0x02,       /* bNumEndpoints = 2 (EP2 IN + EP2 OUT) */
    0x0A,       /* bInterfaceClass = CDC Data */
    0x00,       /* bInterfaceSubClass = 0 */
    0x00,       /* bInterfaceProtocol = 0 */
    0x00,       /* iInterface = 0 */

    /* ── Endpoint 2 OUT — Bulk (7 байт) ── */
    /* Данные от ПК к устройству: SLCAN-команды */
    0x07,       /* bLength */
    0x05,       /* bDescriptorType = Endpoint */
    0x02,       /* bEndpointAddress = EP2 OUT (0x02) */
    0x02,       /* bmAttributes = Bulk */
    0x40, 0x00, /* wMaxPacketSize = 64 */
    0x00,       /* bInterval = 0 (bulk не опрашивается) */

    /* ── Endpoint 2 IN — Bulk (7 байт) ── */
    /* Данные от устройства к ПК: SLCAN-кадры (CAN→USB) */
    0x07,       /* bLength */
    0x05,       /* bDescriptorType = Endpoint */
    0x82,       /* bEndpointAddress = EP2 IN (0x80 | 2) */
    0x02,       /* bmAttributes = Bulk */
    0x40, 0x00, /* wMaxPacketSize = 64 */
    0x00,       /* bInterval = 0 */
};

/* ── Строковые дескрипторы (UTF-16LE) ──────────────────────────────────── */

/* USB строки кодируются в UTF-16LE. ASCII-символы: старший байт = 0x00. */

/** Дескриптор 0: таблица языков. 0x0409 = English (US). */
static const uint8_t g_str0[] = {
    0x04, 0x03, /* bLength=4, bDescriptorType=String */
    0x09, 0x04  /* wLANGID[0] = 0x0409 */
};

/** Дескриптор 1: производитель = "STM32" */
static const uint8_t g_str1[] = {
    12, 0x03,  /* bLength = 2 + 5*2 = 12 */
    'S',0, 'T',0, 'M',0, '3',0, '2',0
};

/** Дескриптор 2: продукт = "CAN-USB SLCAN" (13 символов) */
static const uint8_t g_str2[] = {
    28, 0x03,  /* bLength = 2 + 13*2 = 28 */
    'C',0, 'A',0, 'N',0, '-',0, 'U',0,
    'S',0, 'B',0, ' ',0, 'S',0, 'L',0,
    'C',0, 'A',0, 'N',0
};

/** Дескриптор 3: серийный номер = "00000001" */
static const uint8_t g_str3[] = {
    18, 0x03,  /* bLength = 2 + 8*2 = 18 */
    '0',0, '0',0, '0',0, '0',0,
    '0',0, '0',0, '0',0, '1',0
};

/* ── LineCoding (CDC §6.2.13) ───────────────────────────────────────────── */

/**
 * Структура LineCoding — сообщает хосту параметры виртуального COM-порта.
 * Скорость CAN не зависит от этих настроек (всегда 125 кбод).
 * Хост может изменить их через SET_LINE_CODING, мы это принимаем,
 * но игнорируем.
 */
typedef struct __attribute__((packed)) {
    uint32_t dwDTERate;     /**< Бод (virtual): 115200 */
    uint8_t  bCharFormat;   /**< Стоп-биты: 0=1 бит */
    uint8_t  bParityType;   /**< Чётность: 0=нет */
    uint8_t  bDataBits;     /**< Биты данных: 8 */
} USB_CDC_LineCoding_t;

static USB_CDC_LineCoding_t g_line_coding = {
    .dwDTERate   = 115200U,
    .bCharFormat = 0U,
    .bParityType = 0U,
    .bDataBits   = 8U,
};

/* ── Буферы ────────────────────────────────────────────────────────────── */

/** Буфер для TX на EP0 (SETUP-ответы, дескрипторы). Макс = 75 байт (Config Desc). */
static uint8_t g_ep0_tx_buf[128];

/** Буфер для RX на EP0 (SETUP-пакеты + данные из хоста, напр. SET_LINE_CODING). */
static uint8_t g_ep0_rx_buf[64];

/** Буфер для RX на EP2 OUT (SLCAN-команды от PC). */
static uint8_t g_cdc_rx_buf[64];

/** Буфер для одной USB bulk-транзакции EP2 IN (64 байта). */
static uint8_t g_tx_staging[64];

/* ── Кольцевой буфер TX (глобальный, используется из slcan.c) ──────────── */
CDC_TxRing_t g_cdc_tx_ring;

/* ── Состояние конечной точки 0 ─────────────────────────────────────────── */

/** Тип состояния EP0 (управление фазой передачи данных). */
typedef enum {
    EP0_IDLE,           /**< Ожидание следующего SETUP-пакета */
    EP0_SET_LINE_CODING /**< Ожидание 7 байт LineCoding от хоста (DATA OUT фаза) */
} EP0State_t;

static EP0State_t g_ep0_state  = EP0_IDLE;

/**
 * Сколько байт уже отправлено в текущей EP0 TX передаче.
 * При многопакетной передаче (например Config Desc = 75 байт > 64):
 *   DataInStageCallback отправит следующий чанк из g_ep0_tx_buf[g_ep0_tx_sent..].
 */
static uint16_t g_ep0_tx_sent  = 0U;
static uint16_t g_ep0_tx_total = 0U;

/**
 * Сохранённый wLength из SETUP-пакета.
 * Передача на EP0 IN обрезается до min(descriptor_size, wLength).
 */
static uint16_t g_ep0_wLength  = 0U;

/* ── Состояние EP2 TX ────────────────────────────────────────────────────── */

/**
 * Флаг: 1 = EP2 IN передача идёт, 0 = можно запустить следующую.
 * Устанавливается в usb_cdc_tx_pump, сбрасывается в DataInStageCallback.
 */
static volatile uint8_t g_tx_in_progress = 0U;

/** 1 = USB enumeration завершена (SET_CONFIGURATION получена). */
static volatile uint8_t g_usb_configured = 0U;

/* ══════════════════════════════════════════════════════════════════════════
 *  Вспомогательные функции EP0
 * ══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Начать передачу данных на EP0 IN (ответ на GET_DESCRIPTOR и т.п.).
 *
 * Копирует данные в g_ep0_tx_buf и запускает первый чанк ≤64 байт.
 * Если данных больше 64, DataInStageCallback продолжит передачу.
 *
 * @param data    Указатель на данные (const, копируются в staging буфер).
 * @param len     Размер данных в байтах.
 * @param wLength Запрошенный размер из SETUP (передаём не больше).
 */
static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wLength)
{
    uint16_t n = (len < wLength) ? len : wLength;
    if (n > (uint16_t)sizeof(g_ep0_tx_buf))
        n = (uint16_t)sizeof(g_ep0_tx_buf);

    memcpy(g_ep0_tx_buf, data, n);
    g_ep0_tx_total = n;

    /* Первый чанк: не больше 64 байт (max packet size EP0) */
    uint16_t chunk = (n <= 64U) ? n : 64U;
    g_ep0_tx_sent = chunk;
    HAL_PCD_EP_Transmit(&hpcd_USB_FS, 0x80, g_ep0_tx_buf, chunk);
}

/**
 * @brief Отправить Zero Length Packet (ZLP) на EP0 IN.
 *
 * Используется как статусная фаза для запросов без данных
 * (SET_ADDRESS, SET_CONFIGURATION, SET_CONTROL_LINE_STATE и т.д.).
 */
static void ep0_zlp(void)
{
    g_ep0_tx_total = 0U;
    g_ep0_tx_sent  = 0U;
    /* NULL и len=0 — корректные аргументы, HAL отправит ZLP */
    HAL_PCD_EP_Transmit(&hpcd_USB_FS, 0x80, NULL, 0U);
}

/* ══════════════════════════════════════════════════════════════════════════
 *  HAL PCD Callbacks (переопределяют __weak функции из HAL)
 * ══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Сброс USB (хост детектировал устройство, начинается enumeration).
 *
 * Вызывается из USB ISR при получении USB RESET.
 * Здесь открываем все конечные точки и устанавливаем PMA-адреса.
 *
 * ВАЖНО: pmaadress нужно выставить ДО вызова HAL_PCD_EP_Open,
 * так как USB_ActivateEndpoint читает ep->pmaadress при записи в BTABLE.
 */
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    /* Сбросить адрес устройства */
    HAL_PCD_SetAddress(hpcd, 0U);

    /* ── EP0 Control (управляющая, 64 байта) ── */
    hpcd->IN_ep[0].pmaadress  = PMA_EP0_TX;
    hpcd->OUT_ep[0].pmaadress = PMA_EP0_RX;
    HAL_PCD_EP_Open(hpcd, 0x00U, 64U, EP_TYPE_CTRL);  /* EP0 OUT */
    HAL_PCD_EP_Open(hpcd, 0x80U, 64U, EP_TYPE_CTRL);  /* EP0 IN */

    /* ── EP1 IN Interrupt (уведомления CDC, 8 байт) ── */
    hpcd->IN_ep[1].pmaadress = PMA_EP1_TX;
    HAL_PCD_EP_Open(hpcd, 0x81U, 8U, EP_TYPE_INTR);

    /* ── EP2 IN Bulk (данные MCU→PC, 64 байта) ── */
    hpcd->IN_ep[2].pmaadress = PMA_EP2_TX;
    HAL_PCD_EP_Open(hpcd, 0x82U, 64U, EP_TYPE_BULK);

    /* ── EP2 OUT Bulk (данные PC→MCU, 64 байта) ── */
    hpcd->OUT_ep[2].pmaadress = PMA_EP2_RX;
    HAL_PCD_EP_Open(hpcd, 0x02U, 64U, EP_TYPE_BULK);

    /* Подготовить EP0 к приёму SETUP и EP2 OUT к приёму команд */
    HAL_PCD_EP_Receive(hpcd, 0x00U, g_ep0_rx_buf, 64U);
    HAL_PCD_EP_Receive(hpcd, 0x02U, g_cdc_rx_buf, 64U);

    /* Сбросить флаги */
    g_usb_configured = 0U;
    g_tx_in_progress = 0U;
    g_ep0_state      = EP0_IDLE;
    g_ep0_tx_sent    = 0U;
    g_ep0_tx_total   = 0U;
}

/**
 * @brief Получен SETUP-пакет на EP0.
 *
 * Вызывается из USB ISR. Разбирает 8-байтный SETUP и выполняет
 * стандартные запросы устройства (GET_DESCRIPTOR, SET_ADDRESS и т.д.)
 * и CDC-классовые запросы (SET_LINE_CODING и т.д.).
 *
 * SETUP-пакет хранится в hpcd->Setup[2] как два uint32:
 *   Setup[0] bits  7:0  = bmRequestType
 *   Setup[0] bits 15:8  = bRequest
 *   Setup[0] bits 31:16 = wValue (little-endian)
 *   Setup[1] bits 15:0  = wIndex
 *   Setup[1] bits 31:16 = wLength
 */
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    /* Извлечь поля SETUP-пакета */
    uint8_t  bmRequestType = (uint8_t)(hpcd->Setup[0]);
    uint8_t  bRequest      = (uint8_t)(hpcd->Setup[0] >> 8U);
    uint16_t wValue        = (uint16_t)(hpcd->Setup[0] >> 16U);
    uint16_t wLength       = (uint16_t)(hpcd->Setup[1] >> 16U);

    g_ep0_wLength = wLength;  /* Сохранить для ep0_send */

    /* ── Стандартные запросы устройства (bmRequestType type = Standard) ── */
    if ((bmRequestType & 0x60U) == 0x00U)
    {
        switch (bRequest)
        {
        /* ─ GET_DESCRIPTOR ─ */
        case 0x06U:
        {
            uint8_t desc_type  = (uint8_t)(wValue >> 8U);
            uint8_t desc_index = (uint8_t)(wValue);

            switch (desc_type)
            {
            case 0x01U: /* Device Descriptor */
                ep0_send(g_device_desc, sizeof(g_device_desc), wLength);
                break;

            case 0x02U: /* Configuration Descriptor */
                ep0_send(g_config_desc, sizeof(g_config_desc), wLength);
                break;

            case 0x03U: /* String Descriptor */
                switch (desc_index)
                {
                case 0U:  ep0_send(g_str0, sizeof(g_str0), wLength); break;
                case 1U:  ep0_send(g_str1, sizeof(g_str1), wLength); break;
                case 2U:  ep0_send(g_str2, sizeof(g_str2), wLength); break;
                case 3U:  ep0_send(g_str3, sizeof(g_str3), wLength); break;
                default:
                    HAL_PCD_EP_SetStall(hpcd, 0x80U);
                    HAL_PCD_EP_SetStall(hpcd, 0x00U);
                    break;
                }
                break;

            case 0x06U: /* Device Qualifier — только для HS устройств, мы FS */
                HAL_PCD_EP_SetStall(hpcd, 0x80U);
                HAL_PCD_EP_SetStall(hpcd, 0x00U);
                break;

            default:
                HAL_PCD_EP_SetStall(hpcd, 0x80U);
                HAL_PCD_EP_SetStall(hpcd, 0x00U);
                break;
            }
            break;
        }

        /* ─ SET_ADDRESS ─ */
        /* HAL применит адрес автоматически после ZLP IN в ISR:
           if (USB_Address > 0 && xfer_len == 0) { DADDR = address; }    */
        case 0x05U:
            HAL_PCD_SetAddress(hpcd, (uint8_t)(wValue & 0x7FU));
            ep0_zlp();
            break;

        /* ─ GET_CONFIGURATION ─ */
        case 0x08U:
        {
            static uint8_t cfg = 1U;
            ep0_send(&cfg, 1U, wLength);
            break;
        }

        /* ─ SET_CONFIGURATION ─ */
        case 0x09U:
            g_usb_configured = 1U;
            ep0_zlp();
            break;

        /* ─ GET_STATUS (device) ─ */
        case 0x00U:
        {
            static const uint8_t status[2] = {0x01U, 0x00U}; /* Self-powered */
            ep0_send(status, 2U, wLength);
            break;
        }

        /* ─ Прочие стандартные запросы: просто ZLP ─ */
        default:
            ep0_zlp();
            break;
        }
    }
    /* ── CDC Class requests (bmRequestType = 0x21 Host-to-Device или
                                              0xA1 Device-to-Host)    ── */
    else if ((bmRequestType & 0x60U) == 0x20U)
    {
        switch (bRequest)
        {
        /* ─ SET_LINE_CODING (0x20): хост задаёт параметры порта ─ */
        /* Фаза DATA OUT следует за SETUP: 7 байт LineCoding.       */
        case 0x20U:
            g_ep0_state = EP0_SET_LINE_CODING;
            /* Подготовить EP0 OUT принять 7 байт */
            HAL_PCD_EP_Receive(hpcd, 0x00U, g_ep0_rx_buf,
                               (uint32_t)sizeof(USB_CDC_LineCoding_t));
            break;

        /* ─ GET_LINE_CODING (0x21): хост читает параметры порта ─ */
        case 0x21U:
            ep0_send((const uint8_t *)&g_line_coding,
                     sizeof(USB_CDC_LineCoding_t), wLength);
            break;

        /* ─ SET_CONTROL_LINE_STATE (0x22): DTR/RTS ─ */
        /* Мы игнорируем состояние линий управления. */
        case 0x22U:
            ep0_zlp();
            break;

        /* ─ SEND_BREAK (0x23) и прочие ─ */
        default:
            ep0_zlp();
            break;
        }
    }
    else
    {
        /* Неизвестный тип запроса — STALL */
        HAL_PCD_EP_SetStall(hpcd, 0x80U);
        HAL_PCD_EP_SetStall(hpcd, 0x00U);
    }
}

/**
 * @brief Завершена IN-транзакция на указанной конечной точке.
 *
 * Вызывается из USB ISR.
 *
 * EP0 (epnum=0): ISR вызывает этот коллбэк после КАЖДОГО отправленного
 * пакета, независимо от того, закончилась ли передача (xfer_len для EP0
 * не уменьшается в ISR). Мы сами отслеживаем прогресс через g_ep0_tx_sent.
 *
 * EP2 (epnum=2): ISR вызывает коллбэк только когда вся передача завершена
 * (xfer_len == 0). Для нас это всегда один пакет ≤64 байт.
 */
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (epnum == 0U)
    {
        /* Есть ли ещё данные для отправки на EP0? */
        if (g_ep0_tx_sent < g_ep0_tx_total)
        {
            /* Следующий чанк */
            uint16_t remaining = g_ep0_tx_total - g_ep0_tx_sent;
            uint16_t chunk = (remaining <= 64U) ? remaining : 64U;
            HAL_PCD_EP_Transmit(hpcd, 0x80U,
                                g_ep0_tx_buf + g_ep0_tx_sent,
                                (uint32_t)chunk);
            g_ep0_tx_sent = (uint16_t)(g_ep0_tx_sent + chunk);
        }
        else
        {
            /* Передача EP0 IN завершена — подготовить EP0 OUT к следующему SETUP */
            g_ep0_tx_sent  = 0U;
            g_ep0_tx_total = 0U;
            HAL_PCD_EP_Receive(hpcd, 0x00U, g_ep0_rx_buf, 64U);
        }
    }
    else if (epnum == 2U)
    {
        /* EP2 IN завершён. Сбросить флаг — main loop запустит следующую порцию. */
        g_tx_in_progress = 0U;
    }
}

/**
 * @brief Завершена OUT-транзакция (данные получены от хоста).
 *
 * EP0 (epnum=0): данные от хоста в g_ep0_rx_buf (например, LineCoding).
 * EP2 (epnum=2): SLCAN-команда в g_cdc_rx_buf.
 */
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (epnum == 0U)
    {
        /* Данная ветка срабатывает для DATA OUT фазы управляющих запросов.
           Единственный обрабатываемый случай — SET_LINE_CODING (7 байт). */
        if (g_ep0_state == EP0_SET_LINE_CODING)
        {
            uint16_t cnt = (uint16_t)HAL_PCD_EP_GetRxCount(hpcd, 0x00U);
            if (cnt >= (uint16_t)sizeof(USB_CDC_LineCoding_t))
            {
                /* Сохранить LineCoding (скорость CAN не меняем) */
                memcpy(&g_line_coding, g_ep0_rx_buf, sizeof(USB_CDC_LineCoding_t));
            }
            g_ep0_state = EP0_IDLE;
            /* Статусная фаза: ZLP IN */
            ep0_zlp();
        }
        /* HAL автоматически переподготовит EP0 OUT после возврата из коллбэка */
    }
    else if (epnum == 2U)
    {
        /* Получены данные от PC (SLCAN-команда) */
        uint16_t cnt = (uint16_t)HAL_PCD_EP_GetRxCount(hpcd, 0x02U);
        SLCAN_Feed(g_cdc_rx_buf, cnt);

        /* Переподготовить EP0 для следующего пакета от PC */
        HAL_PCD_EP_Receive(hpcd, 0x02U, g_cdc_rx_buf, 64U);
    }
}

/**
 * @brief USB Suspend (хост отключил питание или нет активности).
 * Просто сбрасываем флаг — порт недоступен.
 */
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *hpcd)
{
    (void)hpcd;
    g_usb_configured = 0U;
    g_tx_in_progress = 0U;
}

/* ══════════════════════════════════════════════════════════════════════════
 *  Кольцевой буфер — реализация
 * ══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Записать байты в кольцевой буфер TX.
 *
 * Lock-free SPSC. Производитель — CAN ISR (prio 2).
 * Потребитель — главный цикл (usb_cdc_tx_pump).
 *
 * На Cortex-M0 нет переупорядочивания операций памяти и нет кэша,
 * поэтому volatile-поля head/tail достаточны для корректности.
 *
 * Используется «бесконечный» (unbounded) 16-битный счётчик:
 *   index в массив = counter & (CDC_TX_RING_SIZE - 1)
 *   used  = head - tail  (беззнаковая 16-битная арифметика, автоперенос)
 *   free  = CDC_TX_RING_SIZE - used
 */
int CDC_TxRing_Write(CDC_TxRing_t *r, const uint8_t *data, uint16_t len)
{
    uint16_t used = (uint16_t)(r->head - r->tail);
    uint16_t free_space = (uint16_t)(CDC_TX_RING_SIZE - used);

    if (len > free_space)
        return -1;  /* Нет места — кадр отброшен */

    for (uint16_t i = 0U; i < len; i++)
        r->buf[(uint16_t)(r->head + i) & (CDC_TX_RING_SIZE - 1U)] = data[i];

    /* Один volatile-write гарантирует, что данные уже в buf перед обновлением head */
    r->head = (uint16_t)(r->head + len);
    return 0;
}

/**
 * @brief Прочитать до max_len байт из кольцевого буфера TX.
 *
 * Вызывается только из главного цикла (single consumer).
 * @return Количество прочитанных байт.
 */
static uint16_t CDC_TxRing_Read(CDC_TxRing_t *r, uint8_t *dst, uint16_t max_len)
{
    uint16_t avail = (uint16_t)(r->head - r->tail);
    uint16_t n     = (avail < max_len) ? avail : max_len;

    for (uint16_t i = 0U; i < n; i++)
        dst[i] = r->buf[(uint16_t)(r->tail + i) & (CDC_TX_RING_SIZE - 1U)];

    r->tail = (uint16_t)(r->tail + n);
    return n;
}

/* ══════════════════════════════════════════════════════════════════════════
 *  Публичный API
 * ══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Инициализация USB CDC.
 * Вызывать из main() до HAL_PCD_Start().
 */
void usb_cdc_init(void)
{
    /* Сброс кольцевого буфера */
    g_cdc_tx_ring.head = 0U;
    g_cdc_tx_ring.tail = 0U;

    /* Сброс состояния */
    g_tx_in_progress = 0U;
    g_usb_configured = 0U;
    g_ep0_state      = EP0_IDLE;
    g_ep0_tx_sent    = 0U;
    g_ep0_tx_total   = 0U;
}

/**
 * @brief Попытаться отправить данные из кольцевого буфера по USB EP2 IN.
 *
 * Вызывается из главного цикла while(1).
 * Если передача уже идёт или буфер пуст — ничего не делает.
 * Когда передача завершится (DataInStageCallback, epnum=2),
 * g_tx_in_progress сбросится и следующий вызов отправит новый пакет.
 */
void usb_cdc_tx_pump(void)
{
    /* Не начинать новую передачу, пока предыдущая не завершена */
    if (g_tx_in_progress)
        return;

    /* Не отправлять, пока USB не сконфигурирован хостом */
    if (!g_usb_configured)
        return;

    uint16_t n = CDC_TxRing_Read(&g_cdc_tx_ring, g_tx_staging, 64U);
    if (n == 0U)
        return;

    g_tx_in_progress = 1U;
    HAL_PCD_EP_Transmit(&hpcd_USB_FS, 0x82U, g_tx_staging, (uint32_t)n);
}
