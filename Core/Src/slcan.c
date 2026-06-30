/**
 * @file slcan.c
 * @brief SLCAN ASCII-протокол: парсер команд и форматирование кадров.
 *
 * ═══════════════════════════════════════════════════════════════════
 * Архитектура
 * ═══════════════════════════════════════════════════════════════════
 *
 * PC → MCU путь (команды):
 *   USB DataOut ISR → SLCAN_Feed() → slcan_execute() → HAL_CAN_AddTxMessage
 *   Ответы команд пишутся в g_cdc_tx_ring через slcan_reply().
 *
 * CAN → PC путь (кадры):
 *   CAN ISR → SLCAN_NotifyRx() → CDC_TxRing_Write(g_cdc_tx_ring)
 *   Главный цикл → usb_cdc_tx_pump() → HAL_PCD_EP_Transmit(EP2 IN)
 *
 * ═══════════════════════════════════════════════════════════════════
 * Буфер команды
 * ═══════════════════════════════════════════════════════════════════
 *
 * Максимальная длина команды:
 *   T + 8 hex (ID) + 1 hex (DLC) + 16 hex (8 байт данных) = 26 символов + '\r'
 *   Итого: 26 байт (без '\r').
 * g_cmd_buf имеет 32 байта с запасом.
 */

#include "slcan.h"
#include "usb_cdc.h"
#include <string.h>

/* ── Внешние объявления (объявлены в main.c) ────────────────────────────── */
extern CAN_HandleTypeDef hcan;

/* ── Состояние SLCAN ────────────────────────────────────────────────────── */

/** Буфер накопления текущей команды (без завершающего '\r'). */
static uint8_t g_cmd_buf[32];

/** Количество байт в g_cmd_buf. */
static uint8_t g_cmd_len;

/**
 * Флаг: 1 = шина «открыта» (получена команда O\r).
 * Только при g_can_open == 1 входящие CAN-кадры передаются на PC.
 */
static uint8_t g_can_open;

/* ── Вспомогательные функции для работы с HEX ──────────────────────────── */

/**
 * @brief Преобразовать один hex-символ ASCII в значение 0..15.
 * Принимает '0'..'9', 'A'..'F', 'a'..'f'. Возвращает 0 для других.
 */
static uint8_t hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
    return 0U;
}

/**
 * @brief Прочитать 2 hex-символа как 1 байт.
 * @param s Указатель на 2 ASCII hex-символа.
 * @return Значение байта.
 */
static uint8_t hex2_to_byte(const uint8_t *s)
{
    return (uint8_t)((hex_nibble((char)s[0]) << 4U) | hex_nibble((char)s[1]));
}

/**
 * @brief Прочитать 8 hex-символов как 32-битное беззнаковое число.
 * @param s Указатель на 8 ASCII hex-символов (старший байт первый).
 * @return 32-битное значение.
 */
static uint32_t hex8_to_u32(const uint8_t *s)
{
    uint32_t v = 0U;
    for (uint8_t i = 0U; i < 8U; i++)
        v = (v << 4U) | hex_nibble((char)s[i]);
    return v;
}

/**
 * @brief Преобразовать nibble (0..15) в hex-символ ASCII.
 * Возвращает символ из набора '0'..'9', 'A'..'F'.
 */
static char nibble_to_hex(uint8_t n)
{
    return (n < 10U) ? (char)('0' + n) : (char)('A' + n - 10U);
}

/* ── Отправка ответа в CDC TX буфер ─────────────────────────────────────── */

/**
 * @brief Записать ASCII-строку в кольцевой буфер CDC TX.
 *
 * Вызывается из ISR-контекста (USB DataOut ISR).
 * Если буфер переполнен — ответ отброшен (PC получит тишину).
 *
 * @param s Строка с завершающим '\0' (не включается в передачу).
 */
static void slcan_reply(const char *s)
{
    CDC_TxRing_Write(&g_cdc_tx_ring, (const uint8_t *)s, (uint16_t)strlen(s));
}

/* ── Передача расширенного CAN-кадра ─────────────────────────────────────── */

/**
 * @brief Разобрать команду 'T' и передать расширенный CAN-кадр.
 *
 * Формат g_cmd_buf (без символа команды 'T'):
 *   g_cmd_buf[0]     = 'T'
 *   g_cmd_buf[1..8]  = 8 hex-цифр расширенного 29-битного ID
 *   g_cmd_buf[9]     = 1 hex-цифра DLC (0..8)
 *   g_cmd_buf[10..]  = DLC*2 hex-цифр данных
 *
 * Минимальная длина команды: 1 + 8 + 1 = 10 байт (DLC=0, нет данных).
 * Максимальная:              1 + 8 + 1 + 16 = 26 байт (DLC=8).
 *
 * @return HAL_OK при успешной постановке в очередь CAN TX, иначе ошибка.
 */
static HAL_StatusTypeDef slcan_transmit_extended(void)
{
    /* Разобрать 29-битный расширенный ID (8 hex-символов) */
    uint32_t ext_id = hex8_to_u32(&g_cmd_buf[1]);

    /* По стандарту CAN 29-битный ID не может превышать 0x1FFFFFFF */
    ext_id &= 0x1FFFFFFFU;

    /* Разобрать DLC (1 hex-символ, 0..8) */
    uint8_t dlc = hex_nibble((char)g_cmd_buf[9]);
    if (dlc > 8U) dlc = 8U;

    /* Разобрать данные (DLC пар hex-символов) */
    uint8_t tx_data[8];
    for (uint8_t i = 0U; i < dlc; i++)
        tx_data[i] = hex2_to_byte(&g_cmd_buf[10U + (uint8_t)(i * 2U)]);

    /* Заполнить заголовок CAN TX */
    CAN_TxHeaderTypeDef tx_hdr;
    tx_hdr.ExtId              = ext_id;
    tx_hdr.IDE                = CAN_ID_EXT;   /* Расширенный 29-битный ID */
    tx_hdr.RTR                = CAN_RTR_DATA; /* Кадр данных (не RTR) */
    tx_hdr.DLC                = dlc;
    tx_hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(&hcan, &tx_hdr, tx_data, &mailbox);
}

/**
 * @brief Разобрать команду 't' и передать стандартный CAN-кадр.
 *
 * Формат:
 *   g_cmd_buf[0]     = 't'
 *   g_cmd_buf[1..3]  = 3 hex-цифры 11-битного ID
 *   g_cmd_buf[4]     = 1 hex-цифра DLC
 *   g_cmd_buf[5..]   = DLC*2 hex-цифр данных
 *
 * @return HAL_OK или ошибка.
 */
static HAL_StatusTypeDef slcan_transmit_standard(void)
{
    /* Разобрать 11-битный стандартный ID (3 hex-символа) */
    uint32_t std_id = (uint32_t)(hex_nibble((char)g_cmd_buf[1]) << 8U)
                    | (uint32_t)(hex_nibble((char)g_cmd_buf[2]) << 4U)
                    | (uint32_t) hex_nibble((char)g_cmd_buf[3]);
    std_id &= 0x7FFU;

    uint8_t dlc = hex_nibble((char)g_cmd_buf[4]);
    if (dlc > 8U) dlc = 8U;

    uint8_t tx_data[8];
    for (uint8_t i = 0U; i < dlc; i++)
        tx_data[i] = hex2_to_byte(&g_cmd_buf[5U + (uint8_t)(i * 2U)]);

    CAN_TxHeaderTypeDef tx_hdr;
    tx_hdr.StdId              = std_id;
    tx_hdr.IDE                = CAN_ID_STD;   /* Стандартный 11-битный ID */
    tx_hdr.RTR                = CAN_RTR_DATA;
    tx_hdr.DLC                = dlc;
    tx_hdr.TransmitGlobalTime = DISABLE;

    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(&hcan, &tx_hdr, tx_data, &mailbox);
}

/* ── Выполнение команды ─────────────────────────────────────────────────── */

/**
 * @brief Выполнить собранную SLCAN-команду.
 *
 * Вызывается когда SLCAN_Feed получил символ '\r'.
 * Команда находится в g_cmd_buf[0..g_cmd_len-1].
 */
static void slcan_execute(void)
{
    if (g_cmd_len == 0U) return;

    switch (g_cmd_buf[0])
    {
    /* ── S<n>: установить скорость ── */
    /* CAN всегда работает на 125 кбод. Принимаем любое значение n
       и подтверждаем — это соответствует стандартному поведению SLCAN. */
    case 'S':
        slcan_reply("\r");
        break;

    /* ── O: открыть шину ── */
    case 'O':
        g_can_open = 1U;
        slcan_reply("\r");
        break;

    /* ── C: закрыть шину ── */
    case 'C':
        g_can_open = 0U;
        slcan_reply("\r");
        break;

    /* ── T<ID8><DLC><data>: передать расширенный кадр ── */
    case 'T':
        /* Минимум: 'T' + 8 hex ID + 1 hex DLC = 10 символов */
        if (g_cmd_len < 10U)
        {
            slcan_reply("\x07");  /* BEL = ошибка */
            break;
        }
        if (slcan_transmit_extended() == HAL_OK)
            slcan_reply("Z\r");  /* 'Z' = ACK для расширенного кадра */
        else
            slcan_reply("\x07"); /* BEL = ошибка (очередь TX занята) */
        break;

    /* ── t<ID3><DLC><data>: передать стандартный кадр ── */
    case 't':
        /* Минимум: 't' + 3 hex ID + 1 hex DLC = 5 символов */
        if (g_cmd_len < 5U)
        {
            slcan_reply("\x07");
            break;
        }
        if (slcan_transmit_standard() == HAL_OK)
            slcan_reply("z\r");  /* 'z' = ACK для стандартного кадра */
        else
            slcan_reply("\x07");
        break;

    /* ── Неизвестная команда ── */
    default:
        slcan_reply("\x07");
        break;
    }
}

/* ══════════════════════════════════════════════════════════════════════════
 *  Публичный API
 * ══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Подать байты от PC в парсер SLCAN-команд.
 *
 * Вызывается из HAL_PCD_DataOutStageCallback в USB ISR.
 * Каждый байт накапливается в g_cmd_buf. Когда встречается '\r' —
 * команда выполняется и буфер очищается.
 *
 * Если буфер переполнится (>31 символа без '\r') — буфер сбрасывается
 * без выполнения команды (защита от мусорных данных).
 */
void SLCAN_Feed(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0U; i < len; i++)
    {
        uint8_t c = data[i];

        if (c == '\r')
        {
            /* Конец команды — выполнить и сбросить буфер */
            slcan_execute();
            g_cmd_len = 0U;
        }
        else if (g_cmd_len < (uint8_t)(sizeof(g_cmd_buf) - 1U))
        {
            /* Накапливать символы */
            g_cmd_buf[g_cmd_len++] = c;
        }
        else
        {
            /* Переполнение буфера команды — сброс (защита от мусора) */
            g_cmd_len = 0U;
        }
    }
}

/**
 * @brief Сформировать SLCAN-строку из принятого CAN-кадра и положить в TX буфер.
 *
 * Вызывается из CAN ISR (HAL_CAN_RxFifo0MsgPendingCallback).
 * Если g_can_open == 0 (шина «закрыта») — кадр игнорируется.
 *
 * Форматы:
 *   Расширенный (29-бит): T<8 hex ID><1 hex DLC><DLC*2 hex data>\r
 *   Стандартный (11-бит): t<3 hex ID><1 hex DLC><DLC*2 hex data>\r
 *
 * Максимальная длина строки: 1+8+1+16+1 = 27 байт (расширенный, DLC=8).
 */
void SLCAN_NotifyRx(CAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    /* Передавать кадры только когда шина открыта */
    if (!g_can_open) return;

    /* Локальный буфер для форматирования (27 байт макс + 1 запас) */
    uint8_t frame[28];
    uint8_t pos = 0U;

    if (hdr->IDE == CAN_ID_EXT)
    {
        /* ── Расширенный кадр: T<8 hex ID><1 hex DLC>... ── */
        frame[pos++] = (uint8_t)'T';

        /* Вывести 29-битный ID как 8 hex-символов, старший nibble первый */
        uint32_t id = hdr->ExtId;
        for (int8_t i = 7; i >= 0; i--)
        {
            frame[pos + (uint8_t)i] = (uint8_t)nibble_to_hex((uint8_t)(id & 0x0FU));
            id >>= 4U;
        }
        pos += 8U;
    }
    else
    {
        /* ── Стандартный кадр: t<3 hex ID><1 hex DLC>... ── */
        frame[pos++] = (uint8_t)'t';

        /* Вывести 11-битный ID как 3 hex-символа */
        uint32_t id = hdr->StdId;
        for (int8_t i = 2; i >= 0; i--)
        {
            frame[pos + (uint8_t)i] = (uint8_t)nibble_to_hex((uint8_t)(id & 0x0FU));
            id >>= 4U;
        }
        pos += 3U;
    }

    /* DLC: 1 hex-символ */
    frame[pos++] = (uint8_t)nibble_to_hex((uint8_t)(hdr->DLC & 0x0FU));

    /* Данные: DLC пар hex-символов */
    for (uint8_t i = 0U; i < hdr->DLC && i < 8U; i++)
    {
        frame[pos++] = (uint8_t)nibble_to_hex(data[i] >> 4U);
        frame[pos++] = (uint8_t)nibble_to_hex(data[i] & 0x0FU);
    }

    /* Завершающий CR */
    frame[pos++] = (uint8_t)'\r';

    /* Записать в кольцевой буфер (главный цикл отправит по USB) */
    CDC_TxRing_Write(&g_cdc_tx_ring, frame, pos);
}
