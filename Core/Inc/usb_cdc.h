/**
 * @file usb_cdc.h
 * @brief Минимальный USB CDC ACM для STM32F072 — публичный интерфейс.
 *
 * Реализует виртуальный COM-порт (CDC ACM) напрямую через HAL PCD,
 * без внешнего USB Device Middleware.
 *
 * ┌──────────────────────────────────────────────────────────────────┐
 * │                   Конечные точки (Endpoints)                     │
 * │  EP0  CTRL    — управляющая: SETUP, дескрипторы, SET_ADDRESS     │
 * │  EP1  IN INTR — уведомления CDC (не используется, но обязателен) │
 * │  EP2  IN BULK — данные MCU → PC (SLCAN-кадры)                   │
 * │  EP2  OUT BULK— данные PC → MCU (SLCAN-команды)                  │
 * └──────────────────────────────────────────────────────────────────┘
 *
 * ┌──────────────────────────────────────────────────────────────────┐
 * │                   Размещение PMA (512 байт)                      │
 * │  0x00–0x3F  BTABLE (8 записей × 8 байт)                         │
 * │  0x40–0x7F  EP0 TX (64 байта)                                    │
 * │  0x80–0xBF  EP0 RX (64 байта)                                    │
 * │  0xC0–0xC7  EP1 TX (8 байт, CDC notification)                   │
 * │  0xD0–0x10F EP2 TX (64 байта, MCU→PC данные)                    │
 * │  0x110–0x14F EP2 RX (64 байта, PC→MCU данные)                   │
 * └──────────────────────────────────────────────────────────────────┘
 */

#ifndef USB_CDC_H
#define USB_CDC_H

#include "stm32f0xx_hal.h"
#include <stdint.h>

/* ── Кольцевой буфер TX ────────────────────────────────────────────────── */

/**
 * @brief Размер кольцевого буфера TX (должен быть степенью двойки).
 *
 * Максимальная длина одного SLCAN-кадра:
 *   T + 8 hex ID + 1 hex DLC + 16 hex данных + \r = 27 байт
 * 512 байт = ~18 кадров одновременно в очереди.
 */
#define CDC_TX_RING_SIZE  512U

/**
 * @brief Кольцевой буфер для TX (CAN ISR пишет, главный цикл читает).
 *
 * Lock-free single-producer / single-consumer очередь.
 * head и tail — «бесконечные» 16-битные счётчики (wrapping modulo 65536).
 * Индекс в массив: head & (CDC_TX_RING_SIZE - 1).
 *
 * Условия корректности:
 *   - Только один производитель (CAN ISR) пишет head.
 *   - Только один потребитель (главный цикл) пишет tail.
 *   - На Cortex-M0 запись 16-битного volatile-поля атомарна.
 */
typedef struct {
    uint8_t           buf[CDC_TX_RING_SIZE];
    volatile uint16_t head;   /**< Индекс следующей ЗАПИСИ (producer) */
    volatile uint16_t tail;   /**< Индекс следующего ЧТЕНИЯ (consumer) */
} CDC_TxRing_t;

/** Глобальный буфер TX, определён в usb_cdc.c */
extern CDC_TxRing_t g_cdc_tx_ring;

/* ── Публичный API ─────────────────────────────────────────────────────── */

/**
 * @brief Инициализация USB CDC.
 *
 * Сбрасывает кольцевой буфер и внутренние флаги.
 * Вызывать ПОСЛЕ MX_USB_PCD_Init(), ДО HAL_PCD_Start().
 * HAL_PCD_Start() подключит D+ pull-up и хост начнёт USB RESET.
 */
void usb_cdc_init(void);

/**
 * @brief Отправить накопленные данные из кольцевого буфера по USB EP2 IN.
 *
 * Читает до 64 байт из g_cdc_tx_ring и запускает одну USB bulk-транзакцию.
 * Вызывается из главного цикла. НЕ вызывать из ISR — используйте только
 * из main loop. Когда транзакция завершится, HAL_PCD_DataInStageCallback
 * очистит флаг g_tx_in_progress.
 */
void usb_cdc_tx_pump(void);

/**
 * @brief Записать данные в кольцевой буфер TX.
 *
 * Безопасно вызывать из ISR (CAN ISR) — единственный производитель.
 * Если данных не хватает (буфер переполнен), кадр отбрасывается.
 *
 * @param r    Указатель на кольцевой буфер.
 * @param data Данные для записи.
 * @param len  Количество байт.
 * @return 0 при успехе, -1 при переполнении.
 */
int CDC_TxRing_Write(CDC_TxRing_t *r, const uint8_t *data, uint16_t len);

#endif /* USB_CDC_H */
