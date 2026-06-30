# STM32 CAN-USB SLCAN Adapter

Bare-metal firmware for a CAN-to-USB bridge based on **STM32F072C8T6** (Cortex-M0, 48 MHz, 64 KB Flash, 16 KB SRAM). The device enumerates as a USB CDC virtual COM port (no driver required on Windows 10+/Linux/macOS) and bridges CAN bus frames using the SLCAN ASCII protocol.

Designed to work with NIUERA V2G modules and IL-50 DC power supply modules over CAN at 125 kbaud, but is generic enough for any CAN network.

## Hardware

| Pin | Function |
|-----|----------|
| PB8 | CAN RX |
| PB9 | CAN TX |
| PA11 | USB DM |
| PA12 | USB DP |
| PA13 | SWDIO (SWD debug) |
| PA14 | SWCLK (SWD debug) |

USB clock is sourced from the internal HSI48 oscillator — no external crystal required.

## SLCAN Protocol

Subset of the standard SLCAN ASCII protocol over USB CDC (VID=`0x0483`, PID=`0x5740`):

| Command | Direction | Description |
|---------|-----------|-------------|
| `S<n>\r` | PC → MCU | Set baud rate (accepted but ignored — CAN fixed at 125 kbaud) |
| `O\r` | PC → MCU | Open bus: enables CAN→PC frame forwarding |
| `C\r` | PC → MCU | Close bus: stops forwarding |
| `T<ID8><DLC><data>\r` | PC → MCU | Transmit 29-bit extended CAN frame |
| `t<ID3><DLC><data>\r` | PC → MCU | Transmit 11-bit standard CAN frame |
| `Z\r` / `z\r` | MCU → PC | ACK for T / t command |
| `\x07` | MCU → PC | NACK (parse error or TX mailbox full) |
| `T<ID8><DLC><data>\r` | MCU → PC | Received extended CAN frame |
| `t<ID3><DLC><data>\r` | MCU → PC | Received standard CAN frame |

**Important:** The adapter only forwards received frames after the bus is opened (`O\r`). Typical init sequence from PC: `C\r` → `S4\r` → `O\r`.

Frame format examples:
```
# Extended 29-bit frame, ID=0x0C1F8060, DLC=8, data=03F00077000186A0
T0C1F806008 03F000770001 86A0\r

# Standard 11-bit frame, ID=0x123, DLC=4, data=DEADBEEF
t12304DEADBEEF\r
```

## CAN Configuration

- **Baud rate**: 125 kbaud (Prescaler=24, BS1=11TQ, BS2=4TQ @ 48 MHz APB1)
- **RX filter**: pass-all — accepts both standard (11-bit) and extended (29-bit) frames
- **AutoRetransmission**: disabled (NART) — prevents TX queue stall on bus errors

## Architecture

```
CAN RX ISR  →  SLCAN_NotifyRx()  →  CDC_TxRing_Write()
                                             ↓
                                    usb_cdc_tx_pump() [main loop]
                                             ↓
                                    HAL_PCD_EP_Transmit EP2 IN → PC

PC  →  USB EP2 OUT  →  SLCAN_Feed()  →  HAL_CAN_AddTxMessage()
```

TX ring buffer (`g_cdc_tx_ring`, 512 bytes): lock-free SPSC — CAN ISR is sole producer, main loop is sole consumer.

USB CDC is implemented directly via HAL PCD callbacks — no ST USB Device Middleware.

## Building

Open the project in **STM32CubeIDE** (GNU Tools for STM32 12.3+). The `.ioc` file contains the full peripheral configuration.

```bash
# Build from Debug directory
cd Debug && make all
# Flash output: CAN-USB.elf
```

Use ST-Link or any SWD programmer to flash.

## File Structure

```
Core/
  Inc/
    main.h          — peripheral handles, clock config
    slcan.h         — SLCAN public API
    usb_cdc.h       — USB CDC ring buffer, TX pump
  Src/
    main.c          — init, superloop
    slcan.c         — SLCAN parser (PC→CAN) and formatter (CAN→PC)
    usb_cdc.c       — USB CDC ACM without ST middleware
CAN-USB.ioc         — STM32CubeMX peripheral config
```
