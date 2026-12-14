#ifndef WS9523DL_BOARD_H
#define WS9523DL_BOARD_H

#include <stdint.h>
#include <stdbool.h>
#include "M051Series.h"

/* Clock profiles selectable live over UART0 ('c' key) — all at HCLK=30.720 MHz
 * so ES7144S CLKIN/LRCK is an exact Table-1 integer ratio (384x, 640x, 128x of 8.000 kHz) */
#define CLOCK_PROFILE_30M72_3M072 0u /* HCLK=30.72 MHz, MCLK=3.072 MHz (384x Fs, BCK=1.536 MHz) */
#define CLOCK_PROFILE_30M72_5M12  1u /* HCLK=30.72 MHz, MCLK=5.120 MHz (640x Fs, BCK=1.536 MHz) */
#define CLOCK_PROFILE_30M72_1M024 2u /* HCLK=30.72 MHz, MCLK=1.024 MHz (128x Fs, BCK=1.536 MHz) */
#define CLOCK_PROFILE_COUNT       3u

/* Direct single-pin MMIO aliases (atomic, no port DOUT read-modify-write races) */
#define PIN_A7137_SCS   P04 /* Pin 35: P0.4 -> A7137 Pin 11 (SCS, active low) */
#define PIN_I2S_LRCK    P14 /* Pin 47: P1.4 (input, driven by shorted P2.3/PWM3 hardware 8 kHz LRCK) */
#define PIN_STATUS_LED  P12 /* Pin 45: P1.2 -> Subwoofer status LED */
#define PIN_PAIR_KEY    P32 /* Pin  8: P3.2 -> Back-panel pairing button (active low) */

static inline void gpio_set_mode(GPIO_T *port, uint32_t pin, uint32_t mode)
{
    uint32_t shift = pin << 1;
    port->PMD = (port->PMD & ~(3u << shift)) | (mode << shift);
}

/* Boot initialization & runtime clock switching */
void board_init(void);
void board_set_clock_profile(uint8_t profile);
uint8_t board_get_clock_profile(void);
uint32_t board_get_hclk_hz(void);
uint32_t board_get_mclk_hz(void);
uint16_t board_get_p2_p1_continuity(void);

/* 1.000 MHz (1 us) monotonic 32-bit hardware timestamp from TIMER2 (16 MHz HXT / 16).
 * Call only from the main thread (not from PWMA ISR). */
uint32_t board_micros(void);
void board_delay_us(uint32_t us);

/* Universal Wisvation CRC-32/16 on on-air byte arrays (n = 8, 12, or 24; n % 4 == 0).
 * Computes un-inverted IEEE CRC-32 over air[i ^ 3] for i = 0 .. n-3, truncated to 16 bits.
 * On-air big-endian check sits at air[n - 4] (MSB) and air[n - 3] (LSB). */
uint16_t wis_crc16_air(const uint8_t *air, uint32_t n);
bool wis_check_air(const uint8_t *air, uint32_t n);

/* Non-blocking 115,200 8N1 UART0 debug console (clocked by 22.1184 MHz HIRC) */
void board_uart_poll(void);
int board_uart_getc(void); /* returns -1 if empty */
void uart_putc(char c);
void uart_puts(const char *s);
void uart_printf(const char *fmt, ...);

#endif /* WS9523DL_BOARD_H */
