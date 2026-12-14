#ifndef WS9523DL_A7137_H
#define WS9523DL_A7137_H

#include <stdint.h>
#include <stdbool.h>

/* A7137 Strobe commands (bits [7:4], 1-byte SPI command) */
#define A7137_STROBE_SLEEP       0x80u
#define A7137_STROBE_IDLE        0x90u
#define A7137_STROBE_STBY        0xA0u
#define A7137_STROBE_PLL         0xB0u
#define A7137_STROBE_RX          0xC0u
#define A7137_STROBE_TX          0xD0u
#define A7137_STROBE_FIFO_WR_RST 0xE0u
#define A7137_STROBE_FIFO_RD_RST 0xF0u

typedef struct {
    bool     spi_ok;
    bool     cal_ok;
    uint8_t  gio2_port;
    uint8_t  gio2_pin;
    uint8_t  cps_reg32;
    uint8_t  if_cal_reg23;
    uint8_t  vcoc_cal_reg25;
    uint16_t vbcf_fail_mask;
} a7137_diag_t;

/* Map 4-bit protocol channel code (0x00..0x0F) <-> linear 5 MHz index k (0..15):
 * freq_mhz = 2404.5 + 5 * k, A7137 CHN (0x0E) = 9 + 10 * k. */
static inline uint8_t a7137_code_to_k(uint8_t code)
{
    return (uint8_t)(((code & 0x03u) << 2) | ((code >> 2) & 0x03u));
}

static inline uint8_t a7137_k_to_code(uint8_t k)
{
    return (uint8_t)(((k & 0x03u) << 2) | ((k >> 2) & 0x03u));
}

bool a7137_init(const uint8_t ctrl_id[4], const uint8_t audio_id[4]);
void a7137_set_ids(const uint8_t ctrl_id[4], const uint8_t audio_id[4]);

void a7137_strobe(uint8_t cmd);
void a7137_write_reg(uint8_t reg, uint8_t val);
uint8_t a7137_read_reg(uint8_t reg);
uint8_t a7137_read_rssi(void);
uint32_t a7137_gio2_read(void);
bool a7137_fpf_ready(void);

/* Tune RF channel by protocol channel code (0x00..0x0F -> k=0..15) */
void a7137_tune_code(uint8_t code);
uint8_t a7137_get_tuned_code(void);

/* Configure & arm 8-byte Easy FIFO RX on control ID (GIO2 = WTR) */
void a7137_start_rx_ctrl8(void);
void a7137_read_fifo8(uint8_t dst[8]);

/* Transmit 24-byte Easy FIFO feedback packet on control ID:
 * preloads FIFO immediately, waits until target_tx_strobe_us, strobes TX,
 * and waits (bounded) for WTR to complete. */
bool a7137_tx_feedback24_at(const uint8_t pkt[24], uint32_t target_tx_strobe_us);

/* Configure & arm 208-byte FIFO-Extension RX on audio ID (FEP=0x00CF, FPM=11b, GIO2=FPF) */
void a7137_start_rx_audio208(void);
/* Fast re-arm for back-to-back 208-byte Packet B when already in audio208 mode (~10 us) */
void a7137_rearm_rx_audio208(void);
/* Called once a7137_fpf_ready() triggers for the 1st 48-byte segment; drains all 208 bytes.
 * If fast_rearm is true, immediately re-arms AUDIO208 RX right after the final 16-byte read. */
bool a7137_drain_rx_audio208(uint8_t dst[208], bool fast_rearm);

const a7137_diag_t *a7137_get_diag(void);

#endif /* WS9523DL_A7137_H */
