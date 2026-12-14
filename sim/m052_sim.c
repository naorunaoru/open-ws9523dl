/* Cycle-accurate ARMv6-M Cortex-M0 + Nuvoton M052LBN + AMICCOM A7137 + Everest ES7144S
 * full-system emulator for testing compiled ws9523dl_rx.bin offline against real RF captures.
 *
 * Master clock: 3,840,000,000 ticks/sec (3,840 ticks == 1.000000 us):
 *   - 48.000 MHz HCLK: 80 ticks/cycle
 *   - 30.720 MHz HCLK: 125 ticks/cycle
 *   -  1.000 MHz TMR2: 3,840 ticks/count
 *   -  2.000 Mbps RF:  15,360 ticks/byte (4.000 us/byte)
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#define TICKS_PER_US       3840ULL
#define FLASH_SIZE         8192u
#define DATA_FLASH_BASE    0x0001F000u
#define DATA_FLASH_SIZE    4096u
#define SRAM_BASE_ADDR     0x20000000u
#define SRAM_SIZE          4096u

#define MAX_RF_RX_QUEUE    20000u  /* Full cooldown scenario, host memory only */
#define MAX_RF_TX_LOG      2400u
#define MAX_I2S_SAMPLES    65536u
#define MAX_UART_LOG       32768u

typedef struct {
    uint64_t start_tick;      /* Preamble start */
    uint64_t sync_end_tick;   /* start_tick + 32 us */
    uint8_t  chn;             /* A7137 0x0E value = 9 + 10*k */
    uint32_t sync_id;         /* Big-endian 32-bit ID */
    uint16_t len;             /* 8 or 208 */
    uint8_t  rssi;
    uint8_t  data[256];
} rf_rx_event_t;

typedef struct {
    uint64_t strobe_tick;
    uint64_t preamble_tick;   /* strobe_tick + 90 us */
    uint8_t  chn;
    uint32_t sync_id;
    uint16_t len;
    uint8_t  data[64];
} rf_tx_record_t;

typedef struct {
    /* Cortex-M0 CPU */
    uint32_t r[16];
    uint8_t  n, z, c, v;
    uint8_t  primask;
    uint8_t  in_handler;
    uint8_t  halted_fault;
    uint32_t fault_pc;
    uint16_t fault_insn;

    uint64_t ticks;
    uint32_t hclk_step_ticks; /* 80 @ 48 MHz, 125 @ 30.72 MHz */

    /* Memories */
    uint8_t  flash[FLASH_SIZE];
    uint8_t  data_flash[DATA_FLASH_SIZE];
    uint8_t  sram[SRAM_SIZE];

    /* NVIC */
    uint32_t nvic_iser;

    /* SYS / CLK / FMC / WDT */
    uint32_t sys_mfp[5];
    uint32_t sys_regwrprot;
    uint32_t clk_pwrcon;
    uint32_t clk_ahbclk;
    uint32_t clk_apbclk;
    uint32_t clk_clksel0;
    uint32_t clk_clksel1;
    uint32_t clk_clksel2;
    uint32_t clk_clkdiv;
    uint32_t clk_pllcon;
    uint32_t fmc_ispcon;
    uint32_t fmc_ispadr;
    uint32_t fmc_ispdat;
    uint32_t fmc_ispcmd;

    /* GPIO P0..P4 */
    uint32_t gpio_pmd[5];
    uint32_t gpio_dout[5];
    uint32_t gpio_dben[5];
    uint32_t gpio_imd[5];
    uint32_t gpio_ien[5];
    uint32_t gpio_isrc[5];
    uint32_t gpio_dbncecon;
    uint32_t prev_gio2_level;

    /* PWMA */
    uint32_t pwma_ppr;
    uint32_t pwma_csr;
    uint32_t pwma_pcr;
    uint32_t pwma_cnr0;
    uint32_t pwma_cmr0;
    uint32_t pwma_cnr2;
    uint32_t pwma_cmr2;
    uint32_t pwma_cnr3;
    uint32_t pwma_cmr3;
    uint32_t pwma_pier;
    uint32_t pwma_piir;
    uint32_t pwma_poe;
    uint64_t pwma_origin_tick;
    uint64_t pwm0_next_tick;

    /* TIMER0 (16 kHz I2S ISR) & TIMER2 (1 MHz free-running) */
    uint32_t tmr0_tcsr;
    uint32_t tmr0_tcmpr;
    uint32_t tmr0_tisr;
    uint64_t tmr0_next_tick;

    uint32_t tmr2_tcsr;
    uint32_t tmr2_tcmpr;
    uint64_t tmr2_origin_tick;

    /* UART0 */
    uint32_t uart0_lcr;
    uint32_t uart0_baud;
    uint8_t  uart_rx_q[256];
    uint32_t uart_rx_head;
    uint32_t uart_rx_tail;
    char     uart_tx_log[MAX_UART_LOG];
    uint32_t uart_tx_len;

    /* SPI0 (ES7144S I2S) */
    uint32_t spi0_cntrl;
    uint32_t spi0_divider;
    uint32_t spi0_ssr;
    uint32_t spi0_tx0;
    uint64_t spi0_busy_until_tick;
    int32_t  i2s_left[MAX_I2S_SAMPLES];
    int32_t  i2s_right[MAX_I2S_SAMPLES];
    uint64_t i2s_left_us[MAX_I2S_SAMPLES];
    uint32_t i2s_left_count;
    uint32_t i2s_right_count;
    uint32_t i2s_format_errors;

    /* SPI1 + Virtual A7137 */
    uint32_t spi1_cntrl;
    uint32_t spi1_divider;
    uint32_t spi1_ssr;
    uint32_t spi1_tx0;
    uint32_t spi1_rx0;
    uint8_t  scs_prev;

    uint8_t  a7137_spi_phase;
    uint8_t  a7137_spi_cmd;
    uint8_t  a7137_spi_subidx;
    uint8_t  a7137_regs[64];
    uint8_t  background_rssi[256];
    uint8_t  a7137_dasp[8];
    uint16_t a7137_fep;
    uint8_t  a7137_id[4];
    uint8_t  a7137_state; /* 0=STBY/IDLE, 1=RX, 2=TX */

    uint8_t  a7137_tx_fifo[256];
    uint32_t a7137_tx_wr_ptr;
    uint64_t a7137_tx_end_tick;

    uint8_t  a7137_rx_fifo[256];
    uint32_t a7137_rx_wr_ptr;
    uint32_t a7137_rx_rd_ptr;
    uint64_t a7137_rx_armed_tick;
    int32_t  a7137_active_rx_idx;
    uint32_t a7137_active_rx_delivered;

    /* Scheduled incoming RF bursts & captured outgoing TX bursts */
    rf_rx_event_t  rf_rx_q[MAX_RF_RX_QUEUE];
    uint32_t       rf_rx_count;
    uint32_t       rf_rx_cursor;

    rf_tx_record_t rf_tx_log[MAX_RF_TX_LOG];
    uint32_t       rf_tx_count;
} sim_t;

static sim_t g_sim;

static void update_hclk_rate(void)
{
    /* Decode HCLK from CLKSEL0, PLLCON, CLKDIV */
    uint32_t hclk_s = g_sim.clk_clksel0 & 7u;
    uint32_t div_n  = (g_sim.clk_clkdiv & 0xFu) + 1u;
    if (hclk_s == 2u) {
        uint32_t fb_dv  = (g_sim.clk_pllcon & 0x1FFu) + 2u;
        uint32_t in_dv  = ((g_sim.clk_pllcon >> 9) & 0x1Fu) + 2u;
        uint32_t out_dv = (g_sim.clk_pllcon >> 14) & 0x3u;
        uint32_t no     = (out_dv == 0u) ? 1u : (out_dv == 1u ? 2u : 4u);
        uint64_t pll_hz = (16000000ULL * fb_dv) / ((uint64_t)in_dv * (uint64_t)no);
        uint64_t hclk   = pll_hz / div_n;
        if (hclk > 0u) {
            g_sim.hclk_step_ticks = (uint32_t)((TICKS_PER_US * 1000000ULL) / hclk);
            return;
        }
    }
    g_sim.hclk_step_ticks = 80u;
}

static uint32_t a7137_compute_gio2_raw(void);
static void latch_gio2_edge(uint32_t cur_lvl);

static void a7137_advance_time(void)
{
    uint64_t now = g_sim.ticks;

    /* Complete active TX when on-air burst finishes */
    if (g_sim.a7137_state == 2u && now >= g_sim.a7137_tx_end_tick) {
        g_sim.a7137_state = 0u;
    }

    /* Advance active RX packet byte-by-byte at 2.000 Mbps (4.000 us = 15,360 ticks/byte) */
    if (g_sim.a7137_state == 1u) {
        if (g_sim.a7137_active_rx_idx < 0) {
            uint32_t cur_id = ((uint32_t)g_sim.a7137_id[0] << 24) |
                              ((uint32_t)g_sim.a7137_id[1] << 16) |
                              ((uint32_t)g_sim.a7137_id[2] << 8)  |
                              ((uint32_t)g_sim.a7137_id[3]);
            uint8_t cur_chn = g_sim.a7137_regs[0x0Eu];

            while (g_sim.rf_rx_cursor < g_sim.rf_rx_count &&
                   g_sim.rf_rx_q[g_sim.rf_rx_cursor].sync_end_tick <= now) {
                rf_rx_event_t *ev = &g_sim.rf_rx_q[g_sim.rf_rx_cursor];
                uint64_t pkt_end = ev->sync_end_tick + (uint64_t)ev->len * 4ULL * TICKS_PER_US;
                /* Radio must have been armed in RX before preamble ended, and packet not long expired */
                if (g_sim.a7137_rx_armed_tick <= (ev->start_tick + 8ULL * TICKS_PER_US) &&
                    now <= (pkt_end + 250ULL * TICKS_PER_US) &&
                    ev->chn == cur_chn && ev->sync_id == cur_id) {
                    g_sim.a7137_active_rx_idx = (int32_t)g_sim.rf_rx_cursor;
                    g_sim.a7137_active_rx_delivered = 0u;
                    g_sim.a7137_regs[0x1Eu] = ev->rssi;
                    g_sim.rf_rx_cursor++;
                    break;
                }
                g_sim.rf_rx_cursor++;
            }
        }

        if (g_sim.a7137_active_rx_idx >= 0) {
            rf_rx_event_t *ev = &g_sim.rf_rx_q[g_sim.a7137_active_rx_idx];
            uint32_t target_len = (uint32_t)g_sim.a7137_fep + 1u;
            if (target_len > ev->len) {
                target_len = ev->len;
            }
            uint64_t elapsed = (now >= ev->sync_end_tick) ? (now - ev->sync_end_tick) : 0ULL;
            uint32_t avail_bytes = (uint32_t)(elapsed / (4ULL * TICKS_PER_US));
            if (avail_bytes > target_len) {
                avail_bytes = target_len;
            }
            while (g_sim.a7137_active_rx_delivered < avail_bytes) {
                if (g_sim.a7137_rx_wr_ptr < sizeof(g_sim.a7137_rx_fifo)) {
                    g_sim.a7137_rx_fifo[g_sim.a7137_rx_wr_ptr++] =
                        ev->data[g_sim.a7137_active_rx_delivered];
                }
                g_sim.a7137_active_rx_delivered++;
                latch_gio2_edge(a7137_compute_gio2_raw());
            }
            if (g_sim.a7137_active_rx_delivered >= target_len) {
                /* Packet finished entering RX FIFO -> auto-return to STBY (WTR falls 1 -> 0!) */
                g_sim.a7137_state = 0u;
                g_sim.a7137_active_rx_idx = -1;
            }
        }
    }
    latch_gio2_edge(a7137_compute_gio2_raw());
}

static uint32_t a7137_get_gio2_level(void)
{
    a7137_advance_time();
    return a7137_compute_gio2_raw();
}

static uint32_t a7137_compute_gio2_raw(void)
{
    uint8_t r0c = g_sim.a7137_regs[0x0Cu];
    if (!(r0c & 0x01u)) {
        return 1u; /* Output disabled -> pull-up */
    }
    uint8_t sel = (r0c >> 2) & 0x0Fu;
    uint32_t sig = 0u;
    if (sel == 0x00u) {
        /* WTR: HIGH while in RX or TX, LOW in STBY/IDLE */
        sig = (g_sim.a7137_state != 0u) ? 1u : 0u;
    } else if (sel == 0x0Du) {
        /* FPF (Figure 16.8): pulses HIGH when Delta = RP - RRX + 1 == 48 (4.0 us pulse!) */
        uint32_t unread = (g_sim.a7137_rx_wr_ptr >= g_sim.a7137_rx_rd_ptr)
                        ? (g_sim.a7137_rx_wr_ptr - g_sim.a7137_rx_rd_ptr)
                        : 0u;
        sig = (unread == 48u) ? 1u : 0u;
    }
    if (r0c & 0x02u) {
        sig ^= 1u; /* GIO2I invert */
    }
    return sig;
}

static void latch_gio2_edge(uint32_t cur_lvl)
{
    if (g_sim.prev_gio2_level == 0u && cur_lvl == 1u) {
        /* P0.2 rising edge -> latch in P0->ISRC bit 2 if IR_EN[2] enabled */
        if ((g_sim.gpio_imd[0] & (1u << 2)) == 0u &&
            (g_sim.gpio_ien[0] & (1u << (16 + 2))) != 0u) {
            g_sim.gpio_isrc[0] |= (1u << 2);
        }
    }
    g_sim.prev_gio2_level = cur_lvl;
}

static uint8_t a7137_spi_byte(uint8_t mosi)
{
    a7137_advance_time();
    if (g_sim.a7137_spi_phase == 0u) {
        g_sim.a7137_spi_cmd = mosi;
        g_sim.a7137_spi_subidx = 0u;
        if (mosi >= 0x80u) {
            /* Strobe command */
            uint8_t st = mosi & 0xF0u;
            if (st == 0xA0u || st == 0x90u || st == 0x80u) {
                g_sim.a7137_state = 0u;
                g_sim.a7137_active_rx_idx = -1;
            } else if (st == 0xE0u) {
                g_sim.a7137_tx_wr_ptr = 0u;
            } else if (st == 0xF0u) {
                g_sim.a7137_rx_wr_ptr = 0u;
                g_sim.a7137_rx_rd_ptr = 0u;
            } else if (st == 0xC0u) {
                g_sim.a7137_state = 1u;
                g_sim.a7137_rx_armed_tick = g_sim.ticks;
                g_sim.a7137_active_rx_idx = -1;
            } else if (st == 0xD0u) {
                g_sim.a7137_state = 2u;
                uint32_t pay_len = (uint32_t)g_sim.a7137_fep + 1u;
                /* 90 us settle/lead-in + (4B preamble + 4B ID + pay_len) * 4 us/B */
                uint64_t air_us = 90ULL + (uint64_t)(8u + pay_len) * 4ULL;
                g_sim.a7137_tx_end_tick = g_sim.ticks + air_us * TICKS_PER_US;
                if (g_sim.rf_tx_count < MAX_RF_TX_LOG) {
                    rf_tx_record_t *rec = &g_sim.rf_tx_log[g_sim.rf_tx_count++];
                    rec->strobe_tick   = g_sim.ticks;
                    rec->preamble_tick = g_sim.ticks + 90ULL * TICKS_PER_US;
                    rec->chn           = g_sim.a7137_regs[0x0Eu];
                    rec->sync_id       = ((uint32_t)g_sim.a7137_id[0] << 24) |
                                         ((uint32_t)g_sim.a7137_id[1] << 16) |
                                         ((uint32_t)g_sim.a7137_id[2] << 8)  |
                                         ((uint32_t)g_sim.a7137_id[3]);
                    rec->len = (uint16_t)(pay_len <= 64u ? pay_len : 64u);
                    memcpy(rec->data, g_sim.a7137_tx_fifo, rec->len);
                }
            }
            return 0u;
        }
        g_sim.a7137_spi_phase = 1u;
        return 0u;
    }

    uint8_t cmd  = g_sim.a7137_spi_cmd;
    bool is_read = (cmd & 0x40u) != 0u;
    uint8_t addr = cmd & 0x3Fu;
    uint8_t idx  = g_sim.a7137_spi_subidx++;

    if (!is_read) {
        if (addr == 0x00u && mosi == 0x00u) {
            memset(g_sim.a7137_regs, 0, sizeof(g_sim.a7137_regs));
            g_sim.a7137_state = 0u;
            g_sim.a7137_active_rx_idx = -1;
        } else if (addr == 0x02u) {
            /* Auto-complete requested calibration items cleanly:
             * IF=0x06 (FBCF=0), VCOC=0x04 (VCCF=0), VB=chn/24 (VBCF=0), DAG=0x82, DEVA=0x28 */
            g_sim.a7137_regs[0x02u] = 0x00u;
            if (mosi & 0x02u) { g_sim.a7137_regs[0x23u] = 0x06u; }
            if (mosi & 0x10u) { g_sim.a7137_regs[0x25u] = 0x04u; }
            if (mosi & 0x08u) {
                uint8_t vb = (uint8_t)((g_sim.a7137_regs[0x0Eu] / 24u) & 0x07u);
                g_sim.a7137_regs[0x26u] = vb; /* Bit 3 VBCF == 0 (Pass!) */
                g_sim.a7137_regs[0x27u] = (uint8_t)(0x80u + vb);
            }
            if (mosi & 0x04u) { g_sim.a7137_regs[0x28u] = 0x28u; }
        } else if (addr == 0x03u) {
            if (idx == 0u) {
                g_sim.a7137_fep = (g_sim.a7137_fep & 0x0F00u) | mosi;
            } else {
                g_sim.a7137_fep = (g_sim.a7137_fep & 0x00FFu) | (((uint16_t)mosi & 0x0Fu) << 8);
            }
        } else if (addr == 0x05u) {
            if (g_sim.a7137_tx_wr_ptr < sizeof(g_sim.a7137_tx_fifo)) {
                g_sim.a7137_tx_fifo[g_sim.a7137_tx_wr_ptr++] = mosi;
            }
        } else if (addr == 0x06u) {
            if (idx < 4u) {
                g_sim.a7137_id[idx] = mosi;
            }
        } else if (addr == 0x2Au) {
            uint8_t page = (g_sim.a7137_regs[0x35u] >> 4) & 0x07u;
            g_sim.a7137_dasp[page] = mosi;
        } else {
            g_sim.a7137_regs[addr] = mosi;
            latch_gio2_edge(a7137_compute_gio2_raw());
        }
        return 0u;
    } else {
        /* Background ADC is valid after settling, until an incoming sync
         * latches packet RSSI. Distinct from the 0x1E write threshold. */
        if (addr == 0x1Eu && g_sim.a7137_state == 1u && g_sim.a7137_active_rx_idx < 0) {
            if (g_sim.ticks - g_sim.a7137_rx_armed_tick < 140ULL * TICKS_PER_US) return 0u;
            return g_sim.background_rssi[g_sim.a7137_regs[0x0Eu]];
        }
        if (addr == 0x05u) {
            if (g_sim.a7137_rx_rd_ptr < g_sim.a7137_rx_wr_ptr) {
                uint8_t b = g_sim.a7137_rx_fifo[g_sim.a7137_rx_rd_ptr++];
                latch_gio2_edge(a7137_compute_gio2_raw());
                return b;
            }
            return 0u;
        }
        return g_sim.a7137_regs[addr];
    }
}

static uint32_t compute_pwm3_lrck_level(void)
{
    uint32_t cp23 = (g_sim.pwma_ppr >> 8) & 0xFFu;
    if ((g_sim.pwma_pcr & (1u << 24)) &&
        cp23 > 0u &&
        (g_sim.pwma_poe & (1u << 3)) &&
        (g_sim.sys_mfp[2] & (1u << 11)) &&
        g_sim.pwma_cnr3 > 0u) {
        uint64_t clk_ticks = (uint64_t)(cp23 + 1u) * (uint64_t)g_sim.hclk_step_ticks;
        uint64_t elapsed   = (g_sim.ticks - g_sim.pwma_origin_tick) / clk_ticks;
        uint32_t period    = g_sim.pwma_cnr3 + 1u;
        uint32_t low_clks  = g_sim.pwma_cnr3 - g_sim.pwma_cmr3;
        uint32_t raw_lvl   = ((uint32_t)(elapsed % period) >= low_clks) ? 1u : 0u;
        return (g_sim.pwma_pcr & (1u << 26)) ? (raw_lvl ^ 1u) : raw_lvl;
    }
    return 1u;
}

static uint32_t gpio_read_pin_vec(uint32_t port)
{
    uint32_t v = g_sim.gpio_dout[port] & 0xFFu;
    if (port == 0u) {
        /* P0.2 = A7137 GIO2 */
        v = (v & ~(1u << 2)) | (a7137_get_gio2_level() << 2);
    } else if (port == 1u) {
        /* On WS9523DL PCB, Pin 22 (P2.3 / PWM3) is physically shorted to Pin 47 (P1.4 / LRCK) */
        if ((g_sim.sys_mfp[2] & (1u << 11)) && (g_sim.pwma_poe & (1u << 3))) {
            uint32_t lrck = compute_pwm3_lrck_level();
            v = (v & ~(1u << 4)) | (lrck << 4);
        } else if (((g_sim.gpio_pmd[2] >> 6) & 3u) != 0u && ((g_sim.gpio_dout[2] >> 3) & 1u) == 0u) {
            v &= ~(1u << 4);
        }
    } else if (port == 3u) {
        /* P3.2 = PAIR KEY pulled high when unpressed */
        v |= (1u << 2);
    }
    return v;
}

static void on_p0_dout_change(void)
{
    uint8_t scs = (uint8_t)((g_sim.gpio_dout[0] >> 4) & 1u);
    if (g_sim.scs_prev == 1u && scs == 0u) {
        g_sim.a7137_spi_phase = 0u;
        g_sim.a7137_spi_subidx = 0u;
    }
    g_sim.scs_prev = scs;
}

static uint32_t mmio_read32(uint32_t addr)
{
    /* GPIO bit-band pin data aliases: 0x50004200 + 0x20*port + 4*pin */
    if (addr >= 0x50004200u && addr < 0x500042A0u) {
        uint32_t off  = addr - 0x50004200u;
        uint32_t port = off >> 5;
        uint32_t pin  = (off >> 2) & 7u;
        return (gpio_read_pin_vec(port) >> pin) & 1u;
    }
    /* GPIO P0..P4 registers: 0x50004000 + 0x40*port */
    if (addr >= 0x50004000u && addr < 0x50004140u) {
        a7137_advance_time();
        uint32_t port = (addr - 0x50004000u) >> 6;
        uint32_t reg  = addr & 0x3Fu;
        if (reg == 0x00u) return g_sim.gpio_pmd[port];
        if (reg == 0x08u) return g_sim.gpio_dout[port];
        if (reg == 0x10u) return gpio_read_pin_vec(port);
        if (reg == 0x14u) return g_sim.gpio_dben[port];
        if (reg == 0x18u) return g_sim.gpio_imd[port];
        if (reg == 0x1Cu) return g_sim.gpio_ien[port];
        if (reg == 0x20u) return g_sim.gpio_isrc[port];
        return 0u;
    }
    if (addr == 0x50004180u) return g_sim.gpio_dbncecon;

    switch (addr) {
        case 0x50000000u: return 0x10005200u; /* PDID = M052LBN */
        case 0x50000030u: return g_sim.sys_mfp[0];
        case 0x50000034u: return g_sim.sys_mfp[1];
        case 0x50000038u: return g_sim.sys_mfp[2];
        case 0x5000003Cu: return g_sim.sys_mfp[3];
        case 0x50000040u: return g_sim.sys_mfp[4];
        case 0x50000100u: return (g_sim.sys_regwrprot == 3u) ? 1u : 0u;

        case 0x50000200u: return g_sim.clk_pwrcon;
        case 0x50000204u: return g_sim.clk_ahbclk;
        case 0x50000208u: return g_sim.clk_apbclk;
        case 0x5000020Cu: return 0x0000001Du; /* XTL12M_STB | PLL_STB | OSC10K_STB | OSC22M_STB */
        case 0x50000210u: return g_sim.clk_clksel0;
        case 0x50000214u: return g_sim.clk_clksel1;
        case 0x50000218u: return g_sim.clk_clkdiv;
        case 0x5000021Cu: return g_sim.clk_clksel2;
        case 0x50000220u: return g_sim.clk_pllcon;

        case 0x5000C000u: return g_sim.fmc_ispcon;
        case 0x5000C004u: return g_sim.fmc_ispadr;
        case 0x5000C008u: return g_sim.fmc_ispdat;
        case 0x5000C00Cu: return g_sim.fmc_ispcmd;
        case 0x5000C010u: return 0u; /* ISPTRG auto-cleared */

        case 0x40010000u: return g_sim.tmr0_tcsr;
        case 0x40010004u: return g_sim.tmr0_tcmpr;
        case 0x40010008u: return g_sim.tmr0_tisr;

        case 0x40110000u: return g_sim.tmr2_tcsr;
        case 0x40110004u: return g_sim.tmr2_tcmpr;
        case 0x4011000Cu: {
            if (!(g_sim.tmr2_tcsr & (1u << 30))) return 0u;
            uint64_t dt = g_sim.ticks - g_sim.tmr2_origin_tick;
            return (uint32_t)((dt / TICKS_PER_US) & 0x00FFFFFFu);
        }

        case 0x40030000u: {
            uint32_t busy = (g_sim.ticks < g_sim.spi0_busy_until_tick) ? 1u : 0u;
            return (g_sim.spi0_cntrl & ~1u) | busy;
        }
        case 0x40030004u: return g_sim.spi0_divider;
        case 0x40030008u: return g_sim.spi0_ssr;

        case 0x40034000u: return g_sim.spi1_cntrl & ~1u;
        case 0x40034004u: return g_sim.spi1_divider;
        case 0x40034008u: return g_sim.spi1_ssr;
        case 0x40034010u: return g_sim.spi1_rx0;

        case 0x40040000u: return g_sim.pwma_ppr;
        case 0x40040004u: return g_sim.pwma_csr;
        case 0x40040008u: return g_sim.pwma_pcr;
        case 0x4004000Cu: return g_sim.pwma_cnr0;
        case 0x40040010u: return g_sim.pwma_cmr0;
        case 0x40040024u: return g_sim.pwma_cnr2;
        case 0x40040028u: return g_sim.pwma_cmr2;
        case 0x40040030u: return g_sim.pwma_cnr3;
        case 0x40040034u: return g_sim.pwma_cmr3;
        case 0x40040040u: return g_sim.pwma_pier;
        case 0x40040044u: return g_sim.pwma_piir;
        case 0x4004007Cu: return g_sim.pwma_poe;

        case 0x40050000u: {
            if (g_sim.uart_rx_tail != g_sim.uart_rx_head) {
                return g_sim.uart_rx_q[g_sim.uart_rx_tail++ & 0xFFu];
            }
            return 0u;
        }
        case 0x40050018u: {
            /* UART_FSR: bit 14 = RX_EMPTY, bit 22 = TX_EMPTY, bit 23 = TX_FULL(0), bit 28 = TE_FLAG */
            uint32_t fsr = (1u << 22) | (1u << 28);
            if (g_sim.uart_rx_tail == g_sim.uart_rx_head) {
                fsr |= (1u << 14);
            }
            return fsr;
        }
        case 0xE000E100u: return g_sim.nvic_iser;
        default:          return 0u;
    }
}

static void mmio_write32(uint32_t addr, uint32_t val)
{
    if (addr >= 0x50004200u && addr < 0x500042A0u) {
        uint32_t off  = addr - 0x50004200u;
        uint32_t port = off >> 5;
        uint32_t pin  = (off >> 2) & 7u;
        if (val & 1u) g_sim.gpio_dout[port] |=  (1u << pin);
        else          g_sim.gpio_dout[port] &= ~(1u << pin);
        if (port == 0u) on_p0_dout_change();
        return;
    }
    if (addr >= 0x50004000u && addr < 0x50004140u) {
        a7137_advance_time();
        uint32_t port = (addr - 0x50004000u) >> 6;
        uint32_t reg  = addr & 0x3Fu;
        if (reg == 0x00u) g_sim.gpio_pmd[port]  = val;
        else if (reg == 0x08u) {
            g_sim.gpio_dout[port] = val;
            if (port == 0u) on_p0_dout_change();
        }
        else if (reg == 0x14u) g_sim.gpio_dben[port] = val;
        else if (reg == 0x18u) g_sim.gpio_imd[port]  = val;
        else if (reg == 0x1Cu) g_sim.gpio_ien[port]  = val;
        else if (reg == 0x20u) g_sim.gpio_isrc[port] &= ~val;
        return;
    }
    if (addr == 0x50004180u) { g_sim.gpio_dbncecon = val; return; }

    switch (addr) {
        case 0x50000030u: g_sim.sys_mfp[0] = val; break;
        case 0x50000034u: g_sim.sys_mfp[1] = val; break;
        case 0x50000038u: g_sim.sys_mfp[2] = val; break;
        case 0x5000003Cu: g_sim.sys_mfp[3] = val; break;
        case 0x50000040u: g_sim.sys_mfp[4] = val; break;
        case 0x50000100u:
            if (val == 0x59u) g_sim.sys_regwrprot = 1u;
            else if (val == 0x16u && g_sim.sys_regwrprot == 1u) g_sim.sys_regwrprot = 2u;
            else if (val == 0x88u && g_sim.sys_regwrprot == 2u) g_sim.sys_regwrprot = 3u;
            else g_sim.sys_regwrprot = 0u;
            break;

        case 0x50000200u: g_sim.clk_pwrcon  = val; break;
        case 0x50000204u: g_sim.clk_ahbclk  = val; break;
        case 0x50000208u: g_sim.clk_apbclk  = val; break;
        case 0x50000210u: g_sim.clk_clksel0 = val; update_hclk_rate(); break;
        case 0x50000214u: g_sim.clk_clksel1 = val; break;
        case 0x50000218u: g_sim.clk_clkdiv  = val; update_hclk_rate(); break;
        case 0x5000021Cu: g_sim.clk_clksel2 = val; break;
        case 0x50000220u: g_sim.clk_pllcon  = val; update_hclk_rate(); break;

        case 0x5000C000u: g_sim.fmc_ispcon = (val & ~(1u << 6)); break;
        case 0x5000C004u: g_sim.fmc_ispadr = val; break;
        case 0x5000C008u: g_sim.fmc_ispdat = val; break;
        case 0x5000C00Cu: g_sim.fmc_ispcmd = val; break;
        case 0x5000C010u:
            if ((val & 1u) && (g_sim.fmc_ispcon & 1u) && g_sim.fmc_ispcmd == 0x00u) {
                uint32_t a = g_sim.fmc_ispadr;
                if (a >= DATA_FLASH_BASE && (a + 4u) <= (DATA_FLASH_BASE + DATA_FLASH_SIZE)) {
                    uint32_t o = a - DATA_FLASH_BASE;
                    g_sim.fmc_ispdat = (uint32_t)g_sim.data_flash[o] |
                                       ((uint32_t)g_sim.data_flash[o + 1u] << 8) |
                                       ((uint32_t)g_sim.data_flash[o + 2u] << 16) |
                                       ((uint32_t)g_sim.data_flash[o + 3u] << 24);
                } else {
                    g_sim.fmc_ispdat = 0xFFFFFFFFu;
                }
            }
            break;

        case 0x40010000u:
            if (val & (1u << 26)) { /* CRST */
                g_sim.tmr0_tcsr = 0u;
            } else {
                bool was_en = (g_sim.tmr0_tcsr & (1u << 30)) != 0u;
                g_sim.tmr0_tcsr = val;
                if (!was_en && (val & (1u << 30))) {
                    uint32_t pre = (val & 0xFFu) + 1u;
                    g_sim.tmr0_next_tick = g_sim.ticks +
                        (uint64_t)pre * (uint64_t)g_sim.tmr0_tcmpr * (uint64_t)g_sim.hclk_step_ticks;
                }
            }
            break;
        case 0x40010004u:
            g_sim.tmr0_tcmpr = val & 0x00FFFFFFu;
            if (g_sim.tmr0_tcsr & (1u << 30)) {
                uint32_t pre = (g_sim.tmr0_tcsr & 0xFFu) + 1u;
                g_sim.tmr0_next_tick = g_sim.ticks +
                    (uint64_t)pre * (uint64_t)g_sim.tmr0_tcmpr * (uint64_t)g_sim.hclk_step_ticks;
            }
            break;
        case 0x40010008u:
            if (val & 1u) g_sim.tmr0_tisr &= ~1u;
            break;

        case 0x40110000u:
            if (val & (1u << 26)) {
                g_sim.tmr2_tcsr = 0u;
            } else {
                bool was_en = (g_sim.tmr2_tcsr & (1u << 30)) != 0u;
                g_sim.tmr2_tcsr = val;
                if (!was_en && (val & (1u << 30))) {
                    g_sim.tmr2_origin_tick = g_sim.ticks;
                }
            }
            break;
        case 0x40110004u: g_sim.tmr2_tcmpr = val & 0x00FFFFFFu; break;

        case 0x40030000u:
            g_sim.spi0_cntrl = val & ~1u;
            if (val & 1u) {
                /* Reject & flag overrun if real silicon GO_BUSY is still active! */
                if (g_sim.ticks < g_sim.spi0_busy_until_tick) {
                    g_sim.i2s_format_errors++;
                    break;
                }
                uint32_t bitlen = (val >> 3) & 0x1Fu;
                if (bitlen == 0u) bitlen = 32u;
                uint64_t sck_div = (uint64_t)((g_sim.spi0_divider & 0xFFFFu) + 1u) * 2ULL;
                /* Include 1 BCK setup/hold overhead matching real M052LBN SPI0 silicon */
                g_sim.spi0_busy_until_tick = g_sim.ticks +
                    (uint64_t)(bitlen + 1u) * sck_div * (uint64_t)g_sim.hclk_step_ticks;

                /* ES7144S 24-bit Philips I2S decode:
                 * Bit 31 = 1-BCK dummy 0, Bits [30:7] = signed 24-bit sample, Bits [6:0] = 0 */
                uint32_t w = g_sim.spi0_tx0;
                if ((w & 0x8000007Fu) != 0u) {
                    g_sim.i2s_format_errors++;
                }
                uint32_t u24 = (w >> 7) & 0x00FFFFFFu;
                int32_t s24 = (u24 & 0x00800000u) ? (int32_t)(u24 | 0xFF000000u) : (int32_t)u24;
                uint32_t lrck = (gpio_read_pin_vec(1u) >> 4) & 1u;
                if (lrck == 0u) {
                    if (g_sim.i2s_left_count < MAX_I2S_SAMPLES) {
                        g_sim.i2s_left_us[g_sim.i2s_left_count] = g_sim.ticks / TICKS_PER_US;
                        g_sim.i2s_left[g_sim.i2s_left_count++]  = s24;
                    }
                } else {
                    if (g_sim.i2s_right_count < MAX_I2S_SAMPLES) {
                        g_sim.i2s_right[g_sim.i2s_right_count++] = s24;
                    }
                }
            }
            break;
        case 0x40030004u: g_sim.spi0_divider = val; break;
        case 0x40030008u: g_sim.spi0_ssr     = val; break;
        case 0x40030020u:
            if (g_sim.ticks < g_sim.spi0_busy_until_tick) {
                g_sim.i2s_format_errors++;
            } else {
                g_sim.spi0_tx0 = val;
            }
            break;

        case 0x40034000u:
            g_sim.spi1_cntrl = val & ~1u;
            if (val & 1u) {
                uint32_t bitlen = (val >> 3) & 0x1Fu;
                if (bitlen == 0u) bitlen = 32u;
                uint32_t sck_div = ((g_sim.spi1_divider & 0xFFFFu) + 1u) * 2u;
                /* Advance real SPI1 bus transfer time! */
                g_sim.ticks += (uint64_t)bitlen * (uint64_t)sck_div * (uint64_t)g_sim.hclk_step_ticks;

                if (((g_sim.gpio_dout[0] >> 4) & 1u) == 0u) {
                    if (bitlen == 8u) {
                        g_sim.spi1_rx0 = a7137_spi_byte((uint8_t)(g_sim.spi1_tx0 & 0xFFu));
                    } else if (bitlen == 32u) {
                        uint32_t tx = g_sim.spi1_tx0;
                        uint8_t b0 = a7137_spi_byte((uint8_t)(tx >> 24));
                        uint8_t b1 = a7137_spi_byte((uint8_t)(tx >> 16));
                        uint8_t b2 = a7137_spi_byte((uint8_t)(tx >> 8));
                        uint8_t b3 = a7137_spi_byte((uint8_t)(tx));
                        g_sim.spi1_rx0 = ((uint32_t)b0 << 24) |
                                         ((uint32_t)b1 << 16) |
                                         ((uint32_t)b2 << 8)  |
                                         ((uint32_t)b3);
                    }
                }
            }
            break;
        case 0x40034004u: g_sim.spi1_divider = val; break;
        case 0x40034008u: g_sim.spi1_ssr     = val; break;
        case 0x40034020u: g_sim.spi1_tx0     = val; break;

        case 0x40040000u: {
            uint32_t old_cp01 = g_sim.pwma_ppr & 0xFFu;
            g_sim.pwma_ppr = val;
            uint32_t new_cp01 = val & 0xFFu;
            if (old_cp01 == 0u && new_cp01 > 0u && (g_sim.pwma_pcr & 1u) && g_sim.pwma_cnr0 > 0u) {
                g_sim.pwma_origin_tick = g_sim.ticks;
                uint64_t period = (uint64_t)(new_cp01 + 1u) *
                                  (uint64_t)(g_sim.pwma_cnr0 + 1u) *
                                  (uint64_t)g_sim.hclk_step_ticks;
                g_sim.pwm0_next_tick = g_sim.ticks + period;
            }
            break;
        }
        case 0x40040004u: g_sim.pwma_csr  = val; break;
        case 0x40040008u: g_sim.pwma_pcr  = val; break;
        case 0x4004000Cu: g_sim.pwma_cnr0 = val & 0xFFFFu; break;
        case 0x40040010u: g_sim.pwma_cmr0 = val & 0xFFFFu; break;
        case 0x40040024u: g_sim.pwma_cnr2 = val & 0xFFFFu; break;
        case 0x40040028u: g_sim.pwma_cmr2 = val & 0xFFFFu; break;
        case 0x40040030u: g_sim.pwma_cnr3 = val & 0xFFFFu; break;
        case 0x40040034u: g_sim.pwma_cmr3 = val & 0xFFFFu; break;
        case 0x40040040u: g_sim.pwma_pier = val & 0x0Fu; break;
        case 0x40040044u: g_sim.pwma_piir &= ~(val & 0x0Fu); break;
        case 0x4004007Cu: g_sim.pwma_poe  = val; break;

        case 0x40050000u:
            if (g_sim.uart_tx_len + 1u < MAX_UART_LOG) {
                g_sim.uart_tx_log[g_sim.uart_tx_len++] = (char)(val & 0xFFu);
                g_sim.uart_tx_log[g_sim.uart_tx_len]   = '\0';
            }
            break;
        case 0x4005000Cu: g_sim.uart0_lcr  = val; break;
        case 0x40050024u: g_sim.uart0_baud = val; break;

        case 0xE000E100u: g_sim.nvic_iser |= val;  break;
        case 0xE000E180u: g_sim.nvic_iser &= ~val; break;
        default: break;
    }
}

static uint32_t mem_read32(uint32_t addr)
{
    addr &= ~3u;
    if (addr + 4u <= FLASH_SIZE) {
        return (uint32_t)g_sim.flash[addr] |
               ((uint32_t)g_sim.flash[addr + 1u] << 8) |
               ((uint32_t)g_sim.flash[addr + 2u] << 16) |
               ((uint32_t)g_sim.flash[addr + 3u] << 24);
    }
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR + 4u) <= SRAM_SIZE) {
        uint32_t o = addr - SRAM_BASE_ADDR;
        return (uint32_t)g_sim.sram[o] |
               ((uint32_t)g_sim.sram[o + 1u] << 8) |
               ((uint32_t)g_sim.sram[o + 2u] << 16) |
               ((uint32_t)g_sim.sram[o + 3u] << 24);
    }
    return mmio_read32(addr);
}

static uint16_t mem_read16(uint32_t addr)
{
    addr &= ~1u;
    if (addr + 2u <= FLASH_SIZE) {
        return (uint16_t)((uint16_t)g_sim.flash[addr] | ((uint16_t)g_sim.flash[addr + 1u] << 8));
    }
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR + 2u) <= SRAM_SIZE) {
        uint32_t o = addr - SRAM_BASE_ADDR;
        return (uint16_t)((uint16_t)g_sim.sram[o] | ((uint16_t)g_sim.sram[o + 1u] << 8));
    }
    return (uint16_t)((mmio_read32(addr & ~3u) >> ((addr & 2u) * 8u)) & 0xFFFFu);
}

static uint8_t mem_read8(uint32_t addr)
{
    if (addr < FLASH_SIZE) {
        return g_sim.flash[addr];
    }
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR) < SRAM_SIZE) {
        return g_sim.sram[addr - SRAM_BASE_ADDR];
    }
    return (uint8_t)((mmio_read32(addr & ~3u) >> ((addr & 3u) * 8u)) & 0xFFu);
}

static void mem_write32(uint32_t addr, uint32_t val)
{
    addr &= ~3u;
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR + 4u) <= SRAM_SIZE) {
        uint32_t o = addr - SRAM_BASE_ADDR;
        g_sim.sram[o]      = (uint8_t)val;
        g_sim.sram[o + 1u] = (uint8_t)(val >> 8);
        g_sim.sram[o + 2u] = (uint8_t)(val >> 16);
        g_sim.sram[o + 3u] = (uint8_t)(val >> 24);
        return;
    }
    mmio_write32(addr, val);
}

static void mem_write16(uint32_t addr, uint16_t val)
{
    addr &= ~1u;
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR + 2u) <= SRAM_SIZE) {
        uint32_t o = addr - SRAM_BASE_ADDR;
        g_sim.sram[o]      = (uint8_t)val;
        g_sim.sram[o + 1u] = (uint8_t)(val >> 8);
        return;
    }
    mmio_write32(addr & ~3u, val);
}

static void mem_write8(uint32_t addr, uint8_t val)
{
    if (addr >= SRAM_BASE_ADDR && (addr - SRAM_BASE_ADDR) < SRAM_SIZE) {
        g_sim.sram[addr - SRAM_BASE_ADDR] = val;
        return;
    }
    mmio_write32(addr & ~3u, val);
}

/* ==================== ARMv6-M Thumb-1 Execution Core ==================== */

static inline void set_nz(uint32_t res)
{
    g_sim.n = (uint8_t)((res >> 31) & 1u);
    g_sim.z = (uint8_t)(res == 0u);
}

static inline uint32_t add_flags(uint32_t a, uint32_t b, uint32_t carry_in)
{
    uint64_t sum64 = (uint64_t)a + (uint64_t)b + (uint64_t)carry_in;
    uint32_t res   = (uint32_t)sum64;
    set_nz(res);
    g_sim.c = (uint8_t)((sum64 >> 32) & 1u);
    g_sim.v = (uint8_t)((~(a ^ b) & (a ^ res)) >> 31);
    return res;
}

static inline uint32_t sub_flags(uint32_t a, uint32_t b, uint32_t carry_in)
{
    return add_flags(a, ~b, carry_in);
}

static bool cond_pass(uint32_t cond)
{
    switch (cond) {
        case 0x0u: return g_sim.z == 1u;
        case 0x1u: return g_sim.z == 0u;
        case 0x2u: return g_sim.c == 1u;
        case 0x3u: return g_sim.c == 0u;
        case 0x4u: return g_sim.n == 1u;
        case 0x5u: return g_sim.n == 0u;
        case 0x6u: return g_sim.v == 1u;
        case 0x7u: return g_sim.v == 0u;
        case 0x8u: return (g_sim.c == 1u) && (g_sim.z == 0u);
        case 0x9u: return (g_sim.c == 0u) || (g_sim.z == 1u);
        case 0xAu: return g_sim.n == g_sim.v;
        case 0xBu: return g_sim.n != g_sim.v;
        case 0xCu: return (g_sim.z == 0u) && (g_sim.n == g_sim.v);
        case 0xDu: return (g_sim.z == 1u) || (g_sim.n != g_sim.v);
        default:   return true;
    }
}

static void enter_irq(uint32_t vector_num)
{
    uint32_t xpsr = ((uint32_t)g_sim.n << 31) |
                    ((uint32_t)g_sim.z << 30) |
                    ((uint32_t)g_sim.c << 29) |
                    ((uint32_t)g_sim.v << 28) |
                    (1u << 24);
    uint32_t sp = (g_sim.r[13] - 32u) & ~3u;
    mem_write32(sp +  0u, g_sim.r[0]);
    mem_write32(sp +  4u, g_sim.r[1]);
    mem_write32(sp +  8u, g_sim.r[2]);
    mem_write32(sp + 12u, g_sim.r[3]);
    mem_write32(sp + 16u, g_sim.r[12]);
    mem_write32(sp + 20u, g_sim.r[14]);
    mem_write32(sp + 24u, g_sim.r[15]);
    mem_write32(sp + 28u, xpsr);
    g_sim.r[13] = sp;
    g_sim.r[14] = 0xFFFFFFF9u;
    g_sim.r[15] = mem_read32(vector_num * 4u) & ~1u;
    g_sim.in_handler = 1u;
    g_sim.ticks += 12ULL * g_sim.hclk_step_ticks;
}

static void exit_irq(void)
{
    uint32_t sp = g_sim.r[13];
    g_sim.r[0]  = mem_read32(sp +  0u);
    g_sim.r[1]  = mem_read32(sp +  4u);
    g_sim.r[2]  = mem_read32(sp +  8u);
    g_sim.r[3]  = mem_read32(sp + 12u);
    g_sim.r[12] = mem_read32(sp + 16u);
    g_sim.r[14] = mem_read32(sp + 20u);
    g_sim.r[15] = mem_read32(sp + 24u) & ~1u;
    uint32_t xpsr = mem_read32(sp + 28u);
    g_sim.n = (uint8_t)((xpsr >> 31) & 1u);
    g_sim.z = (uint8_t)((xpsr >> 30) & 1u);
    g_sim.c = (uint8_t)((xpsr >> 29) & 1u);
    g_sim.v = (uint8_t)((xpsr >> 28) & 1u);
    g_sim.r[13] = sp + 32u;
    g_sim.in_handler = 0u;
    g_sim.ticks += 10ULL * g_sim.hclk_step_ticks;
}

static void step_cpu(void)
{
    /* Check PWMA PWM0 underflow & pending PWMA_IRQn (IRQ 6 => vector 22) */
    uint32_t cp01 = g_sim.pwma_ppr & 0xFFu;
    if ((g_sim.pwma_pcr & 1u) && cp01 > 0u && g_sim.pwma_cnr0 > 0u && g_sim.ticks >= g_sim.pwm0_next_tick) {
        uint64_t period = (uint64_t)(cp01 + 1u) *
                          (uint64_t)(g_sim.pwma_cnr0 + 1u) *
                          (uint64_t)g_sim.hclk_step_ticks;
        if (period == 0ULL) period = 80ULL;
        g_sim.pwm0_next_tick += period;
        g_sim.pwma_piir |= 1u;
    }

    if ((g_sim.pwma_piir & g_sim.pwma_pier) &&
        (g_sim.nvic_iser & (1u << 6)) &&
        !g_sim.primask &&
        !g_sim.in_handler) {
        enter_irq(16u + 6u);
    }

    /* Check TIMER0 timeout & pending TMR0_IRQn (IRQ 8 => vector 24) */
    if ((g_sim.tmr0_tcsr & (1u << 30)) && g_sim.ticks >= g_sim.tmr0_next_tick) {
        uint32_t pre = (g_sim.tmr0_tcsr & 0xFFu) + 1u;
        uint64_t period = (uint64_t)pre * (uint64_t)g_sim.tmr0_tcmpr * (uint64_t)g_sim.hclk_step_ticks;
        if (period == 0ULL) period = 80ULL;
        g_sim.tmr0_next_tick += period;
        g_sim.tmr0_tisr |= 1u;
    }

    if ((g_sim.tmr0_tisr & 1u) &&
        (g_sim.tmr0_tcsr & (1u << 29)) &&
        (g_sim.nvic_iser & (1u << 8)) &&
        !g_sim.primask &&
        !g_sim.in_handler) {
        enter_irq(16u + 8u);
    }

    uint32_t pc = g_sim.r[15];
    uint16_t insn = mem_read16(pc);
    g_sim.r[15] = pc + 2u;
    g_sim.ticks += 2ULL * g_sim.hclk_step_ticks;

    /* 32-bit Thumb instructions */
    uint32_t top5 = insn >> 11;
    if (top5 == 0x1Du || top5 == 0x1Eu || top5 == 0x1Fu) {
        uint16_t insn2 = mem_read16(pc + 2u);
        g_sim.r[15] = pc + 4u;
        g_sim.ticks += 2ULL * g_sim.hclk_step_ticks;

        if ((insn & 0xF800u) == 0xF000u && (insn2 & 0xD000u) == 0xD000u) {
            /* BL label */
            uint32_t s    = (insn >> 10) & 1u;
            uint32_t imm10 = insn & 0x3FFu;
            uint32_t j1   = (insn2 >> 13) & 1u;
            uint32_t j2   = (insn2 >> 11) & 1u;
            uint32_t imm11 = insn2 & 0x7FFu;
            uint32_t i1   = (~(j1 ^ s)) & 1u;
            uint32_t i2   = (~(j2 ^ s)) & 1u;
            uint32_t off  = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
            int32_t  soff = (off & (1u << 24)) ? (int32_t)(off | 0xFE000000u) : (int32_t)off;
            g_sim.r[14] = (pc + 4u) | 1u;
            g_sim.r[15] = (uint32_t)((int32_t)(pc + 4u) + soff) & ~1u;
            return;
        }
        if (insn == 0xF3EFu && (insn2 & 0xF000u) == 0x8000u) {
            /* MRS Rd, SYSm */
            uint32_t rd   = (insn2 >> 8) & 0xFu;
            uint32_t sysm = insn2 & 0xFFu;
            uint32_t val  = 0u;
            if (sysm == 16u) val = g_sim.primask;
            else if (sysm == 8u || sysm == 9u) val = g_sim.r[13];
            g_sim.r[rd] = val;
            return;
        }
        if ((insn & 0xFFF0u) == 0xF380u && (insn2 & 0xFF00u) == 0x8800u) {
            /* MSR SYSm, Rn */
            uint32_t rn   = insn & 0xFu;
            uint32_t sysm = insn2 & 0xFFu;
            if (sysm == 16u) g_sim.primask = (uint8_t)(g_sim.r[rn] & 1u);
            else if (sysm == 8u || sysm == 9u) g_sim.r[13] = g_sim.r[rn] & ~3u;
            return;
        }
        if (insn == 0xF3BFu) {
            /* DSB / DMB / ISB */
            return;
        }
        g_sim.halted_fault = 1u;
        g_sim.fault_pc = pc;
        g_sim.fault_insn = insn;
        return;
    }

    /* 16-bit Thumb-1 instructions */
    switch (insn >> 13) {
        case 0u: { /* Shift immediate / Add / Sub 3-op */
            uint32_t op = (insn >> 11) & 3u;
            uint32_t rd = insn & 7u;
            uint32_t rm = (insn >> 3) & 7u;
            uint32_t imm5 = (insn >> 6) & 0x1Fu;
            if (op == 0u) { /* LSLS */
                uint32_t v = g_sim.r[rm];
                if (imm5 != 0u) {
                    g_sim.c = (uint8_t)((v >> (32u - imm5)) & 1u);
                    v <<= imm5;
                }
                g_sim.r[rd] = v;
                set_nz(v);
            } else if (op == 1u) { /* LSRS */
                uint32_t v = g_sim.r[rm];
                if (imm5 == 0u) {
                    g_sim.c = (uint8_t)((v >> 31) & 1u);
                    v = 0u;
                } else {
                    g_sim.c = (uint8_t)((v >> (imm5 - 1u)) & 1u);
                    v >>= imm5;
                }
                g_sim.r[rd] = v;
                set_nz(v);
            } else if (op == 2u) { /* ASRS */
                int32_t sv = (int32_t)g_sim.r[rm];
                uint32_t uv = g_sim.r[rm];
                if (imm5 == 0u) {
                    g_sim.c = (uint8_t)((uv >> 31) & 1u);
                    uv = g_sim.c ? 0xFFFFFFFFu : 0u;
                } else {
                    g_sim.c = (uint8_t)((uv >> (imm5 - 1u)) & 1u);
                    uv = (uint32_t)(sv >> imm5);
                }
                g_sim.r[rd] = uv;
                set_nz(uv);
            } else { /* ADD/SUB 3-reg or imm3 */
                uint32_t subop = (insn >> 9) & 3u;
                uint32_t arg   = (insn >> 6) & 7u;
                if (subop == 0u)      g_sim.r[rd] = add_flags(g_sim.r[rm], g_sim.r[arg], 0u);
                else if (subop == 1u) g_sim.r[rd] = sub_flags(g_sim.r[rm], g_sim.r[arg], 1u);
                else if (subop == 2u) g_sim.r[rd] = add_flags(g_sim.r[rm], arg, 0u);
                else                  g_sim.r[rd] = sub_flags(g_sim.r[rm], arg, 1u);
            }
            return;
        }
        case 1u: { /* MOVS / CMP / ADDS / SUBS imm8 */
            uint32_t op   = (insn >> 11) & 3u;
            uint32_t rd   = (insn >> 8) & 7u;
            uint32_t imm8 = insn & 0xFFu;
            if (op == 0u)      { g_sim.r[rd] = imm8; set_nz(imm8); }
            else if (op == 1u) { (void)sub_flags(g_sim.r[rd], imm8, 1u); }
            else if (op == 2u) { g_sim.r[rd] = add_flags(g_sim.r[rd], imm8, 0u); }
            else               { g_sim.r[rd] = sub_flags(g_sim.r[rd], imm8, 1u); }
            return;
        }
        case 2u: {
            if ((insn & 0xFC00u) == 0x4000u) {
                /* Data-processing register */
                uint32_t op = (insn >> 6) & 0xFu;
                uint32_t rm = (insn >> 3) & 7u;
                uint32_t rd = insn & 7u;
                uint32_t a = g_sim.r[rd], b = g_sim.r[rm], r;
                switch (op) {
                    case 0x0u: r = a & b; g_sim.r[rd] = r; set_nz(r); break;
                    case 0x1u: r = a ^ b; g_sim.r[rd] = r; set_nz(r); break;
                    case 0x2u: {
                        uint32_t sh = b & 0xFFu;
                        if (sh == 0u) r = a;
                        else if (sh < 32u) { g_sim.c = (uint8_t)((a >> (32u - sh)) & 1u); r = a << sh; }
                        else if (sh == 32u) { g_sim.c = (uint8_t)(a & 1u); r = 0u; }
                        else { g_sim.c = 0u; r = 0u; }
                        g_sim.r[rd] = r; set_nz(r); break;
                    }
                    case 0x3u: {
                        uint32_t sh = b & 0xFFu;
                        if (sh == 0u) r = a;
                        else if (sh < 32u) { g_sim.c = (uint8_t)((a >> (sh - 1u)) & 1u); r = a >> sh; }
                        else if (sh == 32u) { g_sim.c = (uint8_t)((a >> 31) & 1u); r = 0u; }
                        else { g_sim.c = 0u; r = 0u; }
                        g_sim.r[rd] = r; set_nz(r); break;
                    }
                    case 0x4u: {
                        uint32_t sh = b & 0xFFu;
                        if (sh == 0u) r = a;
                        else if (sh < 32u) { g_sim.c = (uint8_t)((a >> (sh - 1u)) & 1u); r = (uint32_t)((int32_t)a >> sh); }
                        else { g_sim.c = (uint8_t)((a >> 31) & 1u); r = g_sim.c ? 0xFFFFFFFFu : 0u; }
                        g_sim.r[rd] = r; set_nz(r); break;
                    }
                    case 0x5u: g_sim.r[rd] = add_flags(a, b, g_sim.c); break;
                    case 0x6u: g_sim.r[rd] = sub_flags(a, b, g_sim.c); break;
                    case 0x7u: {
                        uint32_t sh = b & 0xFFu;
                        if (sh == 0u) r = a;
                        else {
                            uint32_t k = sh & 31u;
                            r = (k == 0u) ? a : ((a >> k) | (a << (32u - k)));
                            g_sim.c = (uint8_t)((r >> 31) & 1u);
                        }
                        g_sim.r[rd] = r; set_nz(r); break;
                    }
                    case 0x8u: set_nz(a & b); break;
                    case 0x9u: g_sim.r[rd] = sub_flags(0u, b, 1u); break;
                    case 0xAu: (void)sub_flags(a, b, 1u); break;
                    case 0xBu: (void)add_flags(a, b, 0u); break;
                    case 0xCu: r = a | b; g_sim.r[rd] = r; set_nz(r); break;
                    case 0xDu: r = a * b; g_sim.r[rd] = r; set_nz(r); break;
                    case 0xEu: r = a & ~b; g_sim.r[rd] = r; set_nz(r); break;
                    case 0xFu: r = ~b; g_sim.r[rd] = r; set_nz(r); break;
                }
                return;
            }
            if ((insn & 0xFC00u) == 0x4400u) {
                /* Special data instructions and branch/exchange */
                uint32_t op = (insn >> 8) & 3u;
                uint32_t d  = ((insn >> 4) & 8u) | (insn & 7u);
                uint32_t m  = (insn >> 3) & 0xFu;
                uint32_t vm = (m == 15u) ? (pc + 4u) : g_sim.r[m];
                if (op == 0u) {
                    uint32_t vd = (d == 15u) ? (pc + 4u) : g_sim.r[d];
                    uint32_t res = vd + vm;
                    if (d == 15u) g_sim.r[15] = res & ~1u;
                    else if (d == 13u) g_sim.r[13] = res & ~3u;
                    else g_sim.r[d] = res;
                } else if (op == 1u) {
                    (void)sub_flags(g_sim.r[d], vm, 1u);
                } else if (op == 2u) {
                    if (d == 15u) g_sim.r[15] = vm & ~1u;
                    else if (d == 13u) g_sim.r[13] = vm & ~3u;
                    else g_sim.r[d] = vm;
                } else {
                    /* BX / BLX Rm */
                    if (insn & 0x0080u) {
                        g_sim.r[14] = (pc + 2u) | 1u;
                    }
                    if (g_sim.in_handler && (vm >= 0xFFFFFFF0u)) {
                        exit_irq();
                    } else {
                        g_sim.r[15] = vm & ~1u;
                    }
                }
                return;
            }
            if ((insn & 0xF800u) == 0x4800u) {
                /* LDR Rt, [PC, #imm8*4] */
                uint32_t rt   = (insn >> 8) & 7u;
                uint32_t addr = ((pc + 4u) & ~3u) + ((uint32_t)(insn & 0xFFu) << 2);
                g_sim.r[rt] = mem_read32(addr);
                return;
            }
            /* Load/store register offset (0101 xxx) */
            uint32_t op = (insn >> 9) & 7u;
            uint32_t rm = (insn >> 6) & 7u;
            uint32_t rn = (insn >> 3) & 7u;
            uint32_t rt = insn & 7u;
            uint32_t addr = g_sim.r[rn] + g_sim.r[rm];
            switch (op) {
                case 0u: mem_write32(addr, g_sim.r[rt]); break;
                case 1u: mem_write16(addr, (uint16_t)g_sim.r[rt]); break;
                case 2u: mem_write8(addr, (uint8_t)g_sim.r[rt]); break;
                case 3u: g_sim.r[rt] = (uint32_t)(int32_t)(int8_t)mem_read8(addr); break;
                case 4u: g_sim.r[rt] = mem_read32(addr); break;
                case 5u: g_sim.r[rt] = mem_read16(addr); break;
                case 6u: g_sim.r[rt] = mem_read8(addr); break;
                case 7u: g_sim.r[rt] = (uint32_t)(int32_t)(int16_t)mem_read16(addr); break;
            }
            return;
        }
        case 3u: { /* STR / LDR / STRB / LDRB immediate */
            uint32_t op   = (insn >> 11) & 3u;
            uint32_t imm5 = (insn >> 6) & 0x1Fu;
            uint32_t rn   = (insn >> 3) & 7u;
            uint32_t rt   = insn & 7u;
            if (op == 0u)      mem_write32(g_sim.r[rn] + (imm5 << 2), g_sim.r[rt]);
            else if (op == 1u) g_sim.r[rt] = mem_read32(g_sim.r[rn] + (imm5 << 2));
            else if (op == 2u) mem_write8(g_sim.r[rn] + imm5, (uint8_t)g_sim.r[rt]);
            else               g_sim.r[rt] = mem_read8(g_sim.r[rn] + imm5);
            return;
        }
        case 4u: {
            if ((insn & 0xF000u) == 0x8000u) {
                /* STRH / LDRH immediate */
                uint32_t imm5 = (insn >> 6) & 0x1Fu;
                uint32_t rn   = (insn >> 3) & 7u;
                uint32_t rt   = insn & 7u;
                if (insn & 0x0800u) g_sim.r[rt] = mem_read16(g_sim.r[rn] + (imm5 << 1));
                else                mem_write16(g_sim.r[rn] + (imm5 << 1), (uint16_t)g_sim.r[rt]);
            } else {
                /* STR / LDR [SP, #imm8*4] */
                uint32_t rt   = (insn >> 8) & 7u;
                uint32_t addr = g_sim.r[13] + ((uint32_t)(insn & 0xFFu) << 2);
                if (insn & 0x0800u) g_sim.r[rt] = mem_read32(addr);
                else                mem_write32(addr, g_sim.r[rt]);
            }
            return;
        }
        case 5u: {
            if ((insn & 0xF000u) == 0xA000u) {
                /* ADR / ADD Rd, SP, #imm8*4 */
                uint32_t rd  = (insn >> 8) & 7u;
                uint32_t imm = (uint32_t)(insn & 0xFFu) << 2;
                if (insn & 0x0800u) g_sim.r[rd] = g_sim.r[13] + imm;
                else                g_sim.r[rd] = ((pc + 4u) & ~3u) + imm;
                return;
            }
            /* Miscellaneous 16-bit (1011 xxxx) */
            uint32_t sub = (insn >> 8) & 0xFu;
            if (sub == 0u) {
                uint32_t imm = (uint32_t)(insn & 0x7Fu) << 2;
                if (insn & 0x0080u) g_sim.r[13] -= imm;
                else                g_sim.r[13] += imm;
                return;
            }
            if (sub == 2u) {
                uint32_t op = (insn >> 6) & 3u;
                uint32_t rm = (insn >> 3) & 7u;
                uint32_t rd = insn & 7u;
                uint32_t v  = g_sim.r[rm];
                if (op == 0u)      g_sim.r[rd] = (uint32_t)(int32_t)(int16_t)v;
                else if (op == 1u) g_sim.r[rd] = (uint32_t)(int32_t)(int8_t)v;
                else if (op == 2u) g_sim.r[rd] = v & 0xFFFFu;
                else               g_sim.r[rd] = v & 0xFFu;
                return;
            }
            if (sub == 4u || sub == 5u) {
                /* PUSH */
                uint32_t mask = (insn & 0xFFu) | ((insn & 0x0100u) ? (1u << 14) : 0u);
                uint32_t cnt = 0u;
                for (uint32_t i = 0u; i < 15u; i++) if (mask & (1u << i)) cnt++;
                uint32_t sp = g_sim.r[13] - 4u * cnt;
                g_sim.r[13] = sp;
                for (uint32_t i = 0u; i < 15u; i++) {
                    if (mask & (1u << i)) {
                        mem_write32(sp, g_sim.r[i]);
                        sp += 4u;
                    }
                }
                return;
            }
            if (sub == 6u) {
                /* CPSIE / CPSID */
                if ((insn & 0xFFE8u) == 0xB660u) {
                    g_sim.primask = (insn & 0x0010u) ? 1u : 0u;
                }
                return;
            }
            if (sub == 0xAu) {
                /* REV / REV16 / REVSH */
                uint32_t op = (insn >> 6) & 3u;
                uint32_t rm = (insn >> 3) & 7u;
                uint32_t rd = insn & 7u;
                uint32_t v  = g_sim.r[rm];
                if (op == 0u) {
                    g_sim.r[rd] = ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) |
                                  ((v >> 8) & 0xFF00u) | ((v >> 24) & 0xFFu);
                } else if (op == 1u) {
                    g_sim.r[rd] = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
                } else {
                    int16_t s16 = (int16_t)(((v & 0xFFu) << 8) | ((v >> 8) & 0xFFu));
                    g_sim.r[rd] = (uint32_t)(int32_t)s16;
                }
                return;
            }
            if (sub == 0xCu || sub == 0xDu) {
                /* POP */
                uint32_t mask = insn & 0xFFu;
                uint32_t sp   = g_sim.r[13];
                for (uint32_t i = 0u; i < 8u; i++) {
                    if (mask & (1u << i)) {
                        g_sim.r[i] = mem_read32(sp);
                        sp += 4u;
                    }
                }
                if (insn & 0x0100u) {
                    uint32_t new_pc = mem_read32(sp);
                    sp += 4u;
                    g_sim.r[13] = sp;
                    if (g_sim.in_handler && (new_pc >= 0xFFFFFFF0u)) {
                        exit_irq();
                    } else {
                        g_sim.r[15] = new_pc & ~1u;
                    }
                } else {
                    g_sim.r[13] = sp;
                }
                return;
            }
            if (sub == 0xFu) {
                /* NOP / WFI / WFE / SEV / YIELD */
                return;
            }
            break;
        }
        case 6u: {
            if ((insn & 0xF000u) == 0xC000u) {
                /* STMIA / LDMIA */
                uint32_t rn   = (insn >> 8) & 7u;
                uint32_t mask = insn & 0xFFu;
                uint32_t addr = g_sim.r[rn];
                if (insn & 0x0800u) {
                    for (uint32_t i = 0u; i < 8u; i++) {
                        if (mask & (1u << i)) {
                            g_sim.r[i] = mem_read32(addr);
                            addr += 4u;
                        }
                    }
                    if (!(mask & (1u << rn))) {
                        g_sim.r[rn] = addr;
                    }
                } else {
                    for (uint32_t i = 0u; i < 8u; i++) {
                        if (mask & (1u << i)) {
                            mem_write32(addr, g_sim.r[i]);
                            addr += 4u;
                        }
                    }
                    g_sim.r[rn] = addr;
                }
                return;
            }
            /* B<cond> (1101 cond imm8) */
            uint32_t cond = (insn >> 8) & 0xFu;
            if (cond < 0xEu) {
                if (cond_pass(cond)) {
                    int32_t off = (int32_t)(int8_t)(insn & 0xFFu) << 1;
                    g_sim.r[15] = (uint32_t)((int32_t)(pc + 4u) + off) & ~1u;
                }
                return;
            }
            break;
        }
        case 7u: {
            if ((insn & 0xF800u) == 0xE000u) {
                /* Unconditional B (11100 imm11) */
                uint32_t u11 = insn & 0x7FFu;
                int32_t off = ((u11 & 0x400u) ? (int32_t)(u11 | 0xFFFFF800u) : (int32_t)u11) << 1;
                g_sim.r[15] = (uint32_t)((int32_t)(pc + 4u) + off) & ~1u;
                return;
            }
            break;
        }
    }

    g_sim.halted_fault = 1u;
    g_sim.fault_pc = pc;
    g_sim.fault_insn = insn;
}

/* ==================== Exported Python ctypes API ==================== */

void sim_init(const uint8_t *fw_bin, uint32_t fw_len)
{
    memset(&g_sim, 0, sizeof(g_sim));
    memset(g_sim.flash, 0xFF, sizeof(g_sim.flash));
    memset(g_sim.data_flash, 0xFF, sizeof(g_sim.data_flash));
    if (fw_len > FLASH_SIZE) fw_len = FLASH_SIZE;
    memcpy(g_sim.flash, fw_bin, fw_len);

    for (uint32_t p = 0u; p < 5u; p++) {
        g_sim.gpio_pmd[p]  = 0xFFFFu; /* Quasi-bidirectional reset default */
        g_sim.gpio_dout[p] = 0xFFu;
    }
    g_sim.scs_prev = 1u;
    g_sim.hclk_step_ticks = 80u;
    g_sim.a7137_active_rx_idx = -1;

    g_sim.r[13] = mem_read32(0x00000000u);
    g_sim.r[14] = 0xFFFFFFFFu;
    g_sim.r[15] = mem_read32(0x00000004u) & ~1u;
}

int sim_schedule_rf(uint64_t start_us, uint8_t chn, uint32_t sync_id,
                    const uint8_t *payload, uint16_t len, uint8_t rssi)
{
    if (g_sim.rf_rx_count >= MAX_RF_RX_QUEUE || len > 256u) {
        return -1;
    }
    rf_rx_event_t *ev  = &g_sim.rf_rx_q[g_sim.rf_rx_count++];
    ev->start_tick     = start_us * TICKS_PER_US;
    ev->sync_end_tick  = (start_us + 32ULL) * TICKS_PER_US;
    ev->chn            = chn;
    ev->sync_id        = sync_id;
    ev->len            = len;
    ev->rssi           = rssi;
    memcpy(ev->data, payload, len);
    return 0;
}

int sim_run_until_us(uint64_t target_us)
{
    uint64_t target_ticks = target_us * TICKS_PER_US;
    while (g_sim.ticks < target_ticks) {
        if (g_sim.halted_fault) {
            return -(int)g_sim.fault_pc - 1;
        }
        step_cpu();
    }
    return 0;
}

void sim_send_uart_char(uint8_t c)
{
    g_sim.uart_rx_q[g_sim.uart_rx_head++ & 0xFFu] = c;
}

uint64_t sim_get_us(void)              { return g_sim.ticks / TICKS_PER_US; }
uint32_t sim_get_tuned_chn(void)       { return g_sim.a7137_regs[0x0Eu]; }
uint32_t sim_get_led_pin(void)         { return (g_sim.gpio_dout[1] >> 2) & 1u; }
uint32_t sim_get_hclk_step_ticks(void) { return g_sim.hclk_step_ticks; }
const char *sim_get_uart_log(void)     { return g_sim.uart_tx_log; }

uint32_t sim_get_rf_tx_count(void)     { return g_sim.rf_tx_count; }
int sim_get_rf_tx(uint32_t idx, uint64_t *preamble_us, uint8_t *chn,
                  uint32_t *sync_id, uint16_t *len, uint8_t *out_data)
{
    if (idx >= g_sim.rf_tx_count) return -1;
    const rf_tx_record_t *r = &g_sim.rf_tx_log[idx];
    *preamble_us = r->preamble_tick / TICKS_PER_US;
    *chn         = r->chn;
    *sync_id     = r->sync_id;
    *len         = r->len;
    memcpy(out_data, r->data, r->len);
    return 0;
}

uint32_t sim_get_i2s_count(void)         { return g_sim.i2s_left_count; }
uint32_t sim_get_i2s_right_count(void)   { return g_sim.i2s_right_count; }
uint32_t sim_get_i2s_format_errors(void) { return g_sim.i2s_format_errors; }
const int32_t *sim_get_i2s_left(void)    { return g_sim.i2s_left; }
const int32_t *sim_get_i2s_right(void)   { return g_sim.i2s_right; }
const uint64_t *sim_get_i2s_left_us(void){ return g_sim.i2s_left_us; }

/* Model a host SWD write while the simulation is between time slices. */
int sim_write_sram(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t off = addr - SRAM_BASE_ADDR;
    if (off >= SRAM_SIZE || len > SRAM_SIZE - off) return -1;
    memcpy(g_sim.sram + off, data, len);
    return 0;
}


void sim_set_background_rssi(uint8_t chn, uint8_t value)
{
    g_sim.background_rssi[chn] = value;
}
