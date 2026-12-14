/* Open replacement firmware for Wisvation WS9523DL wireless subwoofer receiver
 * (Nuvoton M052LBN Cortex-M0 + AMICCOM A7137 2.4 GHz 2 Mbps FSK + Everest ES7144S 24-bit I2S DAC)
 *
 * Eliminates the original firmware's 16-bit fixed-point IIR filter bottleneck:
 * full 24-bit signed PCM (b1:b3) passes bit-for-bit straight to ES7144S at 8.000 kHz.
 */

#include "board.h"
#include "a7137.h"
#include "audio_i2s.h"
#include "protocol.h"

static void print_status(void)
{
    const proto_stats_t *ps = protocol_get_stats();
    audio_stats_t as;
    audio_i2s_get_stats(&as);

    uint32_t mhz = 2404u + 5u * (uint32_t)a7137_code_to_k(ps->tuned_code);
    uart_printf(
        "\r\n[WS9523DL] %s lnk=%u ch=0x%x(%u.5M) adv=%u fb=%u hdr=%u/%u hop=%u md=0x%X"
        "\r\n  pcm24: n=%u ok=%u int=%u stv=%u ovr=%u ld=%d gn=%u y=%d tn=%u spk=%u req=%u\r\n",
        (ps->state == PROTO_STATE_TRACK) ? "TRACK" : "SEARCH",
        (uint32_t)ps->link_alive,
        (uint32_t)ps->tuned_code,
        mhz,
        ps->adv_ok,
        ps->fb_tx_ok,
        ps->hdr_ok,
        ps->data_b_ok,
        ps->hops_done,
        ps->last_mode,
        as.played_samples,
        as.valid_samples,
        as.interp_samples,
        as.starved_samples,
        as.spi_overruns,
        as.last_lead,
        as.gain_q16,
        as.last_out24,
        (uint32_t)as.test_tone,
        as.spike_rejects,
        ps->auto_requests);
}

static void print_radio_diag(void)
{
    const a7137_diag_t *d = a7137_get_diag();
    uart_printf(
        "\r\n[DIAG] HCLK=%u MCLK=%u K=%u"
        "\r\n  A7137 spi=%u cal=%u GIO2=P%u.%u r32=0x%x IF=0x%x VCOC=0x%x fail=0x%h\r\n",
        board_get_hclk_hz(),
        board_get_mclk_hz(),
        (uint32_t)(PIN_PAIR_KEY ? 1u : 0u),
        (uint32_t)d->spi_ok,
        (uint32_t)d->cal_ok,
        (uint32_t)d->gio2_port,
        (uint32_t)d->gio2_pin,
        (uint32_t)d->cps_reg32,
        (uint32_t)d->if_cal_reg23,
        (uint32_t)d->vcoc_cal_reg25,
        (uint32_t)d->vbcf_fail_mask);
}

static void handle_console_key(int ch)
{
    ch |= 0x20; /* Fold ASCII command letters to lowercase. '?' is unchanged. */
    if (ch == 's') {
        print_status();
    } else if (ch == 'r') {
        print_radio_diag();
    } else if (ch == 't') {
        audio_i2s_toggle_test_tone();
        print_status();
    } else if (ch == 'c') {
        uint8_t next = (uint8_t)((board_get_clock_profile() + 1u) % CLOCK_PROFILE_COUNT);
        board_set_clock_profile(next);
        print_radio_diag();
    } else if (ch == 'h' || ch == '?') {
        uart_puts("\r\ns/r/t/c\r\n");
    }
}

int main(void)
{
    board_init();
    audio_i2s_init();
    protocol_init();

    uart_puts("\r\nWS9523DL open 24-bit RX fw booted\r\n");
    print_radio_diag();

    uint8_t report_in = 5u;
    uint32_t last_beat_us = board_micros();
    for (;;) {
        protocol_poll();
        board_uart_poll();

        int ch = board_uart_getc();
        if (ch >= 0) {
            handle_console_key(ch);
        }

        uint32_t now = board_micros();
        if ((now - last_beat_us) >= 1000000u) {
            last_beat_us = now;
            protocol_second();
            if (--report_in == 0u) {
                report_in = 5u;
                print_status();
            }
        }
    }
}
