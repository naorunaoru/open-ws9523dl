#include "protocol.h"
#include "board.h"
#include "a7137.h"
#include "audio_i2s.h"

#ifndef WS9523DL_CTRL_ID
#define WS9523DL_CTRL_ID  0x91D37F56u
#endif
#ifndef WS9523DL_AUDIO_ID
#define WS9523DL_AUDIO_ID 0x27DA7F56u
#endif
#ifndef WS9523DL_DISC
#define WS9523DL_DISC     0xABEFu
#endif

/* Paired link identifiers (override via `make CTRL_ID=... AUDIO_ID=... DISC=...` or Data Flash 0x0001FE00) */
static uint8_t  s_ctrl_id[4] __attribute__((aligned(4))) = {
    (uint8_t)(WS9523DL_CTRL_ID >> 24), (uint8_t)(WS9523DL_CTRL_ID >> 16),
    (uint8_t)(WS9523DL_CTRL_ID >> 8),  (uint8_t)(WS9523DL_CTRL_ID)
};
static uint8_t  s_audio_id[4] __attribute__((aligned(4))) = {
    (uint8_t)(WS9523DL_AUDIO_ID >> 24), (uint8_t)(WS9523DL_AUDIO_ID >> 16),
    (uint8_t)(WS9523DL_AUDIO_ID >> 8),  (uint8_t)(WS9523DL_AUDIO_ID)
};
static uint16_t s_disc        = (uint16_t)WS9523DL_DISC;

/* Optional custom Data Flash override record at 0x0001FE00 (if provisioned in future)
 * Word 0: 0x57533935 ("WS95")
 * Word 1: ctrl_id  big-endian (e.g. 0x91D37F56)
 * Word 2: audio_id big-endian (e.g. 0x27DA7F56)
 * Word 3: (disc << 16) | (~disc & 0xFFFF) */
#define DATA_FLASH_PAIR_ADDR 0x0001FE00u
#define DATA_FLASH_MAGIC     0x57533935u

/* Verified non-zero channel search order (most active observed channels first; 90 ms dwell > 80 ms beacon) */
static const uint8_t s_search_codes[15] = {
    0x07u, 0x0Fu, 0x03u, 0x05u, 0x09u,
    0x0Bu, 0x0Du, 0x02u, 0x06u, 0x0Au,
    0x0Eu, 0x04u, 0x08u, 0x0Cu, 0x01u
};

/* 8x8 audio interleaver row phase permutation (reconstruct_pcm.py) */
static const uint8_t s_row_phase[8] = {0u, 6u, 2u, 4u, 1u, 7u, 3u, 5u};

/* Byte offsets of the 16 per-channel RSSI bytes inside the 24-byte on-air Feedback packet:
 * In Cortex-M0 32-bit word memory, RSSI[0..15] sit contiguously at mem[6..21],
 * which maps to air[(6 + k) ^ 3] = {5, 4, 11, 10, 9, 8, 15, 14, 13, 12, 19, 18, 17, 16, 23, 22}! */

/* Times relative to the start of an audio slot, in microseconds. */
#define SLOT_US        5000u
#define BEACON_US      4298u
#define CTRL_CLOSE_US  4620u
#define SWEEP_US       (16u * SLOT_US)
#define RF_TIMEOUT_US  175000u

typedef enum {
    TRACK_WAIT_PKT_A = 0,
    TRACK_WAIT_PKT_B = 1,
    TRACK_CTRL_WIN   = 2
} track_sub_t;

static proto_state_t s_state          = PROTO_STATE_SEARCH;
static track_sub_t   s_track_sub      = TRACK_WAIT_PKT_A;
static uint8_t       s_search_idx     = 0u;
static uint32_t      s_search_t0_us   = 0u;

static bool          s_link_alive      = false;
static uint32_t      s_last_rf_ok_us   = 0u;
static uint32_t      s_last_hdr_us     = 0u;
static uint32_t      s_last_adv_pre_us = 0u;
static bool          s_slot_had_hdr    = false;
static uint32_t      s_slot_origin_us  = 0u;

/* Scheduled hop from checked Advertisement */
static bool          s_hop_pending    = false;
static uint8_t       s_hop_code       = 0u;
static uint32_t      s_hop_switch_us  = 0u;

/* Return the most recently accepted audio header token in feedback bits 5:3. */
static uint8_t       s_fb_state       = 0x00u;
static uint8_t       s_fb_step        = 0u;

/* Audio packet staging & timeline tracking */
static bool          s_have_pkt_a     = false;
static uint8_t       s_pkt_a[208];
static uint8_t       s_rx_buf[208];

static bool          s_timeline_valid = false;
static uint32_t      s_prev_counter   = 0u;
static int32_t       s_group_S        = 0;
static uint8_t       s_prev_phase     = 0u;
static uint8_t       s_grid_mismatch  = 0u;

static proto_stats_t s_stats;

static uint32_t fmc_read_u32(uint32_t addr)
{
    SYS_UnlockReg();
    CLK->AHBCLK |= CLK_AHBCLK_ISP_EN_Msk;
    FMC->ISPCON |= FMC_ISPCON_ISPEN_Msk;
    FMC->ISPCMD = 0x00u; /* Flash Read */
    FMC->ISPADR = addr;
    FMC->ISPTRG = FMC_ISPTRG_ISPGO_Msk;
    __ISB();
    for (uint32_t guard = 0; guard < 1024u; guard++) {
        if (!(FMC->ISPTRG & FMC_ISPTRG_ISPGO_Msk)) {
            break;
        }
    }
    if (FMC->ISPCON & FMC_ISPCON_ISPFF_Msk) {
        FMC->ISPCON |= FMC_ISPCON_ISPFF_Msk;
        return 0xFFFFFFFFu;
    }
    return FMC->ISPDAT;
}

static void load_optional_data_flash_ids(void)
{
    if (fmc_read_u32(DATA_FLASH_PAIR_ADDR) != DATA_FLASH_MAGIC) {
        return;
    }
    uint32_t c = fmc_read_u32(DATA_FLASH_PAIR_ADDR + 4u);
    uint32_t a = fmc_read_u32(DATA_FLASH_PAIR_ADDR + 8u);
    uint32_t d = fmc_read_u32(DATA_FLASH_PAIR_ADDR + 12u);
    uint16_t disc_hi = (uint16_t)(d >> 16);
    uint16_t disc_chk = (uint16_t)(d & 0xFFFFu);
    if (disc_hi != (uint16_t)(~disc_chk)) {
        return;
    }
    c = __builtin_bswap32(c);
    a = __builtin_bswap32(a);
    __builtin_memcpy(s_ctrl_id, &c, 4);
    __builtin_memcpy(s_audio_id, &a, 4);
    s_disc = disc_hi;
}

static inline uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           ((uint32_t)p[3]);
}

static inline int32_t unpack_pcm24_be(const uint8_t *w)
{
    uint32_t u = ((uint32_t)w[1] << 16) | ((uint32_t)w[2] << 8) | (uint32_t)w[3];
    return (u & 0x00800000u) ? (int32_t)(u | 0xFF000000u) : (int32_t)u;
}

static bool is_valid_audio_header(const uint8_t pkt[208])
{
    if (pkt[10] > 7u) {
        return false;
    }
    for (uint32_t i = 12u; i < 32u; i++) {
        if (pkt[i] != 0u) {
            return false;
        }
    }
    return wis_check_air(pkt, 12u);
}

/* SWD one-shot. One aligned halfword: byte 6 in the upper byte,
 * RR + 1 in the lower byte. Zero disarms, including on loss of sync. */
volatile uint16_t feedback_pulse;

/* Air bytes 4..23. Bank 0 is the live RSSI scan, 1 and 2 are SWD
 * overrides, and bank 3 stays zero for the first five replies. */
volatile uint8_t feedback_bank;
volatile uint32_t feedback_table[4][5];

/* Three fresh bad seconds per request. -1 discards the partial second
 * after a request or carrier change, so the old CC cannot trigger a retry. */
#define BAD_SECONDS 3
static int8_t s_bad_seconds;
static bool s_landing;

static void change_channel(uint8_t cc)
{
    s_stats.tuned_code = cc;
    s_stats.hops_done++;
    s_bad_seconds = -1;
    /* Allow one escape from a silent landing. If we hop again while
     * silent, playout has stopped and this exception cannot renew itself. */
    s_landing = s_state == PROTO_STATE_TRACK && audio_i2s_is_streaming();
}

void protocol_second(void)
{
    bool bad = audio_i2s_bad_window();
    if (s_bad_seconds < 0) {
        s_bad_seconds = 0;
    } else if (bad && s_stats.last_mode == 0x77u &&
               (s_landing || audio_i2s_is_streaming()) &&
               !feedback_bank && !feedback_pulse) {
        if (s_bad_seconds < BAD_SECONDS) ++s_bad_seconds;
    } else {
        s_bad_seconds = 0;
        s_landing = false;
    }
}

static void build_feedback_packet(uint32_t words[6], uint8_t cc, uint8_t ss)
{
    uint8_t state = s_fb_state;
    /* Count startup tables independently of the token, which can repeat. */
    uint8_t step = s_fb_step;
    if (step < 5u) s_fb_step++;
    uint8_t bank = (step < 5u) ? 3u : (feedback_bank & 3u);
    words[0] = 0;
    for (uint32_t i = 0; i < 5; ++i) {
        words[i + 1] = feedback_table[bank][i];
    }
    uint8_t *fb = (uint8_t *)words;
    uint16_t pulse = feedback_pulse;
    fb[6] = 0u;
    /* Piggyback on an ordinary reply. A manual command always wins. */
    if ((uint8_t)pulse == s_stats.last_adv_rr + 1u && step >= 5u) {
        fb[6] = (uint8_t)(pulse >> 8);
        feedback_pulse = 0u;  /* Consume once before TX. No automatic retry. */
        s_bad_seconds = -1;
        s_landing = false;
    } else if (s_bad_seconds == BAD_SECONDS && !pulse && bank == 0u &&
               cc == s_stats.tuned_code && ss < 16u && !s_hop_pending &&
               s_stats.last_mode == 0x77u && !audio_i2s_get_test_tone() &&
               (s_landing || audio_i2s_is_streaming())) {
        fb[6] = 0x10u;
        s_stats.auto_requests++;
        s_bad_seconds = -1;
        s_landing = false;
    }
    fb[7] = state;

    uint16_t crc = wis_crc16_air(fb, 24u);
    fb[20] = (uint8_t)(crc >> 8);
    fb[21] = (uint8_t)(crc & 0xFFu);
}

static void enter_search_mode(uint32_t now_us)
{
    s_state       = PROTO_STATE_SEARCH;
    s_landing     = false;
    s_bad_seconds = -1;
    s_hop_pending = false;
    s_have_pkt_a  = false;
    feedback_pulse = 0u;
    s_fb_step     = 0u;
    s_fb_state    = 0u;
    uint8_t code  = s_search_codes[s_search_idx];
    a7137_tune_code(code);
    s_stats.tuned_code = code;
    a7137_start_rx_ctrl8();
    s_search_t0_us = now_us;
}

static void enter_track_wait_pkt_a(uint32_t slot_origin_us)
{
    s_state          = PROTO_STATE_TRACK;
    s_track_sub      = TRACK_WAIT_PKT_A;
    s_have_pkt_a     = false;
    s_slot_had_hdr   = false;
    s_slot_origin_us = slot_origin_us;
    a7137_start_rx_audio208();
}

/* The logical audio tuning is stable across a temporary control visit. */
static void return_to_audio(void)
{
    if (a7137_get_tuned_code() != s_stats.tuned_code) {
        a7137_tune_code(s_stats.tuned_code);
    }
}

/* Process a potential 8-byte Advertisement after WTR fell low in CTRL8 mode.
 * Returns true if a valid Advertisement was received and answered (leaving radio ready for next action). */
static bool handle_ctrl8_wtr_low(uint32_t t_wtr_fall_us)
{
    uint8_t adv[8];
    a7137_read_fifo8(adv);

    if (adv[0] != 0x00u ||
        (((uint16_t)adv[2] << 8) | adv[3]) != s_disc ||
        adv[1] > 0x0Fu ||
        adv[6] > 0x0Fu) {
        return false;
    }

    if (!wis_check_air(adv, 8u)) {
        return false;
    }

    uint8_t cc = adv[1];
    uint8_t rr = adv[6];
    uint8_t ss = adv[7];
    if (rr != a7137_get_tuned_code()) {
        /* Reject rare adjacent-channel bleed so reply stays on true carrier */
        return false;
    }

    /* Leave time for TX and retuning even if the foreground loop ran late. */
    if (rr != s_stats.tuned_code && t_wtr_fall_us - s_slot_origin_us > 4410u) {
        return false;
    }

    s_stats.adv_ok++;
    s_stats.last_adv_rr = rr;

    s_link_alive    = true;
    s_last_rf_ok_us = t_wtr_fall_us;

    /* Build and transmit 24-byte Feedback reply at t_wtr_fall + 142 us
     * (accounts for ~4 us poll + ~2 us SPI strobe + 90 us A7137 PDL/TDL => preamble at T_adv + ~302 us) */
    uint32_t fb[6];
    build_feedback_packet(fb, cc, ss);
    if (a7137_tx_feedback24_at((const uint8_t *)fb, t_wtr_fall_us + 142u)) {
        s_stats.fb_tx_ok++;
    }

    uint32_t t_adv_pre_us = t_wtr_fall_us - 66u;
    s_last_adv_pre_us = t_adv_pre_us;
    /* In an active 5 ms TDMA schedule, Advertisement arrives at t_slot = +4,298 us,
     * so the next 5 ms slot boundary (Audio Header Packet A) begins at T_adv_pre + 702 us
     * = (T_adv_pre - 4298 us) + 5000 us. */
    uint32_t next_slot_us = t_adv_pre_us + (SLOT_US - BEACON_US);

    /* Compare CC to the audio carrier across visits and tune
     * only once, including when a visited beacon announces its own code. */
    bool searching = s_state == PROTO_STATE_SEARCH;
    uint8_t countdown = ss >> 4;
    s_hop_pending = false;
    if (cc && cc != s_stats.tuned_code) {
        if (searching || !countdown) {
            change_channel(cc);
        } else {
            s_hop_pending = true;
            s_hop_code = cc;
            s_hop_switch_us = t_adv_pre_us + (uint32_t)countdown * SLOT_US - 1500u;
        }
    }
    return_to_audio();
    if (searching) {
        for (uint8_t i = 0u; i < 15u; i++) {
            if (s_search_codes[i] == s_stats.tuned_code) s_search_idx = i;
        }
        s_last_hdr_us = board_micros();
    }
    enter_track_wait_pkt_a(next_slot_us);
    return true;
}

/* Reconcile 40 24-bit words from Header Packet A (+ optional Data Packet B at cycle offset 4)
 * and scatter them through the 8x8 de-interleaver into the 256-sample I2S ring buffer. */
static void commit_audio_group(const uint8_t pkt_a[208], const uint8_t *pkt_b)
{
    /* Check Packet A's internal 4-word repeat: bytes [32..47] == [192..207] */
    uint32_t a_rep_cnt = 0u;
    for (uint32_t w = 0u; w < 4u; w++) {
        if (unpack_pcm24_be(&pkt_a[32u + 4u * w]) == unpack_pcm24_be(&pkt_a[192u + 4u * w])) {
            a_rep_cnt++;
        }
    }

    /* Validate optional Packet B (cycle offset 4: B[0..143]=w[4..39], B[144..159]=w[0..3], B[160..207]=w[4..15]).
     * Require BOTH cross-packet overlap with A (>= 3/4) AND B's own 12-word repeat (>= 10/12)
     * so an all-zero or wrong-slot buffer (int_rep_ok == 12, overlap_ok == 0) is never accepted. */
    bool use_b = false;
    if (pkt_b != 0) {
        uint32_t overlap_ok = 0u;
        for (uint32_t w = 0u; w < 4u; w++) {
            int32_t sb0 = unpack_pcm24_be(&pkt_b[144u + 4u * w]);
            if (sb0 == unpack_pcm24_be(&pkt_a[32u + 4u * w]) ||
                sb0 == unpack_pcm24_be(&pkt_a[192u + 4u * w])) {
                overlap_ok++;
            }
        }
        uint32_t int_rep_ok = 0u;
        for (uint32_t w = 0u; w < 12u; w++) {
            if (unpack_pcm24_be(&pkt_b[4u * w]) == unpack_pcm24_be(&pkt_b[160u + 4u * w])) {
                int_rep_ok++;
            }
        }
        if (overlap_ok >= 3u && int_rep_ok >= 10u) {
            use_b = true;
        }
    }

    /* Without Packet B and without a clean 4/4 Packet A repeat, zero 2-copy samples exist;
     * reject upfront so a false-CRC corrupted header cannot disturb timeline state. */
    if (!use_b && a_rep_cnt < 4u) {
        return;
    }

    uint32_t counter = read_be32(&pkt_a[0]);
    uint32_t mode    = read_be32(&pkt_a[4]);
    uint8_t  phase   = pkt_a[10];

    /* Unwrap 32-bit 16 MHz counter on strict 80,000-tick / +5-phase 5 ms TDMA grid -> 8 kHz origin S */
    if (!s_timeline_valid || !audio_i2s_is_streaming()) {
        s_prev_counter   = counter;
        s_prev_phase     = phase;
        s_grid_mismatch  = 0u;
        s_group_S        = audio_i2s_get_play_idx() + AUDIO_TARGET_LEAD;
        audio_i2s_anchor_stream(s_group_S);
        s_timeline_valid = true;
    } else {
        int32_t dc = (int32_t)(counter - s_prev_counter);
        if (dc == 0 && phase == s_prev_phase) {
            return;
        }
        bool grid_ok = false;
        uint32_t k = 0u;
        if (dc > 0 && dc <= 3200000) {
            k = ((uint32_t)dc + 40000u) / 80000u;
            int32_t rem = dc - (int32_t)(k * 80000u);
            if (k >= 1u && k <= 40u && rem >= -512 && rem <= 512 &&
                (((s_prev_phase + 5u * k) & 7u) == phase)) {
                grid_ok = true;
            }
        }
        if (grid_ok) {
            s_grid_mismatch = 0u;
            s_group_S      += 40 * (int32_t)k;
            s_prev_counter  = counter;
            s_prev_phase    = phase;
            if (!audio_i2s_steer_clock(s_group_S)) {
                s_group_S = audio_i2s_get_play_idx() + AUDIO_TARGET_LEAD;
                audio_i2s_anchor_stream(s_group_S);
            }
        } else {
            /* Reject isolated 16-bit header CRC collisions (all 1-bit counter flips fail grid_ok).
             * Re-anchor only when 3 consecutive packets confirm the soundbar restarted its TX counter. */
            s_grid_mismatch++;
            if (s_grid_mismatch < 3u) {
                return;
            }
            s_grid_mismatch = 0u;
            s_prev_counter  = counter;
            s_prev_phase    = phase;
            s_group_S       = audio_i2s_get_play_idx() + AUDIO_TARGET_LEAD;
            audio_i2s_anchor_stream(s_group_S);
        }
    }

    s_stats.hdr_ok++;
    if (use_b) {
        s_stats.data_b_ok++;
    }
    s_stats.last_mode    = mode;
    /* Only acknowledge checked A headers that passed the timeline checks.
     * Hold the previous token on loss. Byte 10 is the separate PCM phase. */
    if (pkt_a[11] < 8u) s_fb_state = (uint8_t)(pkt_a[11] << 3);

    /* Note: Do NOT mute DAC output on mode == 0x00000088!
     * Live hardware transmits active 24-bit music waveforms inside 0x00000088 headers,
     * while true soundbar mute already replaces the TX PCM payload upstream with -116 dBFS idle words. */

    int32_t base_S = s_group_S - ((int32_t)phase << 3);
    for (uint32_t w = 0u; w < 40u; w++) {
        int32_t s_a = unpack_pcm24_be(&pkt_a[32u + 4u * w]);
        int32_t chosen = s_a;
        bool accept = false;

        /* Strict 2-copy rule (reconstruct_pcm.py --minimum-copies 2):
         * audio payloads have no CRC, so never accept an uncorroborated single copy
         * and never allow Packet B's internal repeat alone to override Packet A. */
        if (use_b) {
            uint32_t b_off = (w >= 4u) ? (4u * (w - 4u)) : (144u + 4u * w);
            int32_t s_b = unpack_pcm24_be(&pkt_b[b_off]);
            if (s_a == s_b) {
                accept = true;
            } else if (w < 4u) {
                if (unpack_pcm24_be(&pkt_a[192u + 4u * w]) == s_b) {
                    chosen = s_b;
                    accept = true;
                }
            } else if (w < 16u) {
                if (s_a == unpack_pcm24_be(&pkt_b[160u + 4u * (w - 4u)])) {
                    accept = true;
                }
            }
        } else if (w < 4u && a_rep_cnt == 4u) {
            /* Packet B missed: accept only the 4 twice-sent words in Packet A;
             * single-copy w[4..39] are bridged across <= 4-sample gaps by 24-bit linear interpolation. */
            accept = true;
        }

        if (accept) {
            uint32_t r = w >> 3;
            uint32_t c = w & 7u;
            uint32_t q = (uint32_t)phase + r;
            int32_t idx = base_S +
                          (int32_t)((q >> 3) << 6) +
                          (int32_t)(c << 3) +
                          (int32_t)s_row_phase[q & 7u];
            audio_i2s_put_sample(idx, chosen);
        }
    }
}

void protocol_init(void)
{
    load_optional_data_flash_ids();
    (void)a7137_init(s_ctrl_id, s_audio_id);
    enter_search_mode(board_micros());
}

void protocol_poll(void)
{
    uint32_t now = board_micros();

    /* 8.0-second presence / link-loss timeout (matches original WS9523DL ~8.03 s timeout) */
    if (s_link_alive && (now - s_last_rf_ok_us) > 8000000u) {
        s_link_alive     = false;
        s_timeline_valid = false;
        audio_i2s_stop_stream();
    }

    /* P1.2 status output stays high when linked and toggles at ~2 Hz otherwise. */
    if (s_link_alive) {
        PIN_STATUS_LED = 1u;
    } else {
        PIN_STATUS_LED = ((now >> 18) & 1u) ? 1u : 0u; /* ~524 ms period */
    }

    if (s_state == PROTO_STATE_SEARCH) {
        /* Poll for 8-byte Advertisement completion (WTR falling low) */
        if (a7137_gio2_read() == 0u) {
            if (handle_ctrl8_wtr_low(now)) {
                return;
            }
            /* False sync hit on noise: immediately re-arm CTRL8 RX on same channel */
            a7137_start_rx_ctrl8();
        }

        /* Dwell 90 ms per channel (> 80 ms soundbar beacon period) */
        if ((now - s_search_t0_us) >= 90000u) {
            s_search_idx++;
            if (s_search_idx >= 15u) {
                s_search_idx = 0u;
            }
            enter_search_mode(now);
        }
        return;
    }

    /* ==================== PROTO_STATE_TRACK ==================== */

    /* Check scheduled channel hop in quiet inter-packet guard interval */
    if (s_hop_pending && (int32_t)(now - s_hop_switch_us) >= 0) {
        a7137_tune_code(s_hop_code);
        change_channel(s_hop_code);
        s_hop_pending = false;
        if (s_have_pkt_a) {
            commit_audio_group(s_pkt_a, 0);
            s_have_pkt_a = false;
        }
        /* First new-channel Audio Header arrives ~2.2 ms after hop switch */
        enter_track_wait_pkt_a(now + 2200u);
        return;
    }

    /* Stop DAC playout cleanly if soundbar paused audio for > 60 ms (while keeping beacon link) */
    if (audio_i2s_is_streaming() && (now - s_last_hdr_us) > 60000u) {
        audio_i2s_stop_stream();
        s_timeline_valid = false;
    }

    /* Fall back to channel scan if > 175 ms (> 2 beacon periods) pass with neither audio nor beacons */
    if ((now - s_last_rf_ok_us) > RF_TIMEOUT_US) {
        if (s_have_pkt_a) {
            commit_audio_group(s_pkt_a, 0);
            s_have_pkt_a = false;
        }
        enter_search_mode(now);
        return;
    }

    if (s_track_sub == TRACK_WAIT_PKT_A || s_track_sub == TRACK_WAIT_PKT_B) {
        /* Poll for 208-byte Audio packet (hardware-latched FPF rising edge on 1st 48 bytes) */
        if (a7137_fpf_ready()) {
            bool fast_rearm = !s_have_pkt_a;
            if (a7137_drain_rx_audio208(s_rx_buf, fast_rearm)) {
                uint32_t t_end = board_micros();
                uint32_t t_pre = t_end - 864u;

                if (is_valid_audio_header(s_rx_buf)) {
                    if (!fast_rearm) {
                        a7137_rearm_rx_audio208();
                    }

                    if (s_have_pkt_a) {
                        commit_audio_group(s_pkt_a, 0);
                    }
                    for (uint32_t i = 0u; i < 208u; i++) {
                        s_pkt_a[i] = s_rx_buf[i];
                    }
                    s_have_pkt_a     = true;
                    s_slot_had_hdr   = true;
                    s_slot_origin_us = t_pre;
                    s_last_hdr_us    = t_end;
                    s_last_rf_ok_us  = t_end;
                    s_link_alive     = true;
                    s_track_sub      = TRACK_WAIT_PKT_B;
                    return;
                } else if (s_have_pkt_a && (int32_t)(t_pre - s_slot_origin_us) < 1600) {
                    /* Each 5 ms audio slot advances the beacon code by one.
                     * Visit all 16 codes after B for background RSSI.
                     * Anchor to a recent checked beacon and skip pending hops. */
                    uint32_t dt = s_slot_origin_us - s_last_adv_pre_us;
                    if (!s_hop_pending && dt < SWEEP_US &&
                        t_pre - s_slot_origin_us - 900u < 250u) {
                        uint32_t rr = s_stats.last_adv_rr + 1u;
                        while (dt >= SLOT_US) {
                            dt -= SLOT_US;
                            rr++;
                        }
                        rr &= 15u;
                        if (dt - 450u < 600u && rr != s_stats.tuned_code) {
                            a7137_tune_code((uint8_t)rr);
                        }
                    }
                    a7137_start_rx_ctrl8();
                    s_track_sub = TRACK_CTRL_WIN;
                    uint32_t armed = board_micros();
                    commit_audio_group(s_pkt_a, s_rx_buf);
                    /* Measure background before the beacon at +4298 us.
                     * A7137 Fig 17.3 requires at least 140 us in RX. */
                    uint32_t now_rx = board_micros();
                    uint8_t code = a7137_get_tuned_code();
                    if (now_rx - armed >= 140u && now_rx - s_slot_origin_us < 4000u) {
                        /* Air offset (6 + code) XOR 3, relative to byte 4. */
                        ((volatile uint8_t *)feedback_table[0])[(2u + code) ^ 3u] = a7137_read_rssi();
                    }
                    /* Only extend a nonstandard scan visit for its armed RR.
                     * Control timeout and the late-reply cutoff still apply. */
                    if ((code & 3u) != 3u && code != s_stats.tuned_code &&
                        (uint8_t)feedback_pulse != code + 1u) {
                        return_to_audio();
                        a7137_start_rx_ctrl8();
                    }
                    s_have_pkt_a = false;
                    return;
                } else {
                    if (!fast_rearm) {
                        a7137_rearm_rx_audio208();
                    }
                    return;
                }
            } else {
                a7137_rearm_rx_audio208();
                return;
            }
        }

        /* With a header we know this slot's phase. Otherwise leave AUDIO208
         * armed except around the predicted home-carrier beacon. */
        if (s_slot_had_hdr) {
            if ((int32_t)(now - s_slot_origin_us) >= 2150) {
                a7137_start_rx_ctrl8();
                s_track_sub = TRACK_CTRL_WIN;
                if (s_have_pkt_a) {
                    commit_audio_group(s_pkt_a, 0);
                    s_have_pkt_a = false;
                }
            }
        } else {
            uint32_t since_adv = now - s_last_adv_pre_us;
            if (since_adv >= RF_TIMEOUT_US) {
                return;
            }
            /* The last checked beacon can be on a different RR. Each step
             * is 5 ms. Skip the anchor itself and any elapsed windows.
             * CTRL closes 4620 - 4298 = 322 us after the beacon. Do not
             * re-enter it over the next audio preamble at +702 us. */
            uint32_t target = ((s_stats.tuned_code - s_stats.last_adv_rr) & 15u) * SLOT_US;
            while (!target || since_adv >= target + (CTRL_CLOSE_US - BEACON_US)) {
                target += SWEEP_US;
            }
            if (since_adv >= target - 1500u) {
                s_slot_origin_us = s_last_adv_pre_us + target - BEACON_US;
                a7137_start_rx_ctrl8();
                s_track_sub = TRACK_CTRL_WIN;
            }
        }
        return;
    }

    /* TRACK_CTRL_WIN: t_slot = 1.91..4.62 ms (soundbar Advertisement arrives at ~4.298..4.362 ms) */
    if (a7137_gio2_read() == 0u) {
        if (handle_ctrl8_wtr_low(now)) {
            return;
        }
        /* False sync on noise: re-arm CTRL8 if enough time remains before 4.62 ms */
        if ((int32_t)(now - s_slot_origin_us) < 4540) {
            a7137_start_rx_ctrl8();
            return;
        }
    }

    if ((int32_t)(now - s_slot_origin_us) >= (int32_t)CTRL_CLOSE_US) {
        /* Switch back to AUDIO208 RX 380 us ahead of the next 5.000 ms Audio Header */
        return_to_audio();
        enter_track_wait_pkt_a(s_slot_origin_us + SLOT_US);
    }
}

const proto_stats_t *protocol_get_stats(void)
{
    s_stats.state      = s_state;
    s_stats.link_alive = s_link_alive;
    return &s_stats;
}
