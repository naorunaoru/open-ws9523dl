#include "audio_i2s.h"
#include "board.h"

/* 256-sample 24-bit signed PCM ring buffer (1,024 + 256 = 1,280 bytes SRAM) */
static int32_t s_pcm_ring[AUDIO_RING_SIZE];
static uint8_t s_valid_ring[AUDIO_RING_SIZE];

static volatile int32_t  s_play_idx      = 0;
static volatile int32_t  s_ready_idx     = 0;
static volatile bool     s_streaming     = false;
static volatile bool     s_test_tone     = false;
static volatile int8_t   s_slip_dir      = 0;

/* ISR-owned state */
static uint8_t  s_have_left        = 0u;
static uint32_t s_curr_i2s_word    = 0u;
static int32_t  s_last_good_s24    = 0;
static int32_t  s_last_out24       = 0;
static int32_t  s_fade_from        = 0;
static uint8_t  s_fade_rem         = 0u; /* 31..0 (32-sample = 4.0 ms linear fade / crossfade; 0 = bit-exact unity) */
static uint8_t  s_in_gap           = 1u;
static uint16_t s_missing_run      = 0u;
static uint8_t  s_tone_phase       = 0u;

/* Telemetry counters */
static volatile uint32_t s_stat_played   = 0u;
static volatile uint32_t s_stat_valid    = 0u;
static volatile uint32_t s_stat_interp   = 0u;
static volatile uint32_t s_stat_starved  = 0u;
static volatile uint32_t s_stat_overrun  = 0u;
static volatile uint32_t s_stat_spikes   = 0u;
static uint32_t          s_stat_reanchor = 0u;
static int32_t           s_last_lead     = 0;

/* 62.5 Hz self-test only. Q15 quarter-wave, scaled to a 24-bit peak of 2^21. */
static const uint16_t s_sine[33] = {
    0, 1608, 3212, 4808, 6393, 7962, 9512, 11039,
    12540, 14010, 15447, 16846, 18205, 19520, 20788, 22006,
    23170, 24279, 25330, 26320, 27246, 28106, 28899, 29622,
    30274, 30853, 31357, 31786, 32138, 32413, 32610, 32729,
    32768,
};

static int32_t next_test_tone_s24(void)
{
    uint8_t p = s_tone_phase++;
    uint8_t q = p & 31u;
    int32_t v = (int32_t)s_sine[(p & 32u) ? 32u - q : q] << 6;
    return (p & 64u) ? -v : v;
}

static inline int32_t clamp_s24(int32_t v)
{
    if (v > 8388607) {
        return 8388607;
    }
    if (v < -8388608) {
        return -8388608;
    }
    return v;
}

/* Overflow-free exact signed (x * k) >> 5 for |x| <= 2^24 and k in 0..31 */
static inline int32_t scale_q5(int32_t x, int32_t k)
{
    return (x * k) >> 5; /* 24-bit difference times 31 fits in int32_t. */
}

/* Smooth 32-sample (4.0 ms) linear ramp to 0 across stream stops, re-anchor priming, and >4-sample RF dropouts */
static int32_t fade_gap_step_isr(void)
{
    if (s_in_gap == 0u) {
        s_in_gap    = 1u;
        s_fade_from = s_last_out24;
        s_fade_rem  = (s_fade_from != 0) ? 31u : 0u;
    }
    if (s_fade_rem > 0u) {
        int32_t k   = (int32_t)s_fade_rem--;
        int32_t out = scale_q5(s_fade_from, k);
        s_last_good_s24 = out;
        return out;
    }
    s_last_good_s24 = 0;
    return 0;
}

/* Up to four holes between two real samples can be bridged. */
static uint32_t next_real(uint32_t slot)
{
    for (uint32_t i = 1u; i <= 5u; i++) {
        uint32_t next = (slot + i) & AUDIO_RING_MASK;
        if (s_valid_ring[next]) return next;
    }
    return AUDIO_RING_SIZE;
}

/* Validate before using a sample as an interpolation target, for a
 * clock slip, or for ordinary playout. A rejected slot stays invalid. */
static bool usable_sample(uint32_t slot)
{
    if (!s_valid_ring[slot]) return false;
    int32_t x = s_last_good_s24;
    if ((uint32_t)(s_pcm_ring[slot] - x + 524288) >= 1048576u) {
        uint32_t next = next_real(slot);
        if (next != AUDIO_RING_SIZE &&
            (uint32_t)(s_pcm_ring[next] - x + 131072) < 262144u) {
            s_valid_ring[slot] = 0u;
            s_stat_spikes++;
            return false;
        }
    }
    return true;
}

static int32_t pop_next_sample24_isr(void)
{
    if (s_test_tone) {
        s_in_gap   = 0u;
        s_fade_rem = 0u;
        return next_test_tone_s24();
    }

    if (!s_streaming) {
        return fade_gap_step_isr();
    }

    int32_t p = s_play_idx;
    s_play_idx = p + 1;

    /* 8x8 interleaver priming window (cold start or mid-stream re-anchor): fade smoothly to 0 */
    if ((p - s_ready_idx) < 0) {
        s_valid_ring[(uint32_t)p & AUDIO_RING_MASK] = 0u;
        return fade_gap_step_isr();
    }

    s_stat_played++;
    uint32_t slot = (uint32_t)p & AUDIO_RING_MASK;
    int32_t s24;

    if (usable_sample(slot)) {
        /* Resume only if the next real sample is within interpolation reach.
         * Otherwise consume the fragment and continue the existing fade. */
        if (s_missing_run >= 5u && next_real(slot) == AUDIO_RING_SIZE) {
            s_valid_ring[slot] = 0u;
            s_stat_starved++;
            return fade_gap_step_isr();
        }
        int32_t prev_s24 = s_last_good_s24;
        s24 = s_pcm_ring[slot];
        int8_t slip = s_slip_dir;
        if (slip != 0 && (((s24 ^ prev_s24) < 0) || (s24 >= -256 && s24 <= 256))) {
            if (slip < 0) {
                /* Producer slightly slower over minutes: insert 1 zero-crossing midpoint */
                s_play_idx = p;
                s24 = (prev_s24 + s24) >> 1;
                s_last_good_s24 = s24;
                s_slip_dir = 0;
                s_stat_valid++;
                goto apply_xfade;
            } else {
                uint32_t next_slot = (uint32_t)(p + 1) & AUDIO_RING_MASK;
                if (usable_sample(next_slot)) {
                    /* Producer slightly faster over minutes: drop 1 zero-crossing sample */
                    s_valid_ring[slot] = 0u;
                    s24 = s_pcm_ring[next_slot];
                    s_valid_ring[next_slot] = 0u;
                    s_play_idx = p + 2;
                    s_slip_dir = 0;
                    s_last_good_s24 = s24;
                    s_missing_run = 0u;
                    s_stat_valid++;
                    goto apply_xfade;
                }
            }
        }
        s_valid_ring[slot] = 0u;
        s_last_good_s24 = s24;
        s_missing_run = 0u;
        s_stat_valid++;
    } else {
        /* Missing slot: 1-slot drop in 8x8 interleaver produces <= 4 consecutive missing samples.
         * Linearly bridge 1..4 sample gaps in 24-bit space; immediately fade >= 5-sample dropouts. */
        s_missing_run++;
        int32_t found_dist = 0;
        int32_t next_s24 = s_last_good_s24;
        if (s_missing_run <= 4u) {
            for (int32_t k = 1; k <= 4; k++) {
                uint32_t look = (uint32_t)(p + k) & AUDIO_RING_MASK;
                if (usable_sample(look)) {
                    found_dist = k;
                    next_s24 = s_pcm_ring[look];
                    break;
                }
            }
        }
        if (found_dist > 0) {
            /* |diff| <= 2^24 - 1 and the largest multiplier is 128, so the signed product fits.
             * Division-free 24-bit linear step 1/(found_dist + 1) for found_dist in 1..4 */
            static const uint8_t s_recip_q8[5] = {0u, 128u, 85u, 64u, 51u};
            int32_t diff = next_s24 - s_last_good_s24;
            s24 = s_last_good_s24 + ((diff * (int32_t)s_recip_q8[found_dist]) >> 8);
            s_last_good_s24 = s24;
            s_stat_interp++;
        } else {
            s_missing_run = 5u;
            s_stat_starved++;
            return fade_gap_step_isr();
        }
    }

apply_xfade:
    /* PCM inputs are signed 24-bit. Midpoints and interpolation stay between endpoints. */
    if (s_in_gap != 0u) {
        s_in_gap    = 0u;
        s_fade_from = s_last_out24;
        s_fade_rem  = 31u;
    }
    if (s_fade_rem > 0u) {
        int32_t k = (int32_t)s_fade_rem--;
        return clamp_s24(s24 + scale_q5(s_fade_from - s24, k));
    }
    /* NO 16-bit truncation, NO 16-bit IIR filter: pass full 24-bit signed PCM bit-for-bit untouched. */
    return s24;
}

/* Highest-priority (sole enabled) interrupt: fires at 16.000 kHz (every 62.500 us)
 * on PWM0 underflow, hardware-synchronized to PWM3 (8.000 kHz LRCK on P2.3->P1.4)
 * and PWM2 (384x/640x/128x MCLK on P4.2). Shifts 24-bit Philips I2S (<< 7) via SPI0. */
void PWMA_IRQHandler(void)
{
    PWMA->PIIR = PWM_PIIR_PWMIF0_Msk;

    if (SPI0->CNTRL & SPI_CNTRL_GO_BUSY_Msk) {
        s_stat_overrun++;
        return;
    }

    uint32_t lrck = PIN_I2S_LRCK;
    if (lrck == 0u) {
        /* Left channel (LRCK = 0) falling edge: pop & latch new 24-bit mono frame word */
        int32_t out24 = pop_next_sample24_isr();
        s_last_out24 = out24;
        s_curr_i2s_word = ((uint32_t)out24 & 0x00FFFFFFu) << 7;
        s_have_left = 1u;
    } else if (s_have_left == 0u) {
        return;
    } else {
        s_have_left = 0u;
    }
    SPI0->TX0 = s_curr_i2s_word;
    SPI0->CNTRL |= SPI_CNTRL_GO_BUSY_Msk;
}

void audio_i2s_init(void)
{
    __disable_irq();
    for (uint32_t i = 0u; i < AUDIO_RING_SIZE; i++) {
        s_pcm_ring[i] = 0;
        s_valid_ring[i] = 0u;
    }
    s_play_idx      = 0;
    s_ready_idx     = 0;
    s_streaming     = false;
    s_test_tone     = false;
    s_slip_dir      = 0;
    s_have_left     = 0u;
    s_curr_i2s_word = 0u;
    s_last_good_s24 = 0;
    s_last_out24    = 0;
    s_fade_from     = 0;
    s_fade_rem      = 0u;
    s_in_gap        = 1u;
    s_missing_run   = 0u;

    /* Wait for any in-flight SPI0 transfer, re-synchronize PWMA cleanly, and clear pending IRQ */
    while (SPI0->CNTRL & SPI_CNTRL_GO_BUSY_Msk) { __NOP(); }
    board_set_clock_profile(board_get_clock_profile());
    s_stat_overrun = 0u;
    NVIC_ClearPendingIRQ(PWMA_IRQn);
    NVIC_SetPriority(PWMA_IRQn, 0u);
    NVIC_EnableIRQ(PWMA_IRQn);
    __enable_irq();
}

void audio_i2s_anchor_stream(int32_t group_S)
{
    s_streaming = false;
    __DMB();
    for (uint32_t i = 0u; i < AUDIO_RING_SIZE; i++) {
        s_valid_ring[i] = 0u;
    }
    __disable_irq();
    s_play_idx    = group_S - AUDIO_TARGET_LEAD;
    s_ready_idx   = group_S + 16; /* First 100%-covered index across all 8 interleaver phases */
    s_missing_run = 0u;
    s_slip_dir    = 0;
    s_streaming   = true;
    __enable_irq();
    s_stat_reanchor++;
}

void audio_i2s_stop_stream(void)
{
    s_streaming = false;
    s_slip_dir  = 0;
}

bool audio_i2s_is_streaming(void)
{
    return s_streaming;
}

void audio_i2s_put_sample(int32_t sample_idx, int32_t sample24)
{
    int32_t ahead = sample_idx - s_play_idx;
    /* Guard unread tail and active ISR slot against wrap overwrite */
    if (ahead < 2 || ahead >= (int32_t)(AUDIO_RING_SIZE - 4u)) {
        return;
    }
    uint32_t slot = (uint32_t)sample_idx & AUDIO_RING_MASK;
    s_pcm_ring[slot] = sample24;
    __DMB();
    s_valid_ring[slot] = 1u;
}

bool audio_i2s_steer_clock(int32_t group_S)
{
    int32_t lead = group_S - s_play_idx;
    s_last_lead = lead;

    /* Hard safety window: group writes [S - 51 .. S + 67], so lead in [64 .. 176] is collision-free */
    if (lead < 64 || lead > 176) {
        return false;
    }

    if (lead > (AUDIO_TARGET_LEAD + 16)) {
        s_slip_dir = 1;
    } else if (lead < (AUDIO_TARGET_LEAD - 16)) {
        s_slip_dir = -1;
    } else if (lead >= (AUDIO_TARGET_LEAD - 6) && lead <= (AUDIO_TARGET_LEAD + 6)) {
        s_slip_dir = 0;
    }
    return true;
}

void audio_i2s_toggle_test_tone(void)
{
    s_test_tone = !s_test_tone;
}

bool audio_i2s_get_test_tone(void)
{
    return s_test_tone;
}

int32_t audio_i2s_get_play_idx(void)
{
    return s_play_idx;
}

/* Good playout includes concealment by interpolation. Once the DAC stops,
 * played and starved both freeze. Count that deficit only when the protocol
 * still expects audio. Unsigned subtraction tolerates counter rollover. */
bool audio_i2s_bad_window(void)
{
    static uint32_t previous;
    uint32_t good = s_stat_played - s_stat_starved;
    uint32_t delivered = good - previous;
    previous = good;
    return delivered <= AUDIO_SAMPLE_RATE_HZ * 9u / 10u && !s_test_tone;
}

void audio_i2s_get_stats(audio_stats_t *out)
{
    out->played_samples  = s_stat_played;
    out->valid_samples   = s_stat_valid;
    out->interp_samples  = s_stat_interp;
    out->starved_samples = s_stat_starved;
    out->spi_overruns    = s_stat_overrun;
    out->spike_rejects   = s_stat_spikes;
    out->reanchors       = s_stat_reanchor;
    out->last_lead       = s_last_lead;
    out->last_out24      = s_last_out24;
    out->gain_q16        = s_test_tone ? 65536u
                         : (s_in_gap != 0u ? ((uint32_t)s_fade_rem << 11)
                                           : ((32u - (uint32_t)s_fade_rem) << 11));
    out->streaming       = s_streaming;
    out->test_tone       = s_test_tone;
}
