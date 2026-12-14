#ifndef WS9523DL_AUDIO_I2S_H
#define WS9523DL_AUDIO_I2S_H

#include <stdint.h>
#include <stdbool.h>

#define AUDIO_SAMPLE_RATE_HZ   8000u
#define AUDIO_RING_SIZE        256u
#define AUDIO_RING_MASK        (AUDIO_RING_SIZE - 1u)
#define AUDIO_TARGET_LEAD      104  /* 13.0 ms playout cushion (> 67-sample 8x8 interleaver span) */

typedef struct {
    uint32_t played_samples;
    uint32_t valid_samples;
    uint32_t interp_samples;
    uint32_t starved_samples;
    uint32_t spi_overruns;
    uint32_t spike_rejects;
    uint32_t reanchors;
    int32_t  last_lead;
    int32_t  last_out24;
    uint32_t gain_q16;
    bool     streaming;
    bool     test_tone;
} audio_stats_t;

void audio_i2s_init(void);

/* Anchor or re-anchor stream playout pointer around group sample origin S */
void audio_i2s_anchor_stream(int32_t group_S);
void audio_i2s_stop_stream(void);
bool audio_i2s_is_streaming(void);

/* Deposit one decoded 24-bit signed sample at absolute sample index `sample_idx` */
void audio_i2s_put_sample(int32_t sample_idx, int32_t sample24);

/* Monitor buffer lead and schedule a zero-crossing 1-sample slip if crystal drift accumulates,
 * keeping hardware MCLK and LRCK 100% phase-locked with zero period modulation.
 * Returns false if lead drifted out of bounds and caller should re-anchor. */
bool audio_i2s_steer_clock(int32_t group_S);

void audio_i2s_toggle_test_tone(void);
bool audio_i2s_get_test_tone(void);

int32_t audio_i2s_get_play_idx(void);
bool audio_i2s_bad_window(void);
void audio_i2s_get_stats(audio_stats_t *out);

#endif /* WS9523DL_AUDIO_I2S_H */
