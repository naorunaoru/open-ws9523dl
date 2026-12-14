#ifndef WS9523DL_PROTOCOL_H
#define WS9523DL_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    PROTO_STATE_SEARCH = 0,
    PROTO_STATE_TRACK  = 1
} proto_state_t;

typedef struct {
    proto_state_t state;
    bool          link_alive;
    uint8_t       tuned_code;
    uint8_t       last_adv_cc;
    uint8_t       last_adv_rr;
    uint8_t       last_adv_ss;
    uint8_t       fb_state;
    uint32_t      adv_ok;
    uint32_t      adv_bad_crc;
    uint32_t      fb_tx_ok;
    uint32_t      hdr_ok;
    uint32_t      hdr_bad;
    uint32_t      data_b_ok;
    uint32_t      hops_done;
    uint32_t      last_counter;
    uint32_t      last_mode;
    uint8_t       rssi_by_k[16];
} proto_stats_t;

void protocol_init(void);
void protocol_poll(void);
const proto_stats_t *protocol_get_stats(void);

#endif /* WS9523DL_PROTOCOL_H */
