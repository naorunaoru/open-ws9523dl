#include "a7137.h"
#include "board.h"

typedef enum {
    RF_MODE_NONE = 0,
    RF_MODE_CTRL8,
    RF_MODE_AUDIO208
} rf_mode_t;

typedef enum {
    RF_ID_NONE = 0,
    RF_ID_CTRL,
    RF_ID_AUDIO
} rf_id_t;

static uint8_t s_ctrl_id[4];
static uint8_t s_audio_id[4];
static rf_mode_t s_rf_mode   = RF_MODE_NONE;
static rf_id_t s_rf_id       = RF_ID_NONE;
static uint8_t s_tuned_code  = 0x07u; /* 2469.5 MHz initial default */
static volatile uint32_t *s_gio2_ptr = &P02;
static GPIO_T *s_gio2_port_regs = P0;
static uint32_t s_gio2_mask = (1u << 2);
static a7137_diag_t s_diag;

static inline void a7137_fpf_clear(void)
{
    s_gio2_port_regs->ISRC = s_gio2_mask;
}

static inline uint8_t spi1_xfer8(uint8_t tx)
{
    SPI1->TX0 = tx;
    SPI1->CNTRL = SPI_MASTER | SPI_MODE_0 | (8u << SPI_CNTRL_TX_BIT_LEN_Pos) | SPI_CNTRL_GO_BUSY_Msk;
    for (uint32_t guard = 0; guard < 1024u; guard++) {
        if (!(SPI1->CNTRL & SPI_CNTRL_GO_BUSY_Msk)) {
            break;
        }
    }
    return (uint8_t)(SPI1->RX0 & 0xFFu);
}

static void spi1_read_fifo_words(uint8_t *dst, uint32_t byte_len)
{
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(0x40u | 0x05u); /* Read FIFO (0x05) */

    uint32_t words = byte_len >> 2;
    for (uint32_t i = 0u; i < words; i++) {
        SPI1->TX0 = 0u;
        SPI1->CNTRL = SPI_MASTER | SPI_MODE_0 | (0u << SPI_CNTRL_TX_BIT_LEN_Pos) | SPI_CNTRL_GO_BUSY_Msk;
        for (uint32_t guard = 0; guard < 1024u; guard++) {
            if (!(SPI1->CNTRL & SPI_CNTRL_GO_BUSY_Msk)) {
                break;
            }
        }
        uint32_t w = SPI1->RX0;
        dst[0] = (uint8_t)(w >> 24);
        dst[1] = (uint8_t)(w >> 16);
        dst[2] = (uint8_t)(w >> 8);
        dst[3] = (uint8_t)w;
        dst += 4;
    }

    PIN_A7137_SCS = 1u;
}

static void spi1_write_fifo_words(const uint8_t *src, uint32_t byte_len)
{
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(0x05u); /* Write FIFO (0x05) */

    uint32_t words = byte_len >> 2;
    for (uint32_t i = 0u; i < words; i++) {
        uint32_t w = ((uint32_t)src[0] << 24) |
                     ((uint32_t)src[1] << 16) |
                     ((uint32_t)src[2] << 8)  |
                     ((uint32_t)src[3]);
        SPI1->TX0 = w;
        SPI1->CNTRL = SPI_MASTER | SPI_MODE_0 | (0u << SPI_CNTRL_TX_BIT_LEN_Pos) | SPI_CNTRL_GO_BUSY_Msk;
        for (uint32_t guard = 0; guard < 1024u; guard++) {
            if (!(SPI1->CNTRL & SPI_CNTRL_GO_BUSY_Msk)) {
                break;
            }
        }
        src += 4;
    }

    PIN_A7137_SCS = 1u;
}

void a7137_strobe(uint8_t cmd)
{
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(cmd);
    PIN_A7137_SCS = 1u;
}

void a7137_write_reg(uint8_t reg, uint8_t val)
{
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(reg & 0x3Fu);
    (void)spi1_xfer8(val);
    PIN_A7137_SCS = 1u;
}

uint8_t a7137_read_reg(uint8_t reg)
{
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(0x40u | (reg & 0x3Fu));
    uint8_t v = spi1_xfer8(0x00u);
    PIN_A7137_SCS = 1u;
    return v;
}

static void a7137_write_fep(uint16_t fep)
{
    /* Register 0x03 (FIFO I) is 16-bit: [FEP_L, FEP_H] */
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(0x03u);
    (void)spi1_xfer8((uint8_t)(fep & 0xFFu));
    (void)spi1_xfer8((uint8_t)((fep >> 8) & 0x0Fu));
    PIN_A7137_SCS = 1u;
}

static void a7137_write_id(const uint8_t id[4])
{
    /* Register 0x06 (ID DATA) is 32-bit MSB-first on-air sync ID */
    PIN_A7137_SCS = 0u;
    (void)spi1_xfer8(0x06u);
    (void)spi1_xfer8(id[0]);
    (void)spi1_xfer8(id[1]);
    (void)spi1_xfer8(id[2]);
    (void)spi1_xfer8(id[3]);
    PIN_A7137_SCS = 1u;
}

static void a7137_select_id(rf_id_t which)
{
    if (s_rf_id == which) {
        return;
    }
    if (which == RF_ID_CTRL) {
        a7137_write_id(s_ctrl_id);
    } else if (which == RF_ID_AUDIO) {
        a7137_write_id(s_audio_id);
    }
    s_rf_id = which;
}

uint32_t a7137_gio2_read(void)
{
    return *s_gio2_ptr;
}

bool a7137_fpf_ready(void)
{
    return ((s_gio2_port_regs->ISRC & s_gio2_mask) != 0u) || (*s_gio2_ptr != 0u);
}

uint8_t a7137_read_rssi(void)
{
    return a7137_read_reg(0x1Eu);
}

/* Base 2 Mbps FSK register configuration (A7137 v1.0 datasheet, 16 MHz external clock on XO) */
typedef struct {
    uint8_t reg;
    uint8_t val;
} reg_pair_t;

static const reg_pair_t s_base_regs[] = {
    {0x0B, 0x19}, /* GIO1 = SDO (4-wire SPI MISO_1 enabled first) */
    {0x0C, 0x01}, /* GIO2 = WTR non-inverted output */
    {0x0D, 0x5E}, /* Clock: CGC=01, GRC=0111, CGS=1, XS=0 (external 16 MHz XO from MCU XTAL2) */
    {0x01, 0x62}, /* Mode Control I: ARSSI=1, AIF=1, FMS=1 (FIFO mode) */
    {0x02, 0x00}, /* Calibration Control cleared */
    {0x04, 0x00}, /* FIFO II: Easy FIFO default */
    {0x07, 0x00}, /* RC OSC I */
    {0x08, 0x00}, /* RC OSC II */
    {0x09, 0x00}, /* RC OSC III */
    {0x0A, 0x00}, /* CKO disabled (unconnected) */
    {0x0E, 0x8B}, /* Channel = 139 (2469.5 MHz initial) */
    {0x0F, 0x0E}, /* PLL I: CHR=0111 (500 kHz channel step) */
    {0x10, 0x96}, /* PLL II: IP=150 (16 MHz * 150 = 2400 MHz base) */
    {0x11, 0x00}, /* PLL III: BFP[15:8]=0 */
    {0x12, 0x04}, /* PLL IV:  BFP[7:0]=4 (+1 kHz fractional offset -> 2400.001 MHz) */
    {0x13, 0x3C}, /* PLL V */
    {0x14, 0x78}, /* TX I */
    {0x15, 0x2E}, /* TX II: FSK filter / deviation */
    {0x16, 0x40}, /* TX III: +-500 kHz deviation @ 2 Mbps */
    {0x17, 0x08}, /* Delay I: PDL=30 us, TDL=40 us fast RX turnaround for Packet B (+141 us gap) */
    {0x18, 0x40}, /* Delay II */
    {0x19, 0xEA}, /* RX: AGC + AFC + RXSM0=0 (2*IF demod LPF) + DMG=1 (x3 demod gain) + ULS=0 */
    {0x1A, 0x7F}, /* RX Gain I: MIC=1, IGC=11, MGC=11, LGC=11 (+60 dB max RF/IF gain ceiling) */
    {0x1B, 0xC2}, /* RX Gain II */
    {0x1C, 0x1F}, /* RX Gain III: IFS=01 (2 MHz IF), ERSSM=1, RSS=1 */
    {0x1D, 0xC7}, /* RX Gain IV */
    {0x1E, 0x92}, /* RSSI Threshold initial default (calibrated to RL + 12 after RSSC) */
    {0x1F, 0xF9}, /* ADC Control */
    {0x20, 0x07}, /* Code I: 4B preamble, 4B ID, no HW CRC/FEC/Whitening */
    {0x21, 0x06}, /* Code II: 1-bit ID error tolerance (ETH=1), 8-bit PMD (CDTM 12 + PMD 8 = 20 < 32b) */
    {0x22, 0x2A}, /* Code III */
    {0x23, 0x20}, /* IF Calibration I: CKGS=01 (2 MHz), MFBS=0 (auto) */
    {0x24, 0xFF}, /* IF Calibration II */
    {0x25, 0x86}, /* VCO Current Calibration: ROSCS=1, MVCS=0 (auto) */
    {0x26, 0xD0}, /* VCO Band Calibration I: DCD=11, CWS=1, MVBS=0 */
    {0x27, 0x80}, /* VCO Band Calibration II: DAGM=0x80 */
    {0x28, 0x70}, /* VCO Deviation I: DEVS=0111 */
    {0x29, 0x28}, /* VCO Deviation II: MVDS=0 */
    {0x2B, 0x9C}, /* CPC */
    {0x2C, 0xF0}, /* Crystal test */
    {0x2D, 0x37}, /* PA (+10 dBm max output power) */
    {0x2E, 0x3F}, /* RX DEM test I */
    {0x2F, 0x60}, /* RX DEM test II: DCH=01 (hold @ Fsync), RAW=0 (latched slicer), CDTM=12 bits */
    {0x30, 0xF0}, /* Charge Pump I */
    {0x31, 0x37}, /* Charge Pump II */
    {0x32, 0x55}, /* VCO test I (auto-fallback to 0x15 if VBCF != 0) */
    {0x33, 0x15}, /* VCO test II */
    {0x34, 0x15}, /* RF Analog */
    {0x37, 0x37}, /* Channel Filter: CHI=3 (2 MHz Auto-IF offset) */
    {0x39, 0x00}, /* Data Rate = 2 Mbps */
    {0x3A, 0x00},
    {0x3B, 0x00},
    {0x3C, 0x00},
    {0x3E, 0x00}
};

static const uint8_t s_dasp_init[8] = {
    0x00u, /* DASP0: QLIM=0, RFSP=0, INTXC=0 (PCB already has external crystal load caps) */
    0x49u, /* DASP1 */
    0x00u, /* DASP2 */
    0x80u, /* DASP3 */
    0x80u, /* DASP4 */
    0x00u, /* DASP5 */
    0x5Au, /* DASP6 */
    0x40u  /* DASP7: VRSEL=1 (Normal AGC -> verified 100% zero-bit-error 208B tail repeat) */
};

static void arm_gio2_edge_latch(void)
{
    static GPIO_T * const k_ports[5] = {P0, P1, P2, P3, P4};
    GPIO_T *port = k_ports[s_diag.gio2_port];
    uint32_t mask = (1u << s_diag.gio2_pin);
    s_gio2_port_regs = port;
    s_gio2_mask      = mask;

    /* Latch >= 1-HCLK FPF rising edges in hardware port->ISRC with NVIC GPIO IRQ disabled
     * so PWMA 16 kHz I2S playout stays the sole interrupt with zero jitter. */
    GPIO->DBNCECON |= GPIO_DBNCECON_ICLK_ON_Msk;
    port->DBEN &= ~mask;
    port->IMD  &= ~mask;
    port->IEN   = (port->IEN & ~mask) | (mask << 16);
    port->ISRC  = mask;
}

static void detect_gio2_pin(void)
{
    /* Default: P0.2 (Pin 38) in emulator; P4.4 (Pin 28) on WS9523DL hardware */
    s_diag.gio2_port = 0u;
    s_diag.gio2_pin  = 2u;
    s_gio2_ptr = &P02;

    /* In STBY mode, WTR == 0; toggling GIO2I (bit 1 of 0x0C) forces GIO2 0 -> 1 -> 0 */
    a7137_strobe(A7137_STROBE_STBY);
    a7137_write_reg(0x0Cu, 0x01u);
    board_delay_us(5u);
    uint32_t p_lo0[5] = {P0->PIN, P1->PIN, P2->PIN, P3->PIN, P4->PIN};

    a7137_write_reg(0x0Cu, 0x03u);
    board_delay_us(5u);
    uint32_t p_hi[5]  = {P0->PIN, P1->PIN, P2->PIN, P3->PIN, P4->PIN};

    a7137_write_reg(0x0Cu, 0x01u);
    board_delay_us(5u);
    uint32_t p_lo1[5] = {P0->PIN, P1->PIN, P2->PIN, P3->PIN, P4->PIN};

    /* Allowed input candidate masks per port (excludes driven SPI, I2S, UART, PWM, LED, SWD) */
    static const uint8_t allowed[5] = {
        0x0Fu, /* P0.0..P0.3 */
        0x0Bu, /* P1.0, P1.1, P1.3 */
        0xFFu, /* P2.0..P2.7 */
        0xFCu, /* P3.2..P3.7 */
        0x3Bu  /* P4.0, P4.1, P4.3..P4.5 */
    };
    for (uint8_t port = 0u; port < 5u; port++) {
        uint32_t toggled = (~p_lo0[port]) & p_hi[port] & (~p_lo1[port]) & allowed[port];
        if (toggled != 0u) {
            for (uint8_t pin = 0u; pin < 8u; pin++) {
                if (toggled & (1u << pin)) {
                    s_diag.gio2_port = port;
                    s_diag.gio2_pin  = pin;
                    s_gio2_ptr = &GPIO_PIN_ADDR(port, pin);
                    arm_gio2_edge_latch();
                    return;
                }
            }
        }
    }
    arm_gio2_edge_latch();
}

static bool wait_cal_clear(uint8_t mask, uint32_t timeout_us)
{
    uint32_t t0 = board_micros();
    for (uint32_t guard = 0; guard < 20000u; guard++) {
        if ((a7137_read_reg(0x02u) & mask) == 0u) {
            return true;
        }
        if ((board_micros() - t0) >= timeout_us) {
            break;
        }
    }
    return false;
}

static bool run_vco_band_cal_all16(uint8_t reg32_val)
{
    /* Calibrate A7137's 3 hardware channel groups defined by CHGL=0x3C (60) and CHGH=0x78 (120)
     * while leaving MVBS=0/DAGS=0/MVDS=0 so A7137 auto-selects banks across the 2 MHz RX IF offset. */
    static const uint8_t grp_chns[3] = {30u, 90u, 150u};
    s_diag.cps_reg32 = reg32_val;
    s_diag.vbcf_fail_mask = 0u;
    a7137_strobe(A7137_STROBE_STBY);
    a7137_write_reg(0x32u, reg32_val);
    a7137_write_reg(0x26u, 0xD0u); /* Auto DAGS=0, MVBS=0 */
    a7137_write_reg(0x29u, 0x28u); /* Auto MVDS=0 */

    a7137_strobe(A7137_STROBE_PLL);
    board_delay_us(120u);

    for (uint8_t g = 0u; g < 3u; g++) {
        a7137_write_reg(0x0Eu, grp_chns[g]);
        board_delay_us(80u);

        a7137_write_reg(0x02u, 0x08u); /* VBC */
        if (!wait_cal_clear(0x08u, 3000u)) {
            s_diag.vbcf_fail_mask |= (uint16_t)(1u << g);
            continue;
        }
        if (a7137_read_reg(0x26u) & 0x08u) {
            s_diag.vbcf_fail_mask |= (uint16_t)(1u << g);
        }

        a7137_write_reg(0x02u, 0x04u); /* VDC */
        (void)wait_cal_clear(0x04u, 3000u);
    }

    a7137_strobe(A7137_STROBE_STBY);
    return (s_diag.vbcf_fail_mask == 0u);
}

void a7137_set_ids(const uint8_t ctrl_id[4], const uint8_t audio_id[4])
{
    for (uint32_t i = 0u; i < 4u; i++) {
        s_ctrl_id[i]  = ctrl_id[i];
        s_audio_id[i] = audio_id[i];
    }
    s_rf_id = RF_ID_NONE;
}

bool a7137_init(const uint8_t ctrl_id[4], const uint8_t audio_id[4])
{
    a7137_set_ids(ctrl_id, audio_id);
    s_rf_mode = RF_MODE_NONE;
    s_rf_id   = RF_ID_NONE;

    /* Allow shared 16 MHz XTAL2 -> A7137 XO to stabilize, then issue SW reset */
    board_delay_us(2000u);
    a7137_write_reg(0x00u, 0x00u);
    board_delay_us(1000u);

    for (uint32_t i = 0u; i < (sizeof(s_base_regs) / sizeof(s_base_regs[0])); i++) {
        a7137_write_reg(s_base_regs[i].reg, s_base_regs[i].val);
    }
    a7137_write_fep(0x0007u);

    /* Program paged DASP0..7 via AGT[3:0] in register 0x35 (bits [7:4]) */
    for (uint8_t page = 0u; page < 8u; page++) {
        a7137_write_reg(0x35u, (uint8_t)(page << 4));
        a7137_write_reg(0x2Au, s_dasp_init[page]);
    }
    a7137_write_reg(0x35u, 0x00u);

    a7137_select_id(RF_ID_CTRL);

    /* Verify 4-wire SPI readback on true R/W register 0x0E (CHN = 0x8B) and 0x0D ([7:2] = 0x5C) */
    uint8_t r0e = a7137_read_reg(0x0Eu);
    uint8_t r0d = a7137_read_reg(0x0Du);
    s_diag.spi_ok = (r0e == 0x8Bu) && ((r0d & 0xFCu) == 0x5Cu);

    detect_gio2_pin();

    /* Step 1: Calibrate IF Filter + RSSI + VCO Current at mid-band (2439.5 MHz, CHN=79) */
    a7137_strobe(A7137_STROBE_STBY);
    a7137_write_reg(0x0Eu, 79u);
    a7137_write_reg(0x02u, 0x13u); /* VCC | FBC | RSSC */
    bool base_ok = wait_cal_clear(0x13u, 5000u);
    s_diag.if_cal_reg23   = a7137_read_reg(0x23u);
    s_diag.vcoc_cal_reg25 = a7137_read_reg(0x25u);
    if ((s_diag.if_cal_reg23 & 0x10u) || (s_diag.vcoc_cal_reg25 & 0x10u)) {
        base_ok = false; /* FBCF or VCCF failed */
    }
    /* Set Carrier Detect RTH (0x1E) 12 counts above calibrated thermal noise floor RL (0x1C) */
    uint8_t rl = a7137_read_reg(0x1Cu);
    if (rl >= 0x40u && rl <= 0xD0u) {
        a7137_write_reg(0x1Eu, (uint8_t)(rl + 12u));
    }

    /* Step 2: Pre-calibrate VCO Bank + Deviation across all 16 RF channels (auto-fallback 0x32) */
    bool vco_ok = run_vco_band_cal_all16(0x55u);
    if (!vco_ok) {
        vco_ok = run_vco_band_cal_all16(0x15u);
    }

    s_diag.cal_ok = s_diag.spi_ok && base_ok && vco_ok;
    a7137_tune_code(0x07u);
    return s_diag.cal_ok;
}

void a7137_tune_code(uint8_t code)
{
    code &= 0x0Fu;
    uint8_t k = a7137_code_to_k(code);
    a7137_strobe(A7137_STROBE_STBY);
    a7137_write_reg(0x0Eu, (uint8_t)(9u + 10u * k));
    s_tuned_code = code;
}

uint8_t a7137_get_tuned_code(void)
{
    return s_tuned_code;
}

void a7137_start_rx_ctrl8(void)
{
    a7137_strobe(A7137_STROBE_STBY);
    a7137_select_id(RF_ID_CTRL);
    if (s_rf_mode != RF_MODE_CTRL8) {
        a7137_write_reg(0x04u, 0x00u); /* Easy FIFO */
        a7137_write_fep(0x0007u);      /* 8 bytes */
        s_rf_mode = RF_MODE_CTRL8;
    }
    a7137_write_reg(0x0Cu, 0x01u);     /* GIO2 = WTR */
    a7137_strobe(A7137_STROBE_FIFO_WR_RST);
    a7137_strobe(A7137_STROBE_FIFO_RD_RST);
    a7137_strobe(A7137_STROBE_RX);

    /* Wait briefly (~2..10 us) for WTR to assert HIGH so caller can poll WTR == 0 for RX done */
    uint32_t t0 = board_micros();
    while (a7137_gio2_read() == 0u) {
        if ((board_micros() - t0) > 30u) {
            break;
        }
    }
}

void a7137_read_fifo8(uint8_t dst[8])
{
    spi1_read_fifo_words(dst, 8u);
}

bool a7137_tx_feedback24_at(const uint8_t pkt[24], uint32_t target_tx_strobe_us)
{
    a7137_strobe(A7137_STROBE_STBY);
    a7137_select_id(RF_ID_CTRL);
    a7137_write_reg(0x17u, 0x10u); /* TDL=60 us unmodulated carrier lead-in for TX */
    a7137_write_reg(0x04u, 0x00u); /* Easy FIFO */
    a7137_write_fep(0x0017u);      /* 24 bytes (0x17 + 1) */
    a7137_write_reg(0x0Cu, 0x01u); /* GIO2 = WTR */
    s_rf_mode = RF_MODE_NONE;      /* FEP changed to 0x17; force restore on next RX */

    a7137_strobe(A7137_STROBE_FIFO_WR_RST);
    spi1_write_fifo_words(pkt, 24u);

    /* Wait until target_tx_strobe_us (T_adv_wtr_fall + 142 us -> preamble at ~300 us) */
    for (uint32_t guard = 0; guard < 16000u; guard++) {
        if ((int32_t)(board_micros() - target_tx_strobe_us) >= 0) {
            break;
        }
    }

    a7137_strobe(A7137_STROBE_TX);

    /* Wait for WTR high (TX active), then WTR low (TX complete, ~220 us total) */
    uint32_t t0 = board_micros();
    while (a7137_gio2_read() == 0u) {
        if ((board_micros() - t0) > 120u) {
            break;
        }
    }
    bool ok = true;
    while (a7137_gio2_read() != 0u) {
        if ((board_micros() - t0) > 450u) {
            a7137_strobe(A7137_STROBE_STBY);
            ok = false;
            break;
        }
    }
    a7137_write_reg(0x17u, 0x08u); /* Restore fast RX turnaround (TDL=40 us) */
    return ok;
}

static void a7137_kick_rx_fpf(void)
{
    a7137_strobe(A7137_STROBE_STBY);
    a7137_write_reg(0x0Cu, 0x35u); /* GIO2 = FPF (1101b), active high */
    a7137_strobe(A7137_STROBE_FIFO_WR_RST);
    a7137_strobe(A7137_STROBE_FIFO_RD_RST);
    a7137_strobe(A7137_STROBE_RX);
    a7137_fpf_clear();
}

void a7137_start_rx_audio208(void)
{
    a7137_strobe(A7137_STROBE_STBY);
    a7137_select_id(RF_ID_AUDIO);
    if (s_rf_mode != RF_MODE_AUDIO208) {
        a7137_write_fep(0x00CFu);      /* 208 bytes (207 + 1) */
        a7137_write_reg(0x04u, 0xC0u); /* FPM=11b (48-byte FPF threshold), PSA=0 */
        s_rf_mode = RF_MODE_AUDIO208;
    }
    a7137_kick_rx_fpf();
}

void a7137_rearm_rx_audio208(void)
{
    if (s_rf_mode != RF_MODE_AUDIO208 || s_rf_id != RF_ID_AUDIO) {
        a7137_start_rx_audio208();
        return;
    }
    a7137_kick_rx_fpf();
}

bool a7137_drain_rx_audio208(uint8_t dst[208], bool fast_rearm)
{
    /* Segment 0 (bytes 0..47): caller already observed a7137_fpf_ready() */
    spi1_read_fifo_words(&dst[0], 48u);
    a7137_fpf_clear();

    /* Segments 1..3 (bytes 48..191): wait for hardware-latched FPF on each 48-byte boundary */
    for (uint32_t seg = 1u; seg < 4u; seg++) {
        uint32_t t0 = board_micros();
        while (!a7137_fpf_ready()) {
            if ((board_micros() - t0) > 360u) {
                a7137_strobe(A7137_STROBE_STBY);
                return false;
            }
        }
        spi1_read_fifo_words(&dst[seg * 48u], 48u);
        a7137_fpf_clear();
    }

    /* Final 16 bytes (bytes 192..207): switch GIO2 to WTR and wait for WTR == 0 */
    a7137_write_reg(0x0Cu, 0x01u);
    uint32_t t0 = board_micros();
    while (a7137_gio2_read() != 0u) {
        if ((board_micros() - t0) > 200u) {
            a7137_strobe(A7137_STROBE_STBY);
            return false;
        }
    }
    spi1_read_fifo_words(&dst[192], 16u);

    if (fast_rearm) {
        a7137_kick_rx_fpf();
    }
    return true;
}

const a7137_diag_t *a7137_get_diag(void)
{
    return &s_diag;
}
