#include <stdarg.h>
#include "board.h"

static uint8_t s_clock_profile = CLOCK_PROFILE_30M72_3M072;
static uint32_t s_hclk_hz = 30720000u;
static uint32_t s_mclk_hz = 3072000u;
static uint16_t s_p2_p1_continuity = 0u;

static uint32_t s_last_hw24 = 0u;
static uint32_t s_us32 = 0u;

/* 256-byte non-blocking UART0 TX ring buffer */
static uint8_t s_uart_tx[256];
static uint8_t s_uart_head = 0u;
static uint8_t s_uart_tail = 0u;

static void wait_clk_ready(uint32_t mask)
{
    /* Bounded wait so hardware fault or emulator never deadlocks */
    for (volatile uint32_t guard = 0; guard < 250000u; guard++) {
        if ((CLK->CLKSTATUS & mask) == mask) {
            return;
        }
    }
}

/* Probe whether any of Wisvation's PWM pins P2.0/P2.3/P2.7 are tied on the module PCB
 * to P1.4..P1.7, using quasi-bidirectional open-drain pull-downs before enabling push-pull outputs. */
static uint16_t probe_p2_p1_continuity(void)
{
    static const uint8_t masks[3] = {1u << 0, 1u << 3, 1u << 7};
    uint16_t mask = 0u;

    P1->PMD |= 0xFF00u; /* P1.4..P1.7 quasi-bidirectional */
    P1->DOUT |= 0xF0u;
    P2->PMD |= (3u << 0) | (3u << 6) | (3u << 14);
    P2->DOUT |= 0x89u;
    for (volatile uint32_t d = 0; d < 24u; d++) { __NOP(); }

    uint32_t base_p1 = (P1->PIN >> 4) & 0x0Fu;
    for (uint32_t i = 0u; i < 3u; i++) {
        P2->DOUT &= ~masks[i];
        for (volatile uint32_t d = 0; d < 24u; d++) { __NOP(); }
        uint32_t pulled = (base_p1 & ~((P1->PIN >> 4) & 0x0Fu)) & 0x0Fu;
        mask |= (uint16_t)(pulled << (i * 4u));
        P2->DOUT |= masks[i];
    }
    /* Leave P2.0, P2.3, P2.7 as high-impedance inputs */
    P2->PMD &= ~((3u << 0) | (3u << 6) | (3u << 14));
    return mask;
}

/* Start PWM2 (MCLK on P4.2), PWM3 (8.000 kHz LRCK on P2.3 -> P1.4), and PWM0 (internal
 * 16.000 kHz half-frame interrupt) synchronously from identical CP01 == CP23 prescalers. */
static void apply_i2s_pwma(uint8_t cp, uint16_t half_ticks)
{
    PWMA->PCR  = 0u;
    PWMA->PPR  = 0u;
    PWMA->CSR  = (4u << PWM_CSR_CSR0_Pos) |
                 (4u << PWM_CSR_CSR2_Pos) |
                 (4u << PWM_CSR_CSR3_Pos);
    /* Set CHxMOD=1 (auto-reload, edge-aligned) + CH3INV=1 BEFORE loading CMR/CNR (TRM 6.6.4.2).
     * CH3INV=1 holds LRCK idle-HIGH during the initial 62.5 us half-cycle so the very first
     * PWM0 interrupt coincides with a clean HIGH->LOW Left-channel LRCK falling edge! */
    PWMA->PCR  = PWM_PCR_CH0MOD_Msk | PWM_PCR_CH2MOD_Msk | PWM_PCR_CH3MOD_Msk | PWM_PCR_CH3INV_Msk;

    PWMA->CMR2 = 0u;
    PWMA->CNR2 = 1u;                              /* MCLK = F_pwm / 2 (50.0% duty) */

    PWMA->CMR3 = (uint32_t)(half_ticks - 1u);
    PWMA->CNR3 = (uint32_t)(2u * half_ticks - 1u);/* LRCK = 8.000 kHz (50.0% duty: 0=Left, 1=Right) */

    PWMA->CMR0 = (uint32_t)((half_ticks >> 1) - 1u);
    PWMA->CNR0 = (uint32_t)(half_ticks - 1u);     /* 16.000 kHz IRQ aligned to both LRCK edges */

    PWMA->POE  = PWM_POE_PWM2_Msk | PWM_POE_PWM3_Msk;
    PWMA->PIIR = PWM_PIIR_PWMIF0_Msk | PWM_PIIR_PWMIF2_Msk | PWM_PIIR_PWMIF3_Msk;
    PWMA->PIER = PWM_PIER_PWMIE0_Msk;

    /* Latch initial counter values while prescalers are frozen (PPR=0), then release CP01 & CP23
     * simultaneously in a single 32-bit write so PWM0, PWM2, and PWM3 lock to 0-cycle skew. */
    PWMA->PCR |= (PWM_PCR_CH0EN_Msk | PWM_PCR_CH2EN_Msk | PWM_PCR_CH3EN_Msk);
    PWMA->PPR  = ((uint32_t)cp << PWM_PPR_CP23_Pos) | ((uint32_t)cp << PWM_PPR_CP01_Pos);
}

void board_set_clock_profile(uint8_t profile)
{
    if (profile >= CLOCK_PROFILE_COUNT) {
        profile = CLOCK_PROFILE_30M72_3M072;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    SYS_UnlockReg();

    /* Park HCLK on 22.1184 MHz HIRC while reprogramming PLL & HCLK divider */
    CLK->PWRCON |= CLK_PWRCON_XTL12M_EN_Msk | CLK_PWRCON_OSC22M_EN_Msk;
    wait_clk_ready(CLK_CLKSTATUS_XTL12M_STB_Msk | CLK_CLKSTATUS_OSC22M_STB_Msk);
    CLK->CLKSEL0 = (CLK->CLKSEL0 & ~CLK_CLKSEL0_HCLK_S_Msk) | CLK_CLKSEL0_HCLK_S_HIRC;

    /* FIN=16 MHz, NR=5 (Fref=3.2 MHz), NF=48 (FCO=153.6 MHz), NO=1 (OUT_DV=0), HCLK_N=4 (/5)
     * -> HCLK = 30.720000 MHz (exact integer multiple of 8.000 kHz & ES7144S Table-1 MCLKs) */
    CLK->PLLCON = (0u << 14) | ((5u - 2u) << 9) | (48u - 2u);
    wait_clk_ready(CLK_CLKSTATUS_PLL_STB_Msk);
    CLK->CLKDIV = (CLK->CLKDIV & ~CLK_CLKDIV_HCLK_N_Msk) | 4u;
    CLK->CLKSEL0 = (CLK->CLKSEL0 & ~CLK_CLKSEL0_HCLK_S_Msk) | CLK_CLKSEL0_HCLK_S_PLL;

    s_hclk_hz = 30720000u;
    SystemCoreClock = 30720000u;
    CyclesPerUs = 30u;
    s_clock_profile = profile;

    uint8_t cp;
    uint16_t half_ticks;

    if (profile == CLOCK_PROFILE_30M72_5M12) {
        /* CP=2 (/3 -> 10.240 MHz): MCLK = 5.120 MHz (640x Fs), BCK = 1.536 MHz (20.83 us / 32 bits) */
        s_mclk_hz  = 5120000u;
        cp         = 2u;
        half_ticks = 640u;
    } else if (profile == CLOCK_PROFILE_30M72_1M024) {
        /* CP=14 (/15 -> 2.048 MHz): MCLK = 1.024 MHz (128x Fs), BCK = 1.536 MHz (20.83 us / 32 bits) */
        s_mclk_hz  = 1024000u;
        cp         = 14u;
        half_ticks = 128u;
    } else {
        /* Default: CP=4 (/5 -> 6.144 MHz): MCLK = 3.072 MHz (384x Fs), BCK = 1.536 MHz (MCLK/2, 20.83 us) */
        s_mclk_hz  = 3072000u;
        cp         = 4u;
        half_ticks = 384u;
    }

    SPI0->DIVIDER = 9u; /* 30.72 MHz / 20 = 1.536 MHz (32 bits in 20.83 us << 62.50 us half-frame) */
    SPI1->DIVIDER = 1u; /* 30.72 MHz / 4  = 7.680 MHz (< 10 MHz A7137 max) */
    apply_i2s_pwma(cp, half_ticks);

    if (!primask) {
        __enable_irq();
    }
}

uint8_t board_get_clock_profile(void)     { return s_clock_profile; }
uint32_t board_get_hclk_hz(void)          { return s_hclk_hz; }
uint32_t board_get_mclk_hz(void)          { return s_mclk_hz; }
uint16_t board_get_p2_p1_continuity(void) { return s_p2_p1_continuity; }

void board_init(void)
{
    SYS_UnlockReg();
    WDT->WTCR = 0u;

    /* Enable 16 MHz HXT (also feeds A7137 XO via XTAL2) + 22.1184 MHz HIRC (for UART0) */
    CLK->PWRCON |= CLK_PWRCON_XTL12M_EN_Msk | CLK_PWRCON_OSC22M_EN_Msk;
    wait_clk_ready(CLK_CLKSTATUS_XTL12M_STB_Msk | CLK_CLKSTATUS_OSC22M_STB_Msk);

    /* Enable peripheral clocks: TMR2 (1 MHz us clock), SPI0 (I2S), SPI1 (A7137),
     * UART0 (debug console), PWM01 + PWM23 (synchronized 16 kHz IRQ, MCLK, and 8 kHz LRCK). */
    CLK->APBCLK = CLK_APBCLK_TMR2_EN_Msk |
                  CLK_APBCLK_SPI0_EN_Msk |
                  CLK_APBCLK_SPI1_EN_Msk |
                  CLK_APBCLK_UART0_EN_Msk |
                  CLK_APBCLK_PWM01_EN_Msk |
                  CLK_APBCLK_PWM23_EN_Msk;

    /* Module clock sources:
     * - TMR2:  HXT  (16.000 MHz -> /16 = exact 1.000 MHz microsecond counter)
     * - UART0: HIRC (22.1184 MHz -> Mode 2 /192 = exact 115,200.0 baud regardless of HCLK)
     * - PWM01 & PWM23: HCLK (drives synchronized PWM0 IRQ, PWM2 MCLK, and PWM3 LRCK) */
    CLK->CLKSEL1 = (CLK->CLKSEL1 & ~(CLK_CLKSEL1_TMR2_S_Msk |
                                     CLK_CLKSEL1_UART_S_Msk |
                                     CLK_CLKSEL1_PWM01_S_Msk |
                                     CLK_CLKSEL1_PWM23_S_Msk)) |
                   CLK_CLKSEL1_TMR2_S_HXT |
                   CLK_CLKSEL1_UART_S_HIRC |
                   CLK_CLKSEL1_PWM01_S_HCLK |
                   CLK_CLKSEL1_PWM23_S_HCLK;
    CLK->CLKDIV &= ~CLK_CLKDIV_UART_N_Msk;

    /* Run P2 -> P1 continuity probe BEFORE driving push-pull outputs */
    SYS->P2_MFP = 0u;
    s_p2_p1_continuity = probe_p2_p1_continuity();

    /* Configure safe initial GPIO states:
     * - P0.4 (A7137 SCS) = HIGH output
     * - P0.2 / P4.4 (A7137 GIO2 candidates) = input
     * - P1.4 (I2S LRCK, shorted on PCB to P2.3/PWM3) = high-Z input
     * - P1.2 (LED) = LOW output
     * - P3.2 (PAIR KEY) = quasi-bidirectional with pull-up */
    PIN_A7137_SCS = 1u;
    gpio_set_mode(P0, 4u, GPIO_PMD_OUTPUT);
    gpio_set_mode(P0, 2u, GPIO_PMD_INPUT);
    gpio_set_mode(P4, 4u, GPIO_PMD_INPUT); /* Pin 28: P4.4 = A7137 GIO2 on WS9523DL */

    /* Keep P1.4 (Pin 47 = LRCK) as high-Z input with digital input buffer enabled,
     * because Pin 22 (P2.3 = PWM3) is shorted to Pin 47 on the WS9523DL PCB and drives LRCK! */
    P1->OFFD &= ~(1u << 20);
    gpio_set_mode(P1, 4u, GPIO_PMD_INPUT);
    PIN_STATUS_LED = 0u;
    gpio_set_mode(P1, 2u, GPIO_PMD_OUTPUT);

    PIN_PAIR_KEY = 1u;
    gpio_set_mode(P3, 2u, GPIO_PMD_QUASI);

    /* Pin-mux matching stock WS9523DL hardware (keeping P4.6/P4.7 SWD ICE enabled!):
     * - P0.5=MOSI_1, P0.6=MISO_1, P0.7=SPICLK1 (0x0000E000)
     * - P1.5=MOSI_0 (SD1), P1.7=SPICLK0 (BCK)  (0x0000A000)
     * - P2.3=PWM3 (hardware 8.000 kHz LRCK!)   (0x00000800)
     * - P3.0=RXD0, P3.1=TXD0                   (0x00000003)
     * - P4.2=PWM2 (MCLK), P4.6/4.7=ICE_CLK/DAT (0x000000C4) */
    SYS->P0_MFP = SYS_MFP_P05_MOSI_1 | SYS_MFP_P06_MISO_1 | SYS_MFP_P07_SPICLK1;
    SYS->P1_MFP = SYS_MFP_P15_MOSI_0 | SYS_MFP_P17_SPICLK0;
    SYS->P2_MFP = SYS_MFP_P23_PWM3;
    SYS->P3_MFP = SYS_MFP_P30_RXD0   | SYS_MFP_P31_TXD0;
    SYS->P4_MFP = SYS_MFP_P42_PWM2   | SYS_MFP_P46_ICE_CLK | SYS_MFP_P47_ICE_DAT;

    /* Start TIMER2 as free-running 24-bit 1.000 MHz (1 us) counter (16 MHz HXT / (15 + 1)) */
    TIMER2->TCSR = TIMER_TCSR_CRST_Msk;
    TIMER2->TCMPR = 0x00FFFFFFu;
    TIMER2->TCSR = TIMER_PERIODIC_MODE | TIMER_TCSR_TDR_EN_Msk | TIMER_TCSR_CEN_Msk | 15u;
    s_last_hw24 = TIMER2->TDR & 0x00FFFFFFu;
    s_us32 = 0u;

    /* Initialize UART0: 115,200 8N1 from 22.1184 MHz HIRC (Mode 2: 22118400 / (190 + 2) = 115200) */
    UART0->FUN_SEL = UART_FUNC_SEL_UART;
    UART0->FCR = UART_FCR_TFR_Msk | UART_FCR_RFR_Msk;
    UART0->LCR = UART_WORD_LEN_8 | UART_PARITY_NONE | UART_STOP_BIT_1;
    UART0->BAUD = UART_BAUD_MODE2 | 190u;

    /* Configure SPI0 (32-bit MSB-first Master Mode 0 for ES7144S I2S)
     * and SPI1 (8-bit MSB-first Master Mode 0 for A7137 control/FIFO) */
    SPI0->SSR = 0u;
    SPI0->CNTRL = SPI_MASTER | SPI_MODE_0 | (0u << SPI_CNTRL_TX_BIT_LEN_Pos); /* 0 => 32-bit */
    SPI1->SSR = 0u;
    SPI1->CNTRL = SPI_MASTER | SPI_MODE_0 | (8u << SPI_CNTRL_TX_BIT_LEN_Pos);

    /* Apply default 30.720 MHz HCLK + 3.072 MHz MCLK (384x Fs) profile */
    board_set_clock_profile(CLOCK_PROFILE_30M72_3M072);
}

uint32_t board_micros(void)
{
    uint32_t hw = TIMER2->TDR & 0x00FFFFFFu;
    uint32_t delta = (hw - s_last_hw24) & 0x00FFFFFFu;
    s_last_hw24 = hw;
    s_us32 += delta;
    return s_us32;
}

void board_delay_us(uint32_t us)
{
    uint32_t start = board_micros();
    uint32_t guard_max = (us + 10u) * 64u;
    for (uint32_t guard = 0; guard < guard_max; guard++) {
        if ((board_micros() - start) >= us) {
            return;
        }
    }
}

static const uint32_t s_crc32_nib[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

uint16_t wis_crc16_air(const uint8_t *air, uint32_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    uint32_t limit = n - 2u;
    for (uint32_t i = 0u; i < limit; i++) {
        uint8_t b = air[i ^ 3u];
        crc = (crc >> 4) ^ s_crc32_nib[(crc ^ b) & 0x0Fu];
        crc = (crc >> 4) ^ s_crc32_nib[(crc ^ (b >> 4)) & 0x0Fu];
    }
    return (uint16_t)crc;
}

bool wis_check_air(const uint8_t *air, uint32_t n)
{
    uint16_t expected = wis_crc16_air(air, n);
    uint16_t actual = ((uint16_t)air[n - 4u] << 8) | (uint16_t)air[n - 3u];
    return expected == actual;
}

void board_uart_poll(void)
{
    while (s_uart_tail != s_uart_head) {
        if (UART0->FSR & UART_FSR_TX_FULL_Msk) {
            break;
        }
        UART0->THR = s_uart_tx[s_uart_tail++];
    }
}

int board_uart_getc(void)
{
    if (UART0->FSR & UART_FSR_RX_EMPTY_Msk) {
        return -1;
    }
    return (int)(UART0->RBR & 0xFFu);
}

void uart_putc(char c)
{
    uint8_t next = (uint8_t)(s_uart_head + 1u);
    if (next != s_uart_tail) {
        s_uart_tx[s_uart_head] = (uint8_t)c;
        s_uart_head = next;
    }
    board_uart_poll();
}

void uart_puts(const char *s)
{
    while (*s) {
        uart_putc(*s++);
    }
}

static void uart_put_u32(uint32_t v)
{
    char buf[10];
    uint32_t i = 0u;
    do {
        buf[i++] = (char)((uint32_t)'0' + (v % 10u));
        v /= 10u;
    } while (v > 0u);
    while (i > 0u) {
        uart_putc(buf[--i]);
    }
}

static void uart_put_hex(uint32_t v, uint32_t digits)
{
    while (digits > 0u) {
        digits--;
        uint32_t d = (v >> (digits * 4u)) & 0xFu;
        uart_putc((char)(d < 10u ? ((uint32_t)'0' + d) : ((uint32_t)'A' + (d - 10u))));
    }
}

/* Supports %s, %u, %d, %x (2 hex), %h (4 hex), %X (8 hex) */
void uart_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    while (*fmt) {
        char c = *fmt++;
        if (c != '%') {
            uart_putc(c);
            continue;
        }
        char sp = *fmt++;
        if (!sp) {
            break;
        }
        if (sp == 's') {
            uart_puts(va_arg(ap, const char *));
        } else if (sp == 'u') {
            uart_put_u32(va_arg(ap, uint32_t));
        } else if (sp == 'd') {
            int32_t iv = va_arg(ap, int32_t);
            if (iv < 0) {
                uart_putc('-');
                uart_put_u32((uint32_t)(-(iv + 1)) + 1u);
            } else {
                uart_put_u32((uint32_t)iv);
            }
        } else if (sp == 'x') {
            uart_put_hex(va_arg(ap, uint32_t), 2u);
        } else if (sp == 'h') {
            uart_put_hex(va_arg(ap, uint32_t), 4u);
        } else if (sp == 'X') {
            uart_put_hex(va_arg(ap, uint32_t), 8u);
        } else {
            uart_putc(sp);
        }
    }
    va_end(ap);
}
