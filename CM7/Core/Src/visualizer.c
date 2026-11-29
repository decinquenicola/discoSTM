/*
 * visualizer.c - riceve i pacchetti dal PC (USART3 = ST-LINK VCP), pilota
 * 6 file di LED in PWM e disegna effetti alternati sull'OLED SSD1306.
 *
 * Protocollo (44 byte, ~60 al secondo):
 *   0xA5 0x5A | bars[32] | leds[6] | flags | level | mode | checksum
 *   flags bit0 = beat, mode 0xFF = auto, checksum = somma payload & 0xFF
 *
 * Effetti OLED: 0 barre, 1 specchio, 2 linee, 3 radiale, 4 stelle.
 * Cambio effetto: automatico (ogni 32 beat o 20 s) oppure pulsante blu B1.
 */
#include "visualizer.h"
#include "ssd1306.h"
#include <math.h>
#include <string.h>

#define N_BARS       32
#define N_LEDS       6
#define PAYLOAD_LEN  (N_BARS + N_LEDS + 3)
#define RX_RING      512
#define FRAME_MS     25        /* ~40 fps sull'OLED (limite pratico I2C 400 kHz) */
#define IDLE_MS      1000      /* nessun pacchetto da 1 s -> animazione di attesa */
#define LED_MAX      255       /* luminosità massima LED (0..255) */
#define AUTO_BEATS   32
#define AUTO_MS      20000

enum { M_BARS, M_MIRROR, M_LINES, M_RADIAL, M_STARS, M_COUNT };

typedef struct {
    uint8_t bars[N_BARS];
    uint8_t leds[N_LEDS];
    uint8_t flags, level, mode;
} packet_t;
_Static_assert(sizeof(packet_t) == PAYLOAD_LEN, "packet_t deve essere 41 byte");

/* --- periferiche --- */
static UART_HandleTypeDef *s_uart;
static TIM_HandleTypeDef  *s_tim_a, *s_tim_b;
static const uint32_t s_led_ch[N_LEDS] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4,  /* TIM1: PE9 PE11 PE13 PE14 */
    TIM_CHANNEL_3, TIM_CHANNEL_4                                  /* TIM4: PD14 PD15 */
};

/* --- ricezione --- */
static uint8_t s_rx_byte;
static uint8_t s_ring[RX_RING];
static volatile uint16_t s_head, s_tail;

/* --- stato --- */
static packet_t s_pkt;
static uint32_t s_last_rx;
static uint8_t  s_have_data, s_beat_pending, s_oled_ok;
static uint8_t  s_fb[2][OLED_FB_SIZE];
static int      s_back;
static int      s_mode;
static uint32_t s_mode_since;
static uint16_t s_beats_in_mode;
static uint8_t  s_led[N_LEDS];
static int      s_chase;
static uint32_t s_pkt_count;

/* ------------------------------------------------------------------ */
/* LED                                                                */
/* ------------------------------------------------------------------ */
static void led_write(int i, uint8_t v)
{
    TIM_HandleTypeDef *t = (i < 4) ? s_tim_a : s_tim_b;
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(t);
    uint64_t g = (uint64_t)v * v * LED_MAX / 255u;        /* gamma ~2: più naturale all'occhio */
    __HAL_TIM_SET_COMPARE(t, s_led_ch[i], (uint32_t)(g * (arr + 1) / 65025u));
}

static void leds_apply(void)
{
    for (int i = 0; i < N_LEDS; i++) led_write(i, s_led[i]);
}

static uint8_t clamp8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v); }

static void leds_from_packet(uint8_t beat)
{
    switch (s_mode) {
    case M_RADIAL:              /* VU meter: le file si accendono una dopo l'altra */
        for (int i = 0; i < N_LEDS; i++) {
            int thr = i * 255 / N_LEDS;
            s_led[i] = clamp8(((int)s_pkt.level - thr) * N_LEDS);
        }
        break;
    case M_STARS:               /* inseguimento: a ogni beat si accende la fila successiva */
        if (beat) s_led[s_chase] = 255;
        for (int i = 0; i < N_LEDS; i++) {
            uint8_t d = (uint8_t)(s_led[i] * 85 / 100);
            uint8_t base = s_pkt.leds[i] / 5;
            s_led[i] = d > base ? d : base;
        }
        break;
    default:                    /* ogni fila = una banda di frequenza */
        memcpy(s_led, s_pkt.leds, N_LEDS);
        break;
    }
    leds_apply();
}

/* ------------------------------------------------------------------ */
/* Modalità                                                           */
/* ------------------------------------------------------------------ */
static void next_mode(uint32_t now)
{
    s_mode = (s_mode + 1) % M_COUNT;
    s_mode_since = now;
    s_beats_in_mode = 0;
}

static void button_poll(uint32_t now)
{
    static uint8_t prev;
    static uint32_t t_last;
    uint8_t cur = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET;  /* B1 blu */
    if (cur && !prev && now - t_last > 200) {
        next_mode(now);
        t_last = now;
    }
    prev = cur;
}

/* ------------------------------------------------------------------ */
/* Protocollo                                                         */
/* ------------------------------------------------------------------ */
static void on_packet(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t beat = s_pkt.flags & 1;
    s_last_rx = now;
    s_have_data = 1;
    if ((++s_pkt_count % 30) == 0) HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);  /* LD1 verde: heartbeat */

    if (beat) {
        s_beat_pending = 1;
        s_beats_in_mode++;
        s_chase = (s_chase + 1) % N_LEDS;
    }
    if (s_pkt.mode < M_COUNT) {
        s_mode = s_pkt.mode;                         /* effetto imposto dal PC */
    } else if (s_beats_in_mode >= AUTO_BEATS || now - s_mode_since > AUTO_MS) {
        next_mode(now);                              /* rotazione automatica */
    }
    leds_from_packet(beat);
}

static void parse_byte(uint8_t b)
{
    static int st, idx;
    static uint8_t buf[PAYLOAD_LEN], sum;
    switch (st) {
    case 0: if (b == 0xA5) st = 1; break;
    case 1:
        if (b == 0x5A) { st = 2; idx = 0; sum = 0; }
        else st = (b == 0xA5) ? 1 : 0;
        break;
    case 2:
        buf[idx++] = b; sum += b;
        if (idx == PAYLOAD_LEN) st = 3;
        break;
    case 3:
        if (b == sum) { memcpy(&s_pkt, buf, PAYLOAD_LEN); on_packet(); }
        st = 0;
        break;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_uart) return;
    uint16_t next = (uint16_t)((s_head + 1) % RX_RING);
    if (next != s_tail) { s_ring[s_head] = s_rx_byte; s_head = next; }
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_uart) return;
    HAL_UART_Receive_IT(huart, &s_rx_byte, 1);       /* overrun/rumore: riparti */
}

/* ------------------------------------------------------------------ */
/* Effetti OLED                                                       */
/* ------------------------------------------------------------------ */
static float s_cos[N_BARS], s_sin[N_BARS];

static void fx_bars(uint8_t *fb)
{
    static uint8_t peak[N_BARS], hold[N_BARS];
    for (int i = 0; i < N_BARS; i++) {
        int h = s_pkt.bars[i] * OLED_H / 256;
        int x = i * (OLED_W / N_BARS);
        gfx_fill_rect(fb, x, OLED_H - h, (OLED_W / N_BARS) - 1, h);
        if (h >= peak[i]) { peak[i] = (uint8_t)h; hold[i] = 12; }
        else if (hold[i]) hold[i]--;
        else if (peak[i]) peak[i]--;
        if (peak[i]) gfx_hline(fb, x, OLED_H - 1 - peak[i], (OLED_W / N_BARS) - 1);
    }
}

static void fx_mirror(uint8_t *fb)
{
    /* farfalla: bassi al centro, acuti ai lati, simmetrico in verticale */
    int cy = OLED_H / 2;
    for (int k = 0; k < 16; k++) {
        int v = (s_pkt.bars[2 * k] + s_pkt.bars[2 * k + 1]) / 2;
        int h = v * (OLED_H / 2) / 256;
        gfx_fill_rect(fb, 61 - 4 * k, cy - h, 3, 2 * h);
        gfx_fill_rect(fb, 64 + 4 * k, cy - h, 3, 2 * h);
    }
    for (int x = 0; x < OLED_W; x += 2) gfx_pixel(fb, x, cy);
}

static void fx_lines(uint8_t *fb)
{
    int px = 0, py = OLED_H - 1;
    for (int i = 0; i < N_BARS; i++) {
        int x = i * (OLED_W - 1) / (N_BARS - 1);
        int y = OLED_H - 2 - s_pkt.bars[i] * (OLED_H - 3) / 255;
        if (i) gfx_line(fb, px, py, x, y);
        for (int yy = y + 2; yy < OLED_H; yy += 2) gfx_pixel(fb, x, yy);  /* riempimento tratteggiato */
        gfx_fill_rect(fb, x - 1, y - 1, 2, 2);
        px = x; py = y;
    }
}

static void fx_radial(uint8_t *fb, uint8_t beat)
{
    static int flash;
    int cx = OLED_W / 2, cy = OLED_H / 2;
    int r0 = 6 + s_pkt.leds[1] * 8 / 255;          /* raggio pulsa coi bassi */
    if (beat) flash = 3;
    if (flash) { gfx_fill_circle(fb, cx, cy, r0 - 2); flash--; }
    gfx_circle(fb, cx, cy, r0);
    for (int i = 0; i < N_BARS; i++) {
        float len = (float)(r0 + 2) + s_pkt.bars[i] * 22.0f / 255.0f;
        int x0 = cx + (int)(s_cos[i] * (r0 + 2)), y0 = cy + (int)(s_sin[i] * (r0 + 2));
        int x1 = cx + (int)(s_cos[i] * len),      y1 = cy + (int)(s_sin[i] * len);
        gfx_line(fb, x0, y0, x1, y1);
    }
}

static uint32_t s_rng = 0x12345678u;
static uint32_t xorshift(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
static float frand(void) { return (float)(xorshift() >> 8) * (2.0f / 16777216.0f) - 1.0f; }

#define N_STARS 48
static struct { float x, y, z; } s_star[N_STARS];

static void fx_stars(uint8_t *fb, uint8_t beat)
{
    static int boost;
    if (beat) boost = 6;
    float speed = 0.008f + s_pkt.level * (0.035f / 255.0f) + (boost ? 0.04f : 0.0f);
    if (boost) boost--;
    for (int i = 0; i < N_STARS; i++) {
        s_star[i].z -= speed;
        int sx = OLED_W / 2 + (int)(s_star[i].x / s_star[i].z * 64.0f);
        int sy = OLED_H / 2 + (int)(s_star[i].y / s_star[i].z * 32.0f);
        if (s_star[i].z <= 0.05f || sx < 0 || sx >= OLED_W || sy < 0 || sy >= OLED_H) {
            s_star[i].x = frand(); s_star[i].y = frand(); s_star[i].z = 1.0f;
            continue;
        }
        if (s_star[i].z < 0.35f) gfx_fill_rect(fb, sx, sy, 2, 2);
        else gfx_pixel(fb, sx, sy);
    }
    /* mini VU in basso */
    gfx_hline(fb, 0, OLED_H - 1, s_pkt.level * OLED_W / 256);
    if (beat) gfx_invert(fb);   /* flash di un frame sul beat */
}

static void fx_idle(uint8_t *fb, uint32_t now)
{
    /* onda che scorre */
    for (int x = 0; x < OLED_W; x++) {
        int y = OLED_H / 2 + (int)(sinf(x * 0.09f + now * 0.004f) * 10.0f
                                   * sinf(now * 0.0007f));
        gfx_pixel(fb, x, y);
    }
    /* LED "Supercar": una fila tenue che rimbalza */
    int p = (int)((now / 120) % (2 * N_LEDS - 2));
    if (p >= N_LEDS) p = 2 * N_LEDS - 2 - p;
    for (int i = 0; i < N_LEDS; i++) s_led[i] = (i == p) ? 90 : (uint8_t)(s_led[i] / 2);
    leds_apply();
}

/* ------------------------------------------------------------------ */
/* API                                                                */
/* ------------------------------------------------------------------ */
void vis_init(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c,
              TIM_HandleTypeDef *htim_a, TIM_HandleTypeDef *htim_b)
{
    s_uart = huart; s_tim_a = htim_a; s_tim_b = htim_b;
    s_pkt.mode = 0xFF;

    for (int i = 0; i < N_LEDS; i++) {
        HAL_TIM_PWM_Start(i < 4 ? s_tim_a : s_tim_b, s_led_ch[i]);
        led_write(i, 0);
    }
    for (int i = 0; i < N_BARS; i++) {
        float a = i * 6.2831853f / N_BARS - 1.5707963f;
        s_cos[i] = cosf(a); s_sin[i] = sinf(a);
    }
    for (int i = 0; i < N_STARS; i++) {
        s_star[i].x = frand(); s_star[i].y = frand(); s_star[i].z = 0.1f + 0.9f * (frand() + 1.0f) / 2.0f;
    }

    s_oled_ok = (ssd1306_init(hi2c) == 0);
    HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1);
}

void vis_task(void)
{
    static uint32_t last_frame;
    uint32_t now = HAL_GetTick();

    while (s_tail != s_head) {
        uint8_t b = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1) % RX_RING);
        parse_byte(b);
    }
    button_poll(now);

    if (now - last_frame < FRAME_MS) return;
    if (s_oled_ok && ssd1306_is_busy()) return;
    last_frame = now;

    int idle = !s_have_data || (now - s_last_rx > IDLE_MS);

    if (!s_oled_ok) {                       /* display non trovato: lampeggia LD3 rosso */
        if ((now / 250) % 2) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        else HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        if (idle) { static uint8_t dummy[OLED_FB_SIZE]; fx_idle(dummy, now); }
        return;
    }

    uint8_t *fb = s_fb[s_back];
    gfx_clear(fb);
    if (idle) {
        fx_idle(fb, now);
    } else {
        uint8_t beat = s_beat_pending;
        s_beat_pending = 0;
        switch (s_mode) {
        case M_BARS:   fx_bars(fb);         break;
        case M_MIRROR: fx_mirror(fb);       break;
        case M_LINES:  fx_lines(fb);        break;
        case M_RADIAL: fx_radial(fb, beat); break;
        case M_STARS:  fx_stars(fb, beat);  break;
        }
    }
    if (ssd1306_flush_async(fb) == 0) s_back ^= 1;
}
