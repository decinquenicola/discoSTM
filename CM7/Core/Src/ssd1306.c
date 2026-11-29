/*
 * ssd1306.c - driver SSD1306 via I2C (HAL STM32H7)
 *
 * Il frame (1024 byte) viene inviato in modalità interrupt: la CPU continua a
 * leggere la seriale e a pilotare i LED mentre il display si aggiorna.
 * Richiede in CubeMX: I2C1 Fast Mode (400 kHz) + NVIC "I2C1 event" e
 * "I2C1 error" interrupt abilitati.
 */
#include "ssd1306.h"
#include <string.h>
#include <stdlib.h>

static I2C_HandleTypeDef *s_hi2c;
static uint16_t s_addr;
static volatile uint8_t s_busy;

static HAL_StatusTypeDef cmd(const uint8_t *c, uint16_t n)
{
    /* control byte 0x00 = sequenza di comandi */
    return HAL_I2C_Mem_Write(s_hi2c, s_addr, 0x00, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)c, n, 50);
}

int ssd1306_init(I2C_HandleTypeDef *hi2c)
{
    static const uint8_t init_seq[] = {
        0xAE,                   /* display off */
        0xD5, 0x80,             /* clock divide */
        0xA8, OLED_H - 1,       /* multiplex */
        0xD3, 0x00,             /* offset */
        0x40,                   /* start line 0 */
        0x8D, 0x14,             /* charge pump ON (moduli alimentati a 3.3 V) */
        0x20, 0x00,             /* horizontal addressing mode */
        0xA1,                   /* segment remap (ruota 180° con 0xA0 + 0xC0) */
        0xC8,                   /* COM scan dec */
        0xDA, (OLED_H == 64) ? 0x12 : 0x02,
        0x81, 0xCF,             /* contrasto */
        0xD9, 0xF1,             /* precharge */
        0xDB, 0x40,             /* VCOMH */
        0xA4,                   /* segue la RAM */
        0xA6,                   /* normale (0xA7 = invertito) */
        0x2E,                   /* scroll off */
        0xAF                    /* display on */
    };

    s_hi2c = hi2c;
    HAL_Delay(50);  /* il modulo ha bisogno di un attimo dopo l'accensione */

    if (HAL_I2C_IsDeviceReady(hi2c, 0x3C << 1, 3, 20) == HAL_OK)
        s_addr = 0x3C << 1;
    else if (HAL_I2C_IsDeviceReady(hi2c, 0x3D << 1, 3, 20) == HAL_OK)
        s_addr = 0x3D << 1;
    else {
        s_hi2c = NULL;
        return -1;
    }
    if (cmd(init_seq, sizeof init_seq) != HAL_OK) {
        s_hi2c = NULL;
        return -2;
    }
    return 0;
}

int ssd1306_is_busy(void) { return s_busy; }

int ssd1306_flush_async(const uint8_t *fb)
{
    static const uint8_t window[] = { 0x21, 0, OLED_W - 1, 0x22, 0, (OLED_H / 8) - 1 };
    if (!s_hi2c || s_busy) return -1;
    if (cmd(window, sizeof window) != HAL_OK) return -2;
    s_busy = 1;
    if (HAL_I2C_Mem_Write_IT(s_hi2c, s_addr, 0x40, I2C_MEMADD_SIZE_8BIT,
                             (uint8_t *)fb, OLED_FB_SIZE) != HAL_OK) {
        s_busy = 0;
        return -3;
    }
    return 0;
}

void ssd1306_set_contrast(uint8_t c)
{
    uint8_t b[2] = { 0x81, c };
    if (s_hi2c && !s_busy) cmd(b, 2);
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == s_hi2c) s_busy = 0;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == s_hi2c) s_busy = 0;
}

/* ------------------------------------------------------------------ */
/* Grafica                                                            */
/* ------------------------------------------------------------------ */
void gfx_clear(uint8_t *fb) { memset(fb, 0, OLED_FB_SIZE); }

void gfx_pixel(uint8_t *fb, int x, int y)
{
    if ((unsigned)x < OLED_W && (unsigned)y < OLED_H)
        fb[x + (y >> 3) * OLED_W] |= (uint8_t)(1u << (y & 7));
}

void gfx_hline(uint8_t *fb, int x, int y, int w)
{
    for (int i = 0; i < w; i++) gfx_pixel(fb, x + i, y);
}

void gfx_vline(uint8_t *fb, int x, int y, int h)
{
    for (int i = 0; i < h; i++) gfx_pixel(fb, x, y + i);
}

void gfx_fill_rect(uint8_t *fb, int x, int y, int w, int h)
{
    for (int i = 0; i < w; i++) gfx_vline(fb, x + i, y, h);
}

void gfx_line(uint8_t *fb, int x0, int y0, int x1, int y1)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        gfx_pixel(fb, x0, y0);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void gfx_circle(uint8_t *fb, int cx, int cy, int r)
{
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        gfx_pixel(fb, cx + x, cy + y); gfx_pixel(fb, cx - x, cy + y);
        gfx_pixel(fb, cx + x, cy - y); gfx_pixel(fb, cx - x, cy - y);
        gfx_pixel(fb, cx + y, cy + x); gfx_pixel(fb, cx - y, cy + x);
        gfx_pixel(fb, cx + y, cy - x); gfx_pixel(fb, cx - y, cy - x);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

void gfx_fill_circle(uint8_t *fb, int cx, int cy, int r)
{
    for (int dy = -r; dy <= r; dy++)
        for (int dx = -r; dx <= r; dx++)
            if (dx * dx + dy * dy <= r * r) gfx_pixel(fb, cx + dx, cy + dy);
}

void gfx_invert(uint8_t *fb)
{
    for (int i = 0; i < OLED_FB_SIZE; i++) fb[i] ^= 0xFF;
}
