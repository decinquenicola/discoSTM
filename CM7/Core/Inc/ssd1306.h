/*
 * ssd1306.h - driver minimale SSD1306 (I2C) con trasferimento non bloccante
 * e primitive grafiche su framebuffer da 1 bit/pixel.
 */
#ifndef SSD1306_DRV_H
#define SSD1306_DRV_H

#include "main.h"
#include <stdint.h>

#define OLED_W 128
#define OLED_H 64            /* metti 32 se il tuo modulo è 128x32 */
#define OLED_FB_SIZE (OLED_W * OLED_H / 8)

int  ssd1306_init(I2C_HandleTypeDef *hi2c);     /* 0 = ok, <0 = display non trovato */
int  ssd1306_is_busy(void);
int  ssd1306_flush_async(const uint8_t *fb);    /* 0 = trasferimento avviato */
void ssd1306_set_contrast(uint8_t c);

void gfx_clear(uint8_t *fb);
void gfx_pixel(uint8_t *fb, int x, int y);
void gfx_hline(uint8_t *fb, int x, int y, int w);
void gfx_vline(uint8_t *fb, int x, int y, int h);
void gfx_fill_rect(uint8_t *fb, int x, int y, int w, int h);
void gfx_line(uint8_t *fb, int x0, int y0, int x1, int y1);
void gfx_circle(uint8_t *fb, int cx, int cy, int r);
void gfx_fill_circle(uint8_t *fb, int cx, int cy, int r);
void gfx_invert(uint8_t *fb);

#endif
