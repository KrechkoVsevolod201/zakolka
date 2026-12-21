#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define ZK_LCD_W 240
#define ZK_LCD_H 240

typedef struct {
    int pin_sclk;   /* SPI SCK  */
    int pin_mosi;   /* SPI MOSI */
    int pin_cs;     /* chip select */
    int pin_dc;     /* data/command */
    int pin_rst;    /* сброс дисплея */
    int pin_bl;     /* подсветка (PWM), -1 если нет */
    int spi_hz;     /* частота SPI, Гц */
    bool invert;    /* инверсия цветов (типовой IPS GC9A01 — true) */
} zk_display_cfg_t;

/* Инициализация шины SPI, панели GC9A01 и подсветки. 0 == ESP_OK */
esp_err_t zk_display_init(const zk_display_cfg_t *cfg);

/* Яркость подсветки: duty 0.0..1.0 */
void zk_display_set_backlight(float duty);

/* Отправить n строк RGB565 на всю ширину, начиная с y0 (блокирующая, DMA) */
esp_err_t zk_display_push_lines(int y0, int n, const uint16_t *buf);

/* Отправить окно RGB565: колонки x0..x0+w-1, строки y0..y0+h-1 */
esp_err_t zk_display_push_window(int x0, int y0, int w, int h, const uint16_t *buf);
