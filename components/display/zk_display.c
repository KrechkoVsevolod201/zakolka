/*
 * GC9A01 240x240 SPI на esp_lcd (компонент espressif/esp_lcd_gc9a01).
 * Подсветка — PWM через LEDC, чтобы можно было приглушать и гасить.
 */

#include "zk_display.h"

#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_gc9a01.h"
#include "esp_check.h"

static esp_lcd_panel_handle_t s_panel = NULL;
static int s_bl_gpio = -1;

static const char *TAG = "zk_display";

#define BL_LEDC_FREQ_HZ 5000
#define BL_LEDC_TIMER   LEDC_TIMER_0
#define BL_LEDC_CH      LEDC_CHANNEL_0
#define BL_LEDC_RES     LEDC_TIMER_10_BIT

esp_err_t zk_display_init(const zk_display_cfg_t *cfg)
{
    /* Шина SPI (HSPI = SPI2_HOST) */
    const spi_bus_config_t bus_cfg = GC9A01_PANEL_BUS_SPI_CONFIG(
        cfg->pin_sclk, cfg->pin_mosi,
        ZK_LCD_W * 40 * sizeof(uint16_t));      /* макс. размер одного чанка */

    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO),
                        TAG, "spi_bus_initialize");

    /* Панельный IO: транзакции драйвера esp_lcd */
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg =
        GC9A01_PANEL_IO_SPI_CONFIG(cfg->pin_cs, cfg->pin_dc, NULL, NULL);
    io_cfg.pclk_hz = cfg->spi_hz;               /* по умолчанию в макросе ниже */

    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST,
                                                 &io_cfg, &io),
                        TAG, "esp_lcd_new_panel_io_spi");

    /* Панель GC9A01 */
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = cfg->pin_rst,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,                   /* RGB565 */
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_gc9a01(io, &panel_cfg, &s_panel),
                        TAG, "esp_lcd_new_panel_gc9a01");

    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "panel_reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "panel_init");
    esp_lcd_panel_invert_color(s_panel, cfg->invert);
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true),
                        TAG, "panel_disp_on_off");

    /* Подсветка: PWM */
    s_bl_gpio = cfg->pin_bl;
    if (s_bl_gpio >= 0) {
        const ledc_timer_config_t t = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = BL_LEDC_RES,
            .timer_num = BL_LEDC_TIMER,
            .freq_hz = BL_LEDC_FREQ_HZ,
            .clk_cfg = LEDC_AUTO_CLK,
        };
        ESP_RETURN_ON_ERROR(ledc_timer_config(&t), TAG, "ledc_timer_config");

        const ledc_channel_config_t ch = {
            .gpio_num = s_bl_gpio,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = BL_LEDC_CH,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = BL_LEDC_TIMER,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), TAG, "ledc_channel_config");
    }

    ESP_LOGI(TAG, "GC9A01 init OK: SPI %d МГц, CS=%d DC=%d RST=%d BL=%d invert=%d",
             cfg->spi_hz / 1000000, cfg->pin_cs, cfg->pin_dc,
             cfg->pin_rst, cfg->pin_bl, cfg->invert);
    return ESP_OK;
}

void zk_display_set_backlight(float duty)
{
    if (s_bl_gpio < 0) return;
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    uint32_t d = (uint32_t)(duty * ((1u << BL_LEDC_RES) - 1));
    ledc_set_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CH, d);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, BL_LEDC_CH);
}

esp_err_t zk_display_push_window(int x0, int y0, int w, int h, const uint16_t *buf)
{
    if (!s_panel) return ESP_ERR_INVALID_STATE;
    /* ВНИМАНИЕ: esp_lcd_panel_draw_bitmap ждёт ЭКСКЛЮЗИВНЫЕ x_end/y_end.
     * Передача x0+w-1 делала окно на 1 px уже буфера — каждая строка
     * съезжала на пиксель, на экране была диагональная «каша». */
    return esp_lcd_panel_draw_bitmap(s_panel, x0, y0, x0 + w, y0 + h, buf);
}

esp_err_t zk_display_push_lines(int y0, int n, const uint16_t *buf)
{
    return zk_display_push_window(0, y0, ZK_LCD_W, n, buf);
}
