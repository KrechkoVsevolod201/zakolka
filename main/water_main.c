/*
 * Заколка с «водой» — вода v2: полуплоскость + пружина + 1D-волны.
 * (docs/Zakolka_shema_i_plan_v2.md, §4.1)
 *
 * Экран круглый GC9A01 240x240, вид сбоку: «стакан» с водой.
 * Пиксель — вода, если s > h(t): s = (x-cx)*nx + (y-cy)*ny — расстояние
 * вглубь, t — координата вдоль поверхности, h — волна (zk_water).
 */

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "nvs_flash.h"

#include "zk_display.h"
#include "zk_mpu6050.h"
#include "zk_water.h"
#include "zk_drops.h"
#include "zk_cal.h"

static const char *TAG = "zakolka";

/* Пины — docs/Zakolka_shema_i_plan_v2.md, таблицы 2.1 и 2.2 */
#define PIN_LCD_SCLK   18
#define PIN_LCD_MOSI   23
#define PIN_LCD_CS     5
#define PIN_LCD_DC     16
#define PIN_LCD_RST    4
#define PIN_LCD_BL     15
#define PIN_I2C_SDA    21
#define PIN_I2C_SCL    22
/* Кнопка BOOT = GPIO0 (EN — аппаратный сброс, как кнопку не использовать).
 * Нажатие тянет GPIO0 к земле; читаем как вход с подтяжкой. */
#define PIN_BOOT       0
#define BTN_DEBOUNCE_US 40000   /* 40 мс удержания для подтверждения нажатия */

#define SPI_HZ         (20 * 1000 * 1000)   /* снижено с 40 МГц: провода-перемычки */
#define CHUNK_LINES    40
#define N_CHUNKS       (ZK_LCD_H / CHUNK_LINES)
#define MAX_BAND_ROWS  96                   /* максимум строк «грязной полосы» */
#define BAND_MARGIN    6                    /* запас по краям полосы, px */

/* Ручная подстройка знаков осей ПОВЕРХ калибровки (zk_cal). Обычно не нужна:
 * ориентацию фиксирует кнопка BOOT. Если вода после калибровки зеркалится —
 * поправить знаки здесь. */
#define MAP_X(ax, ay)  (ax)
#define MAP_Y(ax, ay)  (ay)

#define RGB565(r, g, b) ((uint16_t)((((r) >> 3) << 11) | (((g) >> 2) << 5) | ((b) >> 3)))

#define AIR_COLOR      RGB565(0, 0, 0)       /* монохром: пустота — чёрное */
#define PAL_MAX        48                    /* глубина, px, до «дна» палитры */
/* Монохром: вода сплошь белая, градиента нет — грязную полосу не нужно
 * расширять в сторону воды. Вернуть PAL_MAX, если вернётся градиент. */
#define GRAD_EXT       0

/* Капельки: маленькие окна поверх воды. Отправка асинхронная (очередь 10),
 * поэтому пул буферов по кругу: буфер переиспользуется только спустя
 * DROP_POOL отправок, когда его транзакция гарантированно завершена. */
#define DROP_BUF_SIDE  12
#define DROP_POOL      12
#define DROP_COLOR     RGB565(255, 255, 255)

static uint16_t *s_chunk[2];                  /* два DMA-буфера: 0 и 1 */
static uint16_t *s_band;                      /* DMA-буфер «грязной полосы» */
static uint16_t s_pal[PAL_MAX];                 /* палитра воды по глубине */
static int16_t s_hs[2 * ZK_WAVE_TMAX + 1];      /* поверхность h(t), px, t=-170..170 */
static char s_mode = '?';                        /* R/C/F: полоса-строки/столбцы/весь кадр */
static uint16_t *s_drop_pool[DROP_POOL];         /* DMA-буферы окон капелек */
static int s_drop_pool_i;

/* Палитра: монохром — вода сплошь белая. Механизм палитры оставлен:
 * чтобы вернуть градиент глубины, раскомментировать строки ниже. */
static void build_palette(void)
{
    for (int i = 0; i < PAL_MAX; i++) {
        s_pal[i] = RGB565(255, 255, 255);
        /* int t = i * 100 / (PAL_MAX - 1);
         * int r = 200 + (8   - 200) * t / 100;
         * int g = 235 + (50  - 235) * t / 100;
         * int b = 255 + (150 - 255) * t / 100;
         * s_pal[i] = RGB565(r, g, b); */
    }
}

/* Таблица поверхности h(t) с пиксельным шагом по t (интерполяция волны).
 * Строится раз за кадр: 341 точка, дальше рендер только смотрит в таблицу. */
static void build_surface(const zk_water_t *w)
{
    for (int k = 0; k <= 2 * ZK_WAVE_TMAX; k++) {
        /* позиция в клетках волны, 8.8 */
        int u = k * (ZK_WAVE_N - 1) * 256 / (2 * ZK_WAVE_TMAX);
        int i = u >> 8;
        if (i > ZK_WAVE_N - 2) i = ZK_WAVE_N - 2;
        int frac = u & 255;
        float hv = w->h[i] + (w->h[i + 1] - w->h[i]) * frac / 256.0f;
        s_hs[k] = (int16_t)lrintf(hv);
    }
}

/* Рендер произвольного окна: вода при s > h(t) (fixed point 8.8).
 * s и t линейны по x — считаем инкрементально, на пиксель 2 умножения. */
static void render_window(uint16_t *dst, int x0, int y0, int w, int h,
                           int nx_i, int ny_i)
{
    for (int py = y0; py < y0 + h; py++) {
        int s_row = (py - 119) * ny_i;
        int t_row = (py - 119) * nx_i;
        uint16_t *line = dst + (size_t)(py - y0) * w;
        for (int px = x0; px < x0 + w; px++) {
            int s = (((px - 119) * nx_i) + s_row) >> 8;
            int t = ((-(px - 119) * ny_i) + t_row) >> 8;
            int ti = t + ZK_WAVE_TMAX;
            if (ti < 0) ti = 0;
            if (ti > 2 * ZK_WAVE_TMAX) ti = 2 * ZK_WAVE_TMAX;
            int surf = s_hs[ti];
            if (s <= surf) {
                line[px - x0] = AIR_COLOR;
            } else {
                int idx = s - surf - 1;
                if (idx >= PAL_MAX) idx = PAL_MAX - 1;
                line[px - x0] = s_pal[idx];
            }
        }
    }
}

/* ---------- Капельки: маленькие окна поверх воды ---------- */

/* Окно вокруг (cx, cy): фон вода/воздух + белый кружок радиуса r, если fill.
 * fill=false — просто фон (стирание капли на прошлом месте). */
static void push_drop_rect(float cx, float cy, float r, bool fill,
                           int nx_i, int ny_i)
{
    int R = (int)ceilf(r) + 1;
    int x0 = (int)floorf(cx - R), y0 = (int)floorf(cy - R);
    int x1 = (int)ceilf(cx + R),  y1 = (int)ceilf(cy + R);
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > ZK_LCD_W) x1 = ZK_LCD_W;
    if (y1 > ZK_LCD_H) y1 = ZK_LCD_H;
    int w = x1 - x0, h = y1 - y0;
    if (w <= 0 || h <= 0 || w > DROP_BUF_SIDE || h > DROP_BUF_SIDE) return;

    uint16_t *buf = s_drop_pool[s_drop_pool_i];
    s_drop_pool_i = (s_drop_pool_i + 1) % DROP_POOL;
    if (!buf) return;

    render_window(buf, x0, y0, w, h, nx_i, ny_i);   /* текущий фон */
    if (fill) {
        float r2 = r * r;
        for (int py = y0; py < y1; py++) {
            float dy = py + 0.5f - cy;
            uint16_t *line = buf + (size_t)(py - y0) * w;
            for (int px = x0; px < x1; px++) {
                float dx = px + 0.5f - cx;
                if (dx * dx + dy * dy <= r2) line[px - x0] = DROP_COLOR;
            }
        }
    }
    zk_display_push_window(x0, y0, w, h, buf);
}

/* Стереть капли прошлого кадра и нарисовать живые (после рендера воды). */
static void render_drops(zk_drops_t *drops, int nx_i, int ny_i)
{
    for (int i = 0; i < ZK_DROP_MAX; i++) {          /* 1. стирание старых */
        zk_drop_t *d = &drops->d[i];
        if (d->drawn) {
            push_drop_rect(d->px, d->py, d->r, false, nx_i, ny_i);
            d->drawn = false;
        }
    }
    for (int i = 0; i < ZK_DROP_MAX; i++) {          /* 2. живые поверх */
        zk_drop_t *d = &drops->d[i];
        if (d->used) {
            push_drop_rect(d->x, d->y, d->r, true, nx_i, ny_i);
            d->px = d->x; d->py = d->y;
            d->drawn = true;
        }
    }
}

/* ---------- Отправка только изменившихся строк (§4.2 ревизии 2) ---------- */

/* Горизонтальная полоса (граница воды почти горизонтальна, |ny| >= |nx|).
 * Меняются строки между старой и новой границей (+ волны). GRAD_EXT
 * расширяет полосу в сторону воды, если есть градиент глубины (монохром: 0). */
static int water_row_band(const zk_water_t *a, const zk_water_t *b,
                          int *lo_out, int *hi_out)
{
    float ymin = ZK_LCD_H, ymax = 0;
    for (int x = 0; x < ZK_LCD_W; x++) {
        float ya = 119.5f - a->nx * (x - 119) / a->ny;   /* |ny|>=0.707 — деление безопасно */
        float yb = 119.5f - b->nx * (x - 119) / b->ny;
        if (ya < ymin) ymin = ya;
        if (ya > ymax) ymax = ya;
        if (yb < ymin) ymin = yb;
        if (yb > ymax) ymax = yb;
    }
    int lo = (int)floorf(ymin) - BAND_MARGIN;
    int hi = (int)ceilf(ymax) + BAND_MARGIN;
    /* Волны отклоняют поверхность от базовой линии на |h| <= hmax
     * (s — расстояние, |n|=1), по y это hmax/|ny| <= 1.414*hmax */
    int wave_ext = (int)ceilf(fmaxf(a->hmax, b->hmax) * 1.42f);
    lo -= wave_ext;
    hi += wave_ext;
    if (a->ny > 0 || b->ny > 0) hi += GRAD_EXT;        /* градиент уходит вниз */
    if (a->ny < 0 || b->ny < 0) lo -= GRAD_EXT;         /* ...или вверх (вверх ногами) */
    if (lo < 0) lo = 0;
    if (hi > ZK_LCD_H - 1) hi = ZK_LCD_H - 1;
    *lo_out = lo;
    *hi_out = hi;
    return hi - lo + 1;
}

/* Вертикальная полоса (граница почти вертикальна, |nx| > |ny|) — зеркало
 * горизонтального случая: меняем узкий столбец на всю высоту. */
static int water_col_band(const zk_water_t *a, const zk_water_t *b,
                          int *lo_out, int *hi_out)
{
    float xmin = ZK_LCD_W, xmax = 0;
    for (int y = 0; y < ZK_LCD_H; y++) {
        float xa = 119.5f - a->ny * (y - 119) / a->nx;  /* |nx|>0.707 — безопасно */
        float xb = 119.5f - b->ny * (y - 119) / b->nx;
        if (xa < xmin) xmin = xa;
        if (xa > xmax) xmax = xa;
        if (xb < xmin) xmin = xb;
        if (xb > xmax) xmax = xb;
    }
    int lo = (int)floorf(xmin) - BAND_MARGIN;
    int hi = (int)ceilf(xmax) + BAND_MARGIN;
    int wave_ext = (int)ceilf(fmaxf(a->hmax, b->hmax) * 1.42f);  /* волны, см. row_band */
    lo -= wave_ext;
    hi += wave_ext;
    if (a->nx > 0 || b->nx > 0) hi += GRAD_EXT;        /* вода справа от границы */
    if (a->nx < 0 || b->nx < 0) lo -= GRAD_EXT;         /* ...или слева */
    if (lo < 0) lo = 0;
    if (hi > ZK_LCD_W - 1) hi = ZK_LCD_W - 1;
    *lo_out = lo;
    *hi_out = hi;
    return hi - lo + 1;
}

/* ---------- Самотест дисплея ---------- */

static void fill_chunk(uint16_t *buf, uint16_t color)
{
    for (int i = 0; i < ZK_LCD_W * CHUNK_LINES; i++) buf[i] = color;
}

static void bars_chunk(uint16_t *buf, int y0)
{
    for (int py = 0; py < CHUNK_LINES; py++) {
        uint16_t c = (((y0 + py) / 20) & 1) ? RGB565(240, 240, 240) : RGB565(0, 0, 0);
        uint16_t *line = buf + (size_t)py * ZK_LCD_W;
        for (int px = 0; px < ZK_LCD_W; px++) line[px] = c;
    }
}

/* Красный -> зелёный -> синий -> белый -> полосы. По логу видно этап,
 * по экрану — что именно битое. Если КРАСНЫЙ показывается как ГОЛУБОЙ
 * (а белый как чёрный) — неверная инверсия, отключим .invert. */
static void display_selftest(uint16_t *buf)
{
    static const struct { uint16_t color; const char *name; } fills[] = {
        { RGB565(255, 0,   0),   "КРАСНЫЙ (голубой = инверсия!)" },
        { RGB565(0,   255, 0),   "ЗЕЛЁНЫЙ (пурпурный = инверсия)" },
        { RGB565(0,   0,   255), "СИНИЙ (жёлтый = инверсия)" },
        { RGB565(255, 255, 255), "БЕЛЫЙ (чёрный = инверсия)" },
    };
    for (int f = 0; f < 4; f++) {
        ESP_LOGI(TAG, "ТЕСТ %d/5: весь экран %s", f + 1, fills[f].name);
        fill_chunk(buf, fills[f].color);
        for (int c = 0; c < N_CHUNKS; c++) {
            zk_display_push_lines(c * CHUNK_LINES, CHUNK_LINES, buf);
        }
        vTaskDelay(pdMS_TO_TICKS(900));
    }
    ESP_LOGI(TAG, "ТЕСТ 5/5: горизонтальные полосы 20px чёрный/белый");
    for (int c = 0; c < N_CHUNKS; c++) {
        bars_chunk(buf, c * CHUNK_LINES);
        zk_display_push_lines(c * CHUNK_LINES, CHUNK_LINES, buf);
    }
    vTaskDelay(pdMS_TO_TICKS(1500));
    ESP_LOGI(TAG, "Самотест завершён, запускаю воду");
}

/* Обратная связь калибровки: мигание подсветкой (успех — 1 длинное,
 * отказ — 2 коротких). Блокирует цикл на ~0.2-0.4 с, это редкое событие. */
static void cal_feedback(bool ok)
{
    if (ok) {
        zk_display_set_backlight(0.0f);
        vTaskDelay(pdMS_TO_TICKS(150));
        zk_display_set_backlight(0.9f);
    } else {
        for (int i = 0; i < 2; i++) {
            zk_display_set_backlight(0.0f);
            vTaskDelay(pdMS_TO_TICKS(80));
            zk_display_set_backlight(0.9f);
            vTaskDelay(pdMS_TO_TICKS(80));
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Заколка с водой: старт (v2, волны + капельки + калибровка BOOT)");

    build_palette();

    /* --- NVS + калибровка ориентации --- */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        ESP_LOGW(TAG, "NVS не поднялся (%s) — калибровка не сохранится", esp_err_to_name(nvs_err));
    }
    zk_cal_load();

    /* --- Кнопка BOOT (GPIO0): вход с подтяжкой, нажатие = 0 --- */
    gpio_config_t btn = {
        .pin_bit_mask = (1ULL << PIN_BOOT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn);

    /* --- Дисплей --- */
    const zk_display_cfg_t disp_cfg = {
        .pin_sclk = PIN_LCD_SCLK,
        .pin_mosi = PIN_LCD_MOSI,
        .pin_cs   = PIN_LCD_CS,
        .pin_dc   = PIN_LCD_DC,
        .pin_rst  = PIN_LCD_RST,
        .pin_bl   = PIN_LCD_BL,
        .spi_hz   = SPI_HZ,
        .invert   = true,      /* типовой GC9A01 IPS — инверсия нужна */
    };
    esp_err_t err = zk_display_init(&disp_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Дисплей не поднялся: %s", esp_err_to_name(err));
    }
    zk_display_set_backlight(0.9f);

    /* --- Буферы чанков и полосы (DMA) --- */
    for (int i = 0; i < 2; i++) {
        s_chunk[i] = heap_caps_malloc(ZK_LCD_W * CHUNK_LINES * sizeof(uint16_t),
                                      MALLOC_CAP_DMA);
        if (!s_chunk[i]) {
            ESP_LOGE(TAG, "Нет памяти под буфер %d", i);
        }
    }
    s_band = heap_caps_malloc(ZK_LCD_W * MAX_BAND_ROWS * sizeof(uint16_t),
                              MALLOC_CAP_DMA);
    if (!s_band) {
        ESP_LOGW(TAG, "Нет памяти под полосу — работаю полными кадрами");
    }
    for (int i = 0; i < DROP_POOL; i++) {
        s_drop_pool[i] = heap_caps_malloc(DROP_BUF_SIDE * DROP_BUF_SIDE * sizeof(uint16_t),
                                          MALLOC_CAP_DMA);
    }

    /* --- Самотест дисплея (до сенсора, ~5 секунд) --- */
    if (err == ESP_OK && s_chunk[0]) {
        display_selftest(s_chunk[0]);
    }

    /* --- MPU-6050 --- */
    int mpu_err = zk_mpu_init(PIN_I2C_SDA, PIN_I2C_SCL);
    if (mpu_err != 0) {
        ESP_LOGE(TAG, "MPU-6050 НЕ ОТВЕТИЛ (err=%d): проверь провода 21/22 и питание. "
                 "Работаю без сенсора.", mpu_err);
    } else {
        ESP_LOGI(TAG, "MPU-6050 OK (0x68), DLPF 44 Гц, ±2g, 200 Гц");
    }

    /* --- Вода --- */
    /* static: структура ~1 КБ (массивы волн), на стеке main не помещается */
    static zk_water_t water;
    zk_water_reset(&water);   /* n = (0, 1): вода снизу, уровень по центру */

    /* --- Капельки (static: ~1 КБ, как и вода) --- */
    static zk_drops_t drops;
    zk_drops_reset(&drops);

    float last_ax = 0, last_ay = 0, last_az = 1.0f;
    int i2c_errors = 0;
    int64_t next_i2c_try = 0;      /* троттлинг попыток, чтобы не заваливать лог */
    bool first_frame = true;       /* первый кадр воды — целиком (после самотеста) */
    int frames = 0;
    int64_t now = esp_timer_get_time();
    int64_t last_t = now;
    int64_t last_log = now;

    /* Кнопка BOOT: антидребезг (подтверждение удержанием, один раз на нажатие) */
    bool btn_pressed = false;
    bool btn_fired = false;
    int64_t btn_t = 0;

    while (1) {
        /* 1. Читаем акселерометр (при ошибке держим прошлое значение;
         *    повторяем не чаще раза в 500 мс, чтобы не мешать рендеру) */
        float ax, ay, az;
        bool got = false;
        if (now >= next_i2c_try) {
            got = zk_mpu_read_accel_g(&ax, &ay, &az);
            if (got) {
                last_ax = ax; last_ay = ay; last_az = az;
            } else {
                i2c_errors++;
                next_i2c_try = esp_timer_get_time() + 500000;
            }
        }

        /* 1.5 Кнопка BOOT: зафиксировать текущее положение как опорное */
        {
            int64_t tb = esp_timer_get_time();
            if (gpio_get_level(PIN_BOOT) == 0) {
                if (!btn_pressed) { btn_pressed = true; btn_t = tb; }
                else if (!btn_fired && tb - btn_t >= BTN_DEBOUNCE_US) {
                    btn_fired = true;
                    cal_feedback(zk_cal_capture(last_ax, last_ay));
                }
            } else {
                btn_pressed = false;
                btn_fired = false;
            }
        }

        /* 2. Пружина воды догоняет проекцию гравитации (шаги по 5 мс).
         *    Проекция сначала поворачивается калибровкой (zk_cal). */
        now = esp_timer_get_time();
        float dt = (float)(now - last_t) / 1000000.0f;
        last_t = now;
        if (dt > 0.1f) dt = 0.1f;                 /* после лагов не пугаем пружину */
        static zk_water_t prev;   /* static: ~1 КБ, см. объявление water */
        prev = water;
        float cx, cy;
        zk_cal_apply(last_ax, last_ay, &cx, &cy);
        float mx = MAP_X(cx, cy);
        float my = MAP_Y(cx, cy);
        zk_water_step(&water, mx, my, dt);
        /* Капельки: спавн от тряски + баллистика; воронки в h до build_surface */
        zk_drops_step(&drops, &water, mx, my, dt);
        build_surface(&water);

        /* 3. Рендер: грязная полоса (строки или столбцы), иначе полный кадр */
        int nx_i = (int)(water.nx * 256.0f);
        int ny_i = (int)(water.ny * 256.0f);
        bool sent = false;
        int lo = 0, hi = 0, span = 0;
        if (!first_frame && s_band) {
            if (fabsf(water.ny) >= fabsf(water.nx)) {    /* граница горизонтальнее */
                span = water_row_band(&prev, &water, &lo, &hi);
                if (span > 0 && span <= MAX_BAND_ROWS) {
                    render_window(s_band, 0, lo, ZK_LCD_W, span, nx_i, ny_i);
                    zk_display_push_window(0, lo, ZK_LCD_W, span, s_band);
                    s_mode = 'R';
                    sent = true;
                }
            } else {                                    /* граница вертикальнее */
                span = water_col_band(&prev, &water, &lo, &hi);
                if (span > 0 && span <= MAX_BAND_ROWS) {
                    render_window(s_band, lo, 0, span, ZK_LCD_H, nx_i, ny_i);
                    zk_display_push_window(lo, 0, span, ZK_LCD_H, s_band);
                    s_mode = 'C';
                    sent = true;
                }
            }
        }
        if (!sent) {                                    /* откат: полный кадр */
            s_mode = 'F';
            for (int c = 0; c < N_CHUNKS; c++) {
                int y0 = c * CHUNK_LINES;
                render_window(s_chunk[c & 1], 0, y0, ZK_LCD_W, CHUNK_LINES, nx_i, ny_i);
                zk_display_push_lines(y0, CHUNK_LINES, s_chunk[c & 1]);
            }
        }
        /* Капельки поверх воды: стереть прошлые, нарисовать живые */
        render_drops(&drops, nx_i, ny_i);
        first_frame = false;
        frames++;

        /* 4. Журнал: FPS + состояние (видно в idf.py monitor) */
        if (now - last_log >= 2000000) {
            float fps = frames * 1000000.0f / (float)(now - last_log);
            ESP_LOGI(TAG, "fps=%.1f [%c]  ax=%.2f ay=%.2f az=%.2f  n=(%.2f, %.2f)  hmax=%.1f  drops=%d  i2c_err=%d",
                     fps, s_mode, last_ax, last_ay, last_az, water.nx, water.ny, water.hmax,
                     zk_drops_active(&drops), i2c_errors);
            frames = 0;
            last_log = now;
        }

        vTaskDelay(1);   /* уступаем такт, кормим idle/watchdog */
    }
}
