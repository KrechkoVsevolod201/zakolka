#include "zk_cal.h"

#include <math.h>

#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"

static const char *TAG = "zk_cal";

#define NVS_NS      "zk_cal"
#define NVS_KEY     "rot"
#define CAL_MAGIC   0x5A43414Cu   /* "ZCAL" */
#define PI_F        3.14159265f
#define MIN_PROJ_G  0.3f          /* ниже — экран плашмя, калибровать нельзя */

typedef struct {
    uint32_t magic;
    float c, s;                   /* cos/sin угла поворота */
} cal_blob_t;

static float s_c = 1.0f, s_s = 0.0f;   /* единичный поворот */
static bool s_set = false;

void zk_cal_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        cal_blob_t b;
        size_t len = sizeof(b);
        if (nvs_get_blob(h, NVS_KEY, &b, &len) == ESP_OK &&
            len == sizeof(b) && b.magic == CAL_MAGIC) {
            s_c = b.c;
            s_s = b.s;
            s_set = true;
            ESP_LOGI(TAG, "Калибровка из NVS: поворот %.1f deg",
                     atan2f(s_s, s_c) * 180.0f / PI_F);
        }
        nvs_close(h);
    }
    if (!s_set) {
        ESP_LOGI(TAG, "Калибровки нет (единичный поворот). BOOT — зафиксировать положение");
    }
}

bool zk_cal_capture(float ax, float ay)
{
    float mag = sqrtf(ax * ax + ay * ay);
    if (mag < MIN_PROJ_G) {
        ESP_LOGW(TAG, "Экран плашмя (%.2fg < %.1fg): не калибрую, наклони экран",
                 mag, MIN_PROJ_G);
        return false;
    }

    /* Текущий угол проекции phi; хотим, чтобы он стал «вниз» = +90 deg.
     * Поворот delta = 90 - phi приводит (ax, ay) к (0, +mag). */
    float phi = atan2f(ay, ax);
    float delta = PI_F / 2.0f - phi;
    s_c = cosf(delta);
    s_s = sinf(delta);
    s_set = true;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        cal_blob_t b = { CAL_MAGIC, s_c, s_s };
        if (nvs_set_blob(h, NVS_KEY, &b, sizeof(b)) == ESP_OK) {
            nvs_commit(h);
        }
        nvs_close(h);
    }

    ESP_LOGI(TAG, "КАЛИБРОВКА: положение зафиксировано (поворот %.1f deg), в NVS",
             delta * 180.0f / PI_F);
    return true;
}

void zk_cal_apply(float ax, float ay, float *x, float *y)
{
    *x = ax * s_c - ay * s_s;
    *y = ax * s_s + ay * s_c;
}

bool zk_cal_is_set(void)
{
    return s_set;
}
