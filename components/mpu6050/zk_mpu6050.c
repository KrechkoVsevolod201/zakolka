/*
 * GY-521 MPU-6050, I2C, новый драйвер driver/i2c_master.h (ревизия 2, §4).
 * Для воды v1 достаточно акселерометра; гиро — на этап всплесков (v2).
 */

#include "zk_mpu6050.h"

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

static const char *TAG = "zk_mpu6050";

#define MPU_ADDR        ZK_MPU_ADDR_GND
#define REG_ACCEL_XOUT  0x3B
#define REG_PWR_MGMT_1  0x6B
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_ACCEL_CFG   0x1C
#define REG_WHO_AM_I    0x75

#define TIMEOUT_TICKS   100      /* ~100 мс при тике 1 кГц */

static esp_err_t wr8(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, 2, TIMEOUT_TICKS);
}

/* Скан шины: печатает все адреса, откуда пришёл ACK — диагностика монтажа */
static void scan_bus(void)
{
    int found = 0;
    for (uint16_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(s_bus, addr, 10) == ESP_OK) {
            ESP_LOGW(TAG, "SCAN: устройство по адресу 0x%02X", addr);
            found++;
        }
    }
    if (!found) {
        ESP_LOGE(TAG, "SCAN: на шине НИКТО не отвечает — проверь VCC/GND GY-521 "
                 "и провода SDA(21)/SCL(22), возможен обмен SDA<->SCL");
    }
}

int zk_mpu_init(int pin_sda, int pin_scl)
{
    /* Тест линий ДО создания шины: если GY-521 запитан, его подтяжки
     * (2.2к на VCC) держат обе линии в "1". Уровень "0" = жила не туда /
     * нет питания / короткое на землю. */
    {
        gpio_config_t io = {
            .pin_bit_mask = (1ULL << pin_sda) | (1ULL << pin_scl),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&io);
        int sda_l = gpio_get_level(pin_sda);
        int scl_l = gpio_get_level(pin_scl);
        ESP_LOGW(TAG, "PROBE: SDA(%d)=%d, SCL(%d)=%d — от запитанного GY-521 ждём 1 и 1",
                 pin_sda, sda_l, pin_scl, scl_l);
        if (sda_l == 0 && scl_l == 0) {
            ESP_LOGE(TAG, "PROBE: обе линии на земле -> нет питания модуля "
                     "(VCC/GND?) или обе жилы не туда");
        } else if (sda_l == 0 || scl_l == 0) {
            ESP_LOGE(TAG, "PROBE: линия прижата к земле -> смотри жилу этой "
                     "линии (КЗ или пин не тот)");
        } else {
            ESP_LOGI(TAG, "PROBE: подтяжки есть, модуль запитан");
        }
        gpio_reset_pin(pin_sda);
        gpio_reset_pin(pin_scl);
    }

    /* Шина I2C, внутренние подтяжки не нужны: на GY-521 стоит 4.7к на плату */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,                    /* любой свободный порт */
        .sda_io_num = pin_sda,
        .scl_io_num = pin_scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus: %s", esp_err_to_name(err));
        return -1;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = 400000,            /* GY-521 держит 400 кГц */
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_master_bus_add_dev: %s", esp_err_to_name(err));
        return -1;
    }

    /* Проверяем, что на шине действительно MPU-6050 */
    uint8_t reg = REG_WHO_AM_I, id = 0;
    if (i2c_master_transmit(s_dev, &reg, 1, TIMEOUT_TICKS) != ESP_OK ||
        i2c_master_receive(s_dev, &id, 1, TIMEOUT_TICKS) != ESP_OK) {
        ESP_LOGE(TAG, "MPU-6050 не отвечает по I2C (SDA=%d SCL=%d)",
                 pin_sda, pin_scl);
        scan_bus();
        return -1;
    }
    if (id != 0x68) {
        /* Клоны GY-521 часто несут не MPU-6050, а совместимые чипы:
         * 0x70 (MPU-6500), 0x71 (MPU-9250), 0x73 (MPU-9255), 0x74 и др.
         * Регистровая карта акселерометра у семейства общая (0x3B, ±2g =
         * 16384 LSB/g), продолжаем: живое чтение в цикле подтвердит. */
        ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (не 0x68): похоже, совместимый клон "
                 "MPU-6500/ICM. Регистры общие, продолжаю.", id);
    }

    /* Пробуждаем и настраиваем */
    if (wr8(REG_PWR_MGMT_1, 0x00) != ESP_OK) return -1;  /* выход из сна */
    if (wr8(REG_CONFIG, 0x03) != ESP_OK)     return -1;  /* DLPF ~44 Гц */
    if (wr8(REG_SMPLRT_DIV, 4) != ESP_OK)     return -1;  /* 200 Гц */
    if (wr8(REG_ACCEL_CFG, 0x00) != ESP_OK)   return -1;  /* ±2g */

    ESP_LOGI(TAG, "MPU-6050 OK (0x68), DLPF 44 Гц, ±2g, 200 Гц");
    return 0;
}

bool zk_mpu_read_accel_g(float *ax, float *ay, float *az)
{
    if (!s_dev) return false;

    const uint8_t reg = REG_ACCEL_XOUT;
    uint8_t d[6];
    if (i2c_master_transmit(s_dev, &reg, 1, TIMEOUT_TICKS) != ESP_OK) return false;
    if (i2c_master_receive(s_dev, d, 6, TIMEOUT_TICKS) != ESP_OK) return false;

    int16_t x = (int16_t)((d[0] << 8) | d[1]);
    int16_t y = (int16_t)((d[2] << 8) | d[3]);
    int16_t z = (int16_t)((d[4] << 8) | d[5]);

    const float lsb_per_g = 16384.0f;      /* ±2g */
    *ax = x / lsb_per_g;
    *ay = y / lsb_per_g;
    *az = z / lsb_per_g;
    return true;
}
