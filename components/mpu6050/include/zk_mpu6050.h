#pragma once

#include <stdbool.h>

#define ZK_MPU_ADDR_GND 0x68   /* AD0 -> GND */

/* Инициализация I2C-шины и MPU-6050/совместимого клона (DLPF ~44 Гц, ±2g, 200 Гц).
 * Возвращает 0 при успехе, -1 ошибка I2C/нет ответа.
 * Чужой WHO_AM_I (клоны MPU-6500/ICM) — не ошибка, регистры совместимы. */
int zk_mpu_init(int pin_sda, int pin_scl);

/* Последнее измерение, в g. false — ошибка шины (значения не трогать). */
bool zk_mpu_read_accel_g(float *ax, float *ay, float *az);
