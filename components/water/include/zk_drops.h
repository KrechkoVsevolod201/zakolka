#pragma once

#include <stdbool.h>
#include "zk_water.h"

/*
 * Капельки — баллистические частицы над водой (чистая математика).
 * При сильной тряске (рывок ускорения, g/с) из поверхности выпрыгивают
 * капли: летят по параболе в гравитации экрана (ax, ay)*G_PX, при
 * возврате в воду гибнут и оставляют воронку-всплеск в волновом поле.
 * Рендер — в main: маленькие окна поверх воды/воздуха.
 */

#define ZK_DROP_MAX  24     /* одновременно живых капель */

typedef struct {
    float x, y;      /* экранные px */
    float vx, vy;    /* px/с */
    float r;         /* радиус, px */
    float life;      /* остаток жизни, с */
    bool used;
    /* рендер-книга main: последняя отрисованная позиция (для стирания) */
    float px, py;
    bool drawn;
} zk_drop_t;

typedef struct {
    zk_drop_t d[ZK_DROP_MAX];
    uint32_t rng;    /* LCG — детерминированно, тестируется на ПК */
    float cool;      /* пауза между спавнами, с */
} zk_drops_t;

void zk_drops_reset(zk_drops_t *s);

/* Шаг: спавн при тряске (w->jerk/dt выше порога), баллистика, гибель
 * при возврате в воду (в w->h добавляется воронка) или за краем экрана.
 * (ax, ay) — гравитация в g, dt — секунды. */
void zk_drops_step(zk_drops_t *s, zk_water_t *w, float ax, float ay, float dt);

/* Сколько капель сейчас в полёте (для лога) */
int zk_drops_active(const zk_drops_t *s);
