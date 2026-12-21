#include "zk_drops.h"

#include <math.h>

/* Гравитация экрана: px/с^2 на 1 g. Подобрано так, чтобы капля со
 * скоростью ~200 px/с взлетала на ~50 px и падала обратно за ~1 с. */
#define G_PX        420.0f
/* Тряска-триггер: скорость рывка цели (g/с). Слабое покачивание ~1-5,
 * энергичная тряска — десятки. */
#define SHAKE_RATE  18.0f
#define COOLDOWN_S  0.12f    /* пауза между «залпами» капель */
#define MAX_PER_EVENT 6
#define LIFE_S      2.0f
#define R_MIN       1.0f
#define R_MAX       2.5f
#define SUBSTEP_S   0.02f

static float rand01(zk_drops_t *s)
{
    s->rng = s->rng * 1664525u + 1013904223u;
    return (float)(s->rng >> 8) / 16777216.0f;   /* [0, 1) */
}

/* Высота волны в точке t (линейная интерполяция по массиву h) */
static float wave_h(const zk_water_t *w, float t)
{
    float u = (t + ZK_WAVE_TMAX) * (ZK_WAVE_N - 1) / (2.0f * ZK_WAVE_TMAX);
    if (u < 0.0f) u = 0.0f;
    if (u > ZK_WAVE_N - 1.0f) u = ZK_WAVE_N - 1.0f;
    int i = (int)u;
    if (i > ZK_WAVE_N - 2) i = ZK_WAVE_N - 2;
    float f = u - i;
    return w->h[i] + (w->h[i + 1] - w->h[i]) * f;
}

void zk_drops_reset(zk_drops_t *s)
{
    for (int i = 0; i < ZK_DROP_MAX; i++) {
        s->d[i].used = false;
        s->d[i].drawn = false;
    }
    s->rng = 0xC0FFEEu;
    s->cool = 0.0f;
}

/* Залп капель из поверхности при сильной тряске */
static void spawn(zk_drops_t *s, zk_water_t *w, float rate)
{
    int n = 2 + (int)(rate / 12.0f);
    if (n > MAX_PER_EVENT) n = MAX_PER_EVENT;
    for (int k = 0; k < n; k++) {
        int slot = -1;
        for (int i = 0; i < ZK_DROP_MAX; i++)
            if (!s->d[i].used) { slot = i; break; }
        if (slot < 0) return;                       /* все заняты */

        float t = (rand01(s) * 2.0f - 1.0f) * 110.0f;   /* вдоль поверхности */
        float h = wave_h(w, t);
        /* точка на поверхности: экранные coords из (t, s=h) */
        float x = 119.0f + h * w->nx - t * w->ny;
        float y = 119.0f + h * w->ny + t * w->nx;
        if (x < 4 || x > 236 || y < 4 || y > 236) continue;

        float speed = 120.0f + fminf(rate, 60.0f) * 2.5f;
        speed *= 0.7f + rand01(s) * 0.6f;               /* разброс */
        float tang = (rand01(s) * 2.0f - 1.0f) * 60.0f; /* вдоль поверхности */

        zk_drop_t *d = &s->d[slot];
        d->x = x; d->y = y;
        /* вылет «из воды» — против n, плюс тангенциальный разброс */
        d->vx = -w->nx * speed - w->ny * tang;
        d->vy = -w->ny * speed + w->nx * tang;
        d->r = R_MIN + rand01(s) * (R_MAX - R_MIN);
        d->life = LIFE_S * (0.6f + rand01(s) * 0.4f);
        d->used = true;
        d->drawn = false;
    }
}

/* Воронка в волновом поле при падении капли обратно */
static void dent(zk_water_t *w, float t, float impact)
{
    float u = (t + ZK_WAVE_TMAX) * (ZK_WAVE_N - 1) / (2.0f * ZK_WAVE_TMAX);
    int i = (int)(u + 0.5f);
    if (i < 1) i = 1;
    if (i > ZK_WAVE_N - 2) i = ZK_WAVE_N - 2;
    float amp = 2.0f + impact * 0.012f;
    if (amp > 6.0f) amp = 6.0f;
    w->h[i] += amp;
    w->h[i - 1] += amp * 0.5f;
    w->h[i + 1] += amp * 0.5f;
    if (w->h[i] > w->hmax) w->hmax = w->h[i];   /* чтобы грязная полоса покрыла */
}

void zk_drops_step(zk_drops_t *s, zk_water_t *w, float ax, float ay, float dt)
{
    if (s->cool > 0.0f) s->cool -= dt;

    float rate = (dt > 1e-4f) ? w->jerk / dt : 0.0f;
    if (rate > SHAKE_RATE && s->cool <= 0.0f) {
        spawn(s, w, rate);
        s->cool = COOLDOWN_S;
    }

    float gx = ax * G_PX, gy = ay * G_PX;
    for (int i = 0; i < ZK_DROP_MAX; i++) {
        zk_drop_t *d = &s->d[i];
        if (!d->used) continue;

        float rem = dt;
        while (rem > 0.0f && d->used) {
            float h = rem < SUBSTEP_S ? rem : SUBSTEP_S;
            d->vx += gx * h;
            d->vy += gy * h;
            d->x += d->vx * h;
            d->y += d->vy * h;
            d->life -= h;
            rem -= h;

            /* возврат в воду? s — глубина вдоль n, t — вдоль поверхности */
            float rx = d->x - 119.0f, ry = d->y - 119.0f;
            float sv = rx * w->nx + ry * w->ny;
            float tv = -rx * w->ny + ry * w->nx;
            if (sv > wave_h(w, tv)) {
                float impact = d->vx * w->nx + d->vy * w->ny;  /* скорость в воду */
                if (impact > 0.0f) dent(w, tv, impact);
                d->used = false;
            } else if (d->life <= 0.0f ||
                       d->x < -12 || d->x > 252 || d->y < -12 || d->y > 252) {
                d->used = false;
            }
        }
    }
}

int zk_drops_active(const zk_drops_t *s)
{
    int n = 0;
    for (int i = 0; i < ZK_DROP_MAX; i++)
        if (s->d[i].used) n++;
    return n;
}
