#include "zk_water.h"

#include <math.h>

/* Пружина: частота ~1.2 Гц, недодемпфированная — «бултыхание» */
#define SPRING_K   60.0f    /* 1/с^2, f = sqrt(K)/2pi ~ 1.2 Гц */
#define SPRING_C    5.0f    /* демпфер, zeta ~ 0.32 */
#define SUBSTEP_S   0.005f   /* фиксированный шаг 5 мс */
#define DEADZONE_G  0.25f    /* ниже — шум горизонтального экрана */

/* Волны (§4.1 ревизии 2): устойчивость c² <= 1, старт 0.25 */
#define WAVE_C2     0.25f    /* c = 0.5 клетки/шаг ~ 265 px/s */
#define WAVE_DAMP   0.995f   /* затухание за подшаг, tau ~ 1 с */
#define SLOSH_GAIN  0.35f    /* плескание: импульс ~ поворот n * t */
#define JERK_TH_G   0.12f    /* порог рывка цели (тряска), g за кадр */
#define JERK_AMP    8.0f     /* px всплеска на 1 g рывка */

void zk_water_reset(zk_water_t *w)
{
    w->nx = 0.0f;
    w->ny = 1.0f;      /* вода снизу */
    w->vx = 0.0f;
    w->vy = 0.0f;
    w->tx = 0.0f;
    w->ty = 1.0f;
    for (int i = 0; i < ZK_WAVE_N; i++) {
        w->h[i] = 0.0f;
        w->h_prev[i] = 0.0f;
    }
    w->hmax = 0.0f;
    w->jerk = 0.0f;
    w->ptx = 0.0f;
    w->pty = 1.0f;
    w->rng = 0x1234ABCDu;
}

/* Случайный всплеск в точке idx (отрицательный h = бугор вверх) */
static void splash(zk_water_t *w, int idx, float amp)
{
    if (idx < 1) idx = 1;
    if (idx > ZK_WAVE_N - 2) idx = ZK_WAVE_N - 2;
    w->h[idx]     -= amp;
    w->h[idx - 1] -= amp * 0.5f;
    w->h[idx + 1] -= amp * 0.5f;
}

void zk_water_step(zk_water_t *w, float tx, float ty, float dt)
{
    /* Мертвая зона: экран почти горизонтален — направление это шум */
    float m = sqrtf(tx * tx + ty * ty);
    if (m >= DEADZONE_G) {
        w->tx = tx;
        w->ty = ty;
    }

    /* Тряска: резкое изменение ускорения -> всплески в случайных точках */
    float jerk = fabsf(w->tx - w->ptx) + fabsf(w->ty - w->pty);
    w->jerk = jerk;
    w->ptx = w->tx;
    w->pty = w->ty;
    if (jerk > JERK_TH_G) {
        float amp = jerk * JERK_AMP;
        if (amp > ZK_WAVE_HMAX) amp = ZK_WAVE_HMAX;
        for (int k = 0; k < 3; k++) {
            w->rng = w->rng * 1664525u + 1013904223u;
            splash(w, (int)((w->rng >> 16) % ZK_WAVE_N), amp);
        }
    }

    /* Фиксированные подшаги, устойчивые к любому dt снаружи */
    float rem = dt;
    while (rem > 0.0f) {
        float h = rem < SUBSTEP_S ? rem : SUBSTEP_S;

        /* Пружина-демпфер по вектору (не по углу: нет скачка ±180°) */
        float onx = w->nx, ony = w->ny;
        float accx = SPRING_K * (w->tx - w->nx) - SPRING_C * w->vx;
        float accy = SPRING_K * (w->ty - w->ny) - SPRING_C * w->vy;
        w->vx += accx * h;
        w->vy += accy * h;
        w->nx += w->vx * h;
        w->ny += w->vy * h;

        /* Нормализация: уровень проходит через центр — объём не «уплывает» */
        float len = sqrtf(w->nx * w->nx + w->ny * w->ny);
        if (len > 1e-6f) {
            w->nx /= len;
            w->ny /= len;
        }

        /* Поворот «стакана» за подшаг -> плескание: вода отстаёт,
         * импульс пропорционален повороту и расстоянию вдоль поверхности */
        float dtheta = onx * w->ny - ony * w->nx;   /* ~ sin(dtheta) */
        float slosh = SLOSH_GAIN * dtheta * (h / SUBSTEP_S);

        /* Волновое уравнение, отражающие границы (h[-1]=h[0], h[N]=h[N-1]).
         * left хранит СТАРОЕ h[i-1]: обновляем на месте без третьего массива */
        float left = w->h[0];
        float sum = 0.0f;
        for (int i = 0; i < ZK_WAVE_N; i++) {
            float cur = w->h[i];
            float right = (i < ZK_WAVE_N - 1) ? w->h[i + 1] : cur;
            float lap = left + right - 2.0f * cur;
            float nh = cur + WAVE_DAMP * (cur - w->h_prev[i]) + WAVE_C2 * lap
                     + slosh * zk_wave_t(i);
            if (nh >  ZK_WAVE_HMAX) nh =  ZK_WAVE_HMAX;
            if (nh < -ZK_WAVE_HMAX) nh = -ZK_WAVE_HMAX;
            w->h_prev[i] = cur;
            w->h[i] = nh;
            sum += nh;
            left = cur;
        }

        /* Вычитаем среднее (и из h_prev — без паразитной скорости):
         * объём воды не «уплывает» (§4.1) */
        float mean = sum / ZK_WAVE_N;
        float hmax = 0.0f;
        for (int i = 0; i < ZK_WAVE_N; i++) {
            w->h[i] -= mean;
            w->h_prev[i] -= mean;
            float a = fabsf(w->h[i]);
            if (a > hmax) hmax = a;
        }
        w->hmax = hmax;

        rem -= h;
    }
}
