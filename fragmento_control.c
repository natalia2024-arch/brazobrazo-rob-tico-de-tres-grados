#include <math.h>

#define NJ   3       /* Base, Hombro, Brazo */
#define TS_S 0.01f   /* Periodo de muestreo: 10 ms */

static float Kp[NJ] = {3.0f, 3.0f, 3.0f};
static float Ki[NJ] = {0.5f, 0.5f, 0.5f};
static float Kd[NJ] = {0.0f, 0.0f, 0.0f};

static float refObj[NJ], r_n[NJ], y_n[NJ];
static float e_n1[NJ], ei[NJ];
static float polo, aFilt;

void inicializar_control(void)
{
    polo = expf(-TS_S / 0.3f);
    aFilt = 1.0f - polo;
    for (int i = 0; i < NJ; ++i) {
        refObj[i] = r_n[i] = y_n[i] = 0.0f;
        e_n1[i] = ei[i] = 0.0f;
    }
}
