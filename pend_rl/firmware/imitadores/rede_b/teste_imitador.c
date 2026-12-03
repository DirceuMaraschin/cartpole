/* Confere politica.c contra o Orange.  cc -O2 -o t teste_imitador.c politica.c -lm && ./t */
#include <stdio.h>
#include <math.h>
#include "politica.h"
#include "oraculo.h"
int main(void)
{
    politica_iniciar();
    double max1 = 0, max2 = 0; int ruins = 0;
    for (int k = 0; k < N_ORACULO; k++) {
        const float *u = &ORACULO_U[6 * k];
        /* 1) entrada fisica direta: tem de bater com o Orange */
        float a1 = politica_modelo_fisico(u);
        double d1 = fabs(a1 - ORACULO_A[k]); if (d1 > max1) max1 = d1;
        /* 2) caminho do firmware: estado -> obs normalizado -> bruta * A_MAX */
        float psi = atan2f(u[2], u[3]);
        float obs[POLITICA_DIM_OBS];
        politica_observar(u[0], u[1], psi, -u[4], u[5], obs);
        float a2 = politica_bruta(obs) * POLITICA_A_MAX;
        double d2 = fabs(a2 - ORACULO_A[k]); if (d2 > max2) max2 = d2;
        if (d2 > 1e-3) ruins++;
    }
    printf("%s: %d amostras | entrada fisica: dif max %.3g m/s2 | caminho do firmware: dif max %.3g m/s2, %d acima de 1e-3\n",
           POLITICA_IMITADOR, N_ORACULO, max1, max2, ruins);
    return 0;
}
