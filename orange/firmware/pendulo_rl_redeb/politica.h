/* GERADO POR orange/exportar_orange_c.py -- NAO EDITAR A MAO.
 *
 * Origem : orange/modelos/rede_b_ppo.pkcls  (Orange 3.41.0, scikit-learn 1.7.2)
 * Modelo : 6 -> 64 -> 64 -> 1, tanh, saida linear, normalizacao do Orange embutida; 4673 parametros
 * Imita a politica PPO embarcada (clonagem de comportamento, ver orange/resultados_comparacao.md)
 */
#ifndef POLITICA_H
#define POLITICA_H
#ifdef __cplusplus
extern "C" {
#endif

#define POLITICA_DIM_OBS   6
#define POLITICA_DIM_ACAO  1
#define POLITICA_OCULTA    64   /* neuronios por camada oculta; 0 = nao e rede (o .ino imprime) */
#define POLITICA_N_PARAM   4673
#define POLITICA_IMITADOR  "rede_b"

/* Mesmas escalas da politica PPO -- contrato com pendulo_rl.ino e rl_bridge.py */
#define POLITICA_X_LIM       0.24f
#define POLITICA_V_MAX       0.45f
#define POLITICA_PSID_ESC    15.0f
#define POLITICA_A_MAX       8.0f
#define POLITICA_DT          0.02f

/*   obs[0] =  x / X_LIM          obs[3] =  cos(psi)
 *   obs[1] =  v / V_MAX          obs[4] = -omega / PSID_ESC   (= psidot / PSID_ESC)
 *   obs[2] =  sin(psi)           obs[5] =  a_anterior / A_MAX
 */
enum { POL_X = 0, POL_V = 1, POL_SIN = 2, POL_COS = 3, POL_OMEGA = 4, POL_A_ANT = 5 };

void  politica_iniciar(void);
float politica_bruta(const float obs[POLITICA_DIM_OBS]);       /* a / A_MAX, sem clip */
float politica_aceleracao(const float obs[POLITICA_DIM_OBS]);  /* clip(bruta,-1,1)*A_MAX */
void  politica_observar(float x_m, float v_ms, float psi_rad, float omega_rads,
                        float a_ant_ms2, float obs[POLITICA_DIM_OBS]);
/* Entrada fisica direta (para teste): x_m, v_ms, sin, cos, psidot, a_ant_ms2 -> a_ms2 */
float politica_modelo_fisico(const float u[6]);

#ifdef __cplusplus
}
#endif
#endif
