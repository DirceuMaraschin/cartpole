"""Exporta os imitadores treinados no Orange (.pkcls) para C, com a MESMA API de
pend_rl/firmware/pendulo_rl/politica.h -- assim entram no firmware sem mexer no .ino.

Uso:  python exportar_orange_c.py                (gera rede_b e gb6)
Requer: orange3 3.41 e scikit-learn 1.7.2 (as versões que gravaram os .pkcls)

Saída: pend_rl/firmware/imitadores/<nome>/politica.c, politica.h,
       oraculo.h (amostras do conjunto de teste + saída do Orange) e teste_imitador.c

Contrato (igual à política do PPO):
  politica_observar(x, v, psi, omega, a_ant) -> obs normalizado (mesmas escalas)
  politica_bruta(obs)  -> aceleração / A_MAX  (o firmware faz clip em [-1, 1] e x A_MAX)
O modelo do Orange trabalha em unidades físicas (x_m, v_ms, sin, cos, psidot, a_ant_ms2)
e devolve a_ms2; politica_bruta desfaz a normalização do obs, chama o modelo e divide por A_MAX.
"""
import os, pickle, sys
import numpy as np, pandas as pd

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.normpath(os.path.join(AQUI, '..'))                 # pid_pendulo/
SAIDA = os.path.join(RAIZ, 'pend_rl', 'firmware', 'imitadores')
MODELOS = {'rede_b': 'rede_b_ppo.pkcls', 'gb6': 'gb6_ppo.pkcls'}
ENTRADAS = ['x_m', 'v_ms', 'sin_psi', 'cos_psi', 'psidot_rads', 'a_ant_ms2']
# escalas: as MESMAS de politica.h da política embarcada (contrato com o firmware)
X_LIM, V_MAX, PSID_ESC, A_MAX, DT = 0.24, 0.45, 15.0, 8.0, 0.02
N_ORACULO = 400

f32 = np.float32
def cf(v):   # float32 exato em C, sem perder bits
    return f'{float(f32(v)).hex()}f' if np.isfinite(v) else '0.0f'
def arr(nome, tipo, vals, por_linha=6):
    vals = list(vals)
    linhas = [', '.join(vals[i:i + por_linha]) for i in range(0, len(vals), por_linha)]
    return f'static const {tipo} {nome}[{len(vals)}] = {{\n    ' + ',\n    '.join(linhas) + '\n};\n'

CABECALHO_H = """/* GERADO POR orange/exportar_orange_c.py -- NAO EDITAR A MAO.
 *
 * Origem : orange/modelos/{arquivo}  (Orange {ver_orange}, scikit-learn {ver_skl})
 * Modelo : {descricao}
 * Imita a politica PPO embarcada (clonagem de comportamento, ver orange/resultados_comparacao.md)
 */
#ifndef POLITICA_H
#define POLITICA_H
#ifdef __cplusplus
extern "C" {{
#endif

#define POLITICA_DIM_OBS   6
#define POLITICA_DIM_ACAO  1
#define POLITICA_OCULTA    {oculta}   /* neuronios por camada oculta; 0 = nao e rede (o .ino imprime) */
#define POLITICA_N_PARAM   {n_param}
#define POLITICA_IMITADOR  "{nome}"

/* Mesmas escalas da politica PPO -- contrato com pendulo_rl.ino e rl_bridge.py */
#define POLITICA_X_LIM       {X_LIM}f
#define POLITICA_V_MAX       {V_MAX}f
#define POLITICA_PSID_ESC    {PSID_ESC}f
#define POLITICA_A_MAX       {A_MAX}f
#define POLITICA_DT          {DT}f

/*   obs[0] =  x / X_LIM          obs[3] =  cos(psi)
 *   obs[1] =  v / V_MAX          obs[4] = -omega / PSID_ESC   (= psidot / PSID_ESC)
 *   obs[2] =  sin(psi)           obs[5] =  a_anterior / A_MAX
 */
enum {{ POL_X = 0, POL_V = 1, POL_SIN = 2, POL_COS = 3, POL_OMEGA = 4, POL_A_ANT = 5 }};

void  politica_iniciar(void);
float politica_bruta(const float obs[POLITICA_DIM_OBS]);       /* a / A_MAX, sem clip */
float politica_aceleracao(const float obs[POLITICA_DIM_OBS]);  /* clip(bruta,-1,1)*A_MAX */
void  politica_observar(float x_m, float v_ms, float psi_rad, float omega_rads,
                        float a_ant_ms2, float obs[POLITICA_DIM_OBS]);
/* Entrada fisica direta (para teste): x_m, v_ms, sin, cos, psidot, a_ant_ms2 -> a_ms2 */
float politica_modelo_fisico(const float u[6]);

#ifdef __cplusplus
}}
#endif
#endif
"""

COMUM_C = """
void politica_observar(float x_m, float v_ms, float psi_rad, float omega_rads,
                       float a_ant_ms2, float obs[POLITICA_DIM_OBS])
{
    obs[POL_X]     =  x_m / POLITICA_X_LIM;
    obs[POL_V]     =  v_ms / POLITICA_V_MAX;
    obs[POL_SIN]   =  sinf(psi_rad);
    obs[POL_COS]   =  cosf(psi_rad);
    obs[POL_OMEGA] = -omega_rads / POLITICA_PSID_ESC;
    obs[POL_A_ANT] =  a_ant_ms2 / POLITICA_A_MAX;
}

float politica_bruta(const float obs[POLITICA_DIM_OBS])
{
    /* desfaz as escalas do obs: o modelo do Orange foi treinado em unidades fisicas */
    float u[6];
    u[0] = obs[POL_X] * POLITICA_X_LIM;
    u[1] = obs[POL_V] * POLITICA_V_MAX;
    u[2] = obs[POL_SIN];
    u[3] = obs[POL_COS];
    u[4] = obs[POL_OMEGA] * POLITICA_PSID_ESC;
    u[5] = obs[POL_A_ANT] * POLITICA_A_MAX;
    return politica_modelo_fisico(u) / POLITICA_A_MAX;
}

float politica_aceleracao(const float obs[POLITICA_DIM_OBS])
{
    float y = politica_bruta(obs);
    if (y > 1.0f) y = 1.0f;
    if (y < -1.0f) y = -1.0f;
    return y * POLITICA_A_MAX;
}
"""

def exportar_rede(m, nome, info):
    s = m.skl_model
    assert s.activation == 'tanh' and s.out_activation_ == 'identity', 'esperava rede tanh com saida linear'
    off = [a.compute_value.offset for a in m.domain.attributes]
    fac = [a.compute_value.factor for a in m.domain.attributes]
    assert [a.name for a in m.domain.attributes] == ENTRADAS
    W, B = s.coefs_, s.intercepts_
    camadas = [w.shape for w in W]
    n_param = sum(w.size + b.size for w, b in zip(W, B))
    desc = ' -> '.join([str(camadas[0][0])] + [str(w.shape[1]) for w in W]) + \
           f', tanh, saida linear, normalizacao do Orange embutida; {n_param} parametros'
    c = [f'/* GERADO POR orange/exportar_orange_c.py -- NAO EDITAR A MAO. Modelo: {desc} */\n',
         '#include <math.h>\n#include <string.h>\n#include "politica.h"\n\n',
         '/* normalizacao do Orange (Normalizer): z = (u - OFF) * FAC */\n',
         arr('OFF', 'float', [cf(v) for v in off]), arr('FAC', 'float', [cf(v) for v in fac])]
    tamanhos = [camadas[0][0]] + [w.shape[1] for w in W]
    for k, (w, b) in enumerate(zip(W, B)):
        c.append(f'/* camada {k}: {w.shape[0]} -> {w.shape[1]}, W em ordem [saida][entrada] */\n')
        c.append(arr(f'W{k}_F', 'float', [cf(v) for v in w.T.ravel()], 8))
        c.append(arr(f'B{k}_F', 'float', [cf(v) for v in b], 8))
    # copia para SRAM, como a politica PPO (evita miss de cache de flash no meio da inferencia)
    for k, (w, b) in enumerate(zip(W, B)):
        c.append(f'static float W{k}[{w.size}], B{k}[{b.size}];\n')
    c.append('\nvoid politica_iniciar(void)\n{\n')
    for k in range(len(W)):
        c.append(f'    memcpy(W{k}, W{k}_F, sizeof W{k}); memcpy(B{k}, B{k}_F, sizeof B{k});\n')
    c.append('}\n\n')
    c.append('static int iniciada = 0;\n\nfloat politica_modelo_fisico(const float u[6])\n{\n'
             '    if (!iniciada) { politica_iniciar(); iniciada = 1; }\n'
             f'    float h0[{tamanhos[0]}];\n    for (int i = 0; i < {tamanhos[0]}; i++) h0[i] = (u[i] - OFF[i]) * FAC[i];\n')
    for k in range(len(W)):
        n_in, n_out = tamanhos[k], tamanhos[k + 1]
        ult = k == len(W) - 1
        c.append(f'    float h{k+1}[{n_out}];\n    for (int j = 0; j < {n_out}; j++) {{\n'
                 f'        float s = B{k}[j];\n        const float *w = &W{k}[j * {n_in}];\n'
                 f'        for (int i = 0; i < {n_in}; i++) s += w[i] * h{k}[i];\n'
                 f'        h{k+1}[j] = {"s" if ult else "tanhf(s)"};\n    }}\n')
    c.append(f'    return h{len(W)}[0];\n}}\n')
    c.append(COMUM_C)
    return ''.join(c), desc, n_param

def exportar_gb(m, nome, info):
    s = m.skl_model
    assert [a.name for a in m.domain.attributes] == ENTRADAS
    assert all(type(a.compute_value).__name__ == 'ReplaceUnknowns' for a in m.domain.attributes), \
        'GB com transformacao de entrada inesperada'
    feat, thr, esq, dir_, val = [], [], [], [], []
    raizes = []
    for est in s.estimators_:
        t = est[0].tree_
        base = len(feat); raizes.append(base)
        for n in range(t.node_count):
            folha = t.children_left[n] == -1
            feat.append(-1 if folha else int(t.feature[n]))
            # limiar em float32 arredondado PARA BAIXO: para x float32,
            # x <= thr64  <=>  x <= maior_float32_que_nao_passa_de_thr64 (idêntico ao sklearn)
            if folha:
                thr.append(0.0)
            else:
                t32 = f32(t.threshold[n])
                if float(t32) > t.threshold[n]: t32 = np.nextafter(t32, f32(-np.inf))
                thr.append(t32)
            esq.append(-1 if folha else base + int(t.children_left[n]))
            dir_.append(-1 if folha else base + int(t.children_right[n]))
            val.append(s.learning_rate * t.value[n, 0, 0] if folha else 0.0)
    n = len(feat)
    assert n < 32767, 'indices nao cabem em int16'
    init = float(s.init_.constant_.ravel()[0])
    desc = (f'Gradient Boosting, {s.n_estimators_} arvores, profundidade {s.max_depth}, '
            f'taxa {s.learning_rate} (ja aplicada nas folhas); {n} nos')
    c = [f'/* GERADO POR orange/exportar_orange_c.py -- NAO EDITAR A MAO. Modelo: {desc} */\n',
         '#include <math.h>\n#include <stdint.h>\n#include "politica.h"\n\n',
         f'#define N_ARVORES {len(raizes)}\n#define N_NOS {n}\n',
         f'static const float INIT = {cf(init)};\n',
         '/* no interno: FEAT = indice da entrada (0..5), THR = limiar, ESQ/DIR = filhos\n'
         ' * folha    : FEAT = -1, VAL = taxa * valor da folha */\n',
         arr('RAIZ', 'int16_t', [str(r) for r in raizes], 12),
         arr('FEAT', 'int8_t', [str(v) for v in feat], 20),
         arr('THR', 'float', [cf(v) for v in thr], 6),
         arr('ESQ', 'int16_t', [str(v) for v in esq], 12),
         arr('DIR', 'int16_t', [str(v) for v in dir_], 12),
         arr('VAL', 'float', [cf(v) for v in val], 6),
         '\n/* As arvores ficam em flash (~', f'{n*13//1024}', ' kB): grandes demais para copiar para a SRAM.\n'
         ' * Medir o tempo e o jitter com bench_politica.ino antes da bancada. */\n'
         'void politica_iniciar(void) { }\n\n'
         'float politica_modelo_fisico(const float u[6])\n{\n'
         '    float a = INIT;\n'
         '    for (int k = 0; k < N_ARVORES; k++) {\n'
         '        int n = RAIZ[k];\n'
         '        while (FEAT[n] >= 0) n = (u[FEAT[n]] <= THR[n]) ? ESQ[n] : DIR[n];\n'
         '        a += VAL[n];\n'
         '    }\n    return a;\n}\n',
         COMUM_C]
    return ''.join(c), desc, n

def main():
    import Orange, sklearn
    teste = pd.read_csv(os.path.join(AQUI, 'ppo_teste.csv'), skiprows=[1, 2])
    rng = np.random.default_rng(0)
    idx = np.sort(rng.choice(len(teste), N_ORACULO, replace=False))
    tab = Orange.data.Table(os.path.join(AQUI, 'ppo_teste.csv'))[idx]
    U = teste[ENTRADAS].values[idx]
    for nome, arq in MODELOS.items():
        m = pickle.load(open(os.path.join(AQUI, 'modelos', arq), 'rb'))
        info = dict(arquivo=arq, ver_orange=Orange.version.version, ver_skl=sklearn.__version__)
        if hasattr(m.skl_model, 'coefs_'):
            c, desc, npar = exportar_rede(m, nome, info); oculta = m.skl_model.coefs_[0].shape[1]
        else:
            c, desc, npar = exportar_gb(m, nome, info); oculta = 0
        pasta = os.path.join(SAIDA, nome); os.makedirs(pasta, exist_ok=True)
        open(os.path.join(pasta, 'politica.c'), 'w').write(c)
        open(os.path.join(pasta, 'politica.h'), 'w').write(CABECALHO_H.format(
            descricao=desc, n_param=npar, oculta=oculta, nome=nome, X_LIM=X_LIM, V_MAX=V_MAX,
            PSID_ESC=PSID_ESC, A_MAX=A_MAX, DT=DT, **info))
        esperado = m(tab)
        o = ['/* GERADO -- amostras de ppo_teste.csv e a saida do modelo no ORANGE (a_ms2) */\n',
             f'#define N_ORACULO {N_ORACULO}\n',
             arr('ORACULO_U', 'float', [cf(v) for v in U.ravel()], 6),
             arr('ORACULO_A', 'float', [cf(v) for v in esperado], 6)]
        open(os.path.join(pasta, 'oraculo.h'), 'w').write(''.join(o))
        open(os.path.join(pasta, 'teste_imitador.c'), 'w').write(TESTE_C)
        print(f'{nome}: {desc}\n   -> {pasta}')

TESTE_C = r"""/* Confere politica.c contra o Orange.  cc -O2 -o t teste_imitador.c politica.c -lm && ./t */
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
"""

if __name__ == '__main__':
    main()
