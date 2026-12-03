"""Gera tabelas para o Orange a partir dos logs de bancada (clonagem de comportamento).

Entrada  (_brutos/, recuperados do histórico do git):
  PID : pid_01, swing_01, swing_02   (100 Hz, laço do PID a 1 kHz)
  PPO : et3_solto, et3_02, et3_longo, et3_01   (50 Hz, agente completo embarcado, flags=164)
        sw_01, sw_02, sw_03                    (50 Hz, MESMO agente rodando pela ponte no PC;
        conferido: politica.c sobre os estados gravados reproduz a ação com erro mediano 0,000)
Saída: pid_treino/pid_teste/ppo_treino/ppo_teste.csv com cabeçalho de 3 linhas do Orange
  linha 1 nomes | linha 2 tipo | linha 3 papel (class = alvo, meta = só informativo)

Atributos iguais para os dois controladores:
  x_m, v_ms, sin_psi, cos_psi, psidot_rads, a_ant_ms2   ->  alvo a_ms2
  psi = 0 com a haste em pé; psidot = -omega nos DOIS logs (conferido: corr -0,999 no swing-up);
  a_ant = ação do registro anterior.
"""
import numpy as np, pandas as pd
A_MAX = 8.0
LIM_EQ = np.radians(20)      # mesma fronteira do supervisor: |psi|<20° = equilíbrio

def wrap(a): return (a + np.pi) % (2*np.pi) - np.pi

def pid(nome):
    d = pd.read_csv(f'_brutos/{nome}.csv', comment='#')
    d = d[d.modo.isin([3, 4])].copy()                # 3 = swing-up, 4 = equilíbrio
    psi = wrap(np.pi - d.phi_rad)
    out = pd.DataFrame(dict(x_m=d.x_m, v_ms=d.v_ms, sin_psi=np.sin(psi), cos_psi=np.cos(psi),
                            psidot_rads=-d.omega_rads, a_ant_ms2=d.a_ms2.shift(1), a_ms2=d.a_ms2,
                            fase=np.where(d.modo == 4, 'equilibrio', 'swingup'),
                            psi_graus=np.degrees(psi), ensaio=nome, t_s=d.t_s))
    return out.dropna()

def ppo(nome):
    d = pd.read_csv(f'_brutos/{nome}.csv')
    d = d[d['flags'] == 164]                             # agente completo no comando
    psi = wrap(np.radians(d.psi_graus))
    a = np.clip(d.bruta_placa, -1, 1) * A_MAX         # mesma conversão do firmware
    out = pd.DataFrame(dict(x_m=d.x_mm/1000, v_ms=d.v_ms, sin_psi=np.sin(psi), cos_psi=np.cos(psi),
                            psidot_rads=-d.omega_rads, a_ant_ms2=a.shift(1), a_ms2=a,
                            fase=np.where(np.abs(psi) < LIM_EQ, 'equilibrio', 'swingup'),
                            psi_graus=np.degrees(psi), ensaio=nome, t_s=d.t_s))
    return out.dropna()

def ppo_ponte(nome):
    # logs da ponte: psi_rad e psiDot_rads já na convenção do agente; a_ms2 = ação aplicada
    d = pd.read_csv(f'_brutos/{nome}.csv', comment='#')
    d = d[d['flags'] == 164]
    psi = wrap(d.psi_rad)
    out = pd.DataFrame(dict(x_m=d.x_m, v_ms=d.v_ms, sin_psi=np.sin(psi), cos_psi=np.cos(psi),
                            psidot_rads=d.psiDot_rads, a_ant_ms2=d.a_ms2.shift(1), a_ms2=d.a_ms2,
                            fase=np.where(np.abs(psi) < LIM_EQ, 'equilibrio', 'swingup'),
                            psi_graus=np.degrees(psi), ensaio=nome, t_s=d.t_s))
    return out.dropna()

TIPO  = ['continuous']*7 + ['discrete', 'continuous', 'discrete', 'continuous']
PAPEL = ['']*6 + ['class', 'meta', 'meta', 'meta', 'meta']

def salvar(df, arq):
    with open(arq, 'w') as f:
        f.write(','.join(df.columns) + '\n' + ','.join(TIPO) + '\n' + ','.join(PAPEL) + '\n')
        df.to_csv(f, header=False, index=False, float_format='%.6g')
    print(f'{arq:16s} {len(df):6d} linhas  ', df.fase.value_counts().to_dict())

# treino e teste em ENSAIOS DIFERENTES: amostras vizinhas (10-20 ms) são quase iguais,
# e sorteá-las entre treino e teste daria uma nota otimista demais.
salvar(pd.concat([pid('pid_01'), pid('swing_01')]), 'pid_treino.csv')
salvar(pid('swing_02'), 'pid_teste.csv')
salvar(pd.concat([ppo('et3_solto'), ppo('et3_longo'), ppo_ponte('sw_01')]), 'ppo_treino.csv')
salvar(pd.concat([ppo('et3_02'), ppo('et3_01'), ppo_ponte('sw_02'), ppo_ponte('sw_03')]), 'ppo_teste.csv')
