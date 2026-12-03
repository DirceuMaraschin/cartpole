#!/usr/bin/env python3
"""
Simulador do CONTROLE CLASSICO a 1 kHz, reproduzindo o laco do firmware.

Por que existe: o PIDFirmware de pendulo_env.py decide na taxa do agente
(50 Hz) e usa o KX antigo (1,5). O firmware classico roda a 1 kHz, com
swing-up por energia, captura, saida, filtro de omega, freio de parede e
integral condicional. Para comparar controladores na mesma fisica que treinou
o PPO, este arquivo reimplementa esse laco em cima das MESMAS constantes de
pendulo_env.py (L_eq, atritos, encoder, trilho).

Controladores (lei de equilibrio; todo o resto e comum):
    pid  -> firmware/classico/pendulo_pid/pendulo_pid.ino
            KP 40, KI 1, KD 5,5, KX 5,0, KV 17,5, I_MAX 0,5
    lqr  -> firmware/classico/pendulo_lqr_c3/pendulo_lqr_c3.ino (C3 padronizado)
            K = [7,0020  6,8086  40,9101  5,9791] sobre [x, v, psi, psiDot]

Uso:
    python sim_classico.py                 # varredura completa, pid e lqr
    python sim_classico.py --ctrl lqr      # so um controlador
    python sim_classico.py --n 16 --semente 7
    python sim_classico.py --inicio topo    # so o estabilizador
    python sim_classico.py --inicio centro  # firmware completo, como na bancada

Metricas identicas as de varredura.py (agente): 24 s a partir da haste
pendurada, sem empurroes; "em pe" = |psi| < 10 graus; frac_pe = fracao da
SEGUNDA metade em pe; x medido na segunda metade; bate = |x| > 0,24 m.
A diferenca de condicao inicial em relacao ao firmware real (que parte do
centro) e deliberada: e a mesma distribuicao usada para o agente.
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pendulo_env import (G, L_EQ, B_VISC, C_COUL, OM_EPS, PASSO_ENC,  # noqa: E402
                         X_LIM_FIS, MARGEM_M)

try:
    from numba import njit
except ImportError:                      # roda sem numba, so que ~50x mais lento
    def njit(*a, **k):
        return (lambda f: f) if not (a and callable(a[0])) else a[0]

# ---------------- constantes do firmware classico (pendulo_pid.ino) ----------
DT = 0.001                 # laco de 1 kHz
L_EQ_FW = 0.220            # usado SO no W0 do swing-up (parametro de sintonia)
W0_FW = np.sqrt(G / L_EQ_FW)
ALVO_EN, K_SW, A_SW_MAX, KX_SW, KV_SW = 1.10, 6.0, 4.0, 1.0, 0.1
CAPTURA, CAPTURA_VEL, SAIDA = np.radians(20.0), 5.0, np.radians(35.0)
A_BAL_MAX = 8.0
V_MAX = 18000.0 / 40000.0
A_FREIO = 8.0
X_FIM = 0.24               # mesmo criterio de "bateu" do agente
T_EP = 24.0                # = 1200 passos de 20 ms
PE = np.radians(10.0)

PID = np.array([40.0, 1.0, 5.5, 5.0, 17.5, 0.5])          # KP KI KD KX KV I_MAX
LQR = np.array([7.0020, 6.8086, 40.9101, 5.9791])         # x v psi psiDot


@njit(cache=True)
def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@njit(cache=True)
def episodio(ctrl, ganhos, psi0, om0, x0, L, b, c, ganho_a, off, atraso_ms, esc_x,
             modo0=0, x_fim=X_FIM):
    """Um episodio de 24 s. ctrl: 0 = PID, 1 = LQR. modo0: 0 = comeca no
    swing-up, 1 = comeca equilibrando. Devolve series a 50 Hz."""
    n = int(round(T_EP / DT))
    phi = np.pi - psi0
    om = om0
    x_cmd = x0            # posicao pelo contador de passos (o que o firmware ve)
    x = x0                # posicao verdadeira
    v_cmd = 0.0
    v = 0.0
    fila = np.zeros(max(1, atraso_ms + 1))
    hist = np.empty(8)
    phi_m = np.round(phi / PASSO_ENC) * PASSO_ENC - off
    for i in range(8):
        hist[i] = phi_m
    idx = 0
    om_f = 0.0
    modo = modo0          # 0 = swing-up, 1 = equilibrio
    termoI = 0.0
    out_psi = np.empty(n // 20)
    out_x = np.empty(n // 20)
    out_a = np.empty(n // 20)
    k_out = 0
    bateu = False
    for k in range(n):
        # ---- medicao (encoder quantizado + offset de zero) e filtro de omega ----
        phi_m = np.round(phi / PASSO_ENC) * PASSO_ENC - off
        bruto = (phi_m - hist[idx]) / (8 * DT)
        om_f = 0.5 * om_f + 0.5 * bruto
        hist[idx] = phi_m
        idx = (idx + 1) % 8
        psi = _wrap(np.pi - phi_m)
        psid = -om_f
        xm = x_cmd * esc_x
        # ---- controle, como em controle() do firmware ----
        a = 0.0
        calc = False
        integ_ant = termoI
        if modo == 0:
            En = 0.5 * (om_f / W0_FW) ** 2 - np.cos(phi_m)
            u = min(max(K_SW * (ALVO_EN - En), -A_SW_MAX), A_SW_MAX)
            s = om_f * np.cos(phi_m)
            sg = 1.0 if abs(om_f) < 0.2 else (1.0 if s > 0 else -1.0)
            a = -u * sg - KX_SW * xm - KV_SW * v_cmd
            if abs(psi) < CAPTURA and abs(psid) < CAPTURA_VEL:
                modo = 1
                termoI = 0.0
        else:
            if abs(psi) > SAIDA:
                modo = 0
                termoI = 0.0
            elif ctrl == 0:
                base = ganhos[0] * psi + ganhos[2] * psid + ganhos[3] * xm + ganhos[4] * v_cmd
                cand = min(max(termoI + ganhos[1] * psi * DT, -ganhos[5]), ganhos[5])
                br = base + cand
                sat = abs(br) > A_BAL_MAX
                if (not sat) or (br > A_BAL_MAX and psi < 0) or (br < -A_BAL_MAX and psi > 0):
                    termoI = cand
                a = min(max(base + termoI, -A_BAL_MAX), A_BAL_MAX)
                calc = True
            else:
                u = ganhos[0] * xm + ganhos[1] * v_cmd + ganhos[2] * psi + ganhos[3] * psid
                a = min(max(u, -A_BAL_MAX), A_BAL_MAX)
        # ---- integracao da velocidade comandada + freio de parede ----
        vb = v_cmd + a * DT
        v_cmd = min(max(vb, -V_MAX), V_MAX)
        limitou = v_cmd != vb
        dB = max(0.0, (X_LIM_FIS - x_cmd) - MARGEM_M)
        dA = max(0.0, (x_cmd + X_LIM_FIS) - MARGEM_M)
        vB = np.sqrt(2 * A_FREIO * dB)
        vA = np.sqrt(2 * A_FREIO * dA)
        if v_cmd > vB:
            v_cmd = vB
            limitou = True
        if v_cmd < -vA:
            v_cmd = -vA
            limitou = True
        if calc and limitou:
            termoI = integ_ant
        # ---- atuador: atraso e erro de ganho; planta a 1 ms ----
        for j in range(fila.size - 1):
            fila[j] = fila[j + 1]
        fila[fila.size - 1] = v_cmd
        v_novo = fila[0] * ganho_a
        a_real = (v_novo - v) / DT
        v = v_novo
        x += v * DT
        x_cmd += fila[0] * DT
        acc = ((-G * np.sin(phi) - a_real * np.cos(phi)) / L
               - b * om - c * np.tanh(om / OM_EPS))
        om += acc * DT
        phi += om * DT
        if k % 20 == 19:
            out_psi[k_out] = abs(_wrap(np.pi - phi))
            out_x[k_out] = abs(x)
            out_a[k_out] = a
            k_out += 1
        if abs(x) > x_fim:
            bateu = True
            break
    return out_psi[:k_out], out_x[:k_out], out_a[:k_out], bateu


def avaliar(ctrl, ov, n=16, semente=7, inicio='pendurado'):
    """Mesma leitura de varredura.py. ov: desvios do mundo nominal.

    inicio = 'pendurado': como o agente (psi0 ~ 180 +- 20 graus, x0 em +-100 mm),
             bate em |x| > 0,24 m (limite de software do agente).
    inicio = 'centro':    como o firmware real (haste pendurada, carrinho no
             centro), bate no fim de curso fisico (|x| > X_LIM_FIS).
    inicio = 'topo':      so o estabilizador (psi0 em +-12 graus, omega em
             +-0,8 rad/s, x0 em +-100 mm), como os 30% de inicios no topo do
             treino do agente; bate em |x| > 0,24 m.
    """
    ganhos = PID if ctrl == 'pid' else LQR
    cid = 0 if ctrl == 'pid' else 1
    rng = np.random.default_rng(semente)
    sub, fp, ps, xm, xmax, bat = [], [], [], [], [], 0
    for _ in range(n):
        if inicio == 'topo':
            psi0 = rng.uniform(-np.radians(12), np.radians(12))
            om0 = rng.uniform(-0.8, 0.8)
        else:
            psi0 = np.pi + rng.uniform(-np.radians(20), np.radians(20))
            om0 = rng.uniform(-0.3, 0.3)
        x0 = rng.uniform(-0.10, 0.10)
        if inicio == 'centro':
            x0 = 0.0
        p, x, _, bateu = episodio(
            cid, ganhos, psi0, om0, x0,
            ov.get('L', L_EQ), ov.get('b', B_VISC), ov.get('c', C_COUL),
            ov.get('ganho_a', 1.0), ov.get('off', 0.0),
            int(ov.get('atraso_ms', 0)), ov.get('esc_x', 1.0),
            1 if inicio == 'topo' else 0,
            X_LIM_FIS if inicio == 'centro' else X_FIM)
        bat += bateu
        e = p < PE
        seg = np.zeros(600, bool)
        m = min(len(e) - 600, 600)
        if m > 0:
            seg[:m] = e[600:600 + m]
        sub.append(e.any())
        fp.append(seg.mean())
        if m > 0 and e[600:].any():
            ps.append(np.degrees(p[600:][e[600:]].mean()))
        xm.append(np.mean(x[600:]) * 1000 if len(x) > 600 else np.nan)
        xmax.append(x.max() * 1000)
    return (100 * np.mean(sub), 100 * np.mean(fp), np.mean(ps) if ps else np.nan,
            (np.nanmean(xm) if not np.all(np.isnan(xm)) else np.nan), max(xmax), 100 * bat / n)


CASOS = (
    [('nominal', {})]
    + [(f'L x{f}', {'L': L_EQ * f}) for f in (0.70, 0.80, 0.92, 1.08, 1.20, 1.35)]
    + [(f'atritos x{f}', {'b': B_VISC * f, 'c': C_COUL * f}) for f in (0.25, 1.8, 3.0, 5.0)]
    + [(f'ganho {g}', {'ganho_a': g}) for g in (0.6, 0.75, 0.9, 1.1, 1.25, 1.4)]
    + [(f'offset {o} graus', {'off': np.radians(o)}) for o in (0.8, 1.6, 2.4, 3.2, 4.8)]
    + [(f'atraso +{a} ms', {'atraso_ms': a}) for a in (20, 40, 60)]
)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ctrl', choices=('pid', 'lqr', 'ambos'), default='ambos')
    ap.add_argument('--n', type=int, default=16)
    ap.add_argument('--semente', type=int, default=7)
    ap.add_argument('--inicio', choices=('pendurado', 'centro', 'topo'), default='pendurado')
    args = ap.parse_args()
    ctrls = ('pid', 'lqr') if args.ctrl == 'ambos' else (args.ctrl,)
    for ctrl in ctrls:
        print(f'\n=== {ctrl.upper()} a 1 kHz | inicio {args.inicio} | {args.n} episodios por caso, '
              f'semente {args.semente} ===')
        print(f'{"mundo":<18}{"sobe%":>7}{"empe%":>7}{"psi":>7}{"|x|med":>8}{"|x|max":>8}{"bate%":>7}',
              flush=True)
        for nome, ov in CASOS:
            s = avaliar(ctrl, ov, args.n, args.semente, args.inicio)
            print(f'{nome:<18}{s[0]:7.0f}{s[1]:7.1f}{s[2]:7.2f}{s[3]:8.1f}{s[4]:8.0f}{s[5]:7.0f}',
                  flush=True)


if __name__ == '__main__':
    main()
