#!/usr/bin/env python3
"""Ensaio na bancada do imitador "Rede B" -- lança pend_rl/registrar_local.py SEM alterá-lo.

O que muda em relação a rodar registrar_local.py direto:
  1. a conferência bit a bit (placa x PC) usa o politica.c da REDE B
     (orange/firmware/pendulo_rl_redeb/), não o do PPO -- senão acusaria divergência
     em toda amostra;
  2. compila em orange/firmware/_build_redeb/: a pasta de build do PPO tem um
     libpolitica.so que o politica_c.py REAPROVEITARIA se fosse mais novo que a fonte;
  3. padrões: --etapa 3 (agente completo) e CSV em orange/logs/redeb_et3_<data_hora>.csv;
  4. antes do 'g', na MESMA conexão serial, repete a sequência validada do agente completo
     de rl_bridge.py: s -> (haste pendurada e parada, Enter) -> z -> c -> 6 s -> s.
     O 'g' exige zero definido e carrinho a menos de 120 mm do centro; sem isso o firmware
     recusa e o ensaio aborta sem mexer o carrinho. Para pular: --sem-preparo.

Uso (na pasta pid_pendulo, com o venv do projeto):
    python orange/firmware/registrar_redeb.py --conferir            # sem placa: só confere o C
    python orange/firmware/registrar_redeb.py --porta /dev/cu.usbserial-0001 --seg 120
Os demais argumentos vão direto para registrar_local.py.
"""
import functools, os, sys, time

AQUI = os.path.dirname(os.path.abspath(__file__))                    # orange/firmware
RAIZ = os.path.normpath(os.path.join(AQUI, '..', '..'))              # pid_pendulo
PEND_RL = os.path.join(RAIZ, 'pend_rl')
SKETCH = os.path.join(AQUI, 'pendulo_rl_redeb')
BUILD = os.path.join(AQUI, '_build_redeb')
LOGS = os.path.join(RAIZ, 'orange', 'logs')
sys.path.insert(0, PEND_RL)

import numpy as np            # noqa: E402
import politica_c             # noqa: E402

politica_c.DIR_BUILD = BUILD                                          # (2)
PoliticaRedeB = functools.partial(politica_c.PoliticaC, dir_c=SKETCH, forcar=True)


def conferir():
    """Sem placa: a política que o PC vai usar na conferência é mesmo a Rede B?"""
    h = open(os.path.join(SKETCH, 'politica.h')).read()
    assert 'POLITICA_IMITADOR  "rede_b"' in h, 'politica.h do sketch não é a Rede B'
    pol = PoliticaRedeB()
    # mesmos 400 casos do oráculo do exportador, pelo caminho do firmware
    import re
    o = open(os.path.join(RAIZ, 'pend_rl', 'firmware', 'imitadores', 'rede_b', 'oraculo.h')).read()
    def vet(nome):
        corpo = re.search(nome + r'\[\d+\] = \{(.*?)\};', o, re.S).group(1)
        return np.array([float.fromhex(v.strip().rstrip('f')) for v in corpo.split(',') if v.strip()],
                        dtype=np.float32)
    U, A = vet('ORACULO_U').reshape(-1, 6), vet('ORACULO_A')
    dif = 0.0
    for u, a in zip(U, A):
        obs = np.array([u[0] / 0.24, u[1] / 0.45, u[2], u[3], u[4] / 15.0, u[5] / 8.0], np.float32)
        dif = max(dif, abs(float(pol.agir(obs)[0]) * 8.0 - a))
    print(f'Rede B no PC ({pol.so}): {len(A)} casos, dif. máx contra o Orange {dif:.2e} m/s2 '
          f'{"(ok)" if dif < 1e-3 else "<< INVESTIGAR"}')
    return 0 if dif < 1e-3 else 1


def _preparar(p):
    """Sequência de rl_bridge.py (agente completo), sem fechar a porta."""
    def bombear(seg):
        t0 = time.time()
        while time.time() - t0 < seg:
            p.ler_estado(0.02)
    def esperar(trecho, seg):
        t0 = time.time()
        while time.time() - t0 < seg:
            p.ler_estado(0.02)
            if any(trecho in m for m in p.msgs):
                return True
        return False
    print('\n=== PREPARO (zero e centro) ===')
    p.texto('s'); bombear(0.5); p.msgs.clear()
    input('  Deixe a haste PENDURADA e PARADA, depois tecle Enter: ')
    p.msgs.clear(); p.texto('z')
    if not esperar('Zero definido', 3.0):
        for m in p.msgs: print(f'     [esp32] {m}')
        raise SystemExit('  o firmware não confirmou o zero. Nada foi movido; confira e rode de novo.')
    print('  zero definido')
    p.msgs.clear(); p.texto('c'); print('  centralizando...'); bombear(6.0)
    p.msgs.clear(); p.texto('s'); bombear(0.5); p.msgs.clear()
    print('  pronto: o registrar_local.py segue com l/o e o comando g\n')


def main():
    args = sys.argv[1:]
    if '--conferir' in args:
        return conferir()
    if '--lut' in args:
        raise SystemExit('--lut não se aplica à Rede B (não há tabela de tanh gerada)')
    if '--etapa' not in args:
        args += ['--etapa', '3']                                      # (3)
    if '--csv' not in args:
        os.makedirs(LOGS, exist_ok=True)
        args += ['--csv', os.path.join(LOGS, time.strftime('redeb_et3_%Y%m%d_%H%M%S.csv'))]
    preparar = '--sem-preparo' not in args
    args = [a for a in args if a != '--sem-preparo']
    import registrar_local
    registrar_local.PoliticaC = lambda lut=False: PoliticaRedeB()      # (1)
    if preparar and args[args.index('--etapa') + 1] == '3':           # (4)
        Base = registrar_local.Ponte
        class PonteComPreparo(Base):
            def ler_constantes(self, *a, **k):
                r = super().ler_constantes(*a, **k)
                _preparar(self)
                return r
        registrar_local.Ponte = PonteComPreparo
    sys.argv = [os.path.join(PEND_RL, 'registrar_local.py')] + args
    print(f'# conferência placa x PC contra: {SKETCH}/politica.c (Rede B)')
    print(f'# CSV: {args[args.index("--csv") + 1]}')
    return registrar_local.main()


if __name__ == '__main__':
    sys.exit(main())
