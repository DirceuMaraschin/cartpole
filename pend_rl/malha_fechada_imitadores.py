"""Malha fechada no simulador: PPO (politica.c embarcada) x imitadores do Orange (Rede B, GB6).

Usa EXATAMENTE as métricas de avaliar_sw.rodar(); o torch é dispensado porque o PPO entra
pelo seu politica.c já validado contra o torch (comparar_c.py).

Uso:  python malha_fechada_imitadores.py [n_episodios]
"""
import ctypes, os, subprocess, sys, types
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
# avaliar_sw importa torch e ppo só para carregar .pt -- não usados aqui
sys.modules.setdefault('torch', types.SimpleNamespace(set_num_threads=lambda n: None))
sys.modules.setdefault('ppo', types.SimpleNamespace(AtorCritico=None))
from avaliar_sw import rodar, media            # noqa: E402
from pendulo_env_sw import PenduloSwingUp      # noqa: E402

FW = os.path.join(AQUI, 'firmware')
POLITICAS = {
    'PPO (original)': os.path.join(FW, 'pendulo_rl'),
    'Rede B':         os.path.join(FW, 'imitadores', 'rede_b'),
    'GB6':            os.path.join(FW, 'imitadores', 'gb6'),
}
_pf = ctypes.POINTER(ctypes.c_float)

def carregar_c(pasta, nome):
    so = os.path.join(FW, 'politica', f'lib_{nome}.so')
    os.makedirs(os.path.dirname(so), exist_ok=True)
    subprocess.run(['cc', '-O2', '-fPIC', '-shared', '-o', so,
                    os.path.join(pasta, 'politica.c'), '-lm'], check=True)
    lib = ctypes.CDLL(so)
    lib.politica_bruta.restype = ctypes.c_float
    lib.politica_bruta.argtypes = [_pf]
    lib.politica_iniciar()
    def pol(obs):
        o = np.ascontiguousarray(obs, dtype=np.float32)
        return np.array([lib.politica_bruta(o.ctypes.data_as(_pf))], dtype=np.float32)
    return pol

CENARIOS = {
    # nome: (kwargs do reset via rodar, kwargs do env)
    'swing-up + equilíbrio (pendurado)': dict(rodar=dict(pendurado=True), env=dict(perturbacoes=False)),
    'só equilíbrio (começa perto do topo)': dict(rodar=dict(pendurado=False), env=dict(perturbacoes=False)),
    'completo com perturbações': dict(rodar=dict(pendurado=True), env=dict(perturbacoes=True)),
}

def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    pols = {k: carregar_c(p, f'mf_{i}') for i, (k, p) in enumerate(POLITICAS.items())}
    for cen, cfg in CENARIOS.items():
        print(f'\n=== {cen}  ({n} episódios de 24 s, mesmas sementes para todos)')
        print(f'{"política":16s} {"subiu":>6s} {"caiu":>5s} {"t_subida s":>10s} {"% em pé":>8s} '
              f'{"|ψ| em pé °":>11s} {"x_méd mm":>9s} {"inversões/s":>11s}')
        for nome, pol in pols.items():
            env = PenduloSwingUp(max_passos=1200, semente=4242, **cfg['env'])
            rs = [rodar(pol, env, **cfg['rodar']) for _ in range(n)]
            sub = np.mean([r['subiu'] for r in rs]); caiu = np.mean([r['caiu'] for r in rs])
            print(f'{nome:16s} {sub:6.0%} {caiu:5.0%} {media(rs, "t_subida"):10.2f} '
                  f'{media(rs, "frac_pe"):8.1%} {media(rs, "psi_pe"):11.2f} '
                  f'{media(rs, "x_med"):9.1f} {media(rs, "inv_s"):11.1f}')

if __name__ == '__main__':
    main()
