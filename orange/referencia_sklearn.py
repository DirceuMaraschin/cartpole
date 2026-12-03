"""Referência em Python para conferir o Orange (mesmos parâmetros do Random Forest padrão dele:
10 árvores, sem limite de profundidade, não divide nós com menos de 5 amostras).
Requer: pip install scikit-learn pandas"""
import pandas as pd
from sklearn.ensemble import RandomForestRegressor
from sklearn.metrics import r2_score, mean_absolute_error
L = lambda a: pd.read_csv(a + '.csv', skiprows=[1, 2])      # pula as linhas de tipo e papel
X = ['x_m', 'v_ms', 'sin_psi', 'cos_psi', 'psidot_rads', 'a_ant_ms2']
for c in ['pid', 'ppo']:
    tr, te = L(c + '_treino'), L(c + '_teste')
    rf = RandomForestRegressor(n_estimators=10, min_samples_split=5, random_state=0).fit(tr[X], tr.a_ms2)
    p = rf.predict(te[X])
    print(f'{c.upper()}: R2={r2_score(te.a_ms2, p):.3f}  MAE={mean_absolute_error(te.a_ms2, p):.3f} m/s²')
    print('   importâncias:', dict(zip(X, rf.feature_importances_.round(3))))
