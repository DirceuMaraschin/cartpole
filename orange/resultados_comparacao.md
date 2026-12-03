# Comparação PID × PPO por clonagem de comportamento (Orange)

Pergunta: olhando só o estado (x, v, sin ψ, cos ψ, ψ̇, ação anterior), um modelo consegue
prever a aceleração que o controlador pediu? Alvo: `a_ms2`. Treino e teste em ENSAIOS DIFERENTES.

Dados: gerados por `preparar_orange.py` (versão de 25/11, 18:56)
- PID: treino pid_01 + swing_01 (8.354) · teste swing_02 (3.368)
- PPO: treino et3_solto + et3_longo + sw_01 (31.375) · teste et3_02 + et3_01 + sw_02 + sw_03 (13.431)
- Limites de ação: PID ±8 no equilíbrio, ±4 no swing-up · PPO ±8 nas duas fases

## Teste 1 — Random Forest (10 árvores, não divide < 5), com a_ant — 25/11/2026

MAE em m/s². "Orange" = o que você obteve; "ref." = média de 5 a 10 rodadas em Python.

| Fase | PID Orange | PID ref. | PPO Orange | PPO ref. |
|---|---|---|---|---|
| Geral (R²) | 0,879 | 0,874 | — | — |
| Geral (MAE) | 0,196 | 0,191 | — | — |
| Equilíbrio | 0,137 | 0,126–0,138 | 0,193 | 0,175–0,194 |
| Swing-up | 0,440 | 0,420–0,444 | 1,009 | 0,928–0,988 |

Normalizado pelo limite de saturação (MAE ÷ limite):

| Fase | PID | PPO |
|---|---|---|
| Equilíbrio | 1,7% (Orange: 0,137/8) | 2,4% (Orange: 0,193/8) |
| Swing-up | 11,0% (Orange: 0,440/4) | 12,6% (Orange: 1,009/8) |

MAE por faixa de ângulo (ref.):

| \|ψ\| | PID | PPO |
|---|---|---|
| < 10° | 0,114 | 0,171 |
| 15°–30° (fronteira) | 0,825 | 0,819 |
| > 45° | 0,373 | 0,981 |

### Observações
- 10 árvores dão uma nota instável: o MAE do PID variou de 0,169 a 0,210 entre sementes.
- R² engana entre fases: depende da variação de cada uma. Usar MAE por fase (e ÷ limite).
- PID: colunas verticais em ±4 no swing-up (liga-desliga, `A_SW_MAX = 4`). Coluna em a ≈ −0,6
  com ψ ≈ 22°: o firmware ainda em swing-up num estado que, no treino, era quase sempre
  equilíbrio → a ação depende do MODO do firmware, que não está nas entradas.
- PID: 32 pontos em −8 = captura que falhou (t = 9,49–9,80 s em swing_02).
- PPO: sem colunas de liga-desliga; ação contínua até ±8. Única coluna em +8 = primeiro
  empurrão do swing-up (~25 amostras por ensaio); erro concentrado na chegada à saturação.
- Hipótese "o PPO erra menos na fronteira" NÃO confirmada: os dois ≈ 0,82 em 15°–30°.
- Conclusão parcial: os dois são imitados com qualidade parecida (≈ 2% / 11% do limite);
  a diferença está na FORMA da ação, não na previsibilidade.

## Teste 2 — Random Forest SEM a_ant — 25/11/2026

| Fase | PID Orange | PID ref. | PPO Orange | PPO ref. |
|---|---|---|---|---|
| Equilíbrio | 0,161 | 0,150–0,173 | **0,686** | 0,683–0,688 |
| Swing-up | 0,486 | 0,416–0,495 | 0,976 | 1,009–1,116 |

- PID quase não depende da ação anterior: +18% no equilíbrio, +10% no swing-up.
- 1ª leitura do PPO no Orange (0,828 / 3,512) descartada: o swing-up bate com o cenário
  "treino COM a_ant, teste SEM" (simulado: 0,739 / 3,93), não com a referência correta.
  Conferir o papel de a_ant_ms2 nos DOIS widgets File e refazer.
- 2ª leitura do PPO (refeita, 19:25): 0,686 / 0,976 — bate com a referência. VÁLIDA.
- PPO no swing-up: tirar a_ant não muda nada (1,009 → 0,976). Ali a ação é função do estado.
- PPO no equilíbrio: o erro mais que triplica (0,193 → 0,686, ×3,6).
- Por quê (verificado nos logs de teste): no equilíbrio a ação do PPO TROCA DE SINAL em
  55–62% dos passos; autocorrelação lag-1 ≈ 0 (−0,15 a +0,08), lag-2 ≈ +0,2. Os picos vêm da
  quantização do encoder: quando ψ muda uma contagem (0,15°), ψ̇ salta de 0 para ~0,3 rad/s,
  o agente responde com ~±3 m/s² e no passo seguinte "desfaz" o empurrão com sinal oposto
  (ex.: et3_02, t = 43,27–43,29 s: +2,78 → −2,29). A ação anterior entra na política com
  peso NEGATIVO — é ela que diz ao agente o que compensar.
- Correção: a dependência de a_ant NÃO é suavidade (a recompensa penaliza |a − a_ant|, mas o
  agente não produziu ação suave no equilíbrio). É uma dinâmica de "empurra e desfaz".
- Para a comparação: o PID é ESTÁTICO (ação = f(estado)); o PPO no equilíbrio age como
  controlador DINÂMICO (ação = f(estado, ação anterior)), reagindo ao ruído de quantização.
  Ponto a melhorar num retreino: filtrar ψ̇ ou aumentar o peso de |a − a_ant|.

## Teste 3 — Linear Regression, com a_ant — 25/11/2026

MAE em m/s² (Orange = ref. Python, idênticos: o modelo é determinístico).

| Fase | PID | PPO | PID ÷ RF | PPO ÷ RF |
|---|---|---|---|---|
| Equilíbrio | 0,689 | 1,152 | ×5,0 | ×6,0 |
| Swing-up | 1,141 | 3,132 | ×2,6 | ×3,1 |

Linear treinado SÓ com amostras de equilíbrio (ref. Python):

| | PID | PPO |
|---|---|---|
| MAE no equilíbrio | 0,389 | 0,629 |
| ÷ Random Forest (Teste 1) | ×2,8 | ×3,3 |

### Observações
- Previsão NÃO confirmada: esperava-se o linear indo bem no equilíbrio do PID ("PID é
  linear por construção"). Mesmo treinado só no equilíbrio, erra 2,8× mais que o RF.
- Parte do erro vinha de misturar as fases num único ajuste (0,689 → 0,389).
- O que sobra é não linearidade NOS DADOS REGISTRADOS, não necessariamente na lei do PID.
  Hipóteses (não verificadas): o PID calcula a 1 kHz com ψ̇ filtrado (janela de 8 + EMA),
  e o log guarda 1 amostra a cada 10; o termo integral (KI = 1) é um estado interno fora
  das entradas; saturação de v em ±0,45 m/s. Coeficiente ajustado de sin ψ ≈ 11, longe de
  KP = 40 — indício de que as entradas do log não são as que o PID usou.
- PPO: também não linear no equilíbrio (×3,3), como esperado de uma rede tanh 2×64.
- Swing-up: linear ruim nos dois, como esperado (leis não lineares: energia / rede).


## Teste 4 — Gradient Boosting, com a_ant — 25/11/2026

MAE em m/s². RF = nova rodada no mesmo fluxo (outra semente). GB padrão do Orange:
scikit-learn, 100 árvores, taxa 0,1, profundidade 3, não divide < 2, fração 1,0.

| Fase | RF (Orange) | GB prof. 3 (Orange) | GB prof. 3 (ref.) | GB prof. 6 (Orange) | GB prof. 6 (ref.) |
|---|---|---|---|---|---|
| PID equilíbrio | 0,137 | 0,213 | 0,213 | 0,185 | 0,206 |
| PID swing-up | 0,465 | 0,588 | 0,587 | 0,486 | 0,489 |
| PPO equilíbrio | 0,195 | 0,297 | 0,297 | **0,122** | 0,122 |
| PPO swing-up | 1,044 | 1,221 | 1,221 | **0,840** | 0,844 |

### Observações
- GB padrão (profundidade 3) perde do RF nos quatro casos (+20% a +55% de erro).
- Ref. Python com profundidade 6: GB passa a vencer o RF no PPO (0,122 e 0,844), mas
  continua perdendo no PID. Com 300 árvores, PPO equilíbrio = 0,089.
- Hipótese (não verificada): o PPO é uma função contínua e suave (rede tanh), bem
  aproximada por soma de árvores; o PID registrado tem saltos (modo, captura falha).
- Variação do RF entre rodadas: PID swing-up 0,440 → 0,465; PPO swing-up 1,009 → 1,044.
- CONFIRMADO no Orange (prof. 6, 100 árvores), GB × RF: PPO equilíbrio −37%, PPO swing-up
  −20% (GB melhor); PID equilíbrio +35%, PID swing-up +5% (GB pior ou empatado).
- Inversão de ranking entre controladores: para o PPO o melhor imitador é o GB profundo;
  para o PID, o RF. A explicação (PPO = função suave; PID registrado com saltos) segue hipótese.
- PID equilíbrio no Orange (0,185) melhor que a ref. Python (0,206); demais a ≤ 0,004.
- Planilha: orange/teste4_gb_vs_rf.xlsx

## Teste 5 — Rede neural (Neural Network), com a_ant — 25/11/2026

MAE em m/s². A = padrão do Orange: 1 camada de 100, ReLu, Adam, α = 0,0001, 200 iterações,
treino replicável. B = mesma arquitetura da política do PPO: 64,64, tanh, 1000 iterações.

| Fase | RF | GB prof. 6 | Rede A (Orange) | Rede A (ref.) | Rede B (Orange) | Rede B (ref.) |
|---|---|---|---|---|---|---|
| PID equilíbrio | 0,137 | 0,185 | **0,060** | 0,060–0,072 | **0,058** | 0,058–0,073 |
| PID swing-up | 0,465 | 0,486 | 0,653 | 0,623–0,653 | **0,420** | 0,420–0,447 |
| PPO equilíbrio | 0,195 | 0,122 | **0,028** | 0,028–0,030 | **0,022** | 0,020–0,022 |
| PPO swing-up | 1,044 | 0,840 | **0,629** | 0,618–0,629 | **0,391** | 0,331–0,391 |

### Observações
- Rede A = melhor modelo até aqui em 3 das 4 células: PPO equilíbrio 7× menos erro que o RF
  (0,028 × 0,195), PID equilíbrio 2,3× menos (0,060 × 0,137), PPO swing-up −40%.
- Exceção: PID swing-up, rede A pior que o RF (0,653 × 0,465) — saturação liga-desliga
  em ±4 e troca de modo, melhor representadas por árvores.
- Os valores batem com a ref., que normaliza as entradas: o widget do Orange normaliza sozinho.
- REVISÃO das hipóteses dos Testes 3 e 4: no equilíbrio, o PID registrado NÃO é "com
  saltos" — a rede o imita com 0,060. Ele é não linear nas entradas do log, mas suave. A
  explicação "GB vai melhor no PPO por ser suave" fica fraca: a rede vai melhor nos dois.
- Rede B (64,64, tanh — arquitetura do agente) no Orange: melhor modelo nas QUATRO células.
  Contra o RF: PID equilíbrio −58%, PID swing-up −10%, PPO equilíbrio −89%, PPO swing-up −63%.
  Todos os quatro dentro da faixa da ref. Python.
- Duas camadas resolvem o que uma não resolvia: PID swing-up 0,653 (A) → 0,420 (B), passando
  o RF (0,465); PPO swing-up 0,629 → 0,391.

## Ranking final (MAE, Orange)

| Fase | 1º | 2º | 3º | 4º | 5º |
|---|---|---|---|---|---|
| PID equilíbrio | Rede B 0,058 | Rede A 0,060 | RF 0,137 | GB6 0,185 | Linear 0,689 |
| PID swing-up | Rede B 0,420 | RF 0,465 | GB6 0,486 | Rede A 0,653 | Linear 1,141 |
| PPO equilíbrio | Rede B 0,022 | Rede A 0,028 | GB6 0,122 | RF 0,195 | Linear 1,152 |
| PPO swing-up | Rede B 0,391 | Rede A 0,629 | GB6 0,840 | RF 1,044 | Linear 3,132 |

Leitura: mesmo o melhor imitador erra ~3× mais no equilíbrio do PID que no do PPO
(0,058 × 0,022) — o PID registrado depende de estados internos que não estão no log
(ψ̇ filtrado a 1 kHz, termo integral, modo do firmware); o PPO é função só das entradas
registradas (exceto o ruído de quantização). Normalizado pelo limite: PID swing-up
0,420/4 = 10,5%; PPO swing-up 0,391/8 = 4,9%.

## Teste 6 — Hipótese do PID: o que falta no log? — 25/11/2026 (Python, sem nova coleta)

Hipótese (Testes 3–5): o PID é mais difícil de imitar porque depende de estados internos que
não estão no log — ψ̇ filtrado, termo integral, modo.

Verificação no firmware de log (pendulo_log.ino, recuperado do git, linha 327): o log grava
`s.omega = omega`, a MESMA variável filtrada (janela de 8 + EMA 0,5) que o PID usa.
→ A parte "ψ̇ filtrado" da hipótese está ERRADA.

Lei do firmware aplicada às colunas do log, só no modo 4 (equilíbrio):
a = clip(KP·ψ + KD·ψ̇ + KX·x + KV·v + I, ±8), KP 40, KD 5,5, KX 1,5, KV 17,5, KI 1, I_MAX 0,5

| Log | MAE sem integral | MAE com integral reconstruída | corr(resíduo, integral) |
|---|---|---|---|
| pid_01 | 0,174 | 0,064 | 0,871 |
| swing_01 | 0,048 | 0,013 | 0,905 |
| swing_02 (teste) | 0,035 | **0,016** | 0,869 |

- O resíduo da lei sem integral fica 100% dentro de ±0,5 (= I_MAX) e acompanha a integral
  reconstruída do log (ψ·dt somado desde cada captura): o estado oculto é o TERMO INTEGRAL.
- Com a integral, a lei explica o equilíbrio do PID com MAE 0,016 — melhor que a Rede B (0,058).
- O resto (0,016) vem da reconstrução aproximada: o firmware integra a 1 kHz com integração
  condicional; o log tem 1 amostra a cada 10.
- O "modo" continua sendo o estado oculto do swing-up / captura (não testado aqui).
- Correção do Teste 3: o linear falhou por 78 amostras saturadas em ±8 e pelas entradas
  sin/cos + a_ant. Com ψ em rad, sem saturadas, entradas ψ, ψ̇, x, v: recupera KP 39,1,
  KD 5,41, KV 17,2 (KX 0,55 — confundido com a integral), MAE teste 0,049.

Conclusão: hipótese confirmada em parte. Não precisa de log ampliado para o equilíbrio; para
fechar o swing-up/captura, gravar `modo` já existe — falta testar uma entrada "modo".

## Teste 7 — Imitadores exportados para C, em malha fechada no simulador — 25/11/2026

Exportação: orange/exportar_orange_c.py lê modelos/rede_b_ppo.pkcls e gb6_ppo.pkcls (Orange
3.41, scikit-learn 1.7.2) e gera pend_rl/firmware/imitadores/<nome>/politica.c|.h com a MESMA
API da política embarcada (entra no pendulo_rl.ino sem mudar o .ino).
- Rede B: normalização do Orange embutida; C × Orange em 13.431 amostras: dif. máx 1,8e-5 m/s².
- GB6: 12.448 nós (~157 kB, ficam em flash); limiares em float32 arredondados para baixo
  (idêntico ao sklearn); C × Orange: dif. máx 0,012 m/s² em 1 de 13.431 amostras (sin/cos
  recalculados em float32 no caminho do firmware).
- Com o clip ±8 do firmware, a Rede B no swing-up cai de 0,391 para 0,341 de MAE.

Malha fechada (pend_rl/malha_fechada_imitadores.py; métricas de avaliar_sw.rodar; 30
episódios de 24 s, mesmas sementes, simulador com domínio aleatório e atraso de 1 passo):

| Cenário | Política | Subiu | Caiu | t_subida s | % em pé | \|ψ\| em pé ° | x_méd mm | inversões/s |
|---|---|---|---|---|---|---|---|---|
| Pendurado → em pé | PPO | 100% | 0% | 2,87 | 97,9% | 0,77 | 41,7 | 26,7 |
| | Rede B | 100% | 0% | 3,06 | 98,9% | 0,73 | 43,0 | 26,3 |
| | GB6 | 67% | 57% | 10,29 | 10,6% | 3,87 | 79,3 | 5,2 |
| Só equilíbrio | PPO | 100% | 0% | 0,12 | 97,8% | 0,65 | 38,9 | 31,1 |
| | Rede B | 100% | 3% | 0,12 | 100,0% | 0,70 | 43,4 | 30,7 |
| | GB6 | 97% | 53% | 0,53 | 71,0% | 2,59 | 79,5 | 18,9 |
| Completo + perturbações | PPO | 100% | 3% | 2,87 | 96,6% | 1,11 | 48,1 | 24,0 |
| | Rede B | 100% | 13% | 3,10 | 87,7% | 1,33 | 47,1 | 22,2 |
| | GB6 | 87% | 53% | 7,59 | 24,3% | 3,69 | 75,8 | 7,7 |

### Observações
- Rede B ≈ PPO sem perturbações; com perturbações cai mais (13% × 3%). Herda o "empurra e
  desfaz" (inversões/s iguais às do PPO).
- GB6 FALHA em malha fechada apesar de MAE offline baixo (0,122 no equilíbrio): cai em ~55%
  dos episódios e quase não faz as inversões rápidas (5–19/s × 27–31/s do PPO).
- Lição central: erro offline pequeno NÃO garante controle. Na malha fechada os erros se
  acumulam e levam a estados fora do treino; a saída em degraus das árvores não reproduz a
  correção rápida da rede. (Explicação do GB = hipótese; não isolada.)
- Decisão pelo critério combinado: Rede B segue para a bancada; GB6 não (no máximo modo observador).

## Teste 8 — Rede B na BANCADA (agente completo, embarcado) — 26/11/2026

Ensaios de 120 s com orange/firmware/pendulo_rl_redeb (imitador no ESP32, sem PID).
Logs: redeb_et3_20261126_161410 (#1), _162650 (#2), _162942 (#3, com toques fortes).
Mesmas métricas calculadas nos logs do PPO embarcado (et3_01/02/longo/solto).
"t_subida" = primeira vez |ψ| < 10°; em TODOS os ensaios (PPO inclusive) a haste passa
pelo topo nessa 1ª vez e só é capturada na 2ª subida (≈ 3,2–3,5 s).

| Ensaio | Duração s | Conferência placa×PC | t_subida s | % em pé (após subir) | ⟨\|ψ\|⟩ em pé ° | p95 \|ψ\| ° | ⟨\|x\|⟩ mm | \|x\| máx mm | Inversões/s | Quedas reais |
|---|---|---|---|---|---|---|---|---|---|---|
| Rede B #1 | 120 | 4,6e-6 | 2,41 | 99,4% | 0,81 | 2,10 | 29,9 | 160 | 27,4 | 0 |
| Rede B #2 | 120 | 5,6e-6 | 2,41 | 99,3% | 0,99 | 2,55 | 37,7 | 142 | 26,2 | 0 |
| Rede B #4 | 120 | 5,5e-6 | 2,41 | 99,3% | 0,96 | 2,55 | 30,2 | 142 | 26,5 | 0 |
| Rede B #3 (toques) | 120 | 8,2e-6 | 2,41 | 94,0% | 1,10 | 3,16 | 42,1 | **233** | 24,9 | 3 (recuperou as 3) |
| PPO et3_02 | 180 | 5,4e-6 | 2,45 | 99,5% | 0,75 | 1,95 | 33,6 | 173 | 28,7 | 0 |
| PPO et3_longo | 180 | 2,3e-6 | 2,01 | 99,5% | 0,76 | 1,95 | 34,2 | 145 | 28,3 | 0 |
| PPO et3_solto | 300 | 2,0e-6 | 1,51 | 99,7% | 0,74 | 1,95 | 34,1 | 187 | 28,1 | 0 |

### Observações
- #1 e #2 dentro de todos os critérios do roteiro (conferência < 1e-4; em pé ≥ 90%;
  ⟨|ψ|⟩ ≤ 1,5°; |x| < 200 mm; F_PERDEU = 0). Falta 1 ensaio limpo para o critério "3 seguidos".
- Rede B ≈ PPO na bancada, um pouco pior no ângulo: ⟨|ψ|⟩ 0,81–0,99° × 0,74–0,76°
  (+10 a +30%), p95 2,1–2,6° × 1,95°. Mesmo comportamento previsto no simulador.
- O "empurra e desfaz" foi herdado: 25–27 inversões de sinal/s (PPO 28–29).
- #3, toques: 3 quedas (t = 104,0; 105,5; 115,4 s). Nas 3 o agente REFEZ O SWING-UP sozinho
  e recapturou em 0,7 s, 2,5 s e 2,3 s. Toques menores (5–7,5°) foram absorvidos sem queda.
- #3, ponto de atenção: após a recaptura de 108 s o carrinho derivou e chegou a −233 mm
  em t = 114,6 s (limite de software 240), com a haste em pé; 1,06 s acima de 200 mm.
  A política prioriza o ângulo e recentra devagar depois de perturbações.
- Saltos de tempo no registro (até 96–136 ms em #1 e #3) são pacotes perdidos no PC, não no
  controle (a rede roda na placa); o PPO também os teve (et3_longo: 20).
- #4 (16:39, sem toques): dentro de todos os critérios; relatório do script: CRC ruim 0,
  perdidos 0, intervenções 0, F_PERDEU 0, |bruta| máx 1,175 (saturou 0,4%).
- APROVADO pelo critério do roteiro: 3 ensaios limpos (#1, #2, #4) dentro de todos os critérios.

### Bug encontrado em pend_rl/registrar_local.py, função garantir()
`esta = marca_ligado.lower() in vistas[-1].lower()` com marca "LIGADO": a palavra "ligado" está
DENTRO de "desligado", então o estado desligado é lido como ligado.
- Etapa 3 (estes ensaios): SEM efeito. O comando `g` força `rlObserva = false` no firmware
  (pendulo_rl.ino, l. 1059) e os 4 CSV têm flags = 164 em 100% das amostras (sem F_OBSERVA):
  o agente atuou em todos.
- Etapa 2: o bug é perigoso. Com 'o' termina com o observador LIGADO (o PID atua e parece sucesso
  do agente); com 'm' pode dizer "Supervisor PID: LIGADO (ok)" com o supervisor DESLIGADO.
- Log histórico pend_rl/logs/embarcado/et2_01.csv (PPO, etapa 2): flags = 100 em todas as 2.987
  amostras = F_OBSERVA ligado → nesse registro o PID estava atuando. Conferir se era o esperado.
- 'l' não é afetado ("REDE LOCAL LIGADA" não está dentro de "Rede local DESLIGADA").
- CORRIGIDO em 26/11 (commit 0b93026): garantir() compara a palavra inteira (regex \b).
  Testado contra as mensagens reais do firmware: 12/12 combinações certas (versão antiga: 6/12
  erradas, incluindo "supervisor ligado pedido ligado → disse ok e deixou DESLIGADO").
- et2_01 VERIFICADO (26/11): aceleração realmente aplicada (variação da velocidade comandada,
  20 ms) × ação do agente: correlação 0,390; × lei do PID: 0,691. Nos ensaios em que o agente
  atua (et3_02, Rede B #4) a mesma conta dá 1,000 com o agente. → em et2_01 o PID controlou e o
  agente só observou. Não é registro do agente controlando (se foi intencional, não se sabe).

### Swing-up com loop (observação do usuário, 26/11)
- Bancada, partindo pendurado: PPO (et3_01, et3_02, et3_longo) e Rede B (#1, #2, #4) percorrem
  1,43–1,48 volta até a captura estável → passam pelo topo, dão UMA VOLTA COMPLETA e capturam
  na 2ª chegada (≈ 2,9–3,5 s). Não é defeito da imitação: o PPO faz igual.
- Velocidade na 1ª passagem pelo topo: PPO 1,7–3,1 rad/s; Rede B 3,5–3,9 rad/s (chega mais
  rápido — a imitação amplifica o excesso de energia).
- Simulador (30 ep., domínio aleatório): PPO captura na 1ª passagem em 14/29 e dá 1–3 voltas
  nos outros; Rede B 14/29 na 1ª e 2 voltas em 11/29. Na bancada o loop acontece SEMPRE →
  o pêndulo real fica no lado "com energia sobrando" da faixa sorteada no simulador
  (hipótese: atrito real menor que o identificado em out/15; não verificado).
- As métricas de equilíbrio do Teste 8 não são afetadas (contadas depois da captura).
