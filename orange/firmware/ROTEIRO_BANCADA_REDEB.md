# Roteiro de bancada — imitador "Rede B" no pêndulo real (agente completo)

O imitador **Rede B** (rede 6→64→64→1 tanh treinada no Orange sobre os logs do PPO) roda
**dentro do ESP32**, no lugar da política do PPO: faz o swing-up e o equilíbrio sozinho, sem PID.

Decisão (25/11/2026): ir **direto ao ensaio completo** (sem modo observador e sem a etapa
só-equilíbrio). GB6 fica fora da bancada (caiu em ~55% dos episódios no simulador).

## Arquivos (todos em `orange/firmware/`)

| Arquivo | O que é |
|---|---|
| `pendulo_rl_redeb/pendulo_rl_redeb.ino` | cópia do `pendulo_rl.ino` validado; só muda o cabeçalho e 1 linha que imprime a política |
| `pendulo_rl_redeb/politica.c`, `politica.h` | a Rede B em C (mesma API da política do PPO) |
| `pendulo_rl_redeb/estado_rl.h` | cópia sem alteração |
| `registrar_redeb.py` | lança `pend_rl/registrar_local.py --etapa 3` conferindo contra a Rede B |

`pend_rl/firmware/pendulo_rl/` (o PPO) **não foi alterado**: para voltar ao PPO, é só gravá-lo.

## O que já foi verificado (no computador)

- C × Orange: 13.431 amostras, diferença máxima 1,8·10⁻⁵ m/s².
- Simulador, 30 episódios de 24 s partindo da haste pendurada: subiu 100%, caiu 0%,
  swing-up 3,06 s, 98,9% em pé, |ψ| em pé 0,73° (PPO: 2,87 s, 97,9%, 0,77°).
- Com perturbações no simulador a Rede B caiu em 13% dos episódios (PPO: 3%).
- **Não verificado:** compilação para o ESP32 (não havia o compilador aqui) e tempo de
  inferência na placa (a conta é a mesma da rede do PPO, 335 µs no p99, mais 6 normalizações).

## Passo 0 — Conferências antes de ligar o motor

1. **Compilar.** Abra `orange/firmware/pendulo_rl_redeb/pendulo_rl_redeb.ino` no Arduino IDE,
   mesma placa e mesmas opções do `pendulo_rl.ino`, e clique em **Verify** (✓).
   - Passa: compila sem erro.
   - Falha: me mande a mensagem de erro inteira. Não grave nada.
2. **Gravar** (Upload) com a fonte de 24 V **desligada**.
3. **Conferir a política gravada.** Abra o Serial Monitor (921600 baud) e aperte **EN**.
   Procure as linhas:
   - `# Rede embarcada: 6->64->64->1, 4673 parametros`
   - `# POLITICA: imitador rede_b (orange/exportar_orange_c.py)`
   - Se aparecer `# POLITICA: PPO original`, foi gravado o sketch errado.
   - **Feche o Serial Monitor** (o script precisa da porta).
4. **Conferir a Rede B no PC** (na pasta `pid_pendulo`, com o venv do projeto ativo):
   ```
   python orange/firmware/registrar_redeb.py --conferir
   ```
   - Passa: termina com `dif. máx contra o Orange ... (ok)`.

## Passo 1 — Ensaio completo (repetir 3 vezes)

**Segurança:** haste pendurada e livre, nada no curso do carrinho, **mão na chave de
emergência** durante todo o ensaio. O supervisor de ângulo NÃO vale no modo completo
(a haste passa por 180°); valem trilho, velocidade, aceleração, fins de curso e a sanidade
da saída da rede (NaN ou |saída| > 100 → para).

1. Ligue a fonte de 24 V. Espere a placa achar os fins de curso e ir ao centro.
2. Rode:
   ```
   python orange/firmware/registrar_redeb.py --porta /dev/cu.usbserial-0001 --seg 120
   ```
3. Quando pedir, deixe a haste **pendurada e parada** e tecle Enter. O script define o zero
   (`z`), centraliza (`c`), para (`s`), liga a rede local (`l`), desliga o observador (`o`)
   e entrega o controle ao agente (`g`).
4. O agente sobe a haste e equilibra por 120 s. No fim, o script para o carrinho e imprime
   o relatório. O CSV fica em `orange/logs/redeb_et3_<data_hora>.csv`.

### Interromper imediatamente (chave de emergência ou EN) se

- o carrinho bater ou encostar repetidamente perto de um fim de curso;
- a oscilação da haste crescer em vez de diminuir;
- o motor fizer ruído ou vibração diferente do normal com o PPO;
- passarem 15 s sem a haste subir.

Depois de interromper, **não repita**: me mande o que viu e o CSV (se gravou).

## Critérios de aprovação (por ensaio, lidos no relatório do script)

| Item do relatório | Aprova se | Referência PPO na bancada |
|---|---|---|
| `conferencia bit a bit: erro max` | `(ok)` (< 1·10⁻⁴) | ok |
| `SAIU DO MODO RL` | não aparece | — |
| `em pe (\|psi\|<10)` | ≥ 90% das amostras (inclui o swing-up) | 99,5% |
| `<\|psi\|> em pe` | ≤ 1,5° | 0,75° |
| `\|x\| maximo` | < 200 mm (limite 240) | — |
| `F_PERDEU` | 0 amostras | 0 |
| `CRC ruim` / `perdidos` | 0 / perto de 0 | — |

**Aprovado** = 3 ensaios seguidos dentro de todos os critérios.

## Depois

Mande os 3 CSV e os 3 relatórios. Eu calculo as mesmas métricas do PPO (tempo de swing-up,
% em pé, ⟨|ψ|⟩, distância do centro, inversões de sinal/s) e fecho a comparação
PPO × Rede B na bancada como Teste 8 em `orange/resultados_comparacao.md`.
