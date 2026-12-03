// ESP32 - Pêndulo invertido sobre carrinho com motor de passo (DRV8825, microstep 1/8 = ON-ON-OFF)
// CONTROLADOR DE EQUILÍBRIO: Modos Deslizantes (SMC) Suavizado com Alocação de Polos
// MODO AUTÔNOMO: Ao ligar faz Homing -> Medição -> Centro -> Espera 5s -> Zera -> Swing-Up + SMC
//
// Ligações (DRV8825 + ESP32 Clássico):
//   STEP -> 25 | DIR -> 26 | EN -> 27 (RESET e SLEEP ligados no 3.3V)
//   Fim de curso A -> 32 e GND | Fim de curso B -> 33 e GND (NF, pull-up interno)
//   Encoder A -> 18 | Encoder B -> 19 (NPN Open-Collector, pull-up interno)
//
// Comandos (Monitor Serial 115200):
//   i = centralizar e iniciar swing-up + SMC    s = parar
//   e = centralizar e aguardar elevacao MANUAL para testar apenas o SMC
//   a / b / c = ir ao lado A / lado B / centro
//   z = definir 0° (pêndulo pendurado e parado) p = mostrar posição, ângulo e superfície S
//   g = mostrar ganhos do SMC calculados pela alocação de polos

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <ctype.h>
#include <math.h>

// ===================== PINOS =====================
// --- ESP32-S3 (descomente estes e comente os de baixo apenas se usar ESP32-S3) ---
// const int PIN_STEP  = 4;
// const int PIN_DIR   = 5;
// const int PIN_EN    = 6;
// const int PIN_FC_A  = 7;
// const int PIN_FC_B  = 15;
// const int PIN_ENC_A = 16;
// const int PIN_ENC_B = 17;

// --- ESP32 Clássico (ATIVO) ---
const int PIN_STEP  = 25;
const int PIN_DIR   = 26;
const int PIN_EN    = 27;
const int PIN_FC_A  = 32;
const int PIN_FC_B  = 33;
const int PIN_ENC_A = 18;
const int PIN_ENC_B = 19;

// ===================== CONFIGURAÇÃO BÁSICA =====================
const int ACIONADO   = HIGH;   // fim de curso NF: acionado/aberto = HIGH (mude para LOW se usar NA/NO)
const int DIR_PARA_A = LOW;    // inverta LOW/HIGH se o carrinho for para o lado B no homing
const int DIR_PARA_B = HIGH;

const int  PASSOS_POR_VOLTA    = 200 * 8;  // 1600 (DRV8825: M0=ON, M1=ON, M2=OFF)
const long INTERVALO_HOMING_US = 800;
const long INTERVALO_MEDIDA_US = 500;
const long RECUO_PASSOS        = 80;
const long LIMITE_PASSOS       = 200000;

// Encoder (altere 600 para 400 se o seu encoder for de 400 PPR)
const int CONTAGENS_POR_VOLTA = 600 * 4;   // 2400 (x4)
const int ENC_SINAL = -1;                  // inverta para 1 se o ângulo diminuir ao inclinar para B

// ===================== PARÂMETROS EXPERIMENTAIS DA BANCADA =====================
// Como o atuador é um motor de passo comandado em aceleração (u = x_ddot),
// a massa do carrinho (M) e o atrito do trilho (c) não entram na lei de controle!
const float CURSO_REAL_M        = 0.0f;
const float PASSOS_POR_M_PADRAO = 40000.0f;

const float M_HASTE  = 0.042f;     // Massa da haste [kg]
const float L_CM     = 0.1275f;    // Distância do pivô ao CM (L/2 = 0.255/2) [m]
const float J_HASTE  = 0.001216f;  // Momento de inércia experimental no pivô [kg.m²]
const float B_ATRITO = 0.000100f;  // Atrito viscoso rotacional [N.m.s/rad]
const float G_GRAV   = 9.81f;      // Gravidade [m/s²]

// Comprimento equivalente experimental: l_eq = J / (m*l) ≈ 0.2271 m
const float L_EQ_M = J_HASTE / (M_HASTE * L_CM);
// Frequência natural intrínseca da haste: omega_0 = sqrt(g / l_eq) ≈ 6.5728 rad/s
const float W0     = sqrtf(G_GRAV / L_EQ_M);

// ===================== LIMITES DE MOVIMENTO =====================
const float V_MAX_PASSOS = 18000.0f;  // passos/s
const float A_IR_MS2     = 1.0f;      // aceleração de deslocamento (m/s²)
const float V_IR_MS      = 0.15f;     // velocidade de deslocamento (m/s)
const float A_FREIO_MS2  = 8.0f;      // freada perto das extremidades (m/s²)
const float MARGEM_M     = 0.01f;     // folga das extremidades no swing-up/equilíbrio

// ===================== SWING-UP (ÅSTRÖM-FURUTA OTIMIZADO NO CENTRO) =====================
const float ALVO_EN  = 1.08f;  // energia alvo normalizada (+1.0 = topo parado)
const float K_SW     = 8.0f;   // ganho de bombeamento de energia
const float A_SW_MAX = 6.0f;   // aceleração máxima de bombeamento (m/s²)
const float KX_SW    = 6.0f;   // mola central: mantém o carrinho próximo ao meio
const float KV_SW    = 1.0f;   // amortecimento linear reduzido para não frear o impulso
const float SW_SUAVE = 0.25f;  // transição suave da inversão em omega*cos(phi) = 0

// ===================== EQUILÍBRIO: SINTONIA DO SMC =====================
const float CAPTURA_GRAUS = 22.0f;
const float CAPTURA_VEL   = 6.0f;
const float SAIDA_GRAUS   = 35.0f;
const float A_BAL_MAX     = 8.0f;   // aceleração máxima de equilíbrio (m/s²)
const float X_REF_M       = 0.0f;   // posição alvo do carrinho (0.0 = centro do trilho)

// Especificações da Alocação de Polos sobre S = 0 (calculadas automaticamente no setup):
const float SMC_BETA          = 1.0f;    // normalizado sem perda de generalidade
const float SMC_ZETA          = 0.707f;  // amortecimento desejado dos polos dominantes
const float SMC_OMEGA_N_FATOR = 0.30f;   // omega_n = 0.30 * W0 (faixa segura: 0.25 a 0.40)

// Parâmetros da lei de alcance e camada limite (ajustados para bancada real com encoder):
// DICA DE AJUSTE FINO NA BANCADA:
//   - Se o motor de passo vibrar/chiar demais: AUMENTE SMC_PHI (ex: 0.25 -> 0.40)
//   - Se ficar "mole" ou demorar a voltar ao centro: DIMINUA SMC_PHI (ex: 0.25 -> 0.15)
//     ou aumente levemente SMC_KS (ex: 4.0 -> 6.0)
const float SMC_KS      = 4.0f;   // taxa proporcional de alcance [1/s]
const float SMC_EPSILON = 2.0f;   // ganho de chaveamento (rejeita distúrbios até ~1.0 m/s²)
const float SMC_PHI     = 0.25f;  // espessura da camada limite tanh(S/phi) (k_ef = 12 1/s)

// Ganhos derivados pela alocação de polos (preenchidos em calcularGanhosSMC)
float smcAlpha       = 0.6687f;
float smcLambdaTheta = 6.5728f;
float smcLambdaX     = 1.1504f;
float smcThetaSing   = 70.1f;

// ===================== VARIÁVEIS GLOBAIS =====================
void parar(const char* motivo);

volatile long posicao = 0;
long limiteB = 0;
float passosPorM = PASSOS_POR_M_PADRAO;
volatile long limiteInfA = -1000000000L;
volatile long limiteSupB =  1000000000L;

// ---------- Encoder ----------
volatile long contagemEnc = 0;
volatile uint8_t estadoEnc = 0;
const int8_t tabelaEnc[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR lerEncoder() {
  uint8_t e = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  contagemEnc += tabelaEnc[(estadoEnc << 2) | e];
  estadoEnc = e;
}

long lerContagemEnc() {
  noInterrupts();
  long c = contagemEnc;
  interrupts();
  return c;
}

void zerarEncoder() {
  noInterrupts();
  contagemEnc = 0;
  interrupts();
}

// ---------- Gerador de passos por timer ----------
const uint32_t TICK_HZ = 40000;      // 25 us por tick
volatile uint32_t incFase = 0;
volatile int8_t dirCmd = 0;
hw_timer_t* timerPassos = nullptr;

void IRAM_ATTR onTimer() {
  static uint32_t fase = 0;
  static bool pulsoAlto = false;
  static int dirAtual = -1;

  bool acabouPulso = pulsoAlto;
  if (pulsoAlto) {
    digitalWrite(PIN_STEP, LOW);
    pulsoAlto = false;
  }
  int8_t d = dirCmd;
  if (d == 0 || digitalRead(PIN_FC_A) == ACIONADO ||
      digitalRead(PIN_FC_B) == ACIONADO) { fase = 0; return; }
  int sentido = (d > 0) ? DIR_PARA_B : DIR_PARA_A;
  if (sentido != dirAtual) {
    digitalWrite(PIN_DIR, sentido);
    dirAtual = sentido;
    fase = 0;
    return;
  }
  if ((d > 0 && posicao >= limiteSupB) ||
      (d < 0 && posicao <= limiteInfA)) { fase = 0; return; }

  fase += incFase;
  if (!acabouPulso && fase >= 65536) {
    fase -= 65536;
    digitalWrite(PIN_STEP, HIGH);
    pulsoAlto = true;
    posicao += d;
  }
}

void iniciarTimer() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  timerPassos = timerBegin(1000000);
  if (!timerPassos) parar("falha ao iniciar timer");
  timerAttachInterrupt(timerPassos, &onTimer);
  timerAlarm(timerPassos, 1000000 / TICK_HZ, true, 0);
#else
  timerPassos = timerBegin(0, 80, true);
  if (!timerPassos) parar("falha ao iniciar timer");
  timerAttachInterrupt(timerPassos, &onTimer, true);
  timerAlarmWrite(timerPassos, 1000000 / TICK_HZ, true);
  timerAlarmEnable(timerPassos);
#endif
}

void aplicarVelocidade(float v_ms) {
  float vp = v_ms * passosPorM;
  if (vp > V_MAX_PASSOS) vp = V_MAX_PASSOS;
  if (vp < -V_MAX_PASSOS) vp = -V_MAX_PASSOS;
  float a = fabsf(vp);
  if (a < 1.0f) {
    dirCmd = 0;
    incFase = 0;
    return;
  }
  incFase = (uint32_t)(a * 65536.0f / TICK_HZ);
  dirCmd = (vp > 0) ? 1 : -1;
}

// ---------- Homing e medição ----------
bool fimDeCurso(int pino) {
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(200);
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(200);
  return digitalRead(pino) == ACIONADO;
}

void darPasso(int sentido, long intervaloUs) {
  digitalWrite(PIN_DIR, sentido);
  delayMicroseconds(5); // DRV8825 exige mínimo 650 ns
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(5); // DRV8825 exige mínimo 1.9 us
  digitalWrite(PIN_STEP, LOW);
  delayMicroseconds(intervaloUs);
  posicao += (sentido == DIR_PARA_B) ? 1 : -1;
}

long andarAteFimDeCurso(int pinoFC, int sentido, long intervaloUs) {
  long passos = 0;
  while (!fimDeCurso(pinoFC)) {
    darPasso(sentido, intervaloUs);
    if (++passos > LIMITE_PASSOS) return -1;
  }
  return passos;
}

void andarPassos(long n, int sentido, long intervaloUs) {
  for (long i = 0; i < n; i++) darPasso(sentido, intervaloUs);
}

void parar(const char* motivo) {
  dirCmd = 0;
  incFase = 0;
  digitalWrite(PIN_EN, HIGH); // Desabilita o DRV8825
  Serial.print("ERRO: ");
  Serial.println(motivo);
  while (true) delay(1000);
}

// ---------- Estimativa de ângulo e velocidade angular ----------
const int N_HIST = 8;
float phiHist[N_HIST];
uint32_t tHist[N_HIST];
int idxHist = 0;
float phi = 0;
float omega = 0;

float anguloRad() {
  return ENC_SINAL * (float)lerContagemEnc() * (2.0f * PI / CONTAGENS_POR_VOLTA);
}

void iniciarHistorico() {
  phi = anguloRad();
  idxHist = 0;
  uint32_t t = micros();
  for (int i = 0; i < N_HIST; i++) { phiHist[i] = phi; tHist[i] = t; }
  omega = 0;
}

void atualizarAngulo() {
  phi = anguloRad();
  uint32_t t = micros();
  float janela = (uint32_t)(t - tHist[idxHist]) * 1e-6f;
  if (janela > 0.0005f) {
    float bruto = (phi - phiHist[idxHist]) / janela;
    omega = 0.5f * omega + 0.5f * bruto;
  }
  phiHist[idxHist] = phi;
  tHist[idxHist] = t;
  idxHist = (idxHist + 1) % N_HIST;
}

float wrapPi(float a) {
  while (a > PI) a -= 2.0f * PI;
  while (a < -PI) a += 2.0f * PI;
  return a;
}

float anguloGraus() {
  float d = fmodf(phi * 180.0f / PI, 360.0f);
  if (d < 0) d += 360.0f;
  return d;
}

static inline float limitar(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// ---------- Sintonia e Lei de Controle SMC (Entrada u = aceleração x_ddot) ----------
void calcularGanhosSMC() {
  float wn = SMC_OMEGA_N_FATOR * W0;
  float p  = W0; // Cancela o zero estável em s = -W0 (resulta em lambda_theta = W0)

  float c2 = p + 2.0f * SMC_ZETA * wn;
  float c1 = wn * wn + 2.0f * SMC_ZETA * wn * p;
  float c0 = p * wn * wn;

  smcAlpha       = SMC_BETA * (G_GRAV / c1 + L_EQ_M);
  smcLambdaX     = c0 / c1;
  smcLambdaTheta = (c2 * G_GRAV + L_EQ_M * c0) / (G_GRAV + L_EQ_M * c1);

  float razao = (SMC_BETA * L_EQ_M) / smcAlpha;
  smcThetaSing = (razao < 1.0f) ? (acosf(razao) * 180.0f / PI) : 0.0f;
}

void mostrarGanhosSMC() {
  float kEf = SMC_KS + SMC_EPSILON / SMC_PHI;
  Serial.println("=== GANHOS SMC (ALOCACAO DE POLOS + MOTOR DE PASSO) ===");
  Serial.printf("l_eq=%.4f m | W0=%.4f rad/s | theta_sing=+-%.1f graus\n",
                L_EQ_M, W0, smcThetaSing);
  Serial.printf("alpha=%.4f | beta=%.2f | lam_th=%.4f | lam_x=%.4f\n",
                smcAlpha, SMC_BETA, smcLambdaTheta, smcLambdaX);
  Serial.printf("ks=%.2f | eps=%.2f | phi=%.3f | k_ef=%.2f 1/s\n",
                SMC_KS, SMC_EPSILON, SMC_PHI, kEf);
}

// Calcula a aceleração linear desejada u = x_ddot [m/s²]
// Convenção compatível com o hardware:
//   theta > 0 -> haste inclinada para o lado B (+x)
//   x > 0     -> carrinho deslocado para o lado B (+x)
//   a > 0     -> aceleração do carrinho para o lado B (+x)
float calcularControleSMC(float theta, float thetaDot, float x, float xDot, float xRef, float* sOut) {
  float s1 = sinf(theta);
  float c1 = cosf(theta);

  // Dinâmica da haste: J*theta_ddot + m*l*cos(theta)*u + b*theta_dot - m*g*l*sin(theta) = 0
  // Forma afim: theta_ddot = f2 + g2*u  |  x_ddot = 0 + 1*u (f4 = 0, g4 = 1)
  float f2 = (M_HASTE * G_GRAV * L_CM * s1 - B_ATRITO * thetaDot) / J_HASTE;
  float g2 = -(M_HASTE * L_CM * c1) / J_HASTE;

  // Superfície de deslizamento acoplada: S = alpha*s_theta + beta*s_x
  float eTheta = theta;      // referência angular theta_c = 0
  float eX     = x - xRef;
  float sTheta = thetaDot + smcLambdaTheta * eTheta;
  float sX     = xDot     + smcLambdaX     * eX;
  float S      = smcAlpha * sTheta + SMC_BETA * sX;
  if (sOut) *sOut = S;

  // Ganho efetivo de atuação (denominador da lei de controle)
  float denom = smcAlpha * g2 + SMC_BETA;
  if (fabsf(denom) < 1e-4f) {
    return 0.0f; // Trava de segurança contra singularidade
  }

  // Lei de controle suavizada: u = u_eq + u_sw_suave
  float numEq = -(smcAlpha * (f2 + smcLambdaTheta * thetaDot)
                + SMC_BETA * (smcLambdaX * xDot));
  float numSw = -(SMC_KS * S + SMC_EPSILON * tanhf(S / SMC_PHI));

  float aCmd = (numEq + numSw) / denom;
  return limitar(aCmd, -A_BAL_MAX, A_BAL_MAX);
}

// ---------- Controle ----------
enum Modo { PARADO, IR_PARA, AGUARDAR_TOPO, SWINGUP, EQUILIBRIO };
Modo modo = PARADO;
Modo aposCentro = PARADO;
bool usarSwingup = true;
bool autoZeroAoChegar = false;
uint32_t chegouCentroEm = 0;

float vMs = 0;
float ultimoS = 0;
float ultimaA = 0;
long alvoPassos = 0;
bool zeroDefinido = false;
uint32_t tCtl = 0;

void rampaPara(float vDes, float aMax, float dt) {
  float dv = vDes - vMs;
  float passo = aMax * dt;
  if (dv > passo) dv = passo;
  else if (dv < -passo) dv = -passo;
  vMs += dv;
}

void mostrarPosicao() {
  float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
  Serial.printf("Posicao: %ld passos (%.0f mm do centro) | Angulo: %.1f graus | S: %.3f\n",
                (long)posicao, x_mm, anguloGraus(), ultimoS);
}

void controle(float dt) {
  atualizarAngulo();

  float x = (posicao - limiteB / 2) / passosPorM;
  float vMax = V_MAX_PASSOS / passosPorM;
  float a = 0;

  if (fimDeCurso(PIN_FC_A) || fimDeCurso(PIN_FC_B)) {
    if (modo != PARADO) Serial.println("Fim de curso acionado! Parando.");
    modo = PARADO;
    aposCentro = PARADO;
    autoZeroAoChegar = false;
    vMs = 0;
    ultimaA = 0;
    aplicarVelocidade(0);
    return;
  }

  switch (modo) {
    case PARADO:
      rampaPara(0, A_FREIO_MS2, dt);
      break;

    case IR_PARA: {
      float dPassos = (float)(alvoPassos - posicao);
      float d = dPassos / passosPorM;
      float vDes = 0;
      if (fabsf(dPassos) > 2) {
        vDes = sqrtf(2.0f * 0.8f * A_IR_MS2 * fabsf(d));
        if (vDes > V_IR_MS) vDes = V_IR_MS;
        if (d < 0) vDes = -vDes;
      }
      rampaPara(vDes, A_IR_MS2, dt);
      if (fabsf(dPassos) <= 2 && fabsf(vMs) < 0.005f) {
        modo = aposCentro;
        aposCentro = PARADO;
        chegouCentroEm = millis();
        vMs = 0;
        if (modo == AGUARDAR_TOPO) {
          if (usarSwingup) {
            Serial.println("Chegou ao centro. Aguardando 5s para zerar e iniciar swing-up...");
          } else {
            Serial.println("Chegou ao centro. Eleve a haste manualmente para ativar o SMC.");
          }
        }
      }
      break;
    }

    case AGUARDAR_TOPO: {
      vMs = 0;
      float psi = wrapPi(PI - phi);
      if (usarSwingup) {
        if (millis() - chegouCentroEm >= 5000) {
          if (autoZeroAoChegar) {
            zerarEncoder();
            iniciarHistorico();
            zeroDefinido = true;
            autoZeroAoChegar = false;
            Serial.println("Zero automatico definido (0.0 graus). Iniciando Swing-Up!");
          }
          modo = SWINGUP;
        }
      } else if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f &&
                 fabsf(omega) < CAPTURA_VEL) {
        modo = EQUILIBRIO;
        Serial.println("SMC capturou o pendulo (modo manual).");
      }
      break;
    }

    case SWINGUP: {
      float psi = wrapPi(PI - phi);
      float psiDot = -omega;

      // Energia normalizada: parado embaixo = -1, parado no topo = +1.
      float En = 0.5f * (omega / W0) * (omega / W0) - cosf(phi);
      float dEn = ALVO_EN - En;

      // Critério puro de Åström-Furuta: dEn/dt = -(a/g) * omega * cos(phi).
      // Para injetar energia (dEn > 0), 'a' deve ter sinal OPOSTO a omega*cos(phi).
      float s = omega * cosf(phi);
      float aPump = 0.0f;

      // Partida inicial ("kick"): quebra a simetria quando parado embaixo sem
      // corromper a fase das oscilações seguintes.
      if (En < -0.92f && fabsf(omega) < 0.8f) {
        aPump = (x >= 0.0f) ? -A_SW_MAX : A_SW_MAX;
      } else {
        float u = limitar(K_SW * dEn, -A_SW_MAX, A_SW_MAX);
        aPump = -u * tanhf(s / SW_SUAVE);
      }

      // Combina bombeamento com retorno ao centro e limita à aceleração segura do motor
      a = limitar(aPump - KX_SW * x - KV_SW * vMs, -A_BAL_MAX, A_BAL_MAX);

      if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f && fabsf(psiDot) < CAPTURA_VEL) {
        modo = EQUILIBRIO;
        Serial.println("Capturado! Equilibrando com SMC...");
      }
      break;
    }

    case EQUILIBRIO: {
      float psi = wrapPi(PI - phi);
      float psiDot = -omega;
      if (fabsf(psi) > SAIDA_GRAUS * PI / 180.0f) {
        modo = usarSwingup ? SWINGUP : PARADO;
        if (!usarSwingup) { vMs = 0; aplicarVelocidade(0); }
        Serial.println("Perdeu equilibrio!");
        break;
      }
      a = calcularControleSMC(psi, psiDot, x, vMs, X_REF_M, &ultimoS);
      break;
    }
  }

  ultimaA = a;

  if (modo == SWINGUP || modo == EQUILIBRIO) {
    float vBruta = vMs + a * dt;
    vMs = limitar(vBruta, -vMax, vMax);

    // Proteção dinâmica das extremidades do trilho
    float dB = (limiteB - posicao) / passosPorM - MARGEM_M;
    float dA = posicao / passosPorM - MARGEM_M;
    if (dB < 0) dB = 0;
    if (dA < 0) dA = 0;
    float vB = sqrtf(2.0f * A_FREIO_MS2 * dB);
    float vA = sqrtf(2.0f * A_FREIO_MS2 * dA);
    if (vMs > vB) vMs = vB;
    if (vMs < -vA) vMs = -vA;
  }

  vMs = limitar(vMs, -vMax, vMax);
  aplicarVelocidade(vMs);
}

void tarefaControle() {
  uint32_t agora = micros();
  if ((uint32_t)(agora - tCtl) < 1000) return;   // 1 kHz
  float dt = (uint32_t)(agora - tCtl) * 1e-6f;
  tCtl = agora;
  if (dt > 0.010f) {
    modo = PARADO;
    aposCentro = PARADO;
    vMs = 0;
    aplicarVelocidade(0);
    Serial.println("Controle atrasou mais de 10 ms. Parado.");
    return;
  }
  controle(dt);
}

void tratarComando(char c) {
  switch (tolower(c)) {
    case 'i':
    case 'e':
      if (!zeroDefinido) { Serial.println("Envie z primeiro ou reinicie o ESP32."); break; }
      if (modo != PARADO || fabsf(vMs) > 0.001f) {
        Serial.println("Pare com s e espere antes de iniciar."); break;
      }
      iniciarHistorico();
      usarSwingup = (tolower(c) == 'i');
      alvoPassos = limiteB / 2;
      aposCentro = AGUARDAR_TOPO;
      modo = IR_PARA;
      break;
    case 's':
      modo = PARADO;
      aposCentro = PARADO;
      autoZeroAoChegar = false;
      Serial.println("Parando.");
      break;
    case 'a': case 'b': case 'c':
      aposCentro = PARADO;
      alvoPassos = tolower(c) == 'a' ? 0 : (tolower(c) == 'b' ? limiteB : limiteB / 2);
      modo = IR_PARA;
      break;
    case 'z':
      if (modo != PARADO || fabsf(vMs) > 0.001f) { Serial.println("Pare antes de zerar (comando s)."); break; }
      zerarEncoder();
      iniciarHistorico();
      zeroDefinido = true;
      Serial.println("Zero definido: pendulo pendurado = 0 graus.");
      break;
    case 'p': mostrarPosicao(); break;
    case 'g': mostrarGanhosSMC(); break;
    case '\n': case '\r': case ' ': break;
    default:
      Serial.println("Comandos: i (swing-up+SMC), e (SMC manual), s (parar), a/b/c (mover), z (zero), p (posicao), g (ganhos)");
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_FC_A, INPUT_PULLUP);
  pinMode(PIN_FC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);

  estadoEnc = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), lerEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), lerEncoder, CHANGE);

  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_EN, LOW); // Habilita o DRV8825
  delay(500);

  calcularGanhosSMC();
  mostrarGanhosSMC();

  if (fimDeCurso(PIN_FC_A) && fimDeCurso(PIN_FC_B)) {
    parar("os dois fins de curso estao acionados (fio solto ou logica errada)");
  }

  Serial.println("1/4 - Procurando fim de curso A...");
  if (!fimDeCurso(PIN_FC_A)) {
    if (andarAteFimDeCurso(PIN_FC_A, DIR_PARA_A, INTERVALO_HOMING_US) < 0)
      parar("fim de curso A nao encontrado");
  }
  andarPassos(RECUO_PASSOS, DIR_PARA_B, INTERVALO_HOMING_US);
  if (fimDeCurso(PIN_FC_A)) parar("FC A nao liberou apos recuo");
  posicao = 0;

  Serial.println("2/4 - Medindo ate o fim de curso B...");
  if (andarAteFimDeCurso(PIN_FC_B, DIR_PARA_B, INTERVALO_MEDIDA_US) < 0)
    parar("fim de curso B nao encontrado");
  long distanciaPassos = posicao;
  andarPassos(RECUO_PASSOS, DIR_PARA_A, INTERVALO_HOMING_US);
  if (fimDeCurso(PIN_FC_B)) parar("FC B nao liberou apos recuo");
  limiteB = posicao;
  if (limiteB <= 2 * RECUO_PASSOS) parar("curso medido invalido");

  if (CURSO_REAL_M > 0) passosPorM = (distanciaPassos + RECUO_PASSOS) / CURSO_REAL_M;

  Serial.printf("Curso: %ld passos | %.0f passos/m | curso util %.0f mm\n",
                distanciaPassos, passosPorM, 1000.0f * limiteB / passosPorM);

  limiteInfA = 0;
  limiteSupB = limiteB;

  iniciarHistorico();
  iniciarTimer();
  tCtl = micros();

  // INÍCIO AUTOMÁTICO COMPLETO:
  // Vai ao centro -> aguarda 5s -> zera encoder -> inicia Swing-Up + SMC
  alvoPassos = limiteB / 2;
  usarSwingup = true;
  autoZeroAoChegar = true;
  aposCentro = AGUARDAR_TOPO;
  modo = IR_PARA;
  zeroDefinido = false;

  Serial.println("3/4 - Indo ao centro automaticamente...");
}

// ===================== LOOP =====================
void loop() {
  if (Serial.available()) tratarComando(Serial.read());
  tarefaControle();

  static uint32_t tPrint = 0;
  if ((modo == SWINGUP || modo == EQUILIBRIO) && millis() - tPrint > 200) {
    tPrint = millis();
    float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
    char linha[120];
    int n = snprintf(linha, sizeof(linha), "%s ang=%.1f x=%.0fmm v=%.3f S=%.3f a=%.2f\n",
      modo == SWINGUP ? "SWING" : "SMC", anguloGraus(), x_mm, vMs, ultimoS, ultimaA);
    if (n > 0 && n < (int)sizeof(linha) && Serial.availableForWrite() >= n)
      Serial.write((const uint8_t*)linha, n);
  }
}