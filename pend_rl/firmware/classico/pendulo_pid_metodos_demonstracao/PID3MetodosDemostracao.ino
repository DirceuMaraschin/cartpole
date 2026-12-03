/*
 * ESP32 - Pêndulo invertido sobre carrinho com motor de passo (STEP/DIR, 1/8 microstep)
 * Controle: Swing-up por energia + PID discreto com troca de método e Ts via Serial (115200)
 *
 * Comandos Serial:
 *   1 / 2 / 3 -> Método de discretização: Euler Forward / Euler Backward / Tustin
 *   t<valor>  -> Tempo de amostragem em ms (ex: t15, t1, t 2.5) ou em s se < 0.5 (ex: t0.015)
 *   u ou i    -> Inicia ciclo automático (ir ao centro -> swing-up -> equilíbrio PID)
 *   e         -> Modo captura manual no topo (sem swing-up)
 *   s         -> Parar imediatamente
 *   z         -> Definir zero angular (pêndulo pendurado e parado)
 *   a / b / c -> Mover para extremo A, extremo B ou centro
 *   p         -> Exibir status atual (método, Ts, posição e ângulo)
 */

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <ctype.h>
#include <stdlib.h>
#include <math.h>

// Amostragem do PID (ajustável em tempo real pelo terminal)
float tsPid = 0.015f;
const float TS_PID_MIN = 0.001f;  // Limite inferior imposto pela malha base de 1 kHz
const float TS_PID_MAX = 0.200f;

// Pinos (ESP32)
const int PIN_STEP  = 25;
const int PIN_DIR   = 26;
const int PIN_EN    = 27;
const int PIN_FC_A  = 32;
const int PIN_FC_B  = 33;
const int PIN_ENC_A = 18;
const int PIN_ENC_B = 19;

// Hardware e homing
const int ACIONADO   = HIGH;      // Fins de curso NF: acionado em nível alto
const int DIR_PARA_A = LOW;
const int DIR_PARA_B = HIGH;

const int  PASSOS_POR_VOLTA    = 200 * 8;
const long INTERVALO_HOMING_US = 800;
const long INTERVALO_MEDIDA_US = 500;
const long RECUO_PASSOS        = 80;
const long LIMITE_PASSOS       = 200000;

// Encoder (600 PPR em quadratura x4)
const int CONTAGENS_POR_VOLTA = 600 * 4;
const int ENC_SINAL = -1;

// Parâmetros mecânicos e limites
const float CURSO_REAL_M        = 0.0f;      // Se > 0, calibra passosPorM automaticamente no homing
const float PASSOS_POR_M_PADRAO = 40000.0f;
const float L_EQ_M              = 0.220f;    // Comprimento equivalente do pêndulo (m)
const float W0                  = sqrtf(9.81f / L_EQ_M);

const float V_MAX_PASSOS = 18000.0f;  // passos/s
const float A_IR_MS2     = 1.0f;      // m/s² (posicionamento a/b/c)
const float V_IR_MS      = 0.15f;     // m/s
const float A_FREIO_MS2  = 8.0f;      // m/s² (frenagem de segurança nos extremos)
const float MARGEM_M     = 0.01f;     // Folga mínima até os fins de curso (m)

// Parâmetros do Swing-up por energia
const float ALVO_EN  = 1.10f;
const float K_SW     = 6.0f;
const float A_SW_MAX = 4.0f;
const float KX_SW    = 1.0f;
const float KV_SW    = 0.1f;

// Parâmetros do controlador de equilíbrio (PID + realimentação do carro)
const float CAPTURA_GRAUS = 20.0f;
const float CAPTURA_VEL   = 5.0f;
const float SAIDA_GRAUS   = 35.0f;

const float KP    = 40.0f;   // m/s² por rad
const float KI    = 1.0f;    // m/s² por (rad·s)
const float I_MAX = 0.5f;    // Limite anti-windup da parcela integral (m/s²)
const float KD    = 5.5f;    // m/s² por rad/s
const float TAU_F = 0.015f;  // Constante de tempo do filtro passa-baixas da derivada (s)

const float KX        = 5.0f;
const float KV        = 17.5f;
const float A_BAL_MAX = 8.0f;

void parar(const char* motivo);

volatile long posicao = 0;
long limiteB = 0;
float passosPorM = PASSOS_POR_M_PADRAO;
volatile long limiteInfA = -1000000000L;
volatile long limiteSupB =  1000000000L;

enum MetodoDiscreto { MET_FORWARD = 1, MET_BACKWARD = 2, MET_TUSTIN = 3 };
MetodoDiscreto metodoPID = MET_FORWARD;

float psiAnterior   = 0.0f;
float termoI        = 0.0f;
float termoD        = 0.0f;
float uHoldPID      = 0.0f;
uint32_t tUltimoPID = 0;

// Buffer não bloqueante para leitura do comando 't'
bool lendoTs = false;
char bufTs[16];
uint8_t idxTs = 0;
uint32_t tInicioLeituraTs = 0;

// Decodificação em quadratura do encoder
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

// Gerador de pulsos STEP por acumulador de fase (DDS) a 40 kHz
const uint32_t TICK_HZ = 40000;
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
  if (d == 0) { fase = 0; return; }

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

bool fimDeCursoHoming(int pino) {
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(500);
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(500);
  return digitalRead(pino) == ACIONADO;
}

// Debounce de 8 ms na malha de 1 kHz para rejeitar ruído eletromagnético do motor
bool fimDeCursoFiltrado(int pino) {
  static uint8_t contA = 0;
  static uint8_t contB = 0;
  uint8_t* cont = (pino == PIN_FC_A) ? &contA : &contB;

  if (digitalRead(pino) == ACIONADO) {
    if (*cont < 8) (*cont)++;
  } else {
    *cont = 0;
  }
  return (*cont >= 8);
}

void darPasso(int sentido, long intervaloUs) {
  digitalWrite(PIN_DIR, sentido);
  delayMicroseconds(5);
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_STEP, LOW);
  delayMicroseconds(intervaloUs);
  posicao += (sentido == DIR_PARA_B) ? 1 : -1;
}

long andarAteFimDeCurso(int pinoFC, int sentido, long intervaloUs) {
  long passos = 0;
  while (!fimDeCursoHoming(pinoFC)) {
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
  digitalWrite(PIN_EN, HIGH);
  Serial.print("ERRO: ");
  Serial.println(motivo);
  while (true) delay(1000);
}

// Estimativa de ângulo (phi = 0 pendurado) e velocidade angular via janela deslizante
const int N_HIST = 8;
float phiHist[N_HIST];
uint32_t tHist[N_HIST];
int idxHist = 0;
float phi = 0.0f;
float omega = 0.0f;

float anguloRad() {
  return ENC_SINAL * (float)lerContagemEnc() * (2.0f * PI / CONTAGENS_POR_VOLTA);
}

void iniciarHistorico() {
  phi = anguloRad();
  idxHist = 0;
  uint32_t t = micros();
  for (int i = 0; i < N_HIST; i++) { phiHist[i] = phi; tHist[i] = t; }
  omega = 0.0f;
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
  return remainderf(a, 2.0f * PI);
}

float anguloGraus() {
  float d = fmodf(phi * 180.0f / PI, 360.0f);
  if (d < 0.0f) d += 360.0f;
  return d;
}

static inline float limitar(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

const char* nomeMetodo() {
  switch (metodoPID) {
    case MET_FORWARD:  return "forward";
    case MET_BACKWARD: return "backward";
    default:           return "tustin";
  }
}

enum Modo { PARADO, IR_PARA, AGUARDAR_TOPO, SWINGUP, EQUILIBRIO };
Modo modo = PARADO;
Modo aposCentro = PARADO;
bool usarSwingup = true;
uint32_t chegouCentroEm = 0;

float vMs = 0.0f;
long alvoPassos = 0;
bool zeroDefinido = false;
uint32_t tCtl = 0;

void resetarEstadosPID(float psiAtual, float psiDotAtual) {
  psiAnterior = psiAtual;
  termoI      = 0.0f;
  termoD      = KD * psiDotAtual;
  uHoldPID    = 0.0f;
  tUltimoPID  = micros();
}

void iniciarCiclo(bool comSwingup) {
  if (!zeroDefinido) {
    Serial.println("Pendulo para baixo e parado: envie z primeiro.");
    return;
  }
  iniciarHistorico();
  termoI = 0.0f;
  termoD = 0.0f;
  usarSwingup = comSwingup;
  alvoPassos = limiteB / 2;
  aposCentro = AGUARDAR_TOPO;
  modo = IR_PARA;
  Serial.printf("Iniciando ciclo [%s | Ts=%.1f ms]...\n", nomeMetodo(), tsPid * 1000.0f);
}

void rampaPara(float vDes, float aMax, float dt) {
  float dv = vDes - vMs;
  float passo = aMax * dt;
  if (dv > passo) dv = passo;
  else if (dv < -passo) dv = -passo;
  vMs += dv;
}

void mostrarPosicao() {
  float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
  Serial.printf("Metodo: %s (Ts=%.1f ms) | Posicao: %ld passos (%.0f mm) | Angulo: %.1f graus\n",
                nomeMetodo(), tsPid * 1000.0f, (long)posicao, x_mm, anguloGraus());
}

void aplicarNovoTs(float valor) {
  if (valor <= 0.0f) {
    Serial.println("Valor invalido. Use ex: t15 (15 ms) ou t1 (1 ms).");
    return;
  }
  // Valores < 0.5 são interpretados em segundos; >= 0.5 em milissegundos
  float novoTs = (valor < 0.5f) ? valor : (valor * 0.001f);
  tsPid = limitar(novoTs, TS_PID_MIN, TS_PID_MAX);

  if (modo == EQUILIBRIO) {
    resetarEstadosPID(wrapPi(PI - phi), -omega);
  }
  Serial.printf("Tempo de amostragem atualizado: Ts = %.1f ms (%.4f s)\n",
                tsPid * 1000.0f, tsPid);
}

void finalizarLeituraTs() {
  lendoTs = false;
  if (idxTs == 0) {
    Serial.printf("Ts atual = %.1f ms. Para alterar, envie ex: t15 ou t1\n", tsPid * 1000.0f);
    return;
  }
  bufTs[idxTs] = '\0';
  float val = strtof(bufTs, nullptr);
  idxTs = 0;
  aplicarNovoTs(val);
}

void controle(float dt) {
  atualizarAngulo();

  float x = (posicao - limiteB / 2) / passosPorM;
  float vMax = V_MAX_PASSOS / passosPorM;
  float a = 0.0f;
  float integralAnterior = termoI;
  bool calculouPID = false;

  if (fimDeCursoFiltrado(PIN_FC_A) || fimDeCursoFiltrado(PIN_FC_B)) {
    if (modo != PARADO) Serial.println("Fim de curso acionado! Parando.");
    modo = PARADO;
    aposCentro = PARADO;
    termoI = 0.0f;
    termoD = 0.0f;
    vMs = 0.0f;
    aplicarVelocidade(0.0f);
    return;
  }

  switch (modo) {
    case PARADO:
      rampaPara(0.0f, A_FREIO_MS2, dt);
      break;

    case IR_PARA: {
      float dPassos = (float)(alvoPassos - posicao);
      float d = dPassos / passosPorM;
      float vDes = 0.0f;
      if (fabsf(dPassos) > 2.0f) {
        vDes = sqrtf(2.0f * 0.8f * A_IR_MS2 * fabsf(d));
        if (vDes > V_IR_MS) vDes = V_IR_MS;
        if (d < 0.0f) vDes = -vDes;
      }
      rampaPara(vDes, A_IR_MS2, dt);
      if (fabsf(dPassos) <= 2.0f && fabsf(vMs) < 0.005f) {
        modo = aposCentro;
        aposCentro = PARADO;
        chegouCentroEm = millis();
        termoI = 0.0f;
        termoD = 0.0f;
        vMs = 0.0f;
        Serial.println("Chegou ao centro.");
        mostrarPosicao();
      }
      break;
    }

    case AGUARDAR_TOPO: {
      vMs = 0.0f;
      float psi = wrapPi(PI - phi);  // Erro angular em relação à vertical superior (psi = 0 no topo)
      if (usarSwingup) {
        if (millis() - chegouCentroEm >= 1500) modo = SWINGUP;
      } else if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f &&
                 fabsf(omega) < CAPTURA_VEL) {
        resetarEstadosPID(psi, -omega);
        modo = EQUILIBRIO;
        Serial.printf("PID (%s, Ts=%.1f ms) capturou o pendulo.\n", nomeMetodo(), tsPid * 1000.0f);
      }
      break;
    }

    case SWINGUP: {
      float psi = wrapPi(PI - phi);
      float psiDot = -omega;

      // Controle baseado na energia normalizada (En = 1 no equilíbrio superior)
      float En = 0.5f * (omega / W0) * (omega / W0) - cosf(phi);
      float dEn = ALVO_EN - En;
      float s = omega * cosf(phi);
      float sg = (fabsf(omega) < 0.2f) ? 1.0f : ((s > 0.0f) ? 1.0f : -1.0f);
      float u = limitar(K_SW * dEn, -A_SW_MAX, A_SW_MAX);
      a = -u * sg - KX_SW * x - KV_SW * vMs;

      if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f && fabsf(psiDot) < CAPTURA_VEL) {
        resetarEstadosPID(psi, psiDot);
        modo = EQUILIBRIO;
        Serial.printf("Capturado! Equilibrando com PID %s (Ts=%.1f ms)...\n",
                      nomeMetodo(), tsPid * 1000.0f);
      }
      break;
    }

    case EQUILIBRIO: {
      float psi = wrapPi(PI - phi);
      if (fabsf(psi) > SAIDA_GRAUS * PI / 180.0f) {
        termoI = 0.0f;
        termoD = 0.0f;
        modo = usarSwingup ? SWINGUP : PARADO;
        if (!usarSwingup) { vMs = 0.0f; aplicarVelocidade(0.0f); }
        Serial.println("Perdeu equilibrio.");
        break;
      }

      // Atualização do PID discreto na taxa 1 / tsPid com segurador de ordem zero (ZOH)
      uint32_t agoraUs = micros();
      uint32_t tsUs = (uint32_t)(tsPid * 1e6f);
      if ((uint32_t)(agoraUs - tUltimoPID) >= tsUs) {
        float h = (uint32_t)(agoraUs - tUltimoPID) * 1e-6f;
        if (h > 3.0f * tsPid) h = tsPid;
        tUltimoPID = agoraUs;

        float dPsi = psi - psiAnterior;
        float uP = KP * psi;
        float candI = termoI;
        float uD = termoD;

        if (metodoPID == MET_FORWARD) {
          // Euler Forward: s = (z - 1) / h
          candI = termoI + KI * h * psiAnterior;
          float alphaF = 1.0f - (h / TAU_F);
          if (alphaF < -0.95f) alphaF = -0.95f;
          uD = alphaF * termoD + (KD / TAU_F) * dPsi;
        }
        else if (metodoPID == MET_BACKWARD) {
          // Euler Backward: s = (z - 1) / (z * h)
          candI = termoI + KI * h * psi;
          float alphaB = TAU_F / (TAU_F + h);
          uD = alphaB * termoD + (KD / (TAU_F + h)) * dPsi;
        }
        else {
          // Tustin (Bilinear): s = (2 / h) * (z - 1) / (z + 1)
          candI = termoI + 0.5f * KI * h * (psi + psiAnterior);
          float alphaT = (2.0f * TAU_F - h) / (2.0f * TAU_F + h);
          uD = alphaT * termoD + (2.0f * KD / (2.0f * TAU_F + h)) * dPsi;
        }

        // Anti-windup condicional (clamping)
        candI = limitar(candI, -I_MAX, I_MAX);
        float base = uP + uD + KX * x + KV * vMs;
        float bruto = base + candI;
        bool saturou = fabsf(bruto) > A_BAL_MAX;

        if (!saturou || (bruto > A_BAL_MAX && psi < 0.0f) || (bruto < -A_BAL_MAX && psi > 0.0f)) {
          termoI = candI;
        }
        termoD = uD;
        psiAnterior = psi;
        uHoldPID = limitar(base + termoI, -A_BAL_MAX, A_BAL_MAX);
        calculouPID = true;
      }

      a = uHoldPID;
      break;
    }
  }

  // Integração da aceleração comandada com envelope de frenagem nas extremidades do trilho
  if (modo == SWINGUP || modo == EQUILIBRIO) {
    float vBruta = vMs + a * dt;
    vMs = limitar(vBruta, -vMax, vMax);
    bool limitouVelocidade = (vMs != vBruta);

    float dB = (limiteB - posicao) / passosPorM - MARGEM_M;
    float dA = posicao / passosPorM - MARGEM_M;
    if (dB < 0.0f) dB = 0.0f;
    if (dA < 0.0f) dA = 0.0f;
    float vB = sqrtf(2.0f * A_FREIO_MS2 * dB);
    float vA = sqrtf(2.0f * A_FREIO_MS2 * dA);
    if (vMs > vB)  { vMs = vB;  limitouVelocidade = true; }
    if (vMs < -vA) { vMs = -vA; limitouVelocidade = true; }

    if (calculouPID && limitouVelocidade) termoI = integralAnterior;
  }

  vMs = limitar(vMs, -vMax, vMax);
  aplicarVelocidade(vMs);
}

void tarefaControle() {
  uint32_t agora = micros();
  if ((uint32_t)(agora - tCtl) < 1000) return;  // Malha base fixa em 1 kHz
  float dt = (uint32_t)(agora - tCtl) * 1e-6f;
  tCtl = agora;

  if (dt > 0.100f && modo != PARADO) {
    modo = PARADO;
    aposCentro = PARADO;
    termoI = 0.0f;
    termoD = 0.0f;
    vMs = 0.0f;
    aplicarVelocidade(0.0f);
    Serial.println("Controle travou (> 100 ms). Parado.");
    return;
  }
  if (dt > 0.015f) dt = 0.015f;

  controle(dt);
}

void tratarComando(char c) {
  if (lendoTs) {
    if (c == ' ' || c == '=' || c == ':') return;
    if (isdigit((unsigned char)c) || c == '.' || c == ',') {
      if (idxTs < sizeof(bufTs) - 1) {
        bufTs[idxTs++] = (c == ',') ? '.' : c;
      }
      tInicioLeituraTs = millis();
      return;
    }
    if (c == '\n' || c == '\r') {
      finalizarLeituraTs();
      return;
    }
    if (idxTs > 0) finalizarLeituraTs();
    else lendoTs = false;
  }

  switch (tolower((unsigned char)c)) {
    case '1':
      metodoPID = MET_FORWARD;
      Serial.printf("Metodo: 1 - FORWARD (Ts = %.1f ms)\n", tsPid * 1000.0f);
      if (zeroDefinido && modo == PARADO) iniciarCiclo(true);
      break;
    case '2':
      metodoPID = MET_BACKWARD;
      Serial.printf("Metodo: 2 - BACKWARD (Ts = %.1f ms)\n", tsPid * 1000.0f);
      if (zeroDefinido && modo == PARADO) iniciarCiclo(true);
      break;
    case '3':
      metodoPID = MET_TUSTIN;
      Serial.printf("Metodo: 3 - TUSTIN (Ts = %.1f ms)\n", tsPid * 1000.0f);
      if (zeroDefinido && modo == PARADO) iniciarCiclo(true);
      break;
    case 't':
      lendoTs = true;
      idxTs = 0;
      bufTs[0] = '\0';
      tInicioLeituraTs = millis();
      break;
    case 'u':
    case 'i':
      iniciarCiclo(true);
      break;
    case 'e':
      iniciarCiclo(false);
      break;
    case 's':
      modo = PARADO;
      aposCentro = PARADO;
      termoI = 0.0f;
      termoD = 0.0f;
      Serial.println("Parando.");
      break;
    case 'a': case 'b': case 'c':
      termoI = 0.0f;
      termoD = 0.0f;
      aposCentro = PARADO;
      alvoPassos = tolower((unsigned char)c) == 'a' ? 0 : (tolower((unsigned char)c) == 'b' ? limiteB : limiteB / 2);
      modo = IR_PARA;
      break;
    case 'z':
      if (modo != PARADO || fabsf(vMs) > 0.001f) { Serial.println("Pare antes de zerar (comando s)."); break; }
      zerarEncoder();
      iniciarHistorico();
      zeroDefinido = true;
      Serial.println("Zero definido: pendulo pendurado = 0 graus.");
      break;
    case 'p':
      mostrarPosicao();
      break;
    case '\n': case '\r': case ' ':
      break;
    default:
      Serial.println("Comandos: 1(Forward) 2(Backward) 3(Tustin) | t<ms> | u/i(swing+PID) e(manual) s(parar) z(zero) p(pos)");
  }
}

void setup() {
  Serial.setTxBufferSize(1024);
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
  digitalWrite(PIN_EN, LOW);
  delay(500);

  if (fimDeCursoHoming(PIN_FC_A) && fimDeCursoHoming(PIN_FC_B)) {
    parar("os dois fins de curso estao acionados (fio solto ou logica errada)");
  }

  // Rotina de homing e medição automática do curso útil entre A e B
  Serial.println("Procurando fim de curso A...");
  if (!fimDeCursoHoming(PIN_FC_A)) {
    if (andarAteFimDeCurso(PIN_FC_A, DIR_PARA_A, INTERVALO_HOMING_US) < 0)
      parar("fim de curso A nao encontrado");
  }
  andarPassos(RECUO_PASSOS, DIR_PARA_B, INTERVALO_HOMING_US);
  if (fimDeCursoHoming(PIN_FC_A)) parar("FC A nao liberou apos recuo");
  posicao = 0;

  Serial.println("Medindo ate o fim de curso B...");
  if (andarAteFimDeCurso(PIN_FC_B, DIR_PARA_B, INTERVALO_MEDIDA_US) < 0)
    parar("fim de curso B nao encontrado");
  long distanciaPassos = posicao;
  andarPassos(RECUO_PASSOS, DIR_PARA_A, INTERVALO_HOMING_US);
  if (fimDeCursoHoming(PIN_FC_B)) parar("FC B nao liberou apos recuo");
  limiteB = posicao;
  if (limiteB <= 2 * RECUO_PASSOS) parar("curso medido invalido");

  if (CURSO_REAL_M > 0.0f) passosPorM = (distanciaPassos + RECUO_PASSOS) / CURSO_REAL_M;

  Serial.printf("Curso: %ld passos | %.0f passos/m | curso util %.0f mm\n",
                distanciaPassos, passosPorM, 1000.0f * limiteB / passosPorM);

  limiteInfA = 0;
  limiteSupB = limiteB;

  iniciarHistorico();
  iniciarTimer();

  alvoPassos = limiteB / 2;
  modo = IR_PARA;
  zeroDefinido = false;
  Serial.printf("Ts_PID = %.1f ms. Indo ao meio; apos parar, envie z.\n", tsPid * 1000.0f);

  tCtl = micros();
}

void loop() {
  if (Serial.available()) tratarComando(Serial.read());

  // Finaliza leitura de Ts se o terminal não enviar terminador de linha
  if (lendoTs && idxTs > 0 && (millis() - tInicioLeituraTs >= 150)) {
    finalizarLeituraTs();
  }

  tarefaControle();

  static uint32_t tPrint = 0;
  if ((modo == SWINGUP || modo == EQUILIBRIO) && millis() - tPrint > 200) {
    tPrint = millis();
    float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
    char linha[120];
    int n = snprintf(linha, sizeof(linha), "%s[%s | Ts=%.1fms] ang=%.1f x=%.0fmm v=%.3f I=%.3f\n",
      modo == SWINGUP ? "SWING" : "PID", nomeMetodo(), tsPid * 1000.0f, anguloGraus(), x_mm, vMs, termoI);
    if (n > 0 && n < (int)sizeof(linha) && Serial.availableForWrite() >= n)
      Serial.write((const uint8_t*)linha, n);
  }
}