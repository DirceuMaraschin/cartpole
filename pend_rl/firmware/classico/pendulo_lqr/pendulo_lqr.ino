// ESP32 - Pendulo invertido sobre carrinho com motor de passo (DRV8825, microstep 1/8)
// CONTROLADOR LQR DISCRETO (Ts = 1 ms) - Sintonia Teorica Base (Regra de Bryson)
// MODO AUTONOMO: Homing -> Medicao -> Centro -> Espera 5s (motor mudo) -> Zera -> Swing-Up + LQR

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <ctype.h>
#include <math.h>

// PINOS (ESP32 Classico)
const int PIN_STEP  = 25;
const int PIN_DIR   = 26;
const int PIN_EN    = 27;
const int PIN_FC_A  = 32;
const int PIN_FC_B  = 33;
const int PIN_ENC_A = 18;
const int PIN_ENC_B = 19;

// CONFIGURACAO BASICA
const int ACIONADO   = HIGH;   // fim de curso NF: acionado/aberto = HIGH
const int DIR_PARA_A = LOW;    
const int DIR_PARA_B = HIGH;

const int  PASSOS_POR_VOLTA    = 200 * 8;  // 1600 (DRV8825: M0=ON, M1=ON, M2=OFF)
const long INTERVALO_HOMING_US = 800;
const long INTERVALO_MEDIDA_US = 500;
const long RECUO_PASSOS        = 80;
const long LIMITE_PASSOS       = 200000;

const int CONTAGENS_POR_VOLTA = 600 * 4;   // 2400 (x4)
const int ENC_SINAL = -1;                  

// MECANICA (Comprimento equivalente real obtido de wn = 6.5714 rad/s)
const float CURSO_REAL_M = 0.0;
const float PASSOS_POR_M_PADRAO = 40000.0;
const float L_EQ_M = 0.2272f;

// LIMITES DE MOVIMENTO
const float V_MAX_PASSOS = 18000.0;  // passos/s
const float A_IR_MS2     = 1.0;      // aceleracao de deslocamento (m/s^2)
const float V_IR_MS      = 0.15;     // velocidade de deslocamento (m/s)
const float A_FREIO_MS2  = 8.0;      // freada perto das extremidades (m/s^2)
const float MARGEM_M     = 0.01;     // folga das extremidades

// SWING-UP (Suave e sem tranco)
const float ALVO_EN  = 1.20f;  // Energia alvo ligeiramente acima do topo (1.0)
const float K_SW     = 7.8f;   // Ganho de bombeamento de energia suavizado
const float A_SW_MAX = 4.8f;   // Aceleracao maxima durante o swing-up (m/s^2)
const float KX_SW    = 7.0f;   // Mola de centragem durante o swing-up
const float KV_SW    = 1.4f;   // Amortecimento durante o swing-up

// CONTROLADOR LQR DISCRETO (Ts = 0.001 s) - Sintonia Teorica Base (Regra de Bryson)
// Modelo identificado: J = 0.001216 kg.m^2, b = 0.000100 N.m.s/rad, m = 0.042 kg, l = 0.1275 m
// Matriz de ponderacao: Q1 = diag([25, 1, 100, 1]), R1 = 0.5 (Discretizacao Tustin)
const float CAPTURA_GRAUS = 26.0f;   // Janela de captura no topo
const float CAPTURA_VEL   = 7.0f;    // Velocidade angular maxima aceita na captura
const float SAIDA_GRAUS   = 40.0f;   // Limite angular antes de retomar swing-up

const float K_LQR_X    = 7.0020f;   // Ganho de posicao do carrinho (x)
const float K_LQR_V    = 6.8086f;   // Ganho de velocidade do carrinho (v)
const float K_LQR_PSI  = 40.9101f;  // Ganho de erro angular (psi)
const float K_LQR_DPSI = 5.9791f;   // Ganho de velocidade angular (psi_dot)

const float A_BAL_MAX = 8.5f;

// VARIAVEIS GLOBAIS
void parar(const char* motivo);

volatile long posicao = 0;
long limiteB = 0;
float passosPorM = PASSOS_POR_M_PADRAO;
volatile long limiteInfA = -1000000000L;
volatile long limiteSupB =  1000000000L;

const float W0 = sqrtf(9.81f / L_EQ_M);

// Encoder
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

// Controle de modos
enum Modo { PARADO, IR_PARA, AGUARDAR_TOPO, SWINGUP, EQUILIBRIO };
Modo modo = PARADO;
Modo aposCentro = PARADO;

// Gerador de passos por timer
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
  float zonaMorta = (modo == EQUILIBRIO) ? 35.0f : 1.0f;  // Silencia o LQR parado, deixa o Swing-Up partir livre
  if (a < zonaMorta) {
    dirCmd = 0;
    incFase = 0;
    return;
  }
  incFase = (uint32_t)(a * 65536.0f / TICK_HZ);
  dirCmd = (vp > 0) ? 1 : -1;
}

// Homing e medicao
bool fimDeCurso(int pino) {
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(200);
  if (digitalRead(pino) != ACIONADO) return false;
  delayMicroseconds(200);
  return digitalRead(pino) == ACIONADO;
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
  digitalWrite(PIN_EN, HIGH);
  Serial.print("ERRO: ");
  Serial.println(motivo);
  while (true) delay(1000);
}

// Estimativa de angulo e velocidade angular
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
    omega = 0.82f * omega + 0.18f * bruto; // Filtro suavizado: reduz vibracao e ruido acustico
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

// Variaveis de estado do controle
bool usarSwingup = true;
bool autoZeroAoChegar = false;
uint32_t chegouCentroEm = 0;

float vMs = 0;
long alvoPassos = 0;
bool zeroDefinido = false;
uint32_t tCtl = 0;

bool gravarDados = false;
uint32_t tInicioGravacao = 0;

void rampaPara(float vDes, float aMax, float dt) {
  float dv = vDes - vMs;
  float passo = aMax * dt;
  if (dv > passo) dv = passo;
  else if (dv < -passo) dv = -passo;
  vMs += dv;
}

void mostrarPosicao() {
  float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
  Serial.printf("Posicao: %ld passos (%.0f mm do centro) | Angulo: %.1f graus\n",
                (long)posicao, x_mm, anguloGraus());
}

void controle(float dt) {
  atualizarAngulo();

  // Desliga corrente das bobinas quando parado ou aguardando para silenciar o zunido
  bool motorAtivo = (modo == IR_PARA || modo == SWINGUP || modo == EQUILIBRIO);
  digitalWrite(PIN_EN, motorAtivo ? LOW : HIGH);

  float x = (posicao - limiteB / 2) / passosPorM;
  float vMax = V_MAX_PASSOS / passosPorM;
  float a = 0;

  if (fimDeCurso(PIN_FC_A) || fimDeCurso(PIN_FC_B)) {
    if (modo != PARADO) Serial.println("Fim de curso acionado! Parando.");
    modo = PARADO;
    aposCentro = PARADO;
    autoZeroAoChegar = false;
    gravarDados = false;
    vMs = 0;
    aplicarVelocidade(0);
    digitalWrite(PIN_EN, HIGH);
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
        Serial.println("Chegou ao centro. Aguardando 5s (motor desligado) para zerar e iniciar swing-up...");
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
          digitalWrite(PIN_EN, LOW);
          modo = SWINGUP;
        }
      } else if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f &&
                 fabsf(omega) < CAPTURA_VEL) {
        digitalWrite(PIN_EN, LOW);
        modo = EQUILIBRIO;
        Serial.println("LQR capturou o pendulo.");
      }
      break;
    }

    case SWINGUP: {
      float psi = wrapPi(PI - phi);
      float psiDot = -omega;

      float En = 0.5f * (omega / W0) * (omega / W0) - cosf(phi);
      float dEn = ALVO_EN - En;

      float s = omega * cosf(phi) + 2.0f * sinf(phi);
      float sg = tanhf(4.0f * s);  // Reversao suave sem tranco mecanico

      float u = limitar(K_SW * dEn, -A_SW_MAX, A_SW_MAX);
      a = -u * sg - KX_SW * x - KV_SW * vMs;

      if (fabsf(psi) < CAPTURA_GRAUS * PI / 180.0f && fabsf(psiDot) < CAPTURA_VEL) {
        modo = EQUILIBRIO;
        Serial.println("Capturado! Equilibrando com LQR...");
      }
      break;
    }

    case EQUILIBRIO: {
      float psi = wrapPi(PI - phi);
      float psiDot = -omega;
      if (fabsf(psi) > SAIDA_GRAUS * PI / 180.0f) {
        modo = usarSwingup ? SWINGUP : PARADO;
        if (!usarSwingup) { vMs = 0; aplicarVelocidade(0); }
        Serial.println("Perdeu equilibrio: retomando swing-up...");
        break;
      }

      // Lei de controle por realimentacao de estados LQR: u[k] = K * x[k]
      float u_lqr = K_LQR_X * x + K_LQR_V * vMs + K_LQR_PSI * psi + K_LQR_DPSI * psiDot;
      a = limitar(u_lqr, -A_BAL_MAX, A_BAL_MAX);
      break;
    }
  }

  if (modo == SWINGUP || modo == EQUILIBRIO) {
    float vBruta = vMs + a * dt;
    vMs = limitar(vBruta, -vMax, vMax);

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
    digitalWrite(PIN_EN, HIGH);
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
      gravarDados = false;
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
      gravarDados = false;
      Serial.println("Parando.");
      break;
    case 'g':
      gravarDados = !gravarDados;
      if (gravarDados) {
        tInicioGravacao = millis();
        Serial.println("tempo_s,erro_angulo_graus,posicao_carrinho_mm");
      } else {
        Serial.println("Gravacao encerrada.");
      }
      break;
    case 'a': case 'b': case 'c':
      aposCentro = PARADO;
      gravarDados = false;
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
    case '\n': case '\r': case ' ': break;
    default:
      Serial.println("Comandos: i (swing-up+LQR), e (LQR manual), g (gravar CSV), s (parar), a/b/c (mover), z (zero), p (posicao)");
  }
}

// SETUP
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
  digitalWrite(PIN_EN, LOW);
  delay(500);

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

  // INICIO AUTOMATICO COMPLETO:
  // Vai ao centro -> aguarda 5s -> zera encoder -> inicia Swing-Up + LQR
  alvoPassos = limiteB / 2;
  usarSwingup = true;
  autoZeroAoChegar = true;
  aposCentro = AGUARDAR_TOPO;
  modo = IR_PARA;
  zeroDefinido = false;

  Serial.println("3/4 - Indo ao centro automaticamente...");
}

// LOOP
void loop() {
  if (Serial.available()) tratarComando(Serial.read());
  tarefaControle();

  static uint32_t tPrint = 0;
  if (gravarDados && millis() - tPrint >= 10) {
    tPrint = millis();
    float t_s = (tPrint - tInicioGravacao) * 0.001f;
    float psi_deg = wrapPi(PI - phi) * 180.0f / PI;
    float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;

    char linha[64];
    int n = snprintf(linha, sizeof(linha), "%.3f,%.2f,%.1f\n", t_s, psi_deg, x_mm);
    if (n > 0 && n < (int)sizeof(linha) && Serial.availableForWrite() >= n) {
      Serial.write((const uint8_t*)linha, n);
    }
  } else if (!gravarDados && (modo == SWINGUP || modo == EQUILIBRIO) && millis() - tPrint > 200) {
    tPrint = millis();
    float x_mm = (posicao - limiteB / 2) * 1000.0f / passosPorM;
    char linha[110];
    int n = snprintf(linha, sizeof(linha), "%s ang=%.1f x=%.0fmm v=%.3f\n",
      modo == SWINGUP ? "SWING" : "LQR", anguloGraus(), x_mm, vMs);
    if (n > 0 && n < (int)sizeof(linha) && Serial.availableForWrite() >= n)
      Serial.write((const uint8_t*)linha, n);
  }
}