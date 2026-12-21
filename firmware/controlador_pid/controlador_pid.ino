/*
 * Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
 * Etapa 4: Controlador PID Discreto em Tempo Real no ESP32 (Caminho 2)
 *
 * Ordem deterministica EXATA a cada periodo Ts = 20 ms (50 Hz):
 *   (1) Aguardar timer deterministico (esp_timer)
 *   (2) Ler sensor optico (GPIO 27, PPR = 2, debounce 8 ms + mediana-3) -> y[k] (RPM)
 *   (3) Calcular sinal de controle u[k] (% PWM) com PID + anti-windup + derivativa filtrada
 *   (4) Aplicar PWM imediatamente
 *   (5) Atualizar estados internos e enviar telemetria CSV: k,r,y,u
 *
 * Ligacoes fisicas validadas (NAO ALTERAR):
 *   GPIO 33 -> P1   (ativo em HIGH, desligado em LOW)
 *   GPIO 25 -> PWM2 (ativo em HIGH, 5 kHz, 10 bits)
 *   GPIO 26 -> N2   (ativo em HIGH, desligado em LOW)
 *   GPIO 27 <- J7   (2.2k + 3.3k em serie, INPUT_PULLDOWN, 2 PPR)
 *
 * Comandos via Serial (115200 baud, terminar com '\n'):
 *   t                 -> Ensaio automatico (650 -> 1100 -> 750 -> 0 RPM, 11 s)
 *   g <kp> <ki> <kd>  -> Ajusta ganhos do PID em tempo real
 *   r <rpm>           -> Define referencia fixa em malha fechada (0 = parar)
 *   0                 -> Para motor imediatamente e aborta ensaio
 */

#include <Arduino.h>
#include <esp_timer.h>
#include <cstring>
#include <cstdlib>

// Pinos (NAO ALTERAR)
static constexpr uint8_t PIN_P1     = 33;
static constexpr uint8_t PIN_PWM2   = 25;
static constexpr uint8_t PIN_N2     = 26;
static constexpr uint8_t PIN_SENSOR = 27;

// Parametros PWM (LEDC)
static constexpr uint32_t PWM_FREQ_HZ  = 5000;
static constexpr uint8_t  PWM_RES_BITS = 10;
static constexpr uint32_t PWM_MAX_DUTY = (1UL << PWM_RES_BITS) - 1UL;

// Parametros de amostragem e sensor
static constexpr uint32_t TS_MS           = 20UL;
static constexpr uint64_t TS_US           = TS_MS * 1000ULL;
static constexpr float    TS_S            = static_cast<float>(TS_MS) / 1000.0f;
static constexpr float    SENSOR_PPR      = 2.0f;
static constexpr uint32_t DEBOUNCE_US     = 8000UL;    // 8 ms -> rejeita picos > 3750 RPM
static constexpr uint32_t TIMEOUT_STOP_US = 350000UL;  // 350 ms sem pulso => 0 RPM

// Limites do atuador e filtro derivativo
static constexpr float U_MIN_PCT  = 0.0f;
static constexpr float U_MAX_PCT  = 100.0f;
static constexpr float TAU_DF_S   = 0.04f;  // Constante de tempo do filtro derivativo (40 ms)
static constexpr float ALPHA_DF   = TS_S / (TAU_DF_S + TS_S);

enum class ModoCtrl : uint8_t {
  IDLE = 0,
  ENSAIO_AUTO,
  MANUAL_REF
};

// Variaveis compartilhadas com ISR do sensor
static portMUX_TYPE g_sensorMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_lastPulseUs  = 0;
static volatile uint32_t g_dtHist[3]    = {0, 0, 0};
static volatile uint8_t  g_dtHistIdx    = 0;
static volatile uint8_t  g_dtHistCount  = 0;

// Timer deterministico
static volatile bool g_timerTick = false;
static esp_timer_handle_t g_ctrlTimer = nullptr;

// Ganhos PID (valores iniciais conservadores baseados em IMC/ZN)
static float g_kp = 0.0250f;
static float g_ki = 0.4500f;
static float g_kd = 0.0003f;

// Estados do controlador (atualizados APENAS na etapa 5)
static ModoCtrl g_modo     = ModoCtrl::IDLE;
static uint32_t g_k        = 0;
static float    g_refRpm   = 0.0f;
static float    g_integral = 0.0f;
static float    g_dFilt    = 0.0f;
static float    g_yPrev    = 0.0f;

// Buffer de linha serial
static char   g_rxBuf[96];
static size_t g_rxLen = 0;

static void IRAM_ATTR onSensorRising() {
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&g_sensorMux);
  const uint32_t dt = now - g_lastPulseUs;
  if (g_lastPulseUs == 0 || dt >= DEBOUNCE_US) {
    if (g_lastPulseUs != 0) {
      g_dtHist[g_dtHistIdx] = dt;
      g_dtHistIdx = (g_dtHistIdx + 1) % 3;
      if (g_dtHistCount < 3) {
        g_dtHistCount++;
      }
    }
    g_lastPulseUs = now;
  }
  portEXIT_CRITICAL_ISR(&g_sensorMux);
}

static void IRAM_ATTR onCtrlTimer(void* /*arg*/) {
  g_timerTick = true;
}

static uint32_t median3(uint32_t a, uint32_t b, uint32_t c) {
  if (a > b) { uint32_t t = a; a = b; b = t; }
  if (b > c) { uint32_t t = b; b = c; c = t; }
  if (a > b) { uint32_t t = a; a = b; b = t; }
  return b;
}

static void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_PWM2, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_PWM2, 0);
#else
  ledcSetup(0, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_PWM2, 0);
  ledcWrite(0, 0);
#endif
}

static void pwmSetDuty(uint32_t duty) {
  if (duty > PWM_MAX_DUTY) {
    duty = PWM_MAX_DUTY;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_PWM2, duty);
#else
  ledcWrite(0, duty);
#endif
}

static void pararMotor() {
  pwmSetDuty(0);
  digitalWrite(PIN_N2, LOW);
  digitalWrite(PIN_P1, LOW);
}

static void aplicarPwmPercentual(float uPct) {
  if (uPct <= 0.0f) {
    pararMotor();
    return;
  }
  if (uPct > U_MAX_PCT) {
    uPct = U_MAX_PCT;
  }
  const uint32_t duty = static_cast<uint32_t>((uPct / 100.0f) * static_cast<float>(PWM_MAX_DUTY) + 0.5f);
  digitalWrite(PIN_P1, HIGH);
  digitalWrite(PIN_N2, HIGH);
  pwmSetDuty(duty);
}

static void resetEstados() {
  portENTER_CRITICAL(&g_sensorMux);
  g_lastPulseUs = 0;
  g_dtHist[0]   = 0;
  g_dtHist[1]   = 0;
  g_dtHist[2]   = 0;
  g_dtHistIdx   = 0;
  g_dtHistCount = 0;
  portEXIT_CRITICAL(&g_sensorMux);

  g_k        = 0;
  g_integral = 0.0f;
  g_dFilt    = 0.0f;
  g_yPrev    = 0.0f;
}

static float lerVelocidadeRpm() {
  uint32_t lastPulseUs = 0;
  uint32_t h0 = 0, h1 = 0, h2 = 0;
  uint8_t  count = 0;
  uint8_t  idx = 0;

  portENTER_CRITICAL(&g_sensorMux);
  lastPulseUs = g_lastPulseUs;
  h0          = g_dtHist[0];
  h1          = g_dtHist[1];
  h2          = g_dtHist[2];
  count       = g_dtHistCount;
  idx         = g_dtHistIdx;
  portEXIT_CRITICAL(&g_sensorMux);

  if (lastPulseUs == 0 || count == 0) {
    return 0.0f;
  }

  const uint32_t now = micros();
  const uint32_t elapsedUs = now - lastPulseUs;
  if (elapsedUs >= TIMEOUT_STOP_US) {
    return 0.0f;
  }

  uint32_t dtFiltUs = 0;
  if (count >= 3) {
    dtFiltUs = median3(h0, h1, h2);
  } else {
    const uint8_t prevIdx = (idx + 2) % 3;
    dtFiltUs = (prevIdx == 0) ? h0 : ((prevIdx == 1) ? h1 : h2);
  }

  if (dtFiltUs == 0) {
    return 0.0f;
  }

  const uint32_t effDtUs = (elapsedUs > dtFiltUs) ? elapsedUs : dtFiltUs;
  return 60.0e6f / (SENSOR_PPR * static_cast<float>(effDtUs));
}

static float calcularPid(float r, float y, float* outIntegralNext, float* outDFiltNext) {
  if (r <= 0.0f) {
    *outIntegralNext = 0.0f;
    *outDFiltNext    = 0.0f;
    return 0.0f;
  }

  const float e = r - y;

  // Proporcional
  const float pTerm = g_kp * e;

  // Derivativo na medicao (evita derivative kick) com filtro de 1a ordem
  const float dRaw   = -(y - g_yPrev) / TS_S;
  const float dFilt  = ALPHA_DF * dRaw + (1.0f - ALPHA_DF) * g_dFilt;
  const float dTerm  = g_kd * dFilt;

  // Integral candidato (Euler backward)
  const float iCand = g_integral + g_ki * TS_S * e;

  // Saida bruta e saturacao
  const float uRaw = pTerm + iCand + dTerm;
  float uSat = uRaw;
  if (uSat > U_MAX_PCT) uSat = U_MAX_PCT;
  if (uSat < U_MIN_PCT) uSat = U_MIN_PCT;

  // Anti-windup por clamping condicional
  float iNext = g_integral;
  const bool saturadoAlto  = (uRaw > U_MAX_PCT) && (e > 0.0f);
  const bool saturadoBaixo = (uRaw < U_MIN_PCT) && (e < 0.0f);
  if (!saturadoAlto && !saturadoBaixo) {
    iNext = iCand;
    if (iNext > U_MAX_PCT) iNext = U_MAX_PCT;
    if (iNext < U_MIN_PCT) iNext = U_MIN_PCT;
  }

  *outIntegralNext = iNext;
  *outDFiltNext    = dFilt;
  return uSat;
}

static void processarLinhaSerial(char* line) {
  while (*line == ' ' || *line == '\t') {
    line++;
  }
  if (*line == '\0') {
    return;
  }

  if (line[0] == '0' && (line[1] == '\0' || line[1] == ' ')) {
    const bool estavaAtivo = (g_modo != ModoCtrl::IDLE);
    pararMotor();
    g_modo   = ModoCtrl::IDLE;
    g_refRpm = 0.0f;
    resetEstados();
    Serial.println(estavaAtivo ? F("#ABORTED") : F("#STOPPED"));
    return;
  }

  if (line[0] == 'g' || line[0] == 'G') {
    float kp = g_kp, ki = g_ki, kd = g_kd;
    if (sscanf(line + 1, "%f %f %f", &kp, &ki, &kd) == 3) {
      g_kp = kp;
      g_ki = ki;
      g_kd = kd;
      Serial.printf("#GAINS,Kp=%.5f,Ki=%.5f,Kd=%.6f\n", g_kp, g_ki, g_kd);
    } else {
      Serial.println(F("#ERR,uso: g <kp> <ki> <kd>"));
    }
    return;
  }

  if (line[0] == 't' || line[0] == 'T') {
    pararMotor();
    resetEstados();
    g_modo      = ModoCtrl::ENSAIO_AUTO;
    g_timerTick = false;
    Serial.printf("#START,mode=pid_auto,Ts_ms=%lu,PPR=%.0f,Kp=%.5f,Ki=%.5f,Kd=%.6f\n",
                  static_cast<unsigned long>(TS_MS),
                  SENSOR_PPR,
                  g_kp,
                  g_ki,
                  g_kd);
    Serial.println(F("k,r,y,u"));
    return;
  }

  if (line[0] == 'r' || line[0] == 'R') {
    float novaRef = 0.0f;
    if (sscanf(line + 1, "%f", &novaRef) == 1) {
      if (novaRef <= 0.0f) {
        pararMotor();
        g_modo   = ModoCtrl::IDLE;
        g_refRpm = 0.0f;
        resetEstados();
        Serial.println(F("#STOPPED"));
      } else {
        if (g_modo != ModoCtrl::MANUAL_REF) {
          resetEstados();
          g_modo      = ModoCtrl::MANUAL_REF;
          g_timerTick = false;
          Serial.printf("#START,mode=pid_manual,Ts_ms=%lu,PPR=%.0f,Kp=%.5f,Ki=%.5f,Kd=%.6f\n",
                        static_cast<unsigned long>(TS_MS),
                        SENSOR_PPR,
                        g_kp,
                        g_ki,
                        g_kd);
          Serial.println(F("k,r,y,u"));
        }
        g_refRpm = novaRef;
        Serial.printf("#REF,r=%.2f\n", g_refRpm);
      }
    }
    return;
  }
}

static void lerSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      g_rxBuf[g_rxLen] = '\0';
      processarLinhaSerial(g_rxBuf);
      g_rxLen = 0;
    } else if (g_rxLen + 1 < sizeof(g_rxBuf)) {
      g_rxBuf[g_rxLen++] = c;
    }
  }
}

void setup() {
  // 1. Garantia imediata de motor parado
  digitalWrite(PIN_P1, LOW);
  pinMode(PIN_P1, OUTPUT);

  digitalWrite(PIN_N2, LOW);
  pinMode(PIN_N2, OUTPUT);

  digitalWrite(PIN_PWM2, LOW);
  pinMode(PIN_PWM2, OUTPUT);

  pwmInit();
  pararMotor();

  // 2. Sensor optico
  pinMode(PIN_SENSOR, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIN_SENSOR), onSensorRising, RISING);

  // 3. Serial
  Serial.begin(115200);
  delay(400);
  Serial.printf("#READY,Sistemas_Controle_II_G4,PID_Discreto,Ts_ms=%lu,PPR=%.0f,Kp=%.5f,Ki=%.5f,Kd=%.6f\n",
                static_cast<unsigned long>(TS_MS),
                SENSOR_PPR,
                g_kp,
                g_ki,
                g_kd);
  Serial.println(F("#MOTOR_PARADO (P1=LOW, N2=LOW, PWM2=0%)"));

  // 4. Timer deterministico de 20 ms (50 Hz)
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = &onCtrlTimer;
  timerArgs.name     = "pid_timer";
  esp_timer_create(&timerArgs, &g_ctrlTimer);
  esp_timer_start_periodic(g_ctrlTimer, TS_US);
}

void loop() {
  lerSerial();

  // (1) Aguardar timer deterministico (Ts = 20 ms)
  if (!g_timerTick) {
    return;
  }
  g_timerTick = false;

  if (g_modo == ModoCtrl::IDLE) {
    return;
  }

  // (2) Ler sensor -> y[k] (RPM)
  const float yRpm = lerVelocidadeRpm();

  // (3) Definir referencia r[k] e calcular controle u[k] (% PWM)
  float rRpm = g_refRpm;
  bool encerrar = false;

  if (g_modo == ModoCtrl::ENSAIO_AUTO) {
    // k = 0..174   (0.0s .. 3.5s): 650 RPM
    // k = 175..374 (3.5s .. 7.5s): 1100 RPM (degrau principal +450 RPM)
    // k = 375..549 (7.5s .. 11.0s): 750 RPM (degrau descida -350 RPM)
    // k >= 550: para o motor e encerra
    if (g_k < 175) {
      rRpm = 650.0f;
    } else if (g_k < 375) {
      rRpm = 1100.0f;
    } else if (g_k < 550) {
      rRpm = 750.0f;
    } else {
      rRpm = 0.0f;
      encerrar = true;
    }
  }

  float iNext  = g_integral;
  float dfNext = g_dFilt;
  const float uPct = encerrar ? 0.0f : calcularPid(rRpm, yRpm, &iNext, &dfNext);

  // (4) Aplicar PWM imediatamente
  aplicarPwmPercentual(uPct);

  // (5) Atualizar estados e enviar telemetria (k, r[k], y[k], u[k])
  if (encerrar) {
    g_modo = ModoCtrl::IDLE;
    resetEstados();
    Serial.println(F("#END"));
  } else {
    g_integral = iNext;
    g_dFilt    = dfNext;
    g_yPrev    = yRpm;

    Serial.printf("%lu,%.2f,%.2f,%.2f\n",
                  static_cast<unsigned long>(g_k),
                  rRpm,
                  yRpm,
                  uPct);
    g_k++;
  }
}
