/*
 * Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
 * Etapa 3: Identificacao em Malha Aberta (Curva de Reacao ao Degrau)
 *
 * Arquitetura deterministica em tempo real (Ts = 25 ms, 40 Hz):
 *   (1) Aguardar timer deterministico (esp_timer)
 *   (2) Ler sensor optico (GPIO 27, PPR = 2) -> y[k] em RPM
 *   (3) Calcular sinal de controle u[k] (% PWM)
 *   (4) Aplicar PWM imediatamente
 *   (5) Atualizar estados e enviar telemetria CSV: k,r,y,u
 *
 * Ligacoes fisicas validadas (NAO ALTERAR):
 *   GPIO 33 -> P1   (ativo em HIGH, desligado em LOW)
 *   GPIO 25 -> PWM2 (ativo em HIGH, 5 kHz, 10 bits)
 *   GPIO 26 -> N2   (ativo em HIGH, desligado em LOW)
 *   GPIO 27 <- J7   (2.2k + 3.3k em serie, INPUT_PULLDOWN, 2 PPR)
 *
 * Comandos via Serial (115200 baud):
 *   's' -> Ensaio degrau fora da zona morta: 45% (3.0 s) -> 75% (4.0 s) -> 0%
 *   'd' -> Ensaio degrau do repouso:         0%  (0.5 s) -> 70% (4.5 s) -> 0%
 *   '0' -> PARAR motor imediatamente (aborta ensaio)
 */

#include <Arduino.h>
#include <esp_timer.h>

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
static constexpr uint32_t TS_MS            = 25UL;
static constexpr uint64_t TS_US            = TS_MS * 1000ULL;
static constexpr float    SENSOR_PPR       = 2.0f;      // 2 fendas diametralmente opostas
static constexpr uint32_t DEBOUNCE_US      = 2000UL;    // 2 ms (ate 500 Hz = 15000 RPM)
static constexpr uint32_t TIMEOUT_STOP_US  = 400000UL;  // 400 ms sem pulso => 0 RPM

// Estados de ensaio
enum class ModoEnsaio : uint8_t {
  IDLE = 0,
  DEGRAU_OPERACAO,  // 's': 45% (3.0s) -> 75% (4.0s) -> 0%
  DEGRAU_REPOUSO    // 'd': 0%  (0.5s) -> 70% (4.5s) -> 0%
};

// Variaveis compartilhadas com ISR do sensor
static portMUX_TYPE g_sensorMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_lastPulseUs  = 0;
static volatile uint32_t g_lastPeriodUs = 0;
static volatile uint64_t g_sumDtUs      = 0;
static volatile uint32_t g_dtCount      = 0;

// Timer deterministico
static volatile bool g_timerTick = false;
static esp_timer_handle_t g_sampleTimer = nullptr;

// Estado do ensaio
static ModoEnsaio g_modo = ModoEnsaio::IDLE;
static uint32_t   g_k    = 0;

static void IRAM_ATTR onSensorRising() {
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&g_sensorMux);
  const uint32_t dt = now - g_lastPulseUs;
  if (g_lastPulseUs == 0 || dt >= DEBOUNCE_US) {
    if (g_lastPulseUs != 0) {
      g_lastPeriodUs = dt;
      g_sumDtUs += dt;
      g_dtCount++;
    }
    g_lastPulseUs = now;
  }
  portEXIT_CRITICAL_ISR(&g_sensorMux);
}

static void IRAM_ATTR onSampleTimer(void* /*arg*/) {
  g_timerTick = true;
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
  if (uPct > 100.0f) {
    uPct = 100.0f;
  }
  const uint32_t duty = static_cast<uint32_t>((uPct / 100.0f) * static_cast<float>(PWM_MAX_DUTY) + 0.5f);
  digitalWrite(PIN_P1, HIGH);
  digitalWrite(PIN_N2, HIGH);
  pwmSetDuty(duty);
}

static void resetSensorState() {
  portENTER_CRITICAL(&g_sensorMux);
  g_lastPulseUs  = 0;
  g_lastPeriodUs = 0;
  g_sumDtUs      = 0;
  g_dtCount      = 0;
  portEXIT_CRITICAL(&g_sensorMux);
}

static float lerVelocidadeRpm() {
  uint32_t lastPulseUs  = 0;
  uint32_t lastPeriodUs = 0;
  uint64_t sumDtUs      = 0;
  uint32_t dtCount      = 0;

  portENTER_CRITICAL(&g_sensorMux);
  lastPulseUs  = g_lastPulseUs;
  lastPeriodUs = g_lastPeriodUs;
  sumDtUs      = g_sumDtUs;
  dtCount      = g_dtCount;
  g_sumDtUs    = 0;
  g_dtCount    = 0;
  portEXIT_CRITICAL(&g_sensorMux);

  const uint32_t now = micros();

  if (dtCount > 0) {
    const float avgDtUs = static_cast<float>(sumDtUs) / static_cast<float>(dtCount);
    return 60.0e6f / (SENSOR_PPR * avgDtUs);
  }

  if (lastPulseUs == 0) {
    return 0.0f;
  }

  const uint32_t elapsedUs = now - lastPulseUs;
  if (elapsedUs >= TIMEOUT_STOP_US) {
    return 0.0f;
  }

  if (lastPeriodUs > 0) {
    const uint32_t effDtUs = (elapsedUs > lastPeriodUs) ? elapsedUs : lastPeriodUs;
    return 60.0e6f / (SENSOR_PPR * static_cast<float>(effDtUs));
  }

  return 0.0f;
}

static void iniciarEnsaio(ModoEnsaio modo, const char* nome) {
  pararMotor();
  resetSensorState();
  g_k = 0;
  g_modo = modo;
  g_timerTick = false;

  Serial.printf("#START,mode=%s,Ts_ms=%lu,PPR=%.0f\n",
                nome,
                static_cast<unsigned long>(TS_MS),
                SENSOR_PPR);
  Serial.println(F("k,r,y,u"));
}

static void imprimirBanner() {
  Serial.println(F("#READY,Sistemas_Controle_II_G4,Identificacao_Degrau,Ts_ms=25,PPR=2"));
  Serial.println(F("#MOTOR_PARADO (P1=LOW, N2=LOW, PWM2=0%)"));
  Serial.println(F("#Comandos: 's'=Degrau 45%->75% | 'd'=Degrau 0%->70% | '0'=Parar"));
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
  imprimirBanner();

  // 4. Timer deterministico de 25 ms
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = &onSampleTimer;
  timerArgs.name     = "ctrl_timer";
  esp_timer_create(&timerArgs, &g_sampleTimer);
  esp_timer_start_periodic(g_sampleTimer, TS_US);
}

void loop() {
  // Comandos recebidos pela serial
  while (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == '0') {
      const bool estavaRodando = (g_modo != ModoEnsaio::IDLE);
      pararMotor();
      g_modo = ModoEnsaio::IDLE;
      if (estavaRodando) {
        Serial.println(F("#ABORTED"));
      } else {
        Serial.println(F("#STOPPED"));
      }
    } else if (cmd == 's' || cmd == 'S') {
      iniciarEnsaio(ModoEnsaio::DEGRAU_OPERACAO, "degrau_45_75");
    } else if (cmd == 'd' || cmd == 'D') {
      iniciarEnsaio(ModoEnsaio::DEGRAU_REPOUSO, "degrau_0_70");
    }
  }

  // (1) Aguardar timer deterministico
  if (!g_timerTick) {
    return;
  }
  g_timerTick = false;

  if (g_modo == ModoEnsaio::IDLE) {
    return;
  }

  // (2) Ler sensor -> y[k] (RPM)
  const float yRpm = lerVelocidadeRpm();

  // (3) Calcular u[k] (% PWM) e r[k] (0 em malha aberta)
  const float r = 0.0f;
  float uPct = 0.0f;
  bool encerrar = false;

  if (g_modo == ModoEnsaio::DEGRAU_OPERACAO) {
    // k = 0..119   (0.0s .. 3.0s): 45% PWM (estabilizacao fora da zona morta)
    // k = 120..279 (3.0s .. 7.0s): 75% PWM (degrau +30% PWM)
    // k >= 280: encerra e para motor
    if (g_k < 120) {
      uPct = 45.0f;
    } else if (g_k < 280) {
      uPct = 75.0f;
    } else {
      uPct = 0.0f;
      encerrar = true;
    }
  } else if (g_modo == ModoEnsaio::DEGRAU_REPOUSO) {
    // k = 0..19    (0.0s .. 0.5s): 0% PWM
    // k = 20..199  (0.5s .. 5.0s): 70% PWM
    // k >= 200: encerra e para motor
    if (g_k < 20) {
      uPct = 0.0f;
    } else if (g_k < 200) {
      uPct = 70.0f;
    } else {
      uPct = 0.0f;
      encerrar = true;
    }
  }

  // (4) Aplicar PWM imediatamente
  aplicarPwmPercentual(uPct);

  // (5) Atualizar estados e enviar telemetria (k, r[k], y[k], u[k])
  if (encerrar) {
    g_modo = ModoEnsaio::IDLE;
    Serial.println(F("#END"));
  } else {
    Serial.printf("%lu,%.2f,%.2f,%.2f\n",
                  static_cast<unsigned long>(g_k),
                  r,
                  yRpm,
                  uPct);
    g_k++;
  }
}
