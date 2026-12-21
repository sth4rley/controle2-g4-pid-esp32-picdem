/*
 * Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
 * Etapa 2: Teste do Sensor Optico (J7 -> 2.2k + 3.3k em serie -> GPIO 27)
 *
 * Ligacoes fisicas validadas (NAO ALTERAR):
 *   GPIO 33 -> P1   (lado alto Canal 1 - ativo em HIGH, desligado em LOW)
 *   GPIO 25 -> PWM2 (PWM Canal 2       - ativo em HIGH, 5 kHz, 10 bits)
 *   GPIO 26 -> N2   (lado baixo Canal 2 - ativo em HIGH)
 *   GPIO 27 <- J7   (sensor optico via 2.2k + 3.3k em serie, INPUT_PULLDOWN)
 *   GND     <-> VSS / GND (PICDEM)
 *
 * Comandos via Serial (115200 baud):
 *   '0' -> Parar motor (0% PWM)
 *   '1' -> 25% PWM
 *   '2' -> 50% PWM
 *   '3' -> 75% PWM
 *   'r' -> Zerar contador total de pulsos
 */

#include <Arduino.h>
#include <esp_timer.h>

// Pinos (NAO ALTERAR)
static constexpr uint8_t PIN_P1     = 33;  // Ativo em HIGH
static constexpr uint8_t PIN_PWM2   = 25;  // Ativo em HIGH (PWM)
static constexpr uint8_t PIN_N2     = 26;  // Ativo em HIGH
static constexpr uint8_t PIN_SENSOR = 27;  // Entrada do sensor optico J7

// Parametros PWM (LEDC)
static constexpr uint32_t PWM_FREQ_HZ  = 5000;
static constexpr uint8_t  PWM_RES_BITS = 10;
static constexpr uint32_t PWM_MAX_DUTY = (1UL << PWM_RES_BITS) - 1UL;

// Temporizacao deterministica de amostragem para teste (250 ms)
static constexpr uint64_t TS_US             = 250000ULL;
static constexpr uint32_t DEBOUNCE_US       = 250UL;     // Filtra ruidos < 250 us (ate 4 kHz)
static constexpr uint32_t TIMEOUT_PARADO_US = 1000000UL; // > 1 s sem pulso => 0 Hz

// Variaveis compartilhadas com a ISR do sensor
static portMUX_TYPE g_sensorMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_totalPulses    = 0;
static volatile uint32_t g_windowPulses   = 0;
static volatile uint32_t g_lastPulseUs    = 0;
static volatile uint32_t g_lastPeriodUs   = 0;

// Flag do timer deterministico
static volatile bool g_timerTick = false;
static esp_timer_handle_t g_sampleTimer = nullptr;

static uint8_t g_pwmPct = 0;

static void IRAM_ATTR onSensorRising() {
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&g_sensorMux);
  const uint32_t dt = now - g_lastPulseUs;
  if (g_lastPulseUs == 0 || dt >= DEBOUNCE_US) {
    if (g_lastPulseUs != 0) {
      g_lastPeriodUs = dt;
    }
    g_lastPulseUs = now;
    g_totalPulses++;
    g_windowPulses++;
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
  g_pwmPct = 0;
}

static void acionarMotorPercentual(uint8_t percentual) {
  if (percentual == 0) {
    pararMotor();
    return;
  }
  if (percentual > 75) {
    percentual = 75;
  }
  const uint32_t duty = (PWM_MAX_DUTY * percentual) / 100UL;
  digitalWrite(PIN_P1, HIGH);
  digitalWrite(PIN_N2, HIGH);
  pwmSetDuty(duty);
  g_pwmPct = percentual;
}

static void zerarContador() {
  portENTER_CRITICAL(&g_sensorMux);
  g_totalPulses  = 0;
  g_windowPulses = 0;
  g_lastPulseUs  = 0;
  g_lastPeriodUs = 0;
  portEXIT_CRITICAL(&g_sensorMux);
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

  // 2. Sensor optico no GPIO 27 com pull-down interno
  pinMode(PIN_SENSOR, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIN_SENSOR), onSensorRising, RISING);

  // 3. Serial
  Serial.begin(115200);
  delay(500);

  Serial.println(F("=========================================================="));
  Serial.println(F(" Sistemas de Controle II - G4 | Etapa 2: Teste do Sensor  "));
  Serial.println(F("=========================================================="));
  Serial.println(F("ESTADO INICIAL: MOTOR PARADO (P1=LOW, N2=LOW, PWM2=0%)"));
  Serial.println(F("Sensor optico: GPIO 27 (INPUT_PULLDOWN, interrupcao RISING)"));
  Serial.println(F("Comandos: '0'=Parar | '1'=25% | '2'=50% | '3'=75% | 'r'=Zerar"));
  Serial.println(F("=========================================================="));

  // 4. Timer deterministico de amostragem (250 ms)
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = &onSampleTimer;
  timerArgs.name     = "sample_timer";
  esp_timer_create(&timerArgs, &g_sampleTimer);
  esp_timer_start_periodic(g_sampleTimer, TS_US);
}

void loop() {
  // Leitura de comandos serial (nao bloqueante)
  if (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd != '\r' && cmd != '\n') {
      switch (cmd) {
        case '0':
          pararMotor();
          Serial.println(F("[CMD '0'] MOTOR PARADO"));
          break;
        case '1':
          acionarMotorPercentual(25);
          Serial.println(F("[CMD '1'] MOTOR 25% PWM"));
          break;
        case '2':
          acionarMotorPercentual(50);
          Serial.println(F("[CMD '2'] MOTOR 50% PWM"));
          break;
        case '3':
          acionarMotorPercentual(75);
          Serial.println(F("[CMD '3'] MOTOR 75% PWM"));
          break;
        case 'r':
        case 'R':
          zerarContador();
          Serial.println(F("[CMD 'r'] Contador de pulsos zerado"));
          break;
        default:
          break;
      }
    }
  }

  // Execucao periodica pelo timer deterministico
  if (g_timerTick) {
    g_timerTick = false;

    uint32_t totalPulses  = 0;
    uint32_t windowPulses = 0;
    uint32_t lastPulseUs  = 0;
    uint32_t lastPeriodUs = 0;

    portENTER_CRITICAL(&g_sensorMux);
    totalPulses    = g_totalPulses;
    windowPulses   = g_windowPulses;
    g_windowPulses = 0;
    lastPulseUs    = g_lastPulseUs;
    lastPeriodUs   = g_lastPeriodUs;
    portEXIT_CRITICAL(&g_sensorMux);

    const int nivel = digitalRead(PIN_SENSOR);
    const uint32_t now = micros();

    float freqHz = 0.0f;
    if (lastPulseUs != 0 && (now - lastPulseUs) <= TIMEOUT_PARADO_US) {
      if (windowPulses >= 2) {
        // Quando ha multiplos pulsos na janela, usa contagem/Ts
        freqHz = static_cast<float>(windowPulses) * (1000000.0f / static_cast<float>(TS_US));
      } else if (lastPeriodUs > 0) {
        // Em baixas rotacoes, usa o periodo entre as duas ultimas bordas
        freqHz = 1000000.0f / static_cast<float>(lastPeriodUs);
      }
    }

    Serial.printf("GPIO27=%d | Pulsos=%lu | Freq=%.2f Hz | PWM=%u%%\n",
                  nivel,
                  static_cast<unsigned long>(totalPulses),
                  freqHz,
                  static_cast<unsigned>(g_pwmPct));
  }
}
