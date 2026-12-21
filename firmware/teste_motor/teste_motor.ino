/*
 * Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
 * Etapa 1: Teste Seguro do Motor DC (Malha Aberta - Sem Sensor Optico)
 *
 * Placa: ESP32-WROOM-32UE + Microchip PICDEM Mechatronics (DRIVE 1 / DRIVE 2, J2 e J3 abertos)
 *
 * Ligacoes fisicas (NAO ALTERAR):
 *   GPIO 33 -> P1   (lado alto Canal 1 - ativo em HIGH, desligado em LOW - validado via multimetro)
 *   GPIO 25 -> PWM2 (PWM Canal 2       - ativo em HIGH)
 *   GPIO 26 -> N2   (lado baixo Canal 2 - ativo em HIGH)
 *   GND     <-> VSS / GND (PICDEM)
 *
 * Comandos via Serial (115200 baud):
 *   '0' -> Parar motor (PWM2 = 0, N2 = LOW, P1 = LOW)
 *   '1' -> 25% PWM
 *   '2' -> 50% PWM
 *   '3' -> 75% PWM
 */

#include <Arduino.h>

// Definicao dos pinos (NAO ALTERAR)
static constexpr uint8_t PIN_P1   = 33;  // Ativo em HIGH (validado na bancada com multimetro)
static constexpr uint8_t PIN_PWM2 = 25;  // Ativo em HIGH (PWM)
static constexpr uint8_t PIN_N2   = 26;  // Ativo em HIGH

// Parametros do PWM (LEDC)
static constexpr uint32_t PWM_FREQ_HZ   = 5000;  // 5 kHz (seguro para ponte H da PICDEM)
static constexpr uint8_t  PWM_RES_BITS  = 10;    // Resolucao de 10 bits (0..1023)
static constexpr uint32_t PWM_MAX_DUTY  = (1UL << PWM_RES_BITS) - 1UL;  // 1023

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR < 3)
static constexpr uint8_t PWM_CHANNEL = 0;
#endif

static void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_PWM2, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_PWM2, 0);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_PWM2, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);
#endif
}

static void pwmSetDuty(uint32_t duty) {
  if (duty > PWM_MAX_DUTY) {
    duty = PWM_MAX_DUTY;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_PWM2, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

static void pararMotor() {
  // Sequencia segura de parada: primeiro zera PWM, depois desabilita os transistores
  pwmSetDuty(0);
  digitalWrite(PIN_N2, LOW);
  digitalWrite(PIN_P1, LOW);
}

static void acionarMotorPercentual(uint8_t percentual) {
  if (percentual == 0) {
    pararMotor();
    return;
  }
  if (percentual > 75) {
    percentual = 75;  // Limite de seguranca para Etapa 1
  }

  const uint32_t duty = (PWM_MAX_DUTY * percentual) / 100UL;

  // Habilita a ponte no sentido direto e aplica o ciclo de trabalho
  digitalWrite(PIN_P1, HIGH);
  digitalWrite(PIN_N2, HIGH);
  pwmSetDuty(duty);
}

static void imprimirMenu() {
  Serial.println(F("================================================"));
  Serial.println(F(" Sistemas de Controle II - G4 | Etapa 1: Motor  "));
  Serial.println(F("================================================"));
  Serial.println(F("ESTADO INICIAL: MOTOR PARADO (SEGURO)"));
  Serial.println(F("  P1 (GPIO 33)   = LOW  (desligado)"));
  Serial.println(F("  N2 (GPIO 26)   = LOW  (desligado)"));
  Serial.println(F("  PWM2 (GPIO 25) = 0%   (duty = 0)"));
  Serial.println(F("------------------------------------------------"));
  Serial.println(F("Comandos disponiveis (115200 baud):"));
  Serial.println(F("  '0' -> PARAR motor (0% PWM)"));
  Serial.println(F("  '1' -> 25% PWM"));
  Serial.println(F("  '2' -> 50% PWM"));
  Serial.println(F("  '3' -> 75% PWM"));
  Serial.println(F("================================================"));
}

void setup() {
  // 1. Garantia imediata de estado seguro antes de qualquer outra inicializacao
  digitalWrite(PIN_P1, LOW);
  pinMode(PIN_P1, OUTPUT);

  digitalWrite(PIN_N2, LOW);
  pinMode(PIN_N2, OUTPUT);

  digitalWrite(PIN_PWM2, LOW);
  pinMode(PIN_PWM2, OUTPUT);

  pwmInit();
  pararMotor();

  // 2. Inicializacao da comunicacao serial
  Serial.begin(115200);
  delay(500);

  imprimirMenu();
}

void loop() {
  if (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());

    if (cmd == '\r' || cmd == '\n') {
      return;
    }

    switch (cmd) {
      case '0':
        pararMotor();
        Serial.println(F("[CMD '0'] MOTOR PARADO -> PWM2=0%, N2=LOW, P1=LOW"));
        break;

      case '1':
        acionarMotorPercentual(25);
        Serial.println(F("[CMD '1'] MOTOR 25% PWM -> P1=HIGH, N2=HIGH, PWM2=25%"));
        break;

      case '2':
        acionarMotorPercentual(50);
        Serial.println(F("[CMD '2'] MOTOR 50% PWM -> P1=HIGH, N2=HIGH, PWM2=50%"));
        break;

      case '3':
        acionarMotorPercentual(75);
        Serial.println(F("[CMD '3'] MOTOR 75% PWM -> P1=HIGH, N2=HIGH, PWM2=75%"));
        break;

      default:
        Serial.print(F("[AVISO] Comando desconhecido: '"));
        Serial.print(cmd);
        Serial.println(F("'. Use '0', '1', '2' ou '3'."));
        break;
    }
  }
}
