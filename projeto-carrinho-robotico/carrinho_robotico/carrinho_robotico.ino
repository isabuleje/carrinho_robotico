/*
 * Carrinho Robótico - Firmware final (ESP32 DevKit V1)
 *
 * Arquitetura: o ESP32 decide sozinho quando parar (regra local);
 * o Node-RED só envia comandos, mostra o estado e grava o histórico.
 *
 * Comandos (tópico carrinho/comando):
 *   {"id":1,"acao":"frente|tras|esquerda|direita|parar|linha","vel":0-100}
 *   "linha" liga o modo seguir linha preta (usa os 2 sensores IR apontados para o chão).
 *
 * Bibliotecas (Gerenciador de Bibliotecas da Arduino IDE):
 *   - PubSubClient   (Nick O'Leary)
 *   - ArduinoJson    (versão 7.x)
 *   - ESP32Servo
 *
 * Placa: "ESP32 Dev Module" (ou DOIT ESP32 DEVKIT V1). Velocidade serial: 115200.
 * Obs.: a pasta do projeto deve se chamar "carrinho_robotico" (igual ao .ino).
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>

// =====================================================================
// 1) CONFIGURAÇÃO - EDITE AQUI
// =====================================================================
const char*    WIFI_SSID      = "aura";
const char*    WIFI_SENHA     = "12345678";

const char*    MQTT_HOST      = "10.52.31.178";   // IP do notebook (onde roda o Mosquitto)
const uint16_t MQTT_PORTA     = 1883;
const char*    MQTT_USUARIO   = "";               // deixe vazio se o Mosquitto não tem senha
const char*    MQTT_SENHA     = "";
const char*    MQTT_CLIENT_ID = "carrinho-esp32";

// Se um motor girar ao contrário do esperado, troque false por true aqui
// (assim você não precisa mexer na fiação).
const bool INVERTE_MOTOR_ESQ = false;
const bool INVERTE_MOTOR_DIR = false;

// Maioria dos módulos IR: saída vai para LOW quando o LED do módulo acende
// (superfície clara embaixo / obstáculo na frente). Se o seu for ao contrário, mude para false.
const bool IR_ATIVO_EM_BAIXO = true;

// Os IR são para seguir linha, não para detectar obstáculo (quem faz isso é o ultrassônico).
const bool USAR_IR_COMO_OBSTACULO = false;

// Seguir linha preta
const int  VEL_LINHA_MIN      = 60;   // abaixo disso os motores travam nas correções
const int  VEL_CURVA_MIN      = 85;   // curvas no próprio eixo precisam de mais força (4 rodas)
const unsigned long INTERVALO_LINHA_MS = 15;

// =====================================================================
// 2) PINAGEM (igual ao documento técnico)
// =====================================================================
const uint8_t PIN_ENA   = 25;  // PWM motor esquerdo (retirar jumper do ENA no L298N)
const uint8_t PIN_IN1   = 26;
const uint8_t PIN_IN2   = 27;
const uint8_t PIN_ENB   = 32;  // PWM motor direito (retirar jumper do ENB no L298N)
const uint8_t PIN_IN3   = 33;
const uint8_t PIN_IN4   = 13;
const uint8_t PIN_TRIG  = 18;
const uint8_t PIN_ECHO  = 19;  // passa pelo divisor de tensão 1k/2k
const uint8_t PIN_SERVO = 16;
const uint8_t PIN_IR_ESQ = 34; // só entrada
const uint8_t PIN_IR_DIR = 35; // só entrada

// =====================================================================
// 3) TÓPICOS MQTT
// =====================================================================
const char* T_COMANDO   = "carrinho/comando";
const char* T_CONFIG    = "carrinho/config";
const char* T_ACK       = "carrinho/ack";
const char* T_TELEMETRIA = "carrinho/telemetria/sensores";
const char* T_ESTADO    = "carrinho/estado";
const char* T_EVENTO    = "carrinho/evento/obstaculo";
const char* T_STATUS    = "carrinho/status";

// =====================================================================
// 4) PARÂMETROS DE TEMPO E COMPORTAMENTO
// =====================================================================
const unsigned long INTERVALO_SENSORES_MS    = 100;
const unsigned long INTERVALO_TELEMETRIA_MS  = 500;
const unsigned long TIMEOUT_CONEXAO_MS       = 2000;  // fail-safe: sem MQTT por mais que isso, para
const unsigned long INTERVALO_RECONEXAO_MQTT = 2000;
const unsigned long INTERVALO_RECONEXAO_WIFI = 5000;

const int PWM_FREQ_HZ = 1000;
const int PWM_BITS    = 8;      // duty de 0 a 255
const int VEL_PADRAO  = 40;     // % usado se o comando não trouxer "vel"

// Varredura do servo (só quando "varredura" = true)
const int SERVO_CENTRO = 90;
const int SERVO_MIN    = 50;
const int SERVO_MAX    = 130;
const int SERVO_PASSO  = 10;
const int CONE_FRONTAL = 20;    // leituras com ângulo entre 70 e 110 contam como "à frente"

// =====================================================================
// 5) ESTADO GLOBAL
// =====================================================================
enum Estado { PARADO, FRENTE, TRAS, GIRANDO, BLOQUEADO, SEGUINDO };
const char* NOMES_ESTADO[] = { "PARADO", "FRENTE", "TRAS", "GIRANDO", "BLOQUEADO", "SEGUINDO" };

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
Servo        servo;

Estado    estado       = PARADO;
float     limiteCm     = 20.0;
bool      varredura    = false;
int       velAtual     = VEL_PADRAO;
long long cmdIdAtual   = 0;

float distCm        = -1;     // -1 = sem eco
int   anguloServo   = SERVO_CENTRO;
int   anguloLeitura = SERVO_CENTRO;
int   dirServo      = 1;
bool  irEsq = false, irDir = false;
int   contUS = 0;             // leituras consecutivas abaixo do limite

unsigned long tSensores = 0, tTelemetria = 0;
unsigned long tTentaMqtt = 0, tTentaWifi = 0;
unsigned long ultimaConexaoOk = 0;
unsigned long tLinha = 0;

// =====================================================================
// 6) MOTORES
// =====================================================================
struct Motor {
  uint8_t in1, in2, en;
  uint8_t canal;   // usado só no core ESP32 2.x
  bool    inverte;
};

Motor motorEsq = { PIN_IN1, PIN_IN2, PIN_ENA, 4, INVERTE_MOTOR_ESQ };
Motor motorDir = { PIN_IN3, PIN_IN4, PIN_ENB, 5, INVERTE_MOTOR_DIR };

void pwmEscrever(const Motor& m, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.en, duty);
#else
  ledcWrite(m.canal, duty);
#endif
}

void motorIniciar(Motor& m) {
  pinMode(m.in1, OUTPUT);
  pinMode(m.in2, OUTPUT);
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(m.en, PWM_FREQ_HZ, PWM_BITS);
#else
  ledcSetup(m.canal, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(m.en, m.canal);
#endif
  pwmEscrever(m, 0);
}

// dir: +1 frente, -1 trás, 0 parado. vel: 0 a 100 (%)
void motorMover(Motor& m, int dir, int vel) {
  if (m.inverte) dir = -dir;
  if (dir > 0)      { digitalWrite(m.in1, HIGH); digitalWrite(m.in2, LOW);  }
  else if (dir < 0) { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, HIGH); }
  else              { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, LOW);  }
  int duty = (dir == 0) ? 0 : map(constrain(vel, 0, 100), 0, 100, 0, 255);
  pwmEscrever(m, duty);
}

void motoresParar() {
  motorMover(motorEsq, 0, 0);
  motorMover(motorDir, 0, 0);
}

// =====================================================================
// 7) PUBLICAÇÃO MQTT
// =====================================================================
// Obs.: a biblioteca PubSubClient publica sempre com QoS 0 (a assinatura é QoS 1).
void publicar(const char* topico, JsonDocument& doc, bool retido = false) {
  if (!mqtt.connected()) return;
  char buf[320];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  if (n == 0 || n >= sizeof(buf)) return;
  mqtt.publish(topico, buf, retido);
}

void publicarEstado() {
  JsonDocument doc;
  doc["estado"] = NOMES_ESTADO[estado];
  doc["vel"]    = velAtual;
  doc["rssi"]   = WiFi.RSSI();
  publicar(T_ESTADO, doc, true);
}

void setEstado(Estado novo) {
  if (novo == estado) return;
  estado = novo;
  Serial.printf("Estado: %s\n", NOMES_ESTADO[estado]);
  publicarEstado();
}

void publicarAck(long long id, const char* acao, const char* resultado) {
  JsonDocument doc;
  doc["id"]        = id;
  doc["acao"]      = acao;
  doc["resultado"] = resultado;
  publicar(T_ACK, doc);
}

void publicarTelemetria() {
  JsonDocument doc;
  doc["t_ms"] = millis();
  if (distCm > 0) doc["dist_cm"] = roundf(distCm * 10.0f) / 10.0f;
  else            doc["dist_cm"] = nullptr;
  doc["angulo"] = anguloLeitura;
  doc["ir_esq"] = irEsq ? 1 : 0;   // 1 = vendo superfície clara (LED do módulo aceso)
  doc["ir_dir"] = irDir ? 1 : 0;   // 0 = vendo a fita preta
  publicar(T_TELEMETRIA, doc);
}

void publicarEvento(const char* sensor) {
  JsonDocument doc;
  doc["t_ms"] = millis();
  doc["sensor"] = sensor;
  if (distCm > 0) doc["dist_cm"] = roundf(distCm * 10.0f) / 10.0f;
  else            doc["dist_cm"] = nullptr;
  doc["angulo"]      = anguloLeitura;
  doc["cmd_id"]      = cmdIdAtual;
  doc["acao_tomada"] = "parada";
  publicar(T_EVENTO, doc);
}

// =====================================================================
// 8) SENSORES
// =====================================================================
float lerUltrassonico() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 25000UL);  // timeout 25 ms (~4 m)
  if (dur == 0) return -1;
  float cm = dur * 0.0343f / 2.0f;
  if (cm < 2.0f || cm > 400.0f) return -1;
  return cm;
}

void lerSensores() {
  distCm = lerUltrassonico();
  anguloLeitura = anguloServo;
  int ativo = IR_ATIVO_EM_BAIXO ? LOW : HIGH;
  irEsq = (digitalRead(PIN_IR_ESQ) == ativo);
  irDir = (digitalRead(PIN_IR_DIR) == ativo);
}

bool ultrassonicoAbaixoNaFrente() {
  return distCm > 0 && distCm < limiteCm && abs(anguloLeitura - SERVO_CENTRO) <= CONE_FRONTAL;
}

bool obstaculoAgora() {
  return ultrassonicoAbaixoNaFrente() || (USAR_IR_COMO_OBSTACULO && (irEsq || irDir));
}

void moverServo() {
  if (!varredura) {
    if (anguloServo != SERVO_CENTRO) {
      anguloServo = SERVO_CENTRO;
      servo.write(anguloServo);
    }
    return;
  }
  anguloServo += dirServo * SERVO_PASSO;
  if (anguloServo >= SERVO_MAX) { anguloServo = SERVO_MAX; dirServo = -1; }
  if (anguloServo <= SERVO_MIN) { anguloServo = SERVO_MIN; dirServo = 1; }
  servo.write(anguloServo);
}

// Regra de parada local: roda no ESP32, sem depender da rede.
// Vale para andar em frente e também para o modo seguir linha.
void verificarObstaculo() {
  if (estado != FRENTE && estado != SEGUINDO) { contUS = 0; return; }

  contUS = ultrassonicoAbaixoNaFrente() ? contUS + 1 : 0;  // 2 leituras seguidas evitam falso alarme

  const char* sensor = nullptr;
  if (contUS >= 2)  sensor = "ultrassonico";
  else if (USAR_IR_COMO_OBSTACULO && irEsq) sensor = "infravermelho_esq";
  else if (USAR_IR_COMO_OBSTACULO && irDir) sensor = "infravermelho_dir";

  if (sensor) {
    motoresParar();
    contUS = 0;
    Serial.printf("OBSTACULO (%s) dist=%.1f cm\n", sensor, distCm);
    setEstado(BLOQUEADO);
    publicarEvento(sensor);
  }
}

// ---------------------------------------------------------------------
// Seguir linha preta
// true = sensor vendo superfície clara (LED do módulo aceso)
// ---------------------------------------------------------------------
bool irVeBranco(uint8_t pino) {
  return digitalRead(pino) == (IR_ATIVO_EM_BAIXO ? LOW : HIGH);
}

// Lê os IR a cada 15 ms (mais rápido que o ciclo geral de sensores).
void seguirLinha() {
  if (estado != SEGUINDO) return;
  unsigned long agora = millis();
  if (agora - tLinha < INTERVALO_LINHA_MS) return;
  tLinha = agora;

  bool linhaEsq = !irVeBranco(PIN_IR_ESQ);   // preto sob o sensor esquerdo
  bool linhaDir = !irVeBranco(PIN_IR_DIR);   // preto sob o sensor direito
  int v = velAtual;

  if (!linhaEsq && !linhaDir) {              // linha no meio: segue reto
    motorMover(motorEsq, +1, v);
    motorMover(motorDir, +1, v);
  } else if (linhaEsq && !linhaDir) {        // linha foi para a esquerda: corrige para a esquerda
    motorMover(motorEsq, 0, 0);
    motorMover(motorDir, +1, v);
  } else if (!linhaEsq && linhaDir) {        // linha foi para a direita: corrige para a direita
    motorMover(motorEsq, +1, v);
    motorMover(motorDir, 0, 0);
  } else {                                   // dois pretos: fim da linha, cruzamento ou carrinho no ar
    motoresParar();
    Serial.println("Linha: fim/cruzamento (dois sensores no preto), parando");
    setEstado(PARADO);
  }
}

// =====================================================================
// 9) COMANDOS E CONFIGURAÇÃO RECEBIDOS
// =====================================================================
void tratarComando(long long id, String acao, int vel) {
  acao.trim();
  acao.toLowerCase();
  if (acao == "trás") acao = "tras";
  vel = constrain(vel, 0, 100);

  const char* resultado = "executado";

  if (acao == "frente") {
    lerSensores();                       // leitura nova antes de sair andando
    if (obstaculoAgora()) {
      resultado = "bloqueado";
      motoresParar();
      setEstado(BLOQUEADO);
    } else {
      velAtual = vel; cmdIdAtual = id; contUS = 0;
      motorMover(motorEsq, +1, vel);
      motorMover(motorDir, +1, vel);
      setEstado(FRENTE);
    }
  } else if (acao == "tras") {           // ré sem proteção (não há sensor atrás)
    velAtual = vel; cmdIdAtual = id;
    motorMover(motorEsq, -1, vel);
    motorMover(motorDir, -1, vel);
    setEstado(TRAS);
  } else if (acao == "esquerda") {       // gira no próprio eixo
    int velCurva = max(vel, VEL_CURVA_MIN);
    velAtual = velCurva; cmdIdAtual = id;
    motorMover(motorEsq, -1, velCurva);
    motorMover(motorDir, +1, velCurva);
    setEstado(GIRANDO);
  } else if (acao == "direita") {
    int velCurva = max(vel, VEL_CURVA_MIN);
    velAtual = velCurva; cmdIdAtual = id;
    motorMover(motorEsq, +1, velCurva);
    motorMover(motorDir, -1, velCurva);
    setEstado(GIRANDO);
  } else if (acao == "linha") {          // modo seguir linha preta
    lerSensores();
    if (obstaculoAgora()) {
      resultado = "bloqueado";
      motoresParar();
      setEstado(BLOQUEADO);
    } else {
      velAtual = constrain(vel, VEL_LINHA_MIN, 100);
      cmdIdAtual = id; contUS = 0; tLinha = 0;
      setEstado(SEGUINDO);
    }
  } else if (acao == "parar") {
    cmdIdAtual = id;
    motoresParar();
    setEstado(PARADO);
  } else {
    Serial.printf("Comando desconhecido: '%s'\n", acao.c_str());
    return;                              // não responde ack para comando inválido
  }

  Serial.printf("Comando: %s vel=%d -> %s\n", acao.c_str(), vel, resultado);
  publicarAck(id, acao.c_str(), resultado);
}

void tratarConfig(const String& msg) {
  JsonDocument doc;
  if (deserializeJson(doc, msg)) {
    Serial.println("Config invalida (JSON)");
    return;
  }
  limiteCm  = doc["limite_cm"] | limiteCm;
  varredura = doc["varredura"] | varredura;
  if (!varredura) { anguloServo = SERVO_CENTRO; servo.write(SERVO_CENTRO); }
  Serial.printf("Config: limite=%.1f cm, varredura=%d\n", limiteCm, varredura ? 1 : 0);
}

void aoReceber(char* topico, byte* payload, unsigned int tam) {
  String msg;
  msg.reserve(tam + 1);
  for (unsigned int i = 0; i < tam; i++) msg += (char)payload[i];

  if (strcmp(topico, T_COMANDO) == 0) {
    String t = msg; t.trim();
    if (t.startsWith("{")) {
      JsonDocument doc;
      if (deserializeJson(doc, msg)) { Serial.println("Comando invalido (JSON)"); return; }
      long long id = doc["id"] | 0LL;
      String acao  = doc["acao"] | "";
      int vel      = doc["vel"] | VEL_PADRAO;
      tratarComando(id, acao, vel);
    } else {
      tratarComando(0, t, VEL_PADRAO);   // aceita também texto simples: "frente", "parar"...
    }
  } else if (strcmp(topico, T_CONFIG) == 0) {
    tratarConfig(msg);
  }
}

// =====================================================================
// 10) CONEXÃO
// =====================================================================
bool conectarMqtt() {
  bool ok;
  if (strlen(MQTT_USUARIO) > 0)
    ok = mqtt.connect(MQTT_CLIENT_ID, MQTT_USUARIO, MQTT_SENHA, T_STATUS, 1, true, "offline");
  else
    ok = mqtt.connect(MQTT_CLIENT_ID, nullptr, nullptr, T_STATUS, 1, true, "offline");

  if (!ok) {
    Serial.printf("MQTT falhou (rc=%d)\n", mqtt.state());
    return false;
  }
  mqtt.subscribe(T_COMANDO, 1);
  mqtt.subscribe(T_CONFIG, 1);
  mqtt.publish(T_STATUS, "online", true);
  publicarEstado();
  Serial.println("MQTT conectado");
  return true;
}

void manterConexao() {
  unsigned long agora = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (agora - tTentaWifi >= INTERVALO_RECONEXAO_WIFI) {
      tTentaWifi = agora;
      Serial.println("Wi-Fi caiu, reconectando...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_SENHA);
    }
    return;
  }
  if (!mqtt.connected() && agora - tTentaMqtt >= INTERVALO_RECONEXAO_MQTT) {
    tTentaMqtt = agora;
    conectarMqtt();
  }
}

// =====================================================================
// 11) SETUP E LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nCarrinho robotico - iniciando");

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_IR_ESQ, INPUT);
  pinMode(PIN_IR_DIR, INPUT);

  // Servo primeiro (usa o timer 0), motores depois.
  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);
  servo.write(SERVO_CENTRO);

  motorIniciar(motorEsq);
  motorIniciar(motorDir);
  motoresParar();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
  Serial.print("Conectando ao Wi-Fi");
  unsigned long ini = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - ini < 15000) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("Wi-Fi OK, IP: %s\n", WiFi.localIP().toString().c_str());
  else
    Serial.println("Wi-Fi ainda nao conectou (vai continuar tentando)");

  mqtt.setServer(MQTT_HOST, MQTT_PORTA);
  mqtt.setCallback(aoReceber);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(5);
  mqtt.setSocketTimeout(1);

  ultimaConexaoOk = millis();
}

void loop() {
  unsigned long agora = millis();

  if (mqtt.connected()) {
    mqtt.loop();
    ultimaConexaoOk = agora;
  } else if (estado != PARADO && agora - ultimaConexaoOk > TIMEOUT_CONEXAO_MS) {
    // Fail-safe: perdeu Wi-Fi/broker por mais de 2 s, para os motores.
    motoresParar();
    Serial.println("FAIL-SAFE: conexao perdida, motores parados");
    estado = PARADO;                      // será publicado ao reconectar
  }

  manterConexao();
  seguirLinha();

  if (agora - tSensores >= INTERVALO_SENSORES_MS) {
    tSensores = agora;
    lerSensores();
    verificarObstaculo();
    moverServo();
  }

  if (agora - tTelemetria >= INTERVALO_TELEMETRIA_MS) {
    tTelemetria = agora;
    publicarTelemetria();
  }
}