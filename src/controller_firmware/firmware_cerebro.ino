/*
  firmware_cerebro.ino — ESP32 DevKit (ESP32-WROOM-32, 30 pinos): o "cérebro" do Rover

  O que faz:
    1. Recebe do PC, por UDP (porta 4210), comandos "C,v,w"  (v em m/s, w em rad/s; w > 0 = esquerda)
    2. Lê o giroscópio MPU-6050 (GY-521) e mede o giro real do robô
    3. Laço interno a 200 Hz: um PI corrige as rodas até o giro medido igualar o giro pedido
       (compensa motores diferentes, deriva e bateria descarregando)
    4. Cão de guarda: sem comando por 300 ms, para os motores
    5. Telemetria para o PC (porta 4212), 50 vezes por segundo: "T,ms,w_medido,w_pedido,v,pwmE,pwmD"
    6. Anuncia-se na rede a cada 1 s (porta 4211): "ROVER,<id>,CEREBRO,<ip>,4210"
       — a câmera mostra esse IP no OLED e o PC acha o robô sozinho
    7. Página de controle em http://IP_DO_CEREBRO/ (celular ou PC na mesma rede):
       vídeo da câmera + joystick. Ela acha a câmera pelos anúncios dela.
    8. LED azul da placa: piscando rápido = procurando o Wi-Fi; 1 piscada por segundo = conectado;
       2 piscadas por segundo = conectado, mas SEM giroscópio

  Placa na IDE do Arduino: "ESP32 Dev Module" (pacote esp32 da Espressif, 2.0.5 ou mais nova).
  Bibliotecas: nenhuma além das que vêm com a placa (o MPU-6050 é lido direto pelo I2C).

  Ligações (todas do lado do pino 3V3 da placa):
    L298N IN1 -> GPIO16 (RX2)   IN2 -> GPIO17 (TX2)   motor esquerdo em OUT1/OUT2
    L298N IN3 -> GPIO18 (D18)   IN4 -> GPIO19 (D19)   motor direito  em OUT3/OUT4
    Jumpers ENA e ENB do L298N NO LUGAR: o PWM vai nos pinos IN.
    MPU-6050: VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22   (placa deitada: eixo Z vertical)
    Alimentação: 5 V do LM2596 pelo USB da placa ou no VIN. NUNCA alimente pelo pino 3V3.
    GND comum com o L298N, o LM2596 e a ESP32-CAM.
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Wire.h>
#include "pagina_controle.h"

// ==================== CONFIGURE AQUI ====================
const char* WIFI_SSID  = "karl_marx_sec_XXI";
const char* WIFI_SENHA = "ferrugem21";
const int   ROBO_ID    = 1;            // o MESMO número no firmware da câmera deste robô

const uint16_t PORTA_COMANDO    = 4210;
const uint16_t PORTA_ANUNCIO    = 4211;
const uint16_t PORTA_TELEMETRIA = 4212;

// Pinos (lado do 3V3)
const int PINO_IN1 = 16, PINO_IN2 = 17;   // motor esquerdo
const int PINO_IN3 = 18, PINO_IN4 = 19;   // motor direito
const int PINO_SDA = 21, PINO_SCL = 22;   // MPU-6050
const int PINO_LED = 2;                   // LED azul da DevKit

// Se uma roda girar ao contrário no teste, troque aqui (ou inverta os fios do motor)
const bool INVERTER_ESQ = false;
const bool INVERTER_DIR = false;
// Se o giroscópio medir giro à esquerda como negativo (teste_motores.py mostra), troque aqui
const bool INVERTER_GIRO = false;

// Geometria e motores: MEÇA no seu robô (LEIA-ME, seção 5)
const float BITOLA_M   = 0.13;   // distância entre os centros das rodas, em metros
const float V_MAX_RODA = 0.45;   // velocidade da roda com PWM 255, em m/s
const int   PWM_MIN    = 90;     // abaixo disso o motor amarelo não vence o atrito

// Laço interno de giro (PI sobre w). Comece com USAR_GIRO = false para testar só os motores.
const bool  USAR_GIRO = true;
const float KP_GIRO   = 0.3;     // adimensional
const float KI_GIRO   = 1.5;     // 1/s
const float LIMITE_CORRECAO = 2.0;   // rad/s: o máximo que o PI pode somar ao giro pedido

const uint32_t TEMPO_LIMITE_MS = 300;
// =========================================================

const float DT_INTERNO = 0.005;              // 200 Hz
uint8_t MPU = 0x68;                          // endereço do MPU-6050: 0x68 (AD0 em GND) ou 0x69
const float LSB_POR_GRAU_S = 65.5;           // escala de ±500 °/s

WiFiUDP udpCmd, udpAnuncio, udpTele;
WebServer web(80);
char ipCamera[24] = "";                      // "ip:porta" da câmera deste robô, pelos anúncios dela
uint32_t ultimoAnuncioCamera = 0;
IPAddress ipPC;
bool temPC = false;

float vPedido = 0, wPedido = 0;              // último comando do PC
float wMedido = 0;                           // rad/s, do giroscópio
float biasGiro = 0;                          // desvio medido parado, em contagens
float integralPI = 0;
int pwmEsq = 0, pwmDir = 0;
bool giroOK = false;
uint32_t ultimoComando = 0, ultimoAnuncio = 0, ultimaTele = 0, proximoPasso = 0, ultimaBuscaGiro = 0;

// ---------- MPU-6050 ----------
void mpuEscrever(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

bool mpuIniciar() {
  Wire.begin(PINO_SDA, PINO_SCL);
  Wire.setClock(100000);                       // velocidade padrão: tolera fios mais longos
  for (uint8_t end : {0x68, 0x69}) {           // testa os dois endereços possíveis
    Wire.beginTransmission(end);
    if (Wire.endTransmission() == 0) {
      MPU = end;
      mpuEscrever(0x6B, 0x00);   // acorda
      delay(50);
      mpuEscrever(0x1A, 0x03);   // filtro passa-baixa interno de ~44 Hz (corta a vibração dos motores)
      mpuEscrever(0x1B, 0x08);   // giroscópio em ±500 °/s
      return true;
    }
  }
  return false;
}

int16_t mpuLerGiroZ() {
  Wire.beginTransmission(MPU);
  Wire.write(0x47);          // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU, 2);
  if (Wire.available() < 2) return 0;
  int16_t alto = Wire.read();
  int16_t baixo = Wire.read();
  return (int16_t)((alto << 8) | baixo);
}

void calibrarGiro() {
  // Robô PARADO por ~2 s: a média é o desvio fixo (bias) do sensor
  long soma = 0;
  const int N = 400;
  for (int i = 0; i < N; i++) {
    soma += mpuLerGiroZ();
    delay(5);
  }
  biasGiro = (float)soma / N;
  Serial.printf("Giroscopio calibrado: bias = %.1f contagens\n", biasGiro);
}

float lerGiro() {
  float grausPorS = (mpuLerGiroZ() - biasGiro) / LSB_POR_GRAU_S;
  float w = grausPorS * (float)M_PI / 180.0f;
  return INVERTER_GIRO ? -w : w;
}

// ---------- motores ----------
// velocidade da roda em m/s, com sinal (positivo = para a frente)
int acionarMotor(int pinoA, int pinoB, float vel, bool inverter) {
  if (inverter) vel = -vel;
  int pwm = 0;
  if (fabsf(vel) > 0.005f) {
    pwm = PWM_MIN + (int)((255 - PWM_MIN) * fabsf(vel) / V_MAX_RODA);
    if (pwm > 255) pwm = 255;
  }
  if (pwm == 0) {
    analogWrite(pinoA, 0);
    analogWrite(pinoB, 0);
  } else if (vel > 0) {
    analogWrite(pinoA, pwm);
    analogWrite(pinoB, 0);
  } else {
    analogWrite(pinoA, 0);
    analogWrite(pinoB, pwm);
  }
  return vel >= 0 ? pwm : -pwm;
}

void aplicarRodas(float v, float w) {
  float vEsq = v - w * BITOLA_M / 2.0f;
  float vDir = v + w * BITOLA_M / 2.0f;
  float maior = max(fabsf(vEsq), fabsf(vDir));
  if (maior > V_MAX_RODA) {          // reduz as duas na mesma proporção: mantém a curva
    vEsq *= V_MAX_RODA / maior;
    vDir *= V_MAX_RODA / maior;
  }
  pwmEsq = acionarMotor(PINO_IN1, PINO_IN2, vEsq, INVERTER_ESQ);
  pwmDir = acionarMotor(PINO_IN3, PINO_IN4, vDir, INVERTER_DIR);
}

void parar() {
  vPedido = wPedido = 0;
  integralPI = 0;
  aplicarRodas(0, 0);
}

// ---------- rede ----------
bool interpretar(char* linha) {
  if (linha[0] != 'C' || linha[1] != ',') return false;
  char* p = linha + 2;
  char* fim;
  float v = strtof(p, &fim);
  if (fim == p || *fim != ',') return false;
  p = fim + 1;
  float w = strtof(p, &fim);
  if (fim == p) return false;
  if (fabsf(v) > 1.0f || fabsf(w) > 6.0f) return false;
  vPedido = v;
  wPedido = w;
  ultimoComando = millis();
  return true;
}

void lerComandos() {
  while (udpCmd.parsePacket() > 0) {
    char buf[48];
    int n = udpCmd.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = '\0';
    if (interpretar(buf)) {
      ipPC = udpCmd.remoteIP();      // a telemetria vai para quem manda os comandos
      temPC = true;
    }
  }
}

void anunciar() {
  char msg[64];
  snprintf(msg, sizeof(msg), "ROVER,%d,CEREBRO,%s,%u", ROBO_ID, WiFi.localIP().toString().c_str(), PORTA_COMANDO);
  udpAnuncio.beginPacket(WiFi.broadcastIP(), PORTA_ANUNCIO);
  udpAnuncio.print(msg);
  udpAnuncio.endPacket();
}

void enviarTelemetria() {
  if (!temPC) return;
  char msg[96];
  snprintf(msg, sizeof(msg), "T,%lu,%.4f,%.4f,%.3f,%d,%d", (unsigned long)millis(), wMedido, wPedido, vPedido, pwmEsq, pwmDir);
  udpTele.beginPacket(ipPC, PORTA_TELEMETRIA);
  udpTele.print(msg);
  udpTele.endPacket();
}

void conectarWiFi() {
  char nome[24];
  snprintf(nome, sizeof(nome), "rover%d-cerebro", ROBO_ID);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(nome);                      // é o nome que aparece na lista do roteador/celular
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
  Serial.print("Conectando ao Wi-Fi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Cerebro no IP ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi nao conectou: confira nome e senha (rede de 2,4 GHz).");
  }
}


// ---------- página de controle ----------
void ouvirAnuncios() {
  while (udpAnuncio.parsePacket() > 0) {
    char buf[80];
    int n = udpAnuncio.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = '\0';
    int id = -1;
    unsigned porta = 0;
    char papel[12] = "", ip[20] = "";
    if (sscanf(buf, "ROVER,%d,%11[^,],%19[^,],%u", &id, papel, ip, &porta) == 4 &&
        id == ROBO_ID && strcmp(papel, "CAMERA") == 0) {
      snprintf(ipCamera, sizeof(ipCamera), "%s:%u", ip, porta);
      ultimoAnuncioCamera = millis();
    }
  }
}

void tratarPagina() {
  web.send_P(200, "text/html; charset=utf-8", PAGINA_CONTROLE);
}

void tratarComandoWeb() {
  // /cmd?v=0.150&w=-0.800 — o mesmo comando do PC, pelo navegador
  if (web.hasArg("v") && web.hasArg("w")) {
    float v = web.arg("v").toFloat();
    float w = web.arg("w").toFloat();
    if (fabsf(v) <= 1.0f && fabsf(w) <= 6.0f) {
      vPedido = v;
      wPedido = w;
      ultimoComando = millis();
    }
  }
  char json[96];
  if (giroOK) snprintf(json, sizeof(json), "{\"v\":%.3f,\"w\":%.3f,\"g\":%.3f}", vPedido, wPedido, wMedido);
  else snprintf(json, sizeof(json), "{\"v\":%.3f,\"w\":%.3f,\"g\":null}", vPedido, wPedido);
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", json);
}

void tratarInfo() {
  bool cameraViva = ipCamera[0] && (millis() - ultimoAnuncioCamera < 5000);
  char json[96];
  snprintf(json, sizeof(json), "{\"id\":%d,\"cam\":%s%s%s}", ROBO_ID,
           cameraViva ? "\"" : "", cameraViva ? ipCamera : "null", cameraViva ? "\"" : "");
  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", json);
}

void setup() {
  Serial.begin(9600);                          // Monitor Serial em 9600
  pinMode(PINO_LED, OUTPUT);
  pinMode(PINO_IN1, OUTPUT); pinMode(PINO_IN2, OUTPUT);
  pinMode(PINO_IN3, OUTPUT); pinMode(PINO_IN4, OUTPUT);
  aplicarRodas(0, 0);
  delay(200);                                  // dá tempo ao MPU-6050 de ligar

  giroOK = mpuIniciar();
  if (giroOK) {
    Serial.printf("MPU-6050 encontrado em 0x%02X. Calibrando: deixe o robo PARADO.\n", MPU);
    delay(500);
    calibrarGiro();
  } else {
    Serial.println("MPU-6050 NAO encontrado (confira SDA 21, SCL 22, VCC 3V3). Seguindo sem o laco de giro; tento de novo a cada 2 s.");
  }

  conectarWiFi();
  udpCmd.begin(PORTA_COMANDO);
  udpAnuncio.begin(PORTA_ANUNCIO);         // envia o próprio anúncio e escuta o da câmera
  web.on("/", tratarPagina);
  web.on("/cmd", tratarComandoWeb);
  web.on("/info", tratarInfo);
  web.begin();
  udpTele.begin(PORTA_TELEMETRIA + 100);
  ultimoComando = millis();
  proximoPasso = micros();
}

void loop() {
  lerComandos();
  ouvirAnuncios();
  web.handleClient();

  // laço interno a 200 Hz
  if ((int32_t)(micros() - proximoPasso) >= 0) {
    proximoPasso += (uint32_t)(DT_INTERNO * 1e6);
    if ((int32_t)(micros() - proximoPasso) > 50000) proximoPasso = micros();   // atrasou muito (Wi-Fi): não tenta recuperar
    if (giroOK) wMedido = lerGiro();

    if (millis() - ultimoComando > TEMPO_LIMITE_MS) {
      parar();                                   // cão de guarda
    } else if (fabsf(vPedido) < 0.005f && fabsf(wPedido) < 0.01f) {
      integralPI = 0;                            // parado de propósito: sem correção
      aplicarRodas(0, 0);
    } else {
      float wAplicado = wPedido;
      if (USAR_GIRO && giroOK) {
        float erro = wPedido - wMedido;
        float novaIntegral = integralPI + erro * DT_INTERNO;
        float correcao = KP_GIRO * erro + KI_GIRO * novaIntegral;
        if (fabsf(correcao) < LIMITE_CORRECAO) integralPI = novaIntegral;   // anti-windup
        correcao = constrain(KP_GIRO * erro + KI_GIRO * integralPI, -LIMITE_CORRECAO, LIMITE_CORRECAO);
        wAplicado = wPedido + correcao;          // alimentação direta + correção
      }
      aplicarRodas(vPedido, wAplicado);
    }
  }

  uint32_t agora = millis();
  if (agora - ultimaTele >= 20) {               // 50 Hz
    ultimaTele = agora;
    enviarTelemetria();
  }
  if (agora - ultimoAnuncio >= 1000) {
    ultimoAnuncio = agora;
    if (WiFi.status() == WL_CONNECTED) anunciar();
    else WiFi.reconnect();
  }

  // sem giroscópio: tenta achar de novo a cada 2 s (fio que se acomodou, módulo religado)
  if (!giroOK && agora - ultimaBuscaGiro >= 2000) {
    ultimaBuscaGiro = agora;
    if (mpuIniciar()) {
      parar();
      Serial.printf("MPU-6050 encontrado em 0x%02X. Calibrando...\n", MPU);
      calibrarGiro();
      giroOK = true;
    }
  }

  // LED: rápido = sem Wi-Fi; 1 piscada/s = tudo certo; 2 piscadas/s = sem giroscópio
  uint32_t fase = agora % 1000;
  if (WiFi.status() != WL_CONNECTED) digitalWrite(PINO_LED, (agora / 100) % 2);
  else if (giroOK) digitalWrite(PINO_LED, fase < 80);
  else digitalWrite(PINO_LED, fase < 80 || (fase > 200 && fase < 280));
}