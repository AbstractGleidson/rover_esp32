/*
  firmware_esp32cam.ino — ESP32-CAM (AI-Thinker) do Rover: só a câmera, com OLED

  O que faz:
    1. Transmite o vídeo em MJPEG:  http://IP_DA_CAMERA:81/stream
    2. Anuncia-se na rede a cada 1 s (porta 4211):  "ROVER,<id>,CAMERA,<ip>,81"
    3. Escuta os anúncios do cérebro do MESMO robô e mostra no OLED:
           ROVER 1
           CAM 192.168.0.23
           CER 192.168.0.24     ("CER ---" se o cérebro sumir por 3 s)
           -58dBm 18q/s VIDEO   (sinal do Wi-Fi, quadros por segundo, se alguém está vendo)
           alternando com "http://<IP do cérebro>": o endereço da página de controle

  Os comandos dos motores NÃO passam por aqui: o PC manda direto para o cérebro.
  Não há fio de sinal entre a câmera e o cérebro, só alimentação e GND comuns.

  Placa na IDE do Arduino: "AI Thinker ESP32-CAM" (pacote esp32 da Espressif, 2.0.5 ou mais nova),
  Partition Scheme "Huge APP". Bibliotecas: "Adafruit SSD1306" e "Adafruit GFX Library".

  OLED SSD1306 0,96" I2C:  GND -> GND,  VCC -> 3V3 (não 5V),  SCL -> IO14,  SDA -> IO15
  Sem cartão SD (IO14 e IO15 são pinos do cartão). Não use o IO12 para o OLED: ele impede o boot.
  Alimentação: 5 V do LM2596 no pino 5V, com o capacitor de 470–1000 µF junto da placa.
*/

#include "esp_camera.h"
#include "esp_http_server.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

const char* WIFI_SSID  = "karl_marx_sec_XXI";
const char* WIFI_SENHA = "ferrugem21";
const int   ROBO_ID    = 1;            // o MESMO número no firmware da câmera deste robô

const uint16_t PORTA_VIDEO   = 81;
const uint16_t PORTA_ANUNCIO = 4211;

#define TAMANHO_QUADRO FRAMESIZE_QVGA   // 320x240: mais quadros por segundo e menos atraso
#define QUALIDADE_JPEG 12               // 10 a 63; maior = imagem menor e mais rápida
#define VIRAR_VERTICAL 0                // 1 se a imagem sair de cabeça para baixo
#define ESPELHAR       0                // 1 se a imagem sair espelhada
#define ENDERECO_OLED  0x3C             // alguns módulos usam 0x3D
// =========================================================

// Pinos da ESP32-CAM AI-Thinker (não mude)
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22
#define PINO_LED_FLASH   4
#define PINO_OLED_SDA   15
#define PINO_OLED_SCL   14

Adafruit_SSD1306 tela(128, 64, &Wire, -1);
bool temTela = false;

WiFiUDP udpAnuncio;
httpd_handle_t servidor = NULL;

char ipCerebro[20] = "";
uint32_t ultimoAnuncioCerebro = 0;
volatile uint32_t quadrosEnviados = 0;
volatile bool pcVendo = false;
float quadrosPorSegundo = 0;

#define LIMITE "rover-quadro-limite"
static const char* TIPO_STREAM = "multipart/x-mixed-replace;boundary=" LIMITE;
static const char* SEPARADOR   = "\r\n--" LIMITE "\r\n";
static const char* CABECALHO   = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// --------- vídeo ---------
static esp_err_t tratarStream(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, TIPO_STREAM);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  char parte[80];
  pcVendo = true;
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    int n = snprintf(parte, sizeof(parte), CABECALHO, (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, SEPARADOR, strlen(SEPARADOR));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, parte, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;          // o PC fechou a conexão
    quadrosEnviados++;
  }
  pcVendo = false;
  return res;
}

static esp_err_t tratarRaiz(httpd_req_t* req) {
  const char* txt = "Rover ESP32-CAM: video em /stream\n";
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, txt, strlen(txt));
}

void iniciarServidor() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = PORTA_VIDEO;
  httpd_uri_t uriStream = { "/stream", HTTP_GET, tratarStream, NULL };
  httpd_uri_t uriRaiz   = { "/",       HTTP_GET, tratarRaiz,   NULL };
  if (httpd_start(&servidor, &cfg) == ESP_OK) {
    httpd_register_uri_handler(servidor, &uriStream);
    httpd_register_uri_handler(servidor, &uriRaiz);
  }
}

bool iniciarCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;   c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;   c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;     // OV2640 e OV3660 comprimem em JPEG; GC2145 não
  c.frame_size   = TAMANHO_QUADRO;
  c.jpeg_quality = QUALIDADE_JPEG;
  if (psramFound()) {
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;  // sempre o quadro mais novo: menos atraso no laço
  } else {
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  if (esp_camera_init(&c) != ESP_OK) return false;
  sensor_t* s = esp_camera_sensor_get();
  bool vflip = VIRAR_VERTICAL;
  if (s->id.PID == OV3660_PID) {       // a OV3660 vem de cabeça para baixo nessas placas
    vflip = !vflip;
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }
  s->set_vflip(s, vflip);
  s->set_hmirror(s, ESPELHAR);
  return true;
}

// --------- OLED ---------
void escrever(const char* l1, const char* l2, const char* l3, const char* l4) {
  if (!temTela) return;
  tela.clearDisplay();
  tela.setTextColor(SSD1306_WHITE);
  tela.setTextSize(2);
  tela.setCursor(0, 0);
  tela.print(l1);
  tela.setTextSize(1);
  tela.setCursor(0, 24); tela.print(l2);
  tela.setCursor(0, 38); tela.print(l3);
  tela.setCursor(0, 52); tela.print(l4);
  tela.display();
}

void atualizarTela() {
  char l1[16], l2[32], l3[32], l4[32];
  snprintf(l1, sizeof(l1), "ROVER %d", ROBO_ID);
  if (WiFi.status() == WL_CONNECTED) snprintf(l2, sizeof(l2), "CAM %s", WiFi.localIP().toString().c_str());
  else snprintf(l2, sizeof(l2), "CAM sem Wi-Fi");
  bool cerebroVivo = ipCerebro[0] && (millis() - ultimoAnuncioCerebro < 3000);
  snprintf(l3, sizeof(l3), "CER %s", cerebroVivo ? ipCerebro : "---");
  // linha 4 alterna a cada 3 s: estado do vídeo / endereço da página de controle (no cérebro)
  if (cerebroVivo && (millis() / 3000) % 2 == 1) snprintf(l4, sizeof(l4), "http://%s", ipCerebro);
  else snprintf(l4, sizeof(l4), "%ddBm %.0fq/s %s", (int)WiFi.RSSI(), quadrosPorSegundo, pcVendo ? "VIDEO" : "");
  escrever(l1, l2, l3, l4);
}

// --------- anúncios ---------
void anunciar() {
  char msg[64];
  snprintf(msg, sizeof(msg), "ROVER,%d,CAMERA,%s,%u", ROBO_ID, WiFi.localIP().toString().c_str(), PORTA_VIDEO);
  udpAnuncio.beginPacket(WiFi.broadcastIP(), PORTA_ANUNCIO);
  udpAnuncio.print(msg);
  udpAnuncio.endPacket();
}

void ouvirAnuncios() {
  while (udpAnuncio.parsePacket() > 0) {
    char buf[80];
    int n = udpAnuncio.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = '\0';
    // formato: ROVER,<id>,<papel>,<ip>,<porta>
    int id = -1;
    char papel[12] = "", ip[20] = "";
    if (sscanf(buf, "ROVER,%d,%11[^,],%19[^,]", &id, papel, ip) == 3 && id == ROBO_ID && strcmp(papel, "CEREBRO") == 0) {
      strncpy(ipCerebro, ip, sizeof(ipCerebro) - 1);
      ultimoAnuncioCerebro = millis();
    }
  }
}

void conectarWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    escrever("ROVER", "conectando ao", WIFI_SSID, "");
    delay(250);
  }
}

void setup() {
  pinMode(PINO_LED_FLASH, OUTPUT);
  digitalWrite(PINO_LED_FLASH, LOW);
  Serial.begin(9600);

  bool cameraOK = iniciarCamera();

  Wire.begin(PINO_OLED_SDA, PINO_OLED_SCL);   // depois da câmera
  temTela = tela.begin(SSD1306_SWITCHCAPVCC, ENDERECO_OLED);

  if (!cameraOK) {
    escrever("ERRO", "camera nao iniciou", "cabo flat? 5V fraco?", "sensor GC2145?");
    delay(5000);
    ESP.restart();
  }
  conectarWiFi();
  udpAnuncio.begin(PORTA_ANUNCIO);
  iniciarServidor();
  atualizarTela();
}

void loop() {
  static uint32_t ultimoAnuncio = 0, ultimaTela = 0, ultimaContagem = 0, quadrosAntes = 0;
  uint32_t agora = millis();

  ouvirAnuncios();

  if (agora - ultimoAnuncio >= 1000) {
    ultimoAnuncio = agora;
    if (WiFi.status() == WL_CONNECTED) anunciar();
    else WiFi.reconnect();
  }
  if (agora - ultimaContagem >= 1000) {
    uint32_t q = quadrosEnviados;
    quadrosPorSegundo = (q - quadrosAntes) * 1000.0f / (agora - ultimaContagem);
    quadrosAntes = q;
    ultimaContagem = agora;
  }
  if (agora - ultimaTela >= 500) {
    ultimaTela = agora;
    atualizarTela();
  }
  delay(5);
}
