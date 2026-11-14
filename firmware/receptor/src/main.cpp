#include <Arduino.h>
#include <SPI.h>
// Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) usa RadioLib; a V2 (ESP32 +
// SX1276) continua com a biblioteca LoRa. O ambiente do PlatformIO escolhe.
#if defined(ARDUINO_heltec_wifi_lora_32_V3)
#define PLACA_V3 1
#include <RadioLib.h>
#else
#include <LoRa.h>
#endif
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <LittleFS.h>
#include <ArduinoOTA.h>
#include <time.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#ifndef LORA_SF
#define LORA_SF 7
#endif
// 17 dBm: pico de ~87 mA no radio, contra ~120 mA em 20 dBm (datasheet SX1276)
#ifndef LORA_TX_DBM
#define LORA_TX_DBM 17
#endif
#define VERSAO_FW 6

// Wi-Fi, MQTT, InfluxDB, Telegram e senha da gravacao pela rede (OTA).
// Copie segredos_exemplo.h para segredos.h e preencha. O segredos.h nao vai para o git.
#include "segredos.h"

// ─── MQTT (HiveMQ Cloud) ─────────────────────────
const int   mqttPort = 8883;

#define TOPIC_ALERTA   "tcc/energia/alertas"
#define TOPIC_LEITURAS "tcc/energia/leituras"
#define TOPIC_STATUS   "tcc/energia/status"

// ─── Telegram Bot ────────────────────────────────
#define TELEGRAM_HOST "api.telegram.org"
#define INTERVALO_MIN_TELEGRAM 60000UL // no maximo 1 mensagem por minuto em operacao normal
unsigned long ultimoTelegram = 0;

#ifdef PLACA_V3
// ─── LoRa SX1262 (Heltec V3) ─────────────────────
#define LORA_SCK    9
#define LORA_MISO  11
#define LORA_MOSI  10
#define LORA_CS     8
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14
#define LORA_FREQ_MHZ   915.0
#define LORA_TCXO_V       1.8   // TCXO da Heltec V3 alimentado pelo DIO3
// Palavra de sincronismo 0xAB do SX1276: a RadioLib converte para o formato
// de 2 bytes do SX126x (0xA4B4), compativel com o transmissor V2.
SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);
volatile bool radioSinalizou = false;
void IRAM_ATTR aoEventoRadio() { radioSinalizou = true; }

// ─── OLED Heltec V3 ──────────────────────────────
#define OLED_SDA   17
#define OLED_SCL   18
#define OLED_RST   21
#define VEXT_PIN   36   // LOW liga a alimentacao do display
#else
// ─── LoRa SX1276 (Heltec V2) ─────────────────────
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_CS    18
#define LORA_RST   14
#define LORA_DIO0  26
#define LORA_BAND  915E6

// ─── OLED Heltec V2 ──────────────────────────────
#define OLED_SDA    4
#define OLED_SCL   15
#define OLED_RST   16
#endif
#define SCREEN_W  128
#define SCREEN_H   64
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, OLED_RST);

// ─── Temporizacao e limites ──────────────────────
// O NTPClient e configurado com UTC-3 e devolve hora local em forma de epoch
// (usada no display e no sincronismo do transmissor). O InfluxDB espera epoch
// em UTC, entao os timestamps enviados ao banco somam de volta as 3 h.
#define FUSO_OFFSET_S          10800UL  // Brasilia, UTC-3, sem horario de verao desde 2019
#define INTERVALO_SYNC_HORARIO 600000UL
#define INTERVALO_RETRY_WIFI    30000UL
#define INTERVALO_RETRY_MQTT    10000UL
// Leituras em tempo real sao acumuladas e enviadas em lote: uma requisicao
// HTTPS por leitura bloqueava o laco (e o radio) por cerca de 1 s a cada pacote.
#define INTERVALO_FLUSH_INFLUX  60000UL
#define MAX_LINHAS_BUFFER          80
#define LINHAS_POR_POST_DIA        40
#define TIMEOUT_LOTE_DIARIO    300000UL
// Conexoes TLS limitadas a 10 s (TCP) + 15 s (handshake). Os padroes da
// biblioteca (30 s e 120 s) passariam do watchdog numa rede instavel.
#define TCP_TIMEOUT_MS          10000
#define TLS_HANDSHAKE_S            15
#define WDT_TIMEOUT_S              60
#define RETENCAO_DIAS_MAX          30

// ─── LED onboard: 1 flash = recebeu, 2 flashes = transmitiu ──
#ifdef PLACA_V3
#define LED_PIN 35
#else
#define LED_PIN 25
#endif
int ledTransicoes = 0;
unsigned long ledUltimaTroca = 0;

void iniciarPiscada(int flashes) {
  ledTransicoes = flashes * 2;
  ledUltimaTroca = millis() - 30;
}

void atualizarLed() {
  if (ledTransicoes <= 0 || millis() - ledUltimaTroca < 30) return;
  digitalWrite(LED_PIN, (ledTransicoes % 2 == 0) ? HIGH : LOW);
  ledTransicoes--;
  ledUltimaTroca = millis();
}

void piscarRecebendoLoRa()    { iniciarPiscada(1); }
void piscarTransmitindoLoRa() { iniciarPiscada(2); }

// ─── Clientes ────────────────────────────────────
WiFiClientSecure wifiClient;
PubSubClient     mqtt(wifiClient);
WiFiUDP          ntpUDP;
NTPClient        ntp(ntpUDP, "pool.ntp.org", -3 * 3600, 60000);

// ─── Dados recebidos ─────────────────────────────
float tensao   = 0.0;
float corrente = 0.0;
float potencia = 0.0;
float energia  = 0.0;
float frequencia    = 0.0;
float fatorPotencia = 0.0;
float tensaoAnt   = 0.0;
float correnteAnt = 0.0;
int   rssi     = 0;
float snr      = 0.0;
bool  recebido = false;
bool  critico  = false;
bool  transmissorSincronizado = false;
bool  loraOK = false;
String alerta  = "OK";
int   modoEnsaioRemoto = 0;

// ─── Estatisticas do enlace ──────────────────────
long     ultimoSeq = -1;
uint32_t pktsRecebidos = 0;
uint32_t pktsPerdidos  = 0;
uint32_t errosCrc      = 0;

// ─── Lote diario ─────────────────────────────────
// Os pacotes sao guardados pelo numero, em qualquer ordem: a perda de um
// pacote nao invalida mais os seguintes (antes o receptor ignorava tudo
// depois de uma lacuna e descartava o dia). O lote fecha quando todos os
// pacotes chegam ou, sem pacote novo por TIMEOUT_LOTE_DIARIO, com o que chegou.
#define MAX_PACOTES_DIA 128
#define MAX_LINHAS_DIA  300
struct LoteDiario {
  String   data;
  int      total;
  int      recebidos;   // pacotes distintos
  int      repetidos;   // retransmissoes: o ACK anterior nao chegou ao transmissor
  unsigned long inicioMs;
  bool     chegou[MAX_PACOTES_DIA + 1];
  String   rows[MAX_PACOTES_DIA + 1];
};
LoteDiario lote;
volatile bool aguardandoPacotes = false;
unsigned long ultimoPacoteDiaMs = 0;

// Linhas do dia (arquivo local mesclado com o lote), em memoria global
String linhasDia[MAX_LINHAS_DIA];
int    nLinhasDia = 0;

// ─── Envio dos dias ao InfluxDB e ao Telegram ────
// Desde a versao 6, cada dia a enviar tem um arquivo /pend_AAAA-MM-DD.txt
// com uma linha "g,c,i,t,a,o,n,r": geracao, lote completo, InfluxDB
// pendente, Telegram pendente, aviso por MQTT, posicao do proximo bloco no
// arquivo do dia, tentativas do bloco atual e falhas de rede. A pendencia
// sobrevive a reinicios e quedas de energia, e o envio continua do bloco em
// que parou. Na versao 5 o pedido ficava so em RAM: o reinicio pelo
// watchdog no meio do envio perdia o dia (o banco ficava com os primeiros
// 40 ou 80 registros), e o segundo dia de um ciclo de reenvio substituia o
// primeiro antes de ele ser enviado.
#define INTERVALO_REENVIO_DIA 600000UL
#define MAX_TENTATIVAS_DIA          6
#define MAX_REINICIOS_BLOCO         2   // reinicios no mesmo bloco antes de descarta-lo
#define INTERVALO_BUSCA_PEND    60000UL
#define MAX_DIAS_MIGRACAO          40
struct PendDia { int g; bool c, i, t, a; unsigned long o; int n, r; };
String diaEmEnvio = "";                  // so a tarefa de rede usa
volatile bool procurarPendentes = true;
unsigned long ultimaBuscaPend = 0, ultimaFalhaDia = 0, esperaDia = 0;
uint32_t blocosDescartadosDia = 0;

// ─── Diagnostico do enlace de retorno (receptor -> transmissor) ──
// O transmissor responde {"syncok"} a cada hora recebida e pede a hora
// ({"reqts"}) enquanto nao sincroniza. As contagens vao ao InfluxDB a cada
// INTERVALO_STATUS, para acompanhar o enlace sem cabo.
#define INTERVALO_STATUS 600000UL
uint32_t syncEnviados    = 0;
uint32_t syncConfirmados = 0;
uint32_t pedidosSync     = 0;
unsigned long ultimoStatus = 0;

// ─── Atualizacao pela rede (OTA) ─────────────────
// A senha (otaSenha) fica em segredos.h e tambem na variavel de ambiente TCC_OTA_SENHA,
// usada pelo ambiente heltec_v3_ota do platformio.ini.
#define OTA_HOSTNAME "receptor-tcc"
bool otaIniciado = false;

// ─── Tarefa de rede ──────────────────────────────
// Toda comunicacao com a internet (Telegram, MQTT e InfluxDB) roda em uma
// tarefa propria no nucleo 0. O laco principal atende o radio e entrega
// trabalhos por fila: uma requisicao HTTPS lenta nao bloqueia mais a
// recepcao LoRa (no ensaio preliminar, um envio de 19,3 s ao Telegram fez
// perder 18 pacotes).
enum TipoTrabalho : uint8_t { TRAB_TELEGRAM = 1, TRAB_MQTT = 2 };
struct Trabalho {
  uint8_t tipo;
  bool    reter;
  long    seq;
  unsigned long tCriado;   // millis() da criacao, para medir a espera na fila
  char    topico[32];
  char    texto[480];
};
#define TAM_FILA_TRABALHOS 12
QueueHandle_t     filaTrabalhos = nullptr;
SemaphoreHandle_t mutexInflux   = nullptr;   // bufferInflux e linhasBuffer
SemaphoreHandle_t mutexEnvioDia = nullptr;   // arquivos do dia e pendencias
uint32_t trabalhosDescartados = 0;

// Fila do InfluxDB em memoria flash: quando a internet falha, as linhas
// (que levam carimbo de tempo proprio) vao para um arquivo e sao enviadas
// depois, em vez de serem descartadas quando a fila em RAM enche.
#define ARQ_FILA_INFLUX      "/fila_influx.txt"
#define MAX_FILA_ARQUIVO     150000UL   // bytes, cerca de 750 linhas
#define INTERVALO_FILA_ARQ    60000UL
uint32_t linhasDescartadasArquivo = 0;

// ─── Buffer do InfluxDB ──────────────────────────
String   bufferInflux = "";
int      linhasBuffer = 0;
uint32_t linhasDescartadas = 0;
unsigned long ultimoFlush = 0;

unsigned long ultimoSyncHorario   = 0;
unsigned long ultimaTentativaWifi = 0;
unsigned long ultimaTentativaMqtt = 0;
unsigned long ultimoOled = 0;
int  motivoResetLocal = 0;
bool bootRegistrado = false;

// ─── Diagnostico de reinicios e supervisao da rede ───
// A versao 4 reiniciou por panic e pelo watchdog de tarefas no ensaio de
// campo, sem registro de onde estava. A etapa de cada tarefa fica em memoria
// RTC, que sobrevive a panic e watchdog (nao a falta de energia), e vai para
// o registro de boot seguinte. A tarefa de rede saiu do watchdog de 60 s: uma
// requisicao HTTPS legitima passa disso numa rede lenta (DNS ate 31 s, TCP
// 10 s, TLS 15 s e duas escritas de 10 s). Em vez disso, o laco principal
// reinicia a placa se a tarefa ficar LIMITE_REDE_PARADA_MS sem dar sinal.
#define LIMITE_REDE_PARADA_MS 300000UL
#define MAGICO_DIAG           0x54434336UL   // mudou na versao 6 (novos campos na memoria RTC)
enum EtapaRede : uint8_t { ER_OCIOSA = 1, ER_WIFI, ER_NTP, ER_MQTT_CONEXAO, ER_MQTT_LOOP, ER_TELEGRAM,
                           ER_MQTT_PUBLICA, ER_FLUSH, ER_FILA_ENVIO, ER_FILA_REGRAVA, ER_DIA_INFLUX,
                           ER_DIA_TELEGRAM, ER_DNS };
enum EtapaLaco : uint8_t { EL_RADIO = 1, EL_PACOTE, EL_OTA, EL_REGISTROS, EL_LOTE, EL_OLED };
RTC_NOINIT_ATTR uint32_t magicoDiag;
RTC_NOINIT_ATTR uint8_t  etapaRedeRtc;
RTC_NOINIT_ATTR uint8_t  etapaLacoRtc;
RTC_NOINIT_ATTR uint32_t uptimeRtc;              // s, atualizado pela tarefa de rede
RTC_NOINIT_ATTR uint8_t  reinicioSupervisaoRtc;
// Desde a versao 6: passo dentro da etapa de rede e o millis() da ultima
// volta do laco e do ultimo sinal da tarefa de rede. No reinicio pelo
// watchdog, o laco vivo ate o fim (laco_ms_ant cerca de 60 s depois de
// rede_ms_ant) indica a tarefa de rede presa sem ceder o nucleo 0; o laco
// parado 60 s antes indica o proprio laco travado.
enum PassoRede : uint8_t { PR_NENHUM = 0, PR_TLS, PR_ENVIO, PR_STATUS, PR_LEITURA, PR_PENDENCIA,
                           PR_ARQ_TELEGRAM };
RTC_NOINIT_ATTR uint8_t  passoRedeRtc;
RTC_NOINIT_ATTR uint32_t lacoMsRtc;
RTC_NOINIT_ATTR uint32_t redeMsRtc;
uint8_t  etapaRedeAnterior = 0, etapaLacoAnterior = 0, supervisaoAnterior = 0, passoAnterior = 0;
uint32_t uptimeAnterior = 0, lacoMsAnterior = 0, redeMsAnterior = 0;
volatile unsigned long ultimoSinalRede = 0;

inline void marcarRede(uint8_t e) { etapaRedeRtc = e; ultimoSinalRede = millis(); redeMsRtc = ultimoSinalRede; }
inline void sinalVidaRede()       { ultimoSinalRede = millis(); redeMsRtc = ultimoSinalRede; }
inline void marcarLaco(uint8_t e) { etapaLacoRtc = e; }
inline void passoRede(uint8_t p)  { passoRedeRtc = p; }

// Le as etapas do reinicio anterior e prepara a memoria RTC para este boot
void lerDiagnosticoAnterior() {
  if (magicoDiag == MAGICO_DIAG) {
    etapaRedeAnterior  = etapaRedeRtc;
    etapaLacoAnterior  = etapaLacoRtc;
    uptimeAnterior     = uptimeRtc;
    supervisaoAnterior = reinicioSupervisaoRtc;
    passoAnterior      = passoRedeRtc;
    lacoMsAnterior     = lacoMsRtc;
    redeMsAnterior     = redeMsRtc;
  }
  magicoDiag = MAGICO_DIAG;
  etapaRedeRtc = 0;
  etapaLacoRtc = 0;
  uptimeRtc = 0;
  reinicioSupervisaoRtc = 0;
  passoRedeRtc = 0;
  lacoMsRtc = 0;
  redeMsRtc = 0;
}

// ─────────────────────────────────────────────────
bool relogioValido() {
  unsigned long t = ntp.getEpochTime();
  return ntp.isTimeSet() && t > 1700000000UL && t < 2100000000UL;
}

unsigned long epochUtcAgora() { return ntp.getEpochTime() + FUSO_OFFSET_S; }

String horaLocalReceptor() {
  time_t epoch = ntp.getEpochTime();
  struct tm* t = gmtime(&epoch); // epoch ja esta em hora local (ver FUSO_OFFSET_S)
  char buf[6];
  strftime(buf, sizeof(buf), "%H:%M", t);
  return String(buf);
}

float pdrPercentual() {
  uint32_t esperados = pktsRecebidos + pktsPerdidos;
  return esperados ? 100.0f * pktsRecebidos / esperados : 0.0f;
}

// ─── OLED ─────────────────────────────────────────
void initOLED() {
#ifdef PLACA_V3
  pinMode(VEXT_PIN, OUTPUT);
  digitalWrite(VEXT_PIN, LOW);
  delay(50);
#endif
  Wire.begin(OLED_SDA, OLED_SCL);
  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, LOW);  delay(20);
  digitalWrite(OLED_RST, HIGH); delay(20);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();
}

void oledMsg(String linha1, String linha2 = "", String linha3 = "") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);  display.println(linha1);
  display.setCursor(0, 22); display.println(linha2);
  display.setCursor(0, 44); display.println(linha3);
  display.display();
}

void desenharSinalLoRa(int cx, int cy, bool ok) {
  if (ok) display.fillCircle(cx, cy, 2, SSD1306_WHITE);
  else    display.drawCircle(cx, cy, 2, SSD1306_WHITE);
  display.drawLine(cx-7, cy-3, cx-3, cy, SSD1306_WHITE);
  display.drawLine(cx-7, cy+3, cx-3, cy, SSD1306_WHITE);
  display.drawLine(cx+3, cy, cx+7, cy-3, SSD1306_WHITE);
  display.drawLine(cx+3, cy, cx+7, cy+3, SSD1306_WHITE);
}

void atualizarOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print(relogioValido() ? horaLocalReceptor() : "--:--");
  desenharSinalLoRa(40, 5, loraOK);
  display.setCursor(52, 0);
  display.println("RX");
  display.setCursor(84, 0);
  display.print(rssi); display.print("dBm");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  if (!recebido) {
    display.setCursor(10, 28);
    display.println("Aguardando dados...");
  } else if (modoEnsaioRemoto == 2) {
    // Tela do ensaio de enlace: o que interessa ao caminhar com o transmissor
    display.setCursor(0, 14); display.print("ENLACE SF"); display.print(LORA_SF);
    display.setCursor(0, 26); display.print("SNR:"); display.print(snr, 1); display.print("dB s:"); display.print(ultimoSeq);
    display.setCursor(0, 38); display.print("Perdidos: "); display.print(pktsPerdidos);
    display.setCursor(0, 50); display.print("PDR:"); display.print(pdrPercentual(), 1);
    display.print("% CRC:"); display.print(errosCrc);
  } else {
    display.setCursor(0, 14);
    if (critico) { display.print("! "); display.print(alerta); }
    else { display.print("V:"); display.print(tensao, 1); display.print("V F:"); display.print(frequencia, 1); display.print("Hz"); }
    display.setCursor(0, 26); display.print("I:"); display.print(corrente, 3); display.print("A FP:");
    display.print(fatorPotencia, 2);
    display.setCursor(0, 38); display.print("P:"); display.print(potencia, 1); display.print("W PDR:");
    display.print(pdrPercentual(), 0); display.print("%");
    display.setCursor(0, 50);
    if (critico) { display.print("V:"); display.print(tensao, 1); display.print("V F:"); display.print(frequencia, 1); }
    else { display.print("E: "); display.print(energia, 3); display.print(" kWh"); }
  }
  display.display();
}

// ─── Parser dos pacotes (JSON compacto, sem biblioteca) ──
float extrairFloat(const String& json, const String& chave) {
  String busca = "\"" + chave + "\":";
  int idx = json.indexOf(busca);
  if (idx < 0) return 0.0;
  idx += busca.length();
  int fim = json.indexOf(',', idx);
  if (fim < 0) fim = json.indexOf('}', idx);
  return json.substring(idx, fim).toFloat();
}

long extrairInt(const String& json, const String& chave) {
  String busca = "\"" + chave + "\":";
  int idx = json.indexOf(busca);
  if (idx < 0) return 0;
  idx += busca.length();
  int fim = json.indexOf(',', idx);
  if (fim < 0) fim = json.indexOf('}', idx);
  return json.substring(idx, fim).toInt();
}

String extrairString(const String& json, const String& chave) {
  String busca = "\"" + chave + "\":\"";
  int idx = json.indexOf(busca);
  if (idx < 0) return "";
  idx += busca.length();
  int fim = json.indexOf('"', idx);
  return json.substring(idx, fim);
}

// ─── Codigos de alerta ───────────────────────────
// 0=OK 1=V_ALTA_PREC 2=V_BAIXA_PREC 3=V_ALTA_CRIT 4=V_BAIXA_CRIT 5=DELTA_V
// 6=DELTA_I 7=FREQ_CRIT 8=FREQ_PERT 9=FP_BAIXO 10=FREQ_SUSTENTADA
String codigoParaAlerta(int codigo) {
  switch (codigo) {
    case 1:  return "V_ALTA_PREC";
    case 2:  return "V_BAIXA_PREC";
    case 3:  return "V_ALTA_CRIT";
    case 4:  return "V_BAIXA_CRIT";
    case 5:  return "DELTA_V";
    case 6:  return "DELTA_I";
    case 7:  return "FREQ_CRIT";
    case 8:  return "FREQ_PERT";
    case 9:  return "FP_BAIXO";
    case 10: return "FREQ_SUSTENTADA";
    default: return "OK";
  }
}

int codigoDeAlerta(const String& al) {
  for (int c = 1; c <= 10; c++) if (codigoParaAlerta(c) == al) return c;
  return 0;
}

// Ordem de severidade usada para escolher a tag da janela de 5 min quando
// varios alertas ocorreram nela: violacoes criticas, depois precarias,
// depois variacoes abruptas e, por ultimo, fator de potencia.
const int ordemSeveridade[] = {3, 4, 10, 7, 1, 2, 8, 5, 6, 9};

String alertaMaisSevero(int mascara) {
  for (int c : ordemSeveridade) if (mascara & (1 << c)) return codigoParaAlerta(c);
  return "OK";
}

String criticidadeAlerta(const String& al) {
  if (al == "V_ALTA_PREC" || al == "V_BAIXA_PREC" || al == "FREQ_PERT") return "PRECARIA";
  if (al == "V_ALTA_CRIT" || al == "V_BAIXA_CRIT" || al == "FREQ_CRIT" || al == "FREQ_SUSTENTADA") return "CRITICA";
  if (al == "DELTA_V" || al == "DELTA_I") return "VARIACAO_ABRUPTA";
  if (al == "FP_BAIXO") return "ATENCAO";
  return "ADEQUADA";
}

// Descricao legivel com o valor medido e o limiar violado. Limiares
// replicados de avaliarCriticidade() no transmissor (TCC_PZEM/src/main.cpp).
String formatarDescricaoAlerta(const String& al, float v, float i, float f, float fp,
                                float vAnt, float iAnt) {
  if (al == "V_ALTA_PREC")
    return "Tensao precaria alta: " + String(v, 1) + "V (faixa adequada PRODIST ate 231V)";
  if (al == "V_BAIXA_PREC")
    return "Tensao precaria baixa: " + String(v, 1) + "V (faixa adequada PRODIST a partir de 202V)";
  if (al == "V_ALTA_CRIT")
    return "Tensao CRITICA alta: " + String(v, 1) + "V (limite PRODIST 233V)";
  if (al == "V_BAIXA_CRIT")
    return "Tensao CRITICA baixa: " + String(v, 1) + "V (limite PRODIST 191V)";
  if (al == "DELTA_V")
    return "Variacao abrupta de tensao: " + String(vAnt, 1) + "V -> " + String(v, 1) +
           "V (delta " + String(fabs(v - vAnt), 1) + "V, limiar 10V)";
  if (al == "DELTA_I")
    return "Variacao abrupta de corrente: " + String(iAnt, 3) + "A -> " + String(i, 3) +
           "A (delta " + String(fabs(i - iAnt), 3) + "A, limiar 2A)";
  if (al == "FREQ_CRIT")
    return "Frequencia fora da faixa tolerada: " + String(f, 1) + "Hz (PRODIST 59.5-60.5Hz)";
  if (al == "FREQ_PERT")
    return "Frequencia fora da faixa adequada: " + String(f, 1) + "Hz (PRODIST 59.9-60.1Hz)";
  if (al == "FP_BAIXO")
    return "Fator de potencia baixo: " + String(fp, 2) + " (referencia de boa pratica: 0.92)";
  if (al == "FREQ_SUSTENTADA")
    return "Frequencia " + String(f, 1) + "Hz fora da faixa tolerada por mais de 30s (PRODIST item 66)";
  return "";
}

String descricaoAlerta(const String& al) {
  return formatarDescricaoAlerta(al, tensao, corrente, frequencia, fatorPotencia, tensaoAnt, correnteAnt);
}

String descricaoJanela(int mascara, float vMin, float vMax) {
  if (mascara == 0) return "";
  String s = "Alertas na janela:";
  for (int c = 1; c <= 10; c++) if (mascara & (1 << c)) s += " " + codigoParaAlerta(c);
  s += ". Vmin " + String(vMin, 1) + "V, Vmax " + String(vMax, 1) + "V";
  return s;
}

String escaparCampo(String s) {
  s.replace("\\", "/");
  s.replace("\"", "'");
  return s;
}

// Tag do line protocol nao pode ficar vazia nem ter espaco ou virgula
String sanitizarTag(const String& s) {
  String out = "";
  for (unsigned int k = 0; k < s.length(); k++) {
    char c = s[k];
    if (isalnum(c) || c == '_') out += c;
  }
  return out.length() ? out : "DESCONHECIDO";
}

// ─── Radio LoRa ───────────────────────────────────
#ifdef PLACA_V3
// SX1262 em recepcao continua. O DIO1 gera interrupcao no fim da recepcao
// (e tambem no fim de uma transmissao, por isso a flag e limpa depois de
// transmitir).
bool lerPacoteLoRa(String& pkt) {
  if (!radioSinalizou) return false;
  radioSinalizou = false;
  int estado = radio.readData(pkt);
  bool ok = false;
  if (estado == RADIOLIB_ERR_NONE && pkt.length() > 0) {
    rssi = (int)radio.getRSSI();
    snr  = radio.getSNR();
    ok = true;
  } else if (estado == RADIOLIB_ERR_CRC_MISMATCH) {
    errosCrc++;
  }
  radio.startReceive();
  return ok;
}

void enviarLoRa(const String& payload) {
  piscarTransmitindoLoRa();
  String copia = payload;
  radio.transmit(copia);
  radioSinalizou = false;
  radio.startReceive();
}
#else
// Recepcao continua lida pelo DIO0: parsePacket() sozinho deixa o SX1276 em
// recepcao unica, que desiste apos ~100 simbolos e perde pacotes que chegam
// enquanto o laco esta ocupado.
bool lerPacoteLoRa(String& pkt) {
  if (digitalRead(LORA_DIO0) != HIGH) return false;
  int tamanho = LoRa.parsePacket();
  bool ok = false;
  if (tamanho > 0) {
    pkt = "";
    pkt.reserve(tamanho);
    while (LoRa.available()) pkt += (char)LoRa.read();
    rssi = LoRa.packetRssi();
    snr  = LoRa.packetSnr();
    ok = true;
  } else {
    errosCrc++; // RxDone sinalizado com CRC invalido
  }
  LoRa.receive();
  return ok;
}

void enviarLoRa(const String& payload) {
  piscarTransmitindoLoRa();
  LoRa.idle();
  LoRa.beginPacket();
  LoRa.print(payload);
  LoRa.endPacket();
  LoRa.receive();
}
#endif

// Usa ntp.getEpochTime() (hora local), nao time(nullptr): o relogio da
// biblioteca C nunca e ajustado neste firmware.
void enviarSincronismoHorario() {
  String payload = "{\"ts\":" + String(ntp.getEpochTime()) + "}";
  enviarLoRa(payload);
  syncEnviados++;
  Serial.println("LoRa TX sync horario: " + payload);
}

// ─── HTTP ─────────────────────────────────────────
// Aguarda a linha de status em vez de um delay fixo: devolve o codigo HTTP
// (ou -1) e permite medir o tempo real de cada servico.
int aguardarStatusHttp(WiFiClientSecure& c, unsigned long timeoutMs) {
  unsigned long t0 = millis();
  while (!c.available() && c.connected() && millis() - t0 < timeoutMs) {
    sinalVidaRede();
    delay(5);
  }
  if (!c.available()) return -1;
  String linha = c.readStringUntil('\n');
  int sp = linha.indexOf(' ');
  return (sp > 0) ? linha.substring(sp + 1, sp + 4).toInt() : -1;
}

// Cache de DNS: o framework espera ate 31 s por consulta, e cada requisicao
// resolvia o nome de novo. O IP fica guardado por VALIDADE_DNS_MS ou ate a
// primeira falha de conexao.
#define VALIDADE_DNS_MS 1800000UL
struct HostResolvido { const char* nome; IPAddress ip; unsigned long quando; bool valido; };
HostResolvido hostsResolvidos[3] = {};

bool conectarTls(WiFiClientSecure& c, const char* host) {
  c.setInsecure();
  c.setHandshakeTimeout(TLS_HANDSHAKE_S);
  c.setTimeout(TCP_TIMEOUT_MS / 1000);   // conexao TCP e cada escrita
  HostResolvido* h = nullptr;
  for (auto& r : hostsResolvidos) if (r.nome && strcmp(r.nome, host) == 0) { h = &r; break; }
  if (!h) for (auto& r : hostsResolvidos) if (!r.nome) { r.nome = host; h = &r; break; }
  if (!h) return c.connect(host, 443) == 1;
  if (!h->valido || millis() - h->quando > VALIDADE_DNS_MS) {
    uint8_t etapa = etapaRedeRtc;
    marcarRede(ER_DNS);
    IPAddress ip;
    bool ok = WiFi.hostByName(host, ip) == 1;
    marcarRede(etapa);
    if (!ok) return false;
    h->ip = ip;
    h->quando = millis();
    h->valido = true;
  }
  if (c.connect(h->ip, 443, host, nullptr, nullptr, nullptr) == 1) return true;
  h->valido = false;   // o IP pode ter mudado: resolve de novo na proxima vez
  return false;
}

// 204 = gravado. 400, 413 e 422 = o banco recusou as linhas (formato,
// tamanho ou fora da retencao): repetir nao adianta, entao contam como
// consumidas para nao travar a fila.
bool influxConsumiu(int status) { return status == 204 || status == 400 || status == 413 || status == 422; }

int postInflux(const String& corpo) {
  WiFiClientSecure client;
  passoRede(PR_TLS);
  if (!conectarTls(client, influxHost)) { passoRede(PR_NENHUM); return -1; }
  sinalVidaRede();
  passoRede(PR_ENVIO);

  String path = "/api/v2/write?org=" + String(influxOrg) +
                "&bucket=" + String(influxBucket) + "&precision=s";
  String req = "POST " + path + " HTTP/1.1\r\n";
  req += "Host: " + String(influxHost) + "\r\n";
  req += "Authorization: Token " + String(influxToken) + "\r\n";
  req += "Content-Type: text/plain; charset=utf-8\r\n";
  req += "Content-Length: " + String(corpo.length()) + "\r\n";
  req += "Connection: close\r\n\r\n";
  client.print(req);
  client.print(corpo);

  passoRede(PR_STATUS);
  int status = aguardarStatusHttp(client, 10000);
  client.stop();
  passoRede(PR_NENHUM);
  return status;
}

// Chamada pelas duas tarefas: o acesso ao buffer e protegido por mutex
void enfileirarInflux(const String& linha) {
  if (mutexInflux) xSemaphoreTake(mutexInflux, portMAX_DELAY);
  if (linhasBuffer >= MAX_LINHAS_BUFFER) {
    linhasDescartadas++;
  } else {
    bufferInflux += linha;
    bufferInflux += '\n';
    linhasBuffer++;
  }
  if (mutexInflux) xSemaphoreGive(mutexInflux);
}

// Retira todo o conteudo do buffer em RAM (a tarefa de rede envia sem
// segurar o mutex, para nao travar o laco do radio durante o POST)
int retirarBufferInflux(String& corpo) {
  xSemaphoreTake(mutexInflux, portMAX_DELAY);
  int n = linhasBuffer;
  corpo = bufferInflux;
  bufferInflux = "";
  bufferInflux.reserve(8192);
  linhasBuffer = 0;
  xSemaphoreGive(mutexInflux);
  return n;
}

// Acrescenta linhas ao arquivo da fila; acima do limite, descarta e conta
void gravarFilaArquivo(const String& corpo, int nLinhas) {
  File f = LittleFS.open(ARQ_FILA_INFLUX, "a");
  if (!f) { linhasDescartadasArquivo += nLinhas; return; }
  if (f.size() + corpo.length() > MAX_FILA_ARQUIVO) {
    f.close();
    linhasDescartadasArquivo += nLinhas;
    return;
  }
  f.print(corpo);
  f.close();
}

// Executado pela tarefa de rede. Em falha de rede, as linhas vao para o
// arquivo da fila em vez de voltar ao buffer em RAM.
int ultimoStatusFlush = 0;

void flushInflux() {
  ultimoFlush = millis();
  String corpo;
  int n = retirarBufferInflux(corpo);
  if (n == 0) return;
  if (WiFi.status() != WL_CONNECTED) { gravarFilaArquivo(corpo, n); return; }
  int status = postInflux(corpo);
  ultimoStatusFlush = status;
  if (influxConsumiu(status)) {
    if (status != 204) Serial.println("InfluxDB recusou o lote (HTTP " + String(status) + ")");
  } else {
    Serial.println("InfluxDB: falha (HTTP " + String(status) + "), " + String(n) + " linhas para a fila em flash");
    gravarFilaArquivo(corpo, n);
  }
}

// Envia o arquivo da fila em blocos de LINHAS_POR_POST_DIA linhas, no maximo
// BLOCOS_FILA_POR_VEZ por chamada, e regrava so o que falta. Na versao 4 a
// fila inteira era enviada de uma vez logo apos o boot, e o reinicio pelo
// watchdog se repetia a cada 2 min com o mesmo arquivo. Um bloco recusado
// MAX_FALHAS_BLOCO vezes seguidas enquanto o envio normal funciona e
// descartado, para que uma linha defeituosa nao trave a fila.
#define BLOCOS_FILA_POR_VEZ    5
#define MAX_FALHAS_BLOCO       5
#define MAX_TAMANHO_LINHA   1000
int falhasBlocoFila = 0;

void enviarFilaArquivo() {
  if (!LittleFS.exists(ARQ_FILA_INFLUX)) return;
  marcarRede(ER_FILA_ENVIO);
  File f = LittleFS.open(ARQ_FILA_INFLUX, "r");
  if (!f) return;
  size_t consumidoAte = 0;
  int blocos = 0;
  while (f.available() && blocos < BLOCOS_FILA_POR_VEZ) {
    String corpo = "";
    int n = 0;
    while (f.available() > 0 && n < LINHAS_POR_POST_DIA) {
      size_t antes = f.position();
      String l = f.readStringUntil('\n');
      if (f.position() == antes) break;   // leitura falhou: nao insiste no mesmo ponto
      if (l.length() >= MAX_TAMANHO_LINHA) linhasDescartadasArquivo++;   // linha corrompida
      else if (l.length()) { corpo += l; corpo += '\n'; n++; }
      if (n % 10 == 0) vTaskDelay(1);
    }
    sinalVidaRede();
    if (n == 0) { consumidoAte = f.position(); break; }
    int st = postInflux(corpo);
    if (influxConsumiu(st)) {
      consumidoAte = f.position();
      falhasBlocoFila = 0;
    } else if (ultimoStatusFlush == 204 && ++falhasBlocoFila >= MAX_FALHAS_BLOCO) {
      Serial.println("Fila em flash: bloco recusado " + String(falhasBlocoFila) + " vezes, descartado");
      linhasDescartadasArquivo += n;
      consumidoAte = f.position();
      falhasBlocoFila = 0;
    } else {
      break;
    }
    blocos++;
  }
  size_t tamanho = f.size();
  if (consumidoAte >= tamanho) {
    f.close();
    LittleFS.remove(ARQ_FILA_INFLUX);
    Serial.println("Fila em flash enviada ao InfluxDB");
    return;
  }
  if (consumidoAte == 0) { f.close(); return; }   // nada enviado: o arquivo fica como esta
  // Regrava o restante a partir do ponto em que parou
  marcarRede(ER_FILA_REGRAVA);
  f.seek(consumidoAte);
  File g = LittleFS.open("/fila_tmp.txt", "w");
  if (g) {
    uint8_t buf[256];
    while (f.available() > 0) {
      size_t k = f.read(buf, sizeof(buf));
      if (k == 0) break;
      g.write(buf, k);
    }
    g.close();
  }
  f.close();
  if (g) {
    LittleFS.remove(ARQ_FILA_INFLUX);
    LittleFS.rename("/fila_tmp.txt", ARQ_FILA_INFLUX);
  }
}

size_t tamanhoFilaArquivo() {
  if (!LittleFS.exists(ARQ_FILA_INFLUX)) return 0;
  File f = LittleFS.open(ARQ_FILA_INFLUX, "r");
  size_t t = f ? f.size() : 0;
  if (f) f.close();
  return t;
}

// ─── Telegram ─────────────────────────────────────
String urlEncode(const String& texto) {
  String out = "";
  char buf[4];
  for (unsigned int i = 0; i < texto.length(); i++) {
    char c = texto.charAt(i);
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      out += c;
    } else if (c == ' ') {
      out += '+';
    } else {
      sprintf(buf, "%%%02X", (unsigned char)c);
      out += buf;
    }
  }
  return out;
}

int enviarTelegram(const String& texto) {
  WiFiClientSecure client;
  if (!conectarTls(client, TELEGRAM_HOST)) return -1;
  sinalVidaRede();

  String req = "GET /bot" + String(telegramToken) + "/sendMessage?chat_id=" +
               String(telegramChatId) + "&text=" + urlEncode(texto) + " HTTP/1.1\r\n";
  req += "Host: " + String(TELEGRAM_HOST) + "\r\n";
  req += "Connection: close\r\n\r\n";
  client.print(req);

  int status = aguardarStatusHttp(client, 10000);
  client.stop();
  return status;
}

// Envia um arquivo do LittleFS como documento (multipart/form-data)
int enviarTelegramArquivo(const String& caminhoArquivo, const String& nomeExibicao, const String& legenda) {
  File f = LittleFS.open(caminhoArquivo, "r");
  if (!f) return -1;
  size_t fileSize = f.size();

  WiFiClientSecure client;
  if (!conectarTls(client, TELEGRAM_HOST)) { f.close(); return -1; }
  sinalVidaRede();

  String boundary = "TCCBoundary7MA4YWxkTrZu0gW";
  String chatIdField = "--" + boundary + "\r\n"
                       "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n" +
                       String(telegramChatId) + "\r\n";
  String captionField = "--" + boundary + "\r\n"
                        "Content-Disposition: form-data; name=\"caption\"\r\n\r\n" +
                        legenda + "\r\n";
  String docHeader = "--" + boundary + "\r\n"
                     "Content-Disposition: form-data; name=\"document\"; filename=\"" +
                     nomeExibicao + "\"\r\nContent-Type: text/csv\r\n\r\n";
  String docFooter = "\r\n--" + boundary + "--\r\n";
  size_t totalLen = chatIdField.length() + captionField.length() +
                    docHeader.length() + fileSize + docFooter.length();

  String headers = "POST /bot" + String(telegramToken) + "/sendDocument HTTP/1.1\r\n";
  headers += "Host: " + String(TELEGRAM_HOST) + "\r\n";
  headers += "Content-Type: multipart/form-data; boundary=" + boundary + "\r\n";
  headers += "Content-Length: " + String(totalLen) + "\r\n";
  headers += "Connection: close\r\n\r\n";

  client.print(headers);
  client.print(chatIdField);
  client.print(captionField);
  client.print(docHeader);
  uint8_t buf[256];
  passoRede(PR_ARQ_TELEGRAM);
  while (f.available() > 0) {
    sinalVidaRede();
    size_t n = f.read(buf, sizeof(buf));
    if (n == 0) break;                       // leitura falhou: sem isso o laco nao terminava
    if (client.write(buf, n) != n) break;   // conexao perdida: o envio e repetido depois
    vTaskDelay(1);
  }
  passoRede(PR_NENHUM);
  f.close();
  client.print(docFooter);

  int status = aguardarStatusHttp(client, 15000);
  client.stop();
  return status;
}

String mensagemAlerta() {
  String prefixo = (modoEnsaioRemoto == 1) ? "[ENSAIO] " : "";
  return prefixo + "⚠️ " + ntp.getFormattedTime() + "\n" +
         descricaoAlerta(alerta) + "\n" +
         "V: " + String(tensao, 1) + "V  I: " + String(corrente, 3) + "A\n" +
         "F: " + String(frequencia, 1) + "Hz  FP: " + String(fatorPotencia, 2) + "\n" +
         "P: " + String(potencia, 1) + "W";
}

// ─── MQTT ─────────────────────────────────────────
// Reconexao nao bloqueante: uma tentativa a cada 10 s. A versao anterior
// tentava 5 vezes com 3 s de espera a cada volta do laco, deixando o
// receptor ~15 s sem ler o radio durante qualquer falha do broker.
// Desde a versao 5 o intervalo dobra a cada falha, ate INTERVALO_MAX_MQTT:
// cada tentativa pode levar mais de 60 s (DNS, TCP, TLS e espera do CONNACK),
// e com o broker fora a tarefa de rede ficava quase todo o tempo nela.
#define INTERVALO_MAX_MQTT 300000UL
unsigned long intervaloMqtt = INTERVALO_RETRY_MQTT;

void manterMqtt() {
  if (mqtt.connected()) return;
  if (millis() - ultimaTentativaMqtt < intervaloMqtt) return;
  ultimaTentativaMqtt = millis();
  if (mqtt.connect("HeltecReceptor", mqttUser, mqttPass)) {
    intervaloMqtt = INTERVALO_RETRY_MQTT;
    Serial.println("MQTT conectado!");
    String status = "{\"status\":\"online\",\"reset\":" + String(motivoResetLocal) +
                    ",\"fw\":" + String(VERSAO_FW) + "}";
    mqtt.publish(TOPIC_STATUS, status.c_str(), true);
  } else {
    intervaloMqtt = min(intervaloMqtt * 2, INTERVALO_MAX_MQTT);
    Serial.println("MQTT falhou, estado " + String(mqtt.state()) + ", nova tentativa em " +
                   String(intervaloMqtt / 1000) + " s");
  }
}

// Entrega um trabalho a tarefa de rede sem esperar: se a fila estiver cheia,
// o trabalho e descartado e contado, e o radio nunca fica parado.
bool enfileirarTrabalho(uint8_t tipo, const char* topico, const String& texto, long seq, bool reter,
                        unsigned long tCriado) {
  if (!filaTrabalhos) return false;
  Trabalho t;
  t.tipo = tipo;
  t.reter = reter;
  t.seq = seq;
  t.tCriado = tCriado;
  strncpy(t.topico, topico ? topico : "", sizeof(t.topico) - 1);
  t.topico[sizeof(t.topico) - 1] = '\0';
  strncpy(t.texto, texto.c_str(), sizeof(t.texto) - 1);
  t.texto[sizeof(t.texto) - 1] = '\0';
  if (xQueueSend(filaTrabalhos, &t, 0) != pdTRUE) { trabalhosDescartados++; return false; }
  return true;
}

// Monta o alerta com os valores do pacote atual e o entrega a tarefa de rede
void publicarAlerta(long seq, unsigned long tRecebido) {
  String payload = "{";
  payload += "\"hora\":\"" + ntp.getFormattedTime() + "\",";
  payload += "\"seq\":" + String(seq) + ",";
  payload += "\"tensao\":" + String(tensao, 1) + ",";
  payload += "\"corrente\":" + String(corrente, 3) + ",";
  payload += "\"potencia\":" + String(potencia, 1) + ",";
  payload += "\"frequencia\":" + String(frequencia, 1) + ",";
  payload += "\"fp\":" + String(fatorPotencia, 2) + ",";
  payload += "\"alerta\":\"" + alerta + "\",";
  payload += "\"descricao\":\"" + escaparCampo(descricaoAlerta(alerta)) + "\",";
  payload += "\"rssi\":" + String(rssi) + ",";
  payload += "\"snr\":" + String(snr, 1);
  payload += "}";
  enfileirarTrabalho(TRAB_MQTT, TOPIC_ALERTA, payload, seq, true, tRecebido);
}

// Executa um trabalho na tarefa de rede e registra no banco a espera na fila
// e a duracao do envio (medicao notificacao, usada no ensaio de latencia)
void executarTrabalho(const Trabalho& t) {
  unsigned long inicio = millis();
  int status = -1;
  marcarRede(t.tipo == TRAB_TELEGRAM ? ER_TELEGRAM : ER_MQTT_PUBLICA);
  if (t.tipo == TRAB_TELEGRAM) {
    status = enviarTelegram(String(t.texto));
    if (status != 200) Serial.println("Telegram: HTTP " + String(status));
  } else if (t.tipo == TRAB_MQTT) {
    status = (mqtt.connected() && mqtt.publish(t.topico, t.texto, t.reter)) ? 1 : 0;
  }
  unsigned long fim = millis();
  if (relogioValido()) {
    enfileirarInflux(String("notificacao,canal=") + (t.tipo == TRAB_TELEGRAM ? "telegram" : "mqtt") +
                     " seq=" + String(t.seq) + "i,espera_ms=" + String(inicio - t.tCriado) +
                     "i,dur_ms=" + String(fim - inicio) + "i,total_ms=" + String(fim - t.tCriado) +
                     "i,status=" + String(status) + "i " + String(epochUtcAgora()));
  }
}

// ─── Arquivos locais e conversao de data ─────────
unsigned long epochDeDataHora(const String& data, const String& horaMin) {
  struct tm t = {};
  t.tm_year = data.substring(0, 4).toInt() - 1900;
  t.tm_mon  = data.substring(5, 7).toInt() - 1;
  t.tm_mday = data.substring(8, 10).toInt();
  t.tm_hour = horaMin.substring(0, 2).toInt();
  t.tm_min  = horaMin.substring(3, 5).toInt();
  t.tm_sec  = 0;
  return (unsigned long)mktime(&t); // sem TZ configurada: hora local tratada como epoch
}

void aplicarRetencaoLocal() {
  File root = LittleFS.open("/");
  File arq = root.openNextFile();
  int count = 0;
  String maisAntigo = "";
  while (arq) {
    String nome = String(arq.name());
    if (nome.startsWith("dia_")) {
      if (maisAntigo == "" || nome < maisAntigo) maisAntigo = nome;
      count++;
    }
    arq = root.openNextFile();
  }
  if (count > RETENCAO_DIAS_MAX && maisAntigo != "") LittleFS.remove("/" + maisAntigo);
}

String caminhoDia(const String& data) { return "/dia_" + data + ".csv"; }

// Le o arquivo local do dia para linhasDia (sem o cabecalho)
void carregarArquivoDia(const String& data) {
  nLinhasDia = 0;
  File f = LittleFS.open(caminhoDia(data), "r");
  if (!f) return;
  while (f.available() > 0 && nLinhasDia < MAX_LINHAS_DIA) {
    size_t antes = f.position();
    String l = f.readStringUntil('\n');
    if (f.position() == antes) break;
    l.trim();
    if (l.length() > 0 && isDigit(l[0])) linhasDia[nLinhasDia++] = l;
  }
  f.close();
}

// Acrescenta uma janela se o horario (HH:MM) ainda nao estiver no dia. Um
// reenvio posterior completa um dia parcial sem duplicar janelas.
void mesclarLinha(const String& row) {
  if (row.length() < 6 || nLinhasDia >= MAX_LINHAS_DIA) return;
  String hora = row.substring(0, 5);
  for (int k = 0; k < nLinhasDia; k++) if (linhasDia[k].startsWith(hora)) return;
  linhasDia[nLinhasDia++] = row;
}

void salvarArquivoDia(const String& data) {
  // Ordena pelo horario (as linhas comecam com HH:MM)
  for (int i = 1; i < nLinhasDia; i++) {
    String chave = linhasDia[i];
    int j = i - 1;
    while (j >= 0 && linhasDia[j] > chave) { linhasDia[j + 1] = linhasDia[j]; j--; }
    linhasDia[j + 1] = chave;
  }
  File f = LittleFS.open(caminhoDia(data), "w");
  if (!f) { Serial.println("Erro ao abrir arquivo"); return; }
  f.println("hora,v_rms,v_min,v_max,i_rms,p_media,energia_kwh,f_media,fp_media,mascara_alertas,amostras");
  for (int i = 0; i < nLinhasDia; i++) f.println(linhasDia[i]);
  f.close();
  Serial.println("Salvo: " + caminhoDia(data) + " (" + String(nLinhasDia) + " janelas)");
  aplicarRetencaoLocal();
}

// Linha agregada: hora,v_rms,v_min,v_max,i_rms,p_media,energia,f_media,fp_media,mascara,amostras
String linhaJanela(const String& data, const String& row) {
  int c[10];
  int pos = -1;
  for (int k = 0; k < 10; k++) {
    pos = row.indexOf(',', pos + 1);
    if (pos < 0) return "";
    c[k] = pos;
  }
  String hora  = row.substring(0, c[0]);
  float vRms   = row.substring(c[0] + 1, c[1]).toFloat();
  float vMin   = row.substring(c[1] + 1, c[2]).toFloat();
  float vMax   = row.substring(c[2] + 1, c[3]).toFloat();
  float iRms   = row.substring(c[3] + 1, c[4]).toFloat();
  float pMed   = row.substring(c[4] + 1, c[5]).toFloat();
  float e      = row.substring(c[5] + 1, c[6]).toFloat();
  float fMed   = row.substring(c[6] + 1, c[7]).toFloat();
  float fpMed  = row.substring(c[7] + 1, c[8]).toFloat();
  int mascara  = row.substring(c[8] + 1, c[9]).toInt();
  int amostras = row.substring(c[9] + 1).toInt();

  String al = alertaMaisSevero(mascara);
  String linha = "janela_5min,alerta=" + al + ",criticidade=" + criticidadeAlerta(al) +
                 " v_rms=" + String(vRms, 1) + ",v_min=" + String(vMin, 1) + ",v_max=" + String(vMax, 1) +
                 ",i_rms=" + String(iRms, 3) + ",p_media=" + String(pMed, 1) + ",energia=" + String(e, 3) +
                 ",f_media=" + String(fMed, 2) + ",fp_media=" + String(fpMed, 2) +
                 ",mascara_alertas=" + String(mascara) + "i,amostras=" + String(amostras) + "i";
  String desc = descricaoJanela(mascara, vMin, vMax);
  if (desc.length()) linha += ",descricao=\"" + escaparCampo(desc) + "\"";
  linha += " " + String(epochDeDataHora(data, hora) + FUSO_OFFSET_S);
  return linha;
}

// Conta as janelas gravadas no arquivo local do dia
int contarJanelasArquivo(const String& data) {
  File f = LittleFS.open(caminhoDia(data), "r");
  if (!f) return 0;
  int n = 0, lidas = 0;
  while (f.available() > 0) {
    size_t antes = f.position();
    String l = f.readStringUntil('\n');
    if (f.position() == antes) break;
    l.trim();
    if (l.length() > 0 && isDigit(l[0])) n++;
    if (++lidas % 20 == 0) vTaskDelay(1);
  }
  f.close();
  return n;
}

// Le ate LINHAS_POR_POST_DIA janelas do arquivo do dia a partir da posicao
// 'inicio' e devolve as linhas do InfluxDB em 'corpo', a posicao seguinte e
// o tamanho do arquivo. Retorna o numero de linhas ou -1 sem arquivo. O
// arquivo fecha antes do POST: na versao 5 ele ficava aberto durante todos
// os envios do dia, e uma leitura que falhasse repetia sem fim, sem ceder o
// nucleo 0. Chamada com mutexEnvioDia.
int lerBlocoDia(const String& data, unsigned long inicio, String& corpo, unsigned long& proxima,
                unsigned long& tamanho) {
  corpo = "";
  proxima = inicio;
  tamanho = 0;
  File f = LittleFS.open(caminhoDia(data), "r");
  if (!f) return -1;
  tamanho = f.size();
  if (inicio > 0 && !f.seek(inicio)) { f.close(); return -1; }
  int n = 0, lidas = 0;
  while (n < LINHAS_POR_POST_DIA && f.position() < tamanho) {
    size_t antes = f.position();
    String row = f.readStringUntil('\n');
    if (f.position() == antes) break;
    row.trim();
    if (row.length() > 0 && isDigit(row[0])) {
      String l = linhaJanela(data, row);
      if (l.length()) { corpo += l; corpo += '\n'; n++; }
    }
    if (++lidas % 10 == 0) vTaskDelay(1);
  }
  proxima = f.position();
  f.close();
  return n;
}

String caminhoPend(const String& data) { return "/pend_" + data + ".txt"; }

bool lerPend(const String& data, PendDia& p) {
  File f = LittleFS.open(caminhoPend(data), "r");
  if (!f) return false;
  String l = f.readStringUntil('\n');
  f.close();
  int g, c, i, t, a, n, r;
  unsigned long o;
  if (sscanf(l.c_str(), "%d,%d,%d,%d,%d,%lu,%d,%d", &g, &c, &i, &t, &a, &o, &n, &r) != 8) return false;
  p = {g, c != 0, i != 0, t != 0, a != 0, o, n, r};
  return true;
}

void gravarPend(const String& data, const PendDia& p) {
  File f = LittleFS.open(caminhoPend(data), "w");
  if (!f) return;
  f.printf("%d,%d,%d,%d,%d,%lu,%d,%d\n", p.g, (int)p.c, (int)p.i, (int)p.t, (int)p.a, p.o, p.n, p.r);
  f.close();
}

// Grava a pendencia so se o laco nao tiver fechado outro lote do mesmo dia
// durante o envio (geracao diferente: o dia recomeca do inicio)
bool atualizarPend(const String& data, const PendDia& p) {
  xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
  PendDia atual;
  bool mesma = lerPend(data, atual) && atual.g == p.g;
  if (mesma) gravarPend(data, p);
  xSemaphoreGive(mutexEnvioDia);
  return mesma;
}

// Data da pendencia mais antiga ("" se nao houver)
String pendenteMaisAntigo() {
  xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
  String menor = "";
  File root = LittleFS.open("/");
  File arq = root.openNextFile();
  while (arq) {
    String nome = String(arq.name());
    if (nome.startsWith("pend_") && nome.length() >= 15 && (menor == "" || nome < menor)) menor = nome;
    arq = root.openNextFile();
  }
  xSemaphoreGive(mutexEnvioDia);
  return menor == "" ? "" : menor.substring(5, 15);
}

// Primeiro boot da versao 6: os dias guardados no receptor, que a versao 5
// pode nao ter terminado de enviar, entram como pendencias so do InfluxDB.
// Reenviar um dia ja completo no banco apenas regrava os mesmos pontos; o
// Telegram nao recebe de novo os arquivos antigos.
void migrarPendenciasV6() {
  if (LittleFS.exists("/migr6.txt")) return;
  String datas[MAX_DIAS_MIGRACAO];
  int n = 0;
  File root = LittleFS.open("/");
  File arq = root.openNextFile();
  while (arq && n < MAX_DIAS_MIGRACAO) {
    String nome = String(arq.name());
    if (nome.startsWith("dia_") && nome.endsWith(".csv") && nome.length() >= 14) datas[n++] = nome.substring(4, 14);
    arq = root.openNextFile();
  }
  arq = File();
  root = File();
  int criadas = 0;
  for (int k = 0; k < n; k++) {
    if (LittleFS.exists(caminhoPend(datas[k]))) continue;
    PendDia p = {1, true, true, false, false, 0, 0, 0};
    gravarPend(datas[k], p);
    criadas++;
  }
  File m = LittleFS.open("/migr6.txt", "w");
  if (m) { m.println(criadas); m.close(); }
  Serial.println("Migracao v6: " + String(criadas) + " dias pendentes para o InfluxDB");
}

// Fecha o lote: mescla com o arquivo local, grava, registra o resultado no
// banco e agenda o envio. O envio, que e lento, fica para a tarefa de rede.
// O mutex impede que a tarefa de rede leia o arquivo enquanto ele e regravado.
void finalizarLote() {
  aguardandoPacotes = false;
  xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
  carregarArquivoDia(lote.data);
  for (int n = 1; n <= lote.total && n <= MAX_PACOTES_DIA; n++) {
    if (!lote.chegou[n]) continue;
    const String& rows = lote.rows[n];
    int inicio = 0;
    while (inicio < (int)rows.length()) {
      int fim = rows.indexOf('|', inicio);
      if (fim < 0) fim = rows.length();
      mesclarLinha(rows.substring(inicio, fim));
      inicio = fim + 1;
    }
    lote.rows[n] = "";
  }
  salvarArquivoDia(lote.data);
  bool completo = (lote.recebidos == lote.total);
  PendDia anterior;
  int geracao = lerPend(lote.data, anterior) ? anterior.g + 1 : 1;
  PendDia novo = {geracao, completo, true, true, true, 0, 0, 0};
  gravarPend(lote.data, novo);
  xSemaphoreGive(mutexEnvioDia);
  procurarPendentes = true;

  unsigned long duracaoS = (millis() - lote.inicioMs) / 1000;
  Serial.println("Lote " + lote.data + ": " + String(lote.recebidos) + "/" + String(lote.total) +
                 " pacotes, " + String(lote.repetidos) + " repetidos, " + String(duracaoS) + " s");
  if (relogioValido()) {
    enfileirarInflux("sistema,no=rx,evento=lote dia=\"" + lote.data + "\"" +
                     ",pacotes_total=" + String(lote.total) + "i" +
                     ",pacotes_recebidos=" + String(lote.recebidos) + "i" +
                     ",pacotes_repetidos=" + String(lote.repetidos) + "i" +
                     ",janelas_no_arquivo=" + String(nLinhasDia) + "i" +
                     ",completo=" + String(completo ? "true" : "false") +
                     ",duracao_s=" + String(duracaoS) + "i " + String(epochUtcAgora()));
  }
}

// Executado pela tarefa de rede: envia um bloco do InfluxDB (ou o arquivo ao
// Telegram) por chamada, e entre as chamadas a tarefa atende o MQTT e o
// buffer. As tentativas do bloco sao gravadas antes do POST: um bloco que
// derrubar a placa MAX_REINICIOS_BLOCO vezes e descartado, para nao repetir o
// reinicio sem fim. Falhas de rede repetem a cada INTERVALO_REENVIO_DIA.
void processarEnvioDia() {
  if (WiFi.status() != WL_CONNECTED || !relogioValido() || aguardandoPacotes) return;
  if (esperaDia && millis() - ultimaFalhaDia < esperaDia) return;
  if (diaEmEnvio == "") {
    if (!procurarPendentes && millis() - ultimaBuscaPend < INTERVALO_BUSCA_PEND) return;
    procurarPendentes = false;
    ultimaBuscaPend = millis();
    diaEmEnvio = pendenteMaisAntigo();
    if (diaEmEnvio == "") return;
  }

  marcarRede(ER_DIA_INFLUX);
  PendDia p;
  xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
  bool existe = lerPend(diaEmEnvio, p);
  if (!existe) LittleFS.remove(caminhoPend(diaEmEnvio));   // ilegivel: nao trava a fila
  xSemaphoreGive(mutexEnvioDia);
  if (!existe) {
    diaEmEnvio = "";
    procurarPendentes = true;
    return;
  }

  if (p.i) {
    String corpo;
    unsigned long proxima = p.o, tamanho = 0;
    passoRede(PR_LEITURA);
    xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
    int n = lerBlocoDia(diaEmEnvio, p.o, corpo, proxima, tamanho);
    xSemaphoreGive(mutexEnvioDia);
    if (n < 0) {
      p.i = p.t = false;   // arquivo removido pela retencao
    } else if (n == 0) {
      p.i = false;
    } else if (p.n >= MAX_REINICIOS_BLOCO) {
      Serial.println("Dia " + diaEmEnvio + ": bloco em " + String(p.o) + " descartado apos " +
                     String(p.n) + " reinicios");
      blocosDescartadosDia++;
      p.o = proxima;
      p.n = 0;
    } else {
      p.n++;
      passoRede(PR_PENDENCIA);
      if (!atualizarPend(diaEmEnvio, p)) { passoRede(PR_NENHUM); return; }   // lote novo do mesmo dia
      sinalVidaRede();
      int st = postInflux(corpo);
      p.n = 0;
      if (influxConsumiu(st)) {
        if (st != 204) Serial.println("InfluxDB recusou parte do dia (HTTP " + String(st) + ")");
        p.o = proxima;
      } else {
        p.r++;
        ultimaFalhaDia = millis();
        esperaDia = INTERVALO_REENVIO_DIA;
        Serial.println("Dia " + diaEmEnvio + ": bloco falhou (HTTP " + String(st) + "), nova tentativa em " +
                       String(INTERVALO_REENVIO_DIA / 60000) + " min");
      }
    }
    if (p.i && n >= 0 && p.o >= tamanho) p.i = false;
  } else if (p.t) {
    marcarRede(ER_DIA_TELEGRAM);
    int janelas = contarJanelasArquivo(diaEmEnvio);
    String legenda = "Janelas de 5 min do dia " + diaEmEnvio + " (" + String(janelas) + " registros" +
                     (p.c ? ")" : ", lote incompleto)");
    int st = enviarTelegramArquivo(caminhoDia(diaEmEnvio), "dia_" + diaEmEnvio + ".csv", legenda);
    if (st == 200) {
      p.t = false;
    } else {
      p.r++;
      ultimaFalhaDia = millis();
      esperaDia = INTERVALO_REENVIO_DIA;
      Serial.println("Telegram (arquivo do dia): HTTP " + String(st));
    }
  }

  if ((p.i || p.t) && p.r >= MAX_TENTATIVAS_DIA) {
    Serial.println("Dia " + diaEmEnvio + ": envio abandonado apos " + String(p.r) +
                   " falhas (arquivo mantido no receptor)");
    p.i = p.t = false;
  }

  passoRede(PR_PENDENCIA);
  if (p.i || p.t) {
    atualizarPend(diaEmEnvio, p);
  } else {
    xSemaphoreTake(mutexEnvioDia, portMAX_DELAY);
    PendDia atual;
    bool mesma = lerPend(diaEmEnvio, atual) && atual.g == p.g;
    if (mesma) LittleFS.remove(caminhoPend(diaEmEnvio));
    xSemaphoreGive(mutexEnvioDia);
    if (mesma) {
      Serial.println("Dia " + diaEmEnvio + " enviado");
      if (p.a && mqtt.connected()) {
        String pub = "{\"data\":\"" + diaEmEnvio + "\",\"janelas\":" + String(contarJanelasArquivo(diaEmEnvio)) + "}";
        mqtt.publish(TOPIC_LEITURAS, pub.c_str(), true);
      }
    }
    diaEmEnvio = "";
    procurarPendentes = true;
    esperaDia = 0;
  }
  passoRede(PR_NENHUM);
}

void iniciarLote(const String& data, int total) {
  lote.data      = data;
  lote.total     = total;
  lote.recebidos = 0;
  lote.repetidos = 0;
  lote.inicioMs  = millis();
  for (int k = 0; k <= MAX_PACOTES_DIA; k++) { lote.chegou[k] = false; lote.rows[k] = ""; }
  aguardandoPacotes = true;
  Serial.println("Inicio do lote diario: " + data + " (" + String(total) + " pacotes)");
}

// ─── Processamento dos pacotes ───────────────────
// Lote diario: {"d":"AAAA-MM-DD","n":1,"t":96,"r":"linha|linha|..."}
// O ACK sai antes de qualquer processamento. Pacotes repetidos (ACK perdido
// e retransmissao do transmissor) sao confirmados de novo e contados, sem
// duplicar linhas.
void processarPacoteDiario(const String& payload) {
  String data  = extrairString(payload, "d");
  int    n     = extrairInt(payload, "n");
  int    total = extrairInt(payload, "t");
  if (data.length() != 10 || n < 1 || total < 1 || n > total || total > MAX_PACOTES_DIA) {
    Serial.println("Pacote diario invalido ignorado");
    return;
  }

  // Pacote de outro dia com um lote aberto: fecha o anterior com o que chegou
  if (aguardandoPacotes && data != lote.data) finalizarLote();
  if (!aguardandoPacotes) iniciarLote(data, total);

  enviarLoRa("{\"ack\":" + String(n) + "}");
  ultimoPacoteDiaMs = millis();

  if (lote.chegou[n]) {
    lote.repetidos++;
    Serial.println("Pacote diario " + String(n) + " repetido: ACK reenviado");
    return;
  }
  lote.chegou[n] = true;
  lote.rows[n]   = extrairString(payload, "r");
  lote.recebidos++;
  oledMsg("Recebendo dia", data, String(lote.recebidos) + "/" + String(lote.total) + " pacotes");

  if (lote.recebidos == lote.total) finalizarLote();
}

// ─── Confirmacao de alertas e descarte de copias ─
// O transmissor v3 marca os pacotes de alerta com "ra":1 e os reenvia ate
// receber {"ae":seq}. As copias chegam com o mesmo numero de sequencia e sao
// descartadas aqui, para nao duplicar notificacoes nem distorcer a PDR.
#define N_SEQ_RECENTES 16
long     seqRecentes[N_SEQ_RECENTES];
int      nSeqRecentes = 0, idxSeqRecentes = 0;
uint32_t alertasConfirmados = 0;
uint32_t copiasDescartadas  = 0;

void limparSeqRecentes() { nSeqRecentes = 0; idxSeqRecentes = 0; }

bool seqJaRecebido(long seq) {
  for (int k = 0; k < nSeqRecentes; k++) if (seqRecentes[k] == seq) return true;
  return false;
}

void registrarSeqRecente(long seq) {
  seqRecentes[idxSeqRecentes] = seq;
  idxSeqRecentes = (idxSeqRecentes + 1) % N_SEQ_RECENTES;
  if (nSeqRecentes < N_SEQ_RECENTES) nSeqRecentes++;
}

void contabilizarSequencia(long seq) {
  if (ultimoSeq >= 0) {
    long lacuna = (seq - ultimoSeq - 1 + 65536L) % 65536L;
    if (lacuna > 0 && lacuna < 1000) pktsPerdidos += lacuna; // lacunas maiores indicam reinicio do transmissor
  }
  ultimoSeq = seq;
  pktsRecebidos++;
}

void processarBoot(const String& payload) {
  ultimoSeq = -1; // o transmissor reiniciou a numeracao
  limparSeqRecentes();
  Serial.println("Transmissor reiniciou (motivo " + String(extrairInt(payload, "boot")) + ")");
  if (!relogioValido()) return;
  enfileirarInflux("sistema,no=tx,evento=boot reset=" + String(extrairInt(payload, "boot")) +
                   "i,fw=" + String(extrairInt(payload, "fw")) + "i,sf=" + String(extrairInt(payload, "sf")) +
                   "i,potencia_dbm=" + String(extrairInt(payload, "pw")) +
                   "i,modo=" + String(extrairInt(payload, "md")) + "i " + String(epochUtcAgora()));
}

void processarResultadoEnsaio(const String& payload) {
  if (!relogioValido()) return;
  enfileirarInflux("ensaio_resultado esperado=" + String(extrairInt(payload, "ex")) +
                   "i,fase=" + String(extrairInt(payload, "res")) +
                   "i,acerto=" + String(extrairInt(payload, "ok")) +
                   "i,atraso_deteccao_ms=" + String(extrairInt(payload, "dd")) +
                   "i,atraso_fila_ms=" + String(extrairInt(payload, "dq")) +
                   "i,seq_evento=" + String(extrairInt(payload, "se")) + "i " + String(epochUtcAgora()));
}

void processarTempoReal(const String& payload, unsigned long tRecebido) {
  // Confirmacao antes de qualquer processamento, como no lote diario
  long seqPacote = extrairInt(payload, "s");
  if (payload.indexOf("\"ra\":1") >= 0) {
    enviarLoRa("{\"ae\":" + String(seqPacote) + "}");
    alertasConfirmados++;
  }
  // Numeracao recomecou sem pacote de reinicio: esquece as sequencias antigas
  if (ultimoSeq >= 0 && seqPacote < ultimoSeq && ultimoSeq - seqPacote > 1000) limparSeqRecentes();
  if (seqJaRecebido(seqPacote)) {
    copiasDescartadas++;
    return;
  }
  registrarSeqRecente(seqPacote);

  float vAntPacote = tensao, iAntPacote = corrente;
  tensao        = extrairFloat(payload, "v");
  corrente      = extrairFloat(payload, "i");
  potencia      = extrairFloat(payload, "p");
  energia       = extrairFloat(payload, "e");
  frequencia    = extrairFloat(payload, "f");
  fatorPotencia = extrairFloat(payload, "fp");
  if (payload.indexOf("\"va\":") >= 0) {
    tensaoAnt   = extrairFloat(payload, "va");
    correnteAnt = extrairFloat(payload, "ia");
  } else {
    tensaoAnt   = vAntPacote;
    correnteAnt = iAntPacote;
  }
  alerta   = sanitizarTag(extrairString(payload, "al"));
  critico  = extrairInt(payload, "c") == 1;
  bool evento = extrairInt(payload, "ev") == 1;
  long seq    = extrairInt(payload, "s");
  int modo    = extrairInt(payload, "tm");
  modoEnsaioRemoto = modo;
  contabilizarSequencia(seq);
  recebido = true;

  // As notificacoes vao para a fila da tarefa de rede; o laco do radio segue
  bool online = (WiFi.status() == WL_CONNECTED) && relogioValido();
  bool notificado = false;
  if (online && evento && critico && modo != 2) {
    // No ensaio, notifica apenas a classe avaliada de cada fase
    bool notificar = (modo == 1) ? (codigoDeAlerta(alerta) == extrairInt(payload, "ex")) : true;
    if (notificar) {
      if (modo == 1 || millis() - ultimoTelegram >= INTERVALO_MIN_TELEGRAM) {
        enfileirarTrabalho(TRAB_TELEGRAM, "", mensagemAlerta(), seq, false, tRecebido);
        ultimoTelegram = millis();
      }
      publicarAlerta(seq, tRecebido);
      notificado = true;
    }
  }
  // Com o relogio valido, a leitura e gravada mesmo sem Wi-Fi: a tarefa de
  // rede guarda as linhas na fila em flash ate a conexao voltar
  if (!relogioValido()) return;

  String ts = String(epochUtcAgora());
  String radio = "rssi=" + String(rssi) + "i,snr=" + String(snr, 1) + ",seq=" + String(seq) + "i";

  // Dados sinteticos (ensaios) nunca vao para a measurement das leituras reais
  if (modo == 2) {
    enfileirarInflux("enlace,sf=" + String(LORA_SF) + " " + radio +
                     ",recebidos_acum=" + String(pktsRecebidos) + "i,perdidos_acum=" + String(pktsPerdidos) +
                     "i,erros_crc_acum=" + String(errosCrc) + "i " + ts);
    return;
  }

  String tags = "alerta=" + alerta + ",criticidade=" + criticidadeAlerta(alerta);
  String campos = "tensao=" + String(tensao, 1) + ",corrente=" + String(corrente, 3) +
                  ",potencia=" + String(potencia, 1) + ",energia=" + String(energia, 3) +
                  ",frequencia=" + String(frequencia, 1) + ",fator_potencia=" + String(fatorPotencia, 2) +
                  "," + radio + ",evento=" + String(evento ? 1 : 0) + "i" +
                  ",mascara=" + String(extrairInt(payload, "mk")) + "i" +
                  ",t_aquisicao_ms=" + String(extrairInt(payload, "ta")) + "i" +
                  ",t_classificacao_us=" + String(extrairInt(payload, "tc")) + "i" +
                  ",t_tx_anterior_ms=" + String(extrairInt(payload, "tx")) + "i";
  if (alerta != "OK") campos += ",descricao=\"" + escaparCampo(descricaoAlerta(alerta)) + "\"";
  // Campos do transmissor v3: media de 10 s da frequencia e qualidade da aquisicao
  if (payload.indexOf("\"fm\":") >= 0) campos += ",frequencia_media=" + String(extrairFloat(payload, "fm"), 2);
  if (payload.indexOf("\"fe\":") >= 0) {
    campos += ",falhas_leitura=" + String(extrairInt(payload, "fe")) + "i" +
              ",leituras_invalidas=" + String(extrairInt(payload, "iv")) + "i" +
              ",congelamentos=" + String(extrairInt(payload, "fz")) + "i";
  }
  // Tempo do laco do radio entre a chegada do pacote e a entrega a fila
  if (notificado) campos += ",t_total_rx_ms=" + String(millis() - tRecebido) + "i";

  if (modo == 1) {
    campos += ",fase=" + String(extrairInt(payload, "ph")) + "i,esperado=" + String(extrairInt(payload, "ex")) + "i";
    enfileirarInflux("ensaio," + tags + " " + campos + " " + ts);
  } else {
    enfileirarInflux("energia," + tags + " " + campos + " " + ts);
  }
}

void processarPacote(const String& payload, unsigned long tRecebido) {
  if (payload.indexOf("\"d\":") >= 0 && payload.indexOf("\"n\":") >= 0) { processarPacoteDiario(payload); return; }
  if (payload.indexOf("\"reqts\":") >= 0) {
    pedidosSync++;
    Serial.println("Pedido de sincronismo recebido.");
    if (relogioValido()) enviarSincronismoHorario();
    return;
  }
  if (payload.indexOf("\"syncok\":") >= 0) { transmissorSincronizado = true; syncConfirmados++; return; }
  if (payload.indexOf("\"boot\":") >= 0)   { processarBoot(payload); return; }
  if (payload.indexOf("\"res\":") >= 0)    { processarResultadoEnsaio(payload); return; }
  if (payload.indexOf("\"v\":") >= 0)      { processarTempoReal(payload, tRecebido); return; }
  Serial.println("Pacote LoRa nao reconhecido.");
}

// Estado do receptor a cada INTERVALO_STATUS. sync_confirmados / sync_enviados
// mede o enlace receptor -> transmissor; pedidos_sync crescendo indica
// transmissor sem hora (e, portanto, sem gravar janelas).
void registrarStatus() {
  enfileirarInflux("sistema,no=rx,evento=status uptime_s=" + String(millis() / 1000) + "i" +
                   ",heap_livre=" + String(ESP.getFreeHeap()) + "i" +
                   ",wifi_rssi=" + String(WiFi.RSSI()) + "i" +
                   ",recebidos=" + String(pktsRecebidos) + "i" +
                   ",perdidos=" + String(pktsPerdidos) + "i" +
                   ",erros_crc=" + String(errosCrc) + "i" +
                   ",sync_enviados=" + String(syncEnviados) + "i" +
                   ",sync_confirmados=" + String(syncConfirmados) + "i" +
                   ",pedidos_sync=" + String(pedidosSync) + "i" +
                   ",linhas_descartadas=" + String(linhasDescartadas) + "i" +
                   ",trabalhos_descartados=" + String(trabalhosDescartados) + "i" +
                   ",alertas_confirmados=" + String(alertasConfirmados) + "i" +
                   ",copias_descartadas=" + String(copiasDescartadas) + "i" +
                   ",fila_flash_bytes=" + String((uint32_t)tamanhoFilaArquivo()) + "i" +
                   ",linhas_descartadas_flash=" + String(linhasDescartadasArquivo) + "i" +
                   // Menor heap livre desde o boot e maior bloco alocavel (fragmentacao)
                   ",heap_min=" + String(ESP.getMinFreeHeap()) + "i" +
                   ",maior_bloco=" + String(ESP.getMaxAllocHeap()) + "i" +
                   ",blocos_descartados_dia=" + String(blocosDescartadosDia) + "i " + String(epochUtcAgora()));
}

// Registro de boot. Depois de panic, watchdog ou supervisao, inclui a etapa
// em que cada tarefa estava e o tempo de operacao antes do reinicio.
void registrarBoot() {
  String linha = "sistema,no=rx,evento=boot reset=" + String(motivoResetLocal) +
                 "i,fw=" + String(VERSAO_FW) + "i,sf=" + String(LORA_SF) +
                 "i,ip=\"" + WiFi.localIP().toString() + "\"";
  if (motivoResetLocal != ESP_RST_POWERON && (etapaRedeAnterior || etapaLacoAnterior)) {
    linha += ",etapa_rede_ant=" + String(etapaRedeAnterior) + "i,etapa_laco_ant=" + String(etapaLacoAnterior) +
             "i,uptime_ant_s=" + String(uptimeAnterior) + "i,supervisao_ant=" + String(supervisaoAnterior) +
             "i,passo_ant=" + String(passoAnterior) + "i,laco_ms_ant=" + String(lacoMsAnterior) +
             "i,rede_ms_ant=" + String(redeMsAnterior) + "i";
  }
  enfileirarInflux(linha + " " + String(epochUtcAgora()));
}

// ─── Tarefa de rede (nucleo 0) ───────────────────
// Mantem o MQTT, executa os trabalhos da fila, envia o buffer do InfluxDB e
// a fila em flash e faz o envio dos dias. Nao acessa o radio nem o display.
// Desde a versao 5 a tarefa nao participa do watchdog (ver
// LIMITE_REDE_PARADA_MS) e tambem faz o NTP e a reconexao do Wi-Fi, que
// antes rodavam no laco do radio enquanto esta tarefa usava os sockets.
void tarefaRede(void* parametro) {
  unsigned long ultimaFilaArquivo = 0;
  for (;;) {
    marcarRede(ER_OCIOSA);
    uptimeRtc = millis() / 1000;
    if (WiFi.status() == WL_CONNECTED) {
      marcarRede(ER_NTP);
      ntp.update();
      marcarRede(ER_MQTT_CONEXAO);
      manterMqtt();
      marcarRede(ER_MQTT_LOOP);
      if (mqtt.connected()) mqtt.loop();
      Trabalho t;
      while (xQueueReceive(filaTrabalhos, &t, 0) == pdTRUE) {
        executarTrabalho(t);
        marcarRede(ER_MQTT_LOOP);
        if (mqtt.connected()) mqtt.loop();
      }
      if (relogioValido()) {
        if (linhasBuffer > 0 &&
            (linhasBuffer >= MAX_LINHAS_BUFFER / 2 || millis() - ultimoFlush >= INTERVALO_FLUSH_INFLUX)) {
          marcarRede(ER_FLUSH);
          flushInflux();
        }
        if (millis() - ultimaFilaArquivo >= INTERVALO_FILA_ARQ) {
          ultimaFilaArquivo = millis();
          enviarFilaArquivo();
        }
        processarEnvioDia();
      }
    } else {
      if (linhasBuffer >= MAX_LINHAS_BUFFER / 2) {
        // Sem Wi-Fi: libera a RAM gravando as linhas na fila em flash
        marcarRede(ER_FLUSH);
        flushInflux();
      }
      if (millis() - ultimaTentativaWifi >= INTERVALO_RETRY_WIFI) {
        marcarRede(ER_WIFI);
        Serial.println("Wi-Fi desconectado, tentando reconectar...");
        WiFi.disconnect();
        WiFi.begin(ssid, password);
        ultimaTentativaWifi = millis();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Sem mDNS desde a versao 5: a gravacao usa o IP (--upload-port), e o
// servico deixa de rodar durante as reconexoes do Wi-Fi.
void iniciarOTA() {
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(otaSenha);
  ArduinoOTA.onStart([]() { oledMsg("Atualizando", "firmware via Wi-Fi..."); });
  // A gravacao roda dentro de handle(): alimenta o watchdog a cada bloco
  ArduinoOTA.onProgress([](unsigned int feito, unsigned int total) { esp_task_wdt_reset(); });
  ArduinoOTA.onError([](ota_error_t erro) { Serial.println("OTA: erro " + String(erro)); });
  ArduinoOTA.begin();
  otaIniciado = true;
  Serial.println("OTA pronto: " + String(OTA_HOSTNAME) + " em " + WiFi.localIP().toString());
}

// ─────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  motivoResetLocal = (int)esp_reset_reason();
  lerDiagnosticoAnterior();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  initOLED();
  oledMsg("Iniciando...");
  delay(500);

  if (!LittleFS.begin(true)) Serial.println("LittleFS falhou!");
  bufferInflux.reserve(8192);
  mutexInflux   = xSemaphoreCreateMutex();
  mutexEnvioDia = xSemaphoreCreateMutex();
  migrarPendenciasV6();
  filaTrabalhos = xQueueCreate(TAM_FILA_TRABALHOS, sizeof(Trabalho));

  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
      Serial.println("WiFi DESCONECTADO - motivo (IEEE 802.11): " +
                     String(info.wifi_sta_disconnected.reason));
    }
  });
  Serial.println("MAC do receptor: " + WiFi.macAddress());

  oledMsg("Conectando WiFi...");
  WiFi.begin(ssid, password);
  int t = 0;
  while (WiFi.status() != WL_CONNECTED && t < 60) { delay(500); t++; }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi OK: " + WiFi.localIP().toString());
    ntp.begin();
    ntp.update();
    oledMsg("WiFi OK", WiFi.localIP().toString());
    delay(1500);
  } else {
    oledMsg("WiFi falhou", "Sem MQTT/NTP");
    delay(1500);
  }

  wifiClient.setInsecure();
  wifiClient.setHandshakeTimeout(TLS_HANDSHAKE_S);
  wifiClient.setTimeout(TCP_TIMEOUT_MS / 1000);
  mqtt.setServer(mqttHost, mqttPort);
  mqtt.setBufferSize(1024);
  if (WiFi.status() == WL_CONNECTED) manterMqtt();

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
#ifdef PLACA_V3
  // Mesmos parametros do transmissor: 915 MHz, BW 125 kHz, CR 4/5,
  // palavra 0xAB, preambulo de 8 simbolos e CRC ativo.
  int estadoRadio = radio.begin(LORA_FREQ_MHZ, 125.0, LORA_SF, 5, 0xAB, LORA_TX_DBM, 8, LORA_TCXO_V);
  if (estadoRadio != RADIOLIB_ERR_NONE) {
    Serial.println("SX1262 falhou, codigo " + String(estadoRadio));
    oledMsg("LoRa falhou!", "codigo " + String(estadoRadio), "Reiniciando...");
    delay(5000);
    ESP.restart();
  }
  radio.setDio2AsRfSwitch(true);
  radio.setCurrentLimit(140.0);
  radio.setCRC(2);
  radio.setPacketReceivedAction(aoEventoRadio);
  radio.startReceive();
  loraOK = true;
#else
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_BAND)) {
    oledMsg("LoRa falhou!", "Reiniciando...");
    delay(5000);
    ESP.restart();
  }
  loraOK = true;
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(0xAB);
  LoRa.enableCrc();
  LoRa.setTxPower(LORA_TX_DBM);
  pinMode(LORA_DIO0, INPUT);
  LoRa.receive();
#endif
  Serial.println("LoRa RX pronto (SF" + String(LORA_SF) + ", " + String(LORA_TX_DBM) + " dBm).");

  if (relogioValido()) {
    enviarSincronismoHorario();
    ultimoSyncHorario = millis();
  }

  oledMsg("Sistema pronto", "LoRa + MQTT + DB");
  delay(1000);

  // Watchdog so depois das esperas longas do setup
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);

  // Tarefa de rede no nucleo 0 (o laco principal roda no nucleo 1). A pilha
  // de 16 KB acomoda a negociacao TLS.
  ultimoSinalRede = millis();
  xTaskCreatePinnedToCore(tarefaRede, "rede", 16384, nullptr, 1, nullptr, 0);
}

// Chamado pelo laco quando a tarefa de rede fica LIMITE_REDE_PARADA_MS sem
// sinal. Guarda o buffer em RAM na fila em flash antes de reiniciar.
void reiniciarPorSupervisao() {
  Serial.println("Tarefa de rede sem sinal ha " + String((millis() - ultimoSinalRede) / 1000) +
                 " s na etapa " + String(etapaRedeRtc) + ": reiniciando");
  reinicioSupervisaoRtc = 1;
  if (xSemaphoreTake(mutexInflux, pdMS_TO_TICKS(1000)) == pdTRUE) {
    if (linhasBuffer > 0) gravarFilaArquivo(bufferInflux, linhasBuffer);
    xSemaphoreGive(mutexInflux);
  }
  ESP.restart();
}

void loop() {
  esp_task_wdt_reset();
  lacoMsRtc = millis();
  atualizarLed();

  // O radio vem primeiro no laco para reduzir o tempo ate o tratamento
  marcarLaco(EL_RADIO);
  String pkt;
  if (lerPacoteLoRa(pkt)) {
    unsigned long tRecebido = millis();
    piscarRecebendoLoRa();
    Serial.println("LoRa RX (" + String(pkt.length()) + "B, RSSI " + String(rssi) +
                   " dBm, SNR " + String(snr, 1) + " dB): " + pkt);
    marcarLaco(EL_PACOTE);
    processarPacote(pkt, tRecebido);
  }

  if (WiFi.status() == WL_CONNECTED) {
    marcarLaco(EL_OTA);
    if (!otaIniciado) iniciarOTA();
    ArduinoOTA.handle();
  }

  // MQTT, InfluxDB, Telegram, NTP, reconexao do Wi-Fi e envio dos dias ficam
  // na tarefa de rede. Os registros dependem so do relogio: sem internet,
  // vao para a fila em flash. Durante um lote diario o laco nao envia a
  // hora, que atrasaria o ACK.
  if (!aguardandoPacotes && relogioValido()) {
    marcarLaco(EL_REGISTROS);
    if (!bootRegistrado) {
      registrarBoot();
      bootRegistrado = true;
    }
    // Zero = o NTP falhou no setup: envia a hora assim que o relogio valer
    if (ultimoSyncHorario == 0 || millis() - ultimoSyncHorario >= INTERVALO_SYNC_HORARIO) {
      enviarSincronismoHorario();
      ultimoSyncHorario = millis();
    }
    if (millis() - ultimoStatus >= INTERVALO_STATUS) {
      registrarStatus();
      ultimoStatus = millis();
    }
  }

  if (aguardandoPacotes && millis() - ultimoPacoteDiaMs > TIMEOUT_LOTE_DIARIO) {
    Serial.println("Lote diario sem pacotes novos: fechando com o que chegou.");
    marcarLaco(EL_LOTE);
    finalizarLote();
  }

  if (millis() - ultimoOled >= 500) {
    marcarLaco(EL_OLED);
    atualizarOLED();
    ultimoOled = millis();
  }

  // Le o sinal antes de millis(): na ordem inversa, uma atualizacao feita
  // pela outra tarefa entre as duas leituras daria diferenca negativa
  unsigned long sinal = ultimoSinalRede;
  if (millis() - sinal > LIMITE_REDE_PARADA_MS) reiniciarPorSupervisao();
  delay(2);
}
