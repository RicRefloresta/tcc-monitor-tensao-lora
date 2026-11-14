#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SPI.h>
#include <LoRa.h>
#include <LittleFS.h>
#include <time.h>
#include <sys/time.h> // settimeofday() para sincronismo via LoRa (sem NTP na borda)
#include <esp_task_wdt.h>
#include <esp_system.h>

// ─── Modo de operacao (definido pelo ambiente no platformio.ini) ──────
// 0 = operacao normal
// 1 = ensaio de injecao de anomalias (roteiro de valores no lugar do PZEM)
// 2 = ensaio de enlace (pacote a cada 2 s, sem PZEM, para RSSI/SNR/PDR x distancia)
#ifndef MODO_ENSAIO
#define MODO_ENSAIO 0
#endif
#ifndef LORA_SF
#define LORA_SF 7
#endif
// 17 dBm: pico de ~87 mA no radio, contra ~120 mA em 20 dBm (datasheet SX1276)
#ifndef LORA_TX_DBM
#define LORA_TX_DBM 17
#endif
#define VERSAO_FW 3

// ─── OLED Heltec V2 ──────────────────────────────
#define OLED_SDA    4
#define OLED_SCL   15
#define OLED_RST   16
#define SCREEN_W  128
#define SCREEN_H   64
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, OLED_RST);

// ─── LoRa SX1276 ─────────────────────────────────
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_CS    18
#define LORA_RST   14
#define LORA_DIO0  26
#define LORA_BAND  915E6

// ─── PZEM-004T por Modbus RTU proprio ─────────────
// A biblioteca PZEM004Tv30 so fazia nova transacao 200 ms depois do fim da
// anterior e devolvia valores guardados nas consultas intermediarias: com
// consulta a cada 250 ms, uma leitura em cada duas era repetida (ensaio
// preliminar). A leitura propria faz uma transacao por consulta, confere o
// CRC e conta as falhas.
#define PZEM_RX   23   // ESP32 recebe aqui (fio TX do PZEM)
#define PZEM_TX   22   // ESP32 transmite aqui (fio RX do PZEM)
#define PZEM_ENDERECO    0xF8   // endereco geral, aceito por qualquer PZEM
#define PZEM_TIMEOUT_MS   100
HardwareSerial& pzemSerial = Serial2;

// Calibracao de ganho e offset, obtida no ensaio de exatidao (E2) contra um
// instrumento de referencia. Valores neutros ate o ensaio.
#define CAL_V_GANHO   1.0f
#define CAL_V_OFFSET  0.0f
#define CAL_I_GANHO   1.0f

// Qualidade da aquisicao: falhas de comunicacao, leituras fora da faixa do
// modulo e periodos com todos os valores congelados (60 s sem variacao)
#define LEITURAS_CONGELADAS 240
uint32_t falhasLeitura     = 0;
uint32_t leiturasInvalidas = 0;
uint32_t congelamentos     = 0;

struct LeituraPzem { float v, i, p, e, f, fp; };

uint16_t crc16Modbus(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t k = 0; k < n; k++) {
    crc ^= d[k];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}

// Le os 10 registradores de entrada (funcao 0x04) em uma unica transacao.
// Mapa conferido com a biblioteca PZEM004Tv30: tensao em 0,1 V, corrente em
// 1 mA (32 bits, palavra baixa primeiro), potencia em 0,1 W, energia em 1 Wh,
// frequencia em 0,1 Hz e fator de potencia em 0,01.
bool lerRegistradoresPzem(LeituraPzem& r) {
  uint8_t req[8] = {PZEM_ENDERECO, 0x04, 0x00, 0x00, 0x00, 0x0A, 0, 0};
  uint16_t crc = crc16Modbus(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;
  while (pzemSerial.available()) pzemSerial.read();  // descarta restos
  pzemSerial.write(req, sizeof(req));
  pzemSerial.flush();
  uint8_t resp[25];
  size_t n = 0;
  unsigned long t0 = millis();
  while (n < sizeof(resp) && millis() - t0 < PZEM_TIMEOUT_MS) {
    if (pzemSerial.available()) resp[n++] = pzemSerial.read();
  }
  if (n != sizeof(resp) || resp[1] != 0x04 || resp[2] != 20) return false;
  if (crc16Modbus(resp, 23) != (uint16_t)(resp[23] | (resp[24] << 8))) return false;
  auto reg = [&](int k) -> uint32_t { return ((uint32_t)resp[3 + 2 * k] << 8) | resp[4 + 2 * k]; };
  r.v  = reg(0) / 10.0f;
  r.i  = (reg(1) | (reg(2) << 16)) / 1000.0f;
  r.p  = (reg(3) | (reg(4) << 16)) / 10.0f;
  r.e  = (reg(5) | (reg(6) << 16)) / 1000.0f;
  r.f  = reg(7) / 10.0f;
  r.fp = reg(8) / 100.0f;
  return true;
}

// ─── LED onboard (GPIO25): 1 flash = recebeu, 2 flashes = transmitiu ──
// Nao bloqueante: a versao anterior usava delay() e atrasava cada
// transmissao em 120 ms.
#define LED_PIN 25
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

// ─── Sincronismo de horario via LoRa ──────────────
// Sem RTC e sem Wi-Fi na borda: o receptor (que tem NTP) envia a hora pelo
// proprio enlace LoRa e o transmissor ajusta o relogio com settimeofday().
bool horarioSincronizado = false;
bool verificarPendentesAposSync = false;
bool loraOK = false;

// ─── Medicoes ─────────────────────────────────────
float tensao      = 0.0;
float corrente    = 0.0;
float potencia    = 0.0;
float energia     = 0.0;
float frequencia  = 0.0;
float fatorPotencia = 0.0;
float tensaoAnt   = 0.0;
float correnteAnt = 0.0;
// Media movel da frequencia nas ultimas N_MEDIA_FREQ leituras (cerca de 10 s)
float frequenciaMedia = 0.0;

// ─── Edge Computing — PRODIST 220V (Modulo 8, Secao 8.1, Anexo 8.A) ──
#define V_ADEQUADA_MIN   202.0f
#define V_ADEQUADA_MAX   231.0f
#define V_PRECARIA_MIN   191.0f
#define V_PRECARIA_MAX   233.0f
#define DELTA_V_BRUSCO    10.0f
#define DELTA_I_BRUSCO     2.0f

// Frequencia (itens 65-66): adequada 59,9-60,1 Hz; tolerada 59,5-60,5 Hz,
// com retorno obrigatorio em ate 30 s apos o disturbio.
#define F_ADEQUADA_MIN    59.9f
#define F_ADEQUADA_MAX    60.1f
#define F_PERTURBADA_MIN  59.5f
#define F_PERTURBADA_MAX  60.5f

// Fator de potencia: sem exigencia do PRODIST para o Grupo B; 0,92 e
// referencia de boa pratica, usada como indicador complementar.
#define FP_MINIMO          0.92f
// O fator de potencia so e avaliado acima desta corrente: em cargas de
// poucos watts o indicador nao tem significado pratico (ensaio preliminar).
#define FP_CORRENTE_MIN    0.5f

// ─── Temporizacao ────────────────────────────────
// Com a leitura Modbus propria, cada consulta e uma transacao real (cerca de
// 60 ms). A taxa de atualizacao interna do PZEM e medida pelo ambiente
// diagnostico_taxa antes de reduzir este intervalo.
#define INTERVALO_LEITURA        250UL
// Frequencia classificada pela media das ultimas 40 leituras (cerca de
// 10 s, intervalo do metodo da IEC 61000-4-30), o que reduz o efeito da
// resolucao de 0,1 Hz do modulo. A faixa tolerada (59,5 a 60,5 Hz) segue
// avaliada pela leitura instantanea, para nao atrasar disturbios rapidos.
#define N_MEDIA_FREQ              40
// Temporizacao do estado de alerta (gestao de alarmes): uma condicao de
// nivel so vira alerta depois de ALERTA_ON_MS e so volta ao normal depois de
// ALERTA_OFF_MS sem a condicao. Variacoes abruptas passam direto.
#define ALERTA_ON_MS            500UL
#define ALERTA_OFF_MS         10000UL
// Verificacao de vida mais frequente com a tensao a menos de 2 V de um
// limite de faixa, onde o risco de transgressao entre mensagens e maior.
#define INTERVALO_HEARTBEAT_PERTO 5000UL
#define MARGEM_LIMITE_V           2.0f
// Confirmacao dos pacotes de alerta: ate 4 alertas aguardando confirmacao,
// reenviados a cada 3 s, no maximo 3 vezes
#define MAX_ALERTAS_PENDENTES       4
#define ALERTA_REENVIO_MS        3000UL
#define ALERTA_TENTATIVAS           3
// Janela de agregacao de 5 min alinhada ao relogio: duas janelas
// consecutivas formam exatamente um intervalo de 10 min do PRODIST.
#define INTERVALO_JANELA_S       300UL
#define INTERVALO_HEARTBEAT    15000UL
// Transmissao por excecao: dispara na mudanca de estado, com espacamento
// minimo para limitar a ocupacao do canal se o estado oscilar.
#define INTERVALO_MIN_EVENTO    1000UL
#define INTERVALO_PEDIDO_SYNC  15000UL
#define INTERVALO_ENLACE        2000UL
#define FREQ_TEMPO_RECUPERACAO 30000UL
#define LORA_ACK_TIMEOUT       ((LORA_SF >= 9) ? 5000UL : 3000UL)
#define LORA_MAX_TENTATIVAS        3
#define LORA_PAYLOAD_MAX         240   // limite fisico do SX1276/biblioteca e 255 bytes
#define REENVIO_BACKUP_HORAS      12
#define WDT_TIMEOUT_S             30

// Particao LittleFS de 1536 KB. Cada linha agregada tem ~60 bytes, 288
// linhas/dia ~= 17 KB, 30 dias ~= 520 KB (34% da particao).
#define RETENCAO_DIAS_MAX 30

unsigned long ultimaLeitura    = 0;
unsigned long ultimoHeartbeat  = 0;
unsigned long ultimoTxEvento   = 0;
unsigned long ultimoPedidoSync = 0;

String alertaAtual  = "OK";
String ultimoAlertaTransmitido = "OK";
bool   estadoCritico  = false;
bool   eventoPendente = false;

uint16_t seqTx = 0;
uint16_t mascaraDesdeUltimoTx = 0;
uint32_t tempoAquisicaoMs = 0;
uint32_t tempoClassificacaoUs = 0;
uint32_t duracaoUltimoTxMs = 0;

// ─────────────────────────────────────────────────
String avaliarCriticidade() {
  static unsigned long inicioFreqFora = 0;
  static bool          freqEstavaFora = false;

  bool freqForaAgora = frequencia > 0.0f &&
                       (frequencia < F_PERTURBADA_MIN || frequencia > F_PERTURBADA_MAX);
  if (freqForaAgora) {
    if (!freqEstavaFora) inicioFreqFora = millis();
    freqEstavaFora = true;
  } else {
    freqEstavaFora = false;
  }

  if (tensaoAnt > 0.0f) {
    if (fabs(tensao - tensaoAnt) >= DELTA_V_BRUSCO)     return "DELTA_V";
    if (fabs(corrente - correnteAnt) >= DELTA_I_BRUSCO) return "DELTA_I";
  }
  if (tensao > V_PRECARIA_MAX) return "V_ALTA_CRIT";
  if (tensao < V_PRECARIA_MIN) return "V_BAIXA_CRIT";
  if (freqForaAgora && millis() - inicioFreqFora >= FREQ_TEMPO_RECUPERACAO)
    return "FREQ_SUSTENTADA";
  if (freqForaAgora) return "FREQ_CRIT";
  if (tensao > V_ADEQUADA_MAX) return "V_ALTA_PREC";
  if (tensao < V_ADEQUADA_MIN) return "V_BAIXA_PREC";
  // Faixa adequada avaliada pela media de 10 s; a folga de 0,005 Hz evita que
  // o arredondamento da media de leituras iguais a 59,9 Hz mude a classe
  if (frequenciaMedia > 0.0f && (frequenciaMedia < F_ADEQUADA_MIN - 0.005f ||
                                 frequenciaMedia > F_ADEQUADA_MAX + 0.005f))
    return "FREQ_PERT";
  if (corrente >= FP_CORRENTE_MIN && fatorPotencia > 0.0f && fatorPotencia < FP_MINIMO) return "FP_BAIXO";
  return "OK";
}

// Gravidade de cada alerta, na mesma ordem de avaliarCriticidade (menor =
// mais grave). Usada para decidir quando um estado pode ser substituido.
int prioridadeAlerta(const String& a) {
  static const char* ordem[] = {"DELTA_V", "DELTA_I", "V_ALTA_CRIT", "V_BAIXA_CRIT", "FREQ_SUSTENTADA",
                                "FREQ_CRIT", "V_ALTA_PREC", "V_BAIXA_PREC", "FREQ_PERT", "FP_BAIXO"};
  for (int k = 0; k < 10; k++) if (a == ordem[k]) return k;
  return 10;  // OK
}

// Estado de alerta com temporizacao. A classificacao de cada leitura continua
// estrita (e e ela que vai para a janela de 5 min); o que se filtra e o estado
// usado para transmitir e notificar. Uma condicao mais grave assume depois de
// ALERTA_ON_MS; uma menos grave, inclusive a volta ao normal, so depois de
// ALERTA_OFF_MS. Variacoes abruptas sao eventos de uma leitura e passam direto.
String filtrarAlerta(const String& leitura, unsigned long agora) {
  static String estado = "OK";
  static String candidato = "OK";
  static unsigned long desde = 0;
  bool abrupto = (leitura == "DELTA_V" || leitura == "DELTA_I");
  if (abrupto) {
    estado = leitura;
    candidato = leitura;
    desde = agora;
    return estado;
  }
  if (leitura != candidato) { candidato = leitura; desde = agora; }
  if (candidato == estado) return estado;
  if (estado == "DELTA_V" || estado == "DELTA_I") {  // depois do evento, segue a condicao atual
    estado = candidato;
    return estado;
  }
  unsigned long espera = (prioridadeAlerta(candidato) > prioridadeAlerta(estado)) ? ALERTA_OFF_MS : ALERTA_ON_MS;
  if (agora - desde >= espera) estado = candidato;
  return estado;
}

// Media movel da frequencia nas ultimas N_MEDIA_FREQ leituras validas
void atualizarMediaFrequencia(float f) {
  static float buf[N_MEDIA_FREQ];
  static int n = 0, idx = 0;
  static double soma = 0.0;
  if (f <= 0.0f) return;
  if (n == N_MEDIA_FREQ) soma -= buf[idx];
  else n++;
  buf[idx] = f;
  soma += f;
  idx = (idx + 1) % N_MEDIA_FREQ;
  frequenciaMedia = (float)(soma / n);
}

// Distancia da tensao ao limite de faixa mais proximo
bool tensaoPertoDeLimite() {
  const float limites[] = {V_PRECARIA_MIN, V_ADEQUADA_MIN, V_ADEQUADA_MAX, V_PRECARIA_MAX};
  for (float l : limites) if (fabs(tensao - l) <= MARGEM_LIMITE_V) return true;
  return false;
}

// 0=OK 1=V_ALTA_PREC 2=V_BAIXA_PREC 3=V_ALTA_CRIT 4=V_BAIXA_CRIT 5=DELTA_V
// 6=DELTA_I 7=FREQ_CRIT 8=FREQ_PERT 9=FP_BAIXO 10=FREQ_SUSTENTADA
uint8_t codigoAlerta(const String& alerta) {
  if (alerta == "V_ALTA_PREC")     return 1;
  if (alerta == "V_BAIXA_PREC")    return 2;
  if (alerta == "V_ALTA_CRIT")     return 3;
  if (alerta == "V_BAIXA_CRIT")    return 4;
  if (alerta == "DELTA_V")         return 5;
  if (alerta == "DELTA_I")         return 6;
  if (alerta == "FREQ_CRIT")       return 7;
  if (alerta == "FREQ_PERT")       return 8;
  if (alerta == "FP_BAIXO")        return 9;
  if (alerta == "FREQ_SUSTENTADA") return 10;
  return 0;
}

void oledStatus(String msg); // definida na secao OLED
bool tratarConfirmacaoAlerta(const String& pkt);  // definida na secao de aquisicao

// ─── Radio LoRa ───────────────────────────────────
// Recepcao continua: chamar parsePacket() sozinho deixa o SX1276 em recepcao
// unica, que desiste apos ~100 simbolos (~100 ms em SF7) e perde pacotes que
// chegam fora dessa janela. O radio fica em RX continuo e so e lido quando o
// DIO0 sinaliza RxDone.
bool lerPacoteLoRa(String& pkt, int& rssi) {
  if (digitalRead(LORA_DIO0) != HIGH) return false;
  int tamanho = LoRa.parsePacket();
  bool ok = false;
  if (tamanho > 0) {
    pkt = "";
    while (LoRa.available()) pkt += (char)LoRa.read();
    rssi = LoRa.packetRssi();
    ok = true;
  }
  LoRa.receive();
  return ok;
}

// Retorna a duracao da transmissao em microssegundos (endPacket bloqueia
// ate o TxDone, entao o valor e o tempo no ar mais alguns us de SPI).
uint32_t enviarLoRa(const String& payload) {
  piscarTransmitindoLoRa();
  LoRa.idle();
  uint32_t t0 = micros();
  LoRa.beginPacket();
  LoRa.print(payload);
  LoRa.endPacket();
  uint32_t duracao = micros() - t0;
  LoRa.receive();
  return duracao;
}

// ─── Sincronismo de horario recebido via LoRa ─────
// Payload esperado do receptor: {"ts":<epoch_segundos>}
bool aplicarSincronismo(const String& payload) {
  int idx = payload.indexOf("\"ts\":");
  if (idx < 0) return false;
  idx += 5;
  int fim = payload.indexOf('}', idx);
  if (fim < 0) fim = payload.length();
  long epoch = payload.substring(idx, fim).toInt();
  if (epoch < 1700000000L || epoch > 2100000000L) {
    Serial.println("Sync recebido mas REJEITADO (epoch fora da faixa): " + String(epoch));
    return false;
  }

  struct timeval tv;
  tv.tv_sec  = epoch;
  tv.tv_usec = 0;
  settimeofday(&tv, NULL);
  if (!horarioSincronizado) verificarPendentesAposSync = true;
  horarioSincronizado = true;
  Serial.println("Hora sincronizada via LoRa: epoch=" + String(epoch));

  enviarLoRa("{\"syncok\":" + String(epoch) + "}");
  return true;
}

void verificarPacoteLoRa() {
  String pkt;
  int rssi = 0;
  if (!lerPacoteLoRa(pkt, rssi)) return;
  piscarRecebendoLoRa();
  Serial.println("LoRa RX (" + String(pkt.length()) + "B, RSSI " + String(rssi) + "dB): " + pkt);
  if (tratarConfirmacaoAlerta(pkt)) return;
  aplicarSincronismo(pkt);
}

void enviarPedidoSincronismo() {
  enviarLoRa("{\"reqts\":1}");
  Serial.println("Pedido de sincronismo de horario enviado.");
}

// Pede a hora ao ligar, a cada 5 s, por ate 30 s. Depois disso o loop()
// continua pedindo a cada 15 s enquanto nao sincronizar.
void aguardarSincronismoInicial() {
  oledStatus("Solicitando hora\nvia LoRa (receptor)");
  unsigned long inicio = millis();
  unsigned long ultimoPedido = 0;
  while (!horarioSincronizado && millis() - inicio < 30000UL) {
    esp_task_wdt_reset();
    atualizarLed();
    if (millis() - ultimoPedido >= 5000UL) {
      enviarPedidoSincronismo();
      ultimoPedido = millis();
    }
    verificarPacoteLoRa();
    delay(5);
  }
  oledStatus(horarioSincronizado ? "Hora sincronizada\nvia LoRa!"
                                  : "Sem sync ainda.\nContinuando...");
  delay(1000);
}

// Espera ate timeoutMs por {"ack":numeroEsperado}. Um sync de horario que
// chegue no meio da espera e aplicado e nao conta como falha.
bool aguardarAck(int numeroEsperado, unsigned long timeoutMs) {
  unsigned long inicio = millis();
  while (millis() - inicio < timeoutMs) {
    esp_task_wdt_reset();
    atualizarLed();
    String pkt;
    int rssi = 0;
    if (lerPacoteLoRa(pkt, rssi)) {
      if (aplicarSincronismo(pkt)) continue;
      if (tratarConfirmacaoAlerta(pkt)) continue;
      int idx = pkt.indexOf("\"ack\":");
      if (idx >= 0 && pkt.substring(idx + 6).toInt() == numeroEsperado) return true;
    }
    delay(2);
  }
  return false;
}

// ─── Helpers de data/hora ─────────────────────────
// O epoch recebido ja vem em hora local (convencao do NTPClient do receptor),
// entao localtime() sem fuso configurado devolve a hora de Brasilia.
String dataDeEpoch(time_t t) {
  struct tm* tmv = localtime(&t);
  char buf[11];
  strftime(buf, sizeof(buf), "%Y-%m-%d", tmv);
  return String(buf);
}

String horaDeEpoch(time_t t) {
  struct tm* tmv = localtime(&t);
  char buf[6];
  strftime(buf, sizeof(buf), "%H:%M", tmv);
  return String(buf);
}

String dataHoje()  { return dataDeEpoch(time(nullptr)); }
String horaAgora() { return horaDeEpoch(time(nullptr)); }

// ─── Agregacao em janelas de 5 min ────────────────
// Registra o valor eficaz agregado da janela (raiz da media dos quadrados das
// amostras de 250 ms), minimo e maximo de tensao, medias de potencia,
// frequencia e FP, a mascara de todos os alertas ocorridos e o numero de
// amostras (janelas incompletas ficam identificaveis na analise).
struct Janela {
  long     indice;
  double   somaV2, somaI2, somaP, somaF, somaFP;
  float    vMin, vMax;
  uint16_t mascara;
  uint16_t amostras;
  float    energiaFinal;
};
Janela janela;
String diaParaEnviar = "";

void zerarJanela(long indice) {
  janela.indice = indice;
  janela.somaV2 = janela.somaI2 = janela.somaP = janela.somaF = janela.somaFP = 0.0;
  janela.vMin = 1e9f;
  janela.vMax = 0.0f;
  janela.mascara = 0;
  janela.amostras = 0;
  janela.energiaFinal = 0.0f;
}

void aplicarRetencao() {
  File root = LittleFS.open("/data");
  File arq = root.openNextFile();
  int count = 0;
  String maisAntigo = "";
  while (arq) {
    String nome = String(arq.name());
    if (maisAntigo == "" || nome < maisAntigo) maisAntigo = nome;
    count++;
    arq = root.openNextFile();
  }
  if (count > RETENCAO_DIAS_MAX && maisAntigo != "") {
    LittleFS.remove("/data/" + maisAntigo);
    LittleFS.remove("/env/" + maisAntigo.substring(0, 10));  // marcador de envio
    Serial.println("Retencao: removido /data/" + maisAntigo + " (" + String(count) + " arquivos)");
  }
}

void registrarJanela() {
  time_t inicio = (time_t)janela.indice * INTERVALO_JANELA_S;
  String path = "/data/" + dataDeEpoch(inicio) + ".csv";
  if (!LittleFS.exists("/data")) LittleFS.mkdir("/data");

  bool novo = !LittleFS.exists(path);
  File f = LittleFS.open(path, "a");
  if (!f) { Serial.println("Erro ao abrir log"); return; }
  if (novo) f.println("hora,v_rms,v_min,v_max,i_rms,p_media,energia_kwh,f_media,fp_media,mascara_alertas,amostras");

  double n = janela.amostras;
  char linha[100];
  snprintf(linha, sizeof(linha), "%s,%.1f,%.1f,%.1f,%.3f,%.1f,%.3f,%.1f,%.2f,%u,%u",
           horaDeEpoch(inicio).c_str(),
           sqrt(janela.somaV2 / n), janela.vMin, janela.vMax,
           sqrt(janela.somaI2 / n), janela.somaP / n, janela.energiaFinal,
           janela.somaF / n, janela.somaFP / n,
           (unsigned)janela.mascara, (unsigned)janela.amostras);
  f.println(linha);
  f.close();
  Serial.println(String("Janela registrada: ") + linha);

  aplicarRetencao();
}

void acumularAmostra(uint8_t codigo) {
  long indice = (long)(time(nullptr) / INTERVALO_JANELA_S);
  if (indice != janela.indice) {
    if (janela.indice >= 0 && janela.amostras > 0) {
      String dataFechada = dataDeEpoch((time_t)janela.indice * INTERVALO_JANELA_S);
      registrarJanela();
      // A ultima janela do dia fecha no primeiro instante do dia seguinte:
      // e esse o momento de enviar o dia completo (antes, o envio usava a
      // data do dia que acabara de comecar e o dia anterior nunca era enviado).
      if (dataDeEpoch((time_t)indice * INTERVALO_JANELA_S) != dataFechada) diaParaEnviar = dataFechada;
    }
    zerarJanela(indice);
  }
  janela.somaV2 += (double)tensao * tensao;
  janela.somaI2 += (double)corrente * corrente;
  janela.somaP  += potencia;
  janela.somaF  += frequencia;
  janela.somaFP += fatorPotencia;
  if (tensao < janela.vMin) janela.vMin = tensao;
  if (tensao > janela.vMax) janela.vMax = tensao;
  if (codigo > 0) janela.mascara |= (1u << codigo);
  janela.amostras++;
  janela.energiaFinal = energia;
}

// ─── Controle persistente do ultimo dia enviado ───
// Permite reenviar o dia anterior depois de uma queda de energia que
// atravesse a meia-noite (o controle em RAM se perderia no reboot).
String lerUltimoEnvio() {
  File f = LittleFS.open("/ultimo_envio.txt", "r");
  if (!f) return "";
  String s = f.readStringUntil('\n');
  f.close();
  s.trim();
  return s;
}

void gravarUltimoEnvio(const String& data) {
  if (data <= lerUltimoEnvio()) return;
  File f = LittleFS.open("/ultimo_envio.txt", "w");
  if (!f) return;
  f.println(data);
  f.close();
}

// ─── Controle dos dias enviados ───────────────────
// Cada dia confirmado ganha um marcador em /env. Dias com arquivo em /data e
// sem marcador sao reenviados, do mais antigo ao mais recente, depois do
// primeiro sincronismo e a cada REENVIO_BACKUP_HORAS. Na versao anterior so
// um dia pendente era lembrado, e em RAM: dois dias seguidos de falha ou um
// reinicio faziam o dia mais antigo ficar sem reenvio.
#define MAX_DIAS_POR_CICLO   2
#define MAX_DIAS_LISTA      31
unsigned long ultimoCicloPendentes = 0;
unsigned long esperaCicloPendentes = (unsigned long)REENVIO_BACKUP_HORAS * 3600000UL;
bool verificarPendentes = false;

bool diaEnviado(const String& data) { return LittleFS.exists("/env/" + data); }

void marcarEnviado(const String& data) {
  if (!LittleFS.exists("/env")) LittleFS.mkdir("/env");
  File f = LittleFS.open("/env/" + data, "w");
  if (f) f.close();
  gravarUltimoEnvio(data);
}

// Primeira execucao desta versao: so o ultimo dia registrado pela versao
// anterior e marcado como enviado. Os demais arquivos entram na fila, o que
// recupera os dias cujo lote se perdeu.
void migrarControleEnvio() {
  if (LittleFS.exists("/env")) return;
  LittleFS.mkdir("/env");
  String u = lerUltimoEnvio();
  if (u.length() == 10) {
    File f = LittleFS.open("/env/" + u, "w");
    if (f) f.close();
  }
}

// Dias anteriores a hoje com arquivo e sem marcador, em ordem crescente
int listarDiasPendentes(String* dias, int max) {
  String hoje = dataHoje();
  int n = 0;
  File root = LittleFS.open("/data");
  if (!root) return 0;
  File arq = root.openNextFile();
  while (arq && n < max) {
    String nome = String(arq.name());
    if (nome.endsWith(".csv") && nome.length() >= 14) {
      String d = nome.substring(0, 10);
      if (d < hoje && !diaEnviado(d)) dias[n++] = d;
    }
    arq = root.openNextFile();
  }
  for (int i = 1; i < n; i++) {
    String chave = dias[i];
    int j = i - 1;
    while (j >= 0 && dias[j] > chave) { dias[j + 1] = dias[j]; j--; }
    dias[j + 1] = chave;
  }
  return n;
}

// Buffers do dia inteiro em memoria global (nao na pilha do loop).
String linhas[300];
int inicioPacote[301];

// Arquivos gravados antes da versao 2 tem linhas instantaneas no formato
// hora,v,i,p,e,f,fp,ALERTA. Sao convertidas para o formato agregado com
// v_min = v_max = v e amostras = 1, para o receptor tratar tudo igual.
String normalizarLinha(const String& linha) {
  int virgulas = 0;
  for (unsigned int k = 0; k < linha.length(); k++) if (linha[k] == ',') virgulas++;
  if (virgulas == 10) return linha;
  if (virgulas != 7) return "";

  int c[7];
  int pos = -1;
  for (int k = 0; k < 7; k++) { pos = linha.indexOf(',', pos + 1); c[k] = pos; }
  String hora = linha.substring(0, c[0]);
  String v    = linha.substring(c[0] + 1, c[1]);
  String i    = linha.substring(c[1] + 1, c[2]);
  String p    = linha.substring(c[2] + 1, c[3]);
  String e    = linha.substring(c[3] + 1, c[4]);
  String f    = linha.substring(c[4] + 1, c[5]);
  String fp   = linha.substring(c[5] + 1, c[6]);
  uint8_t cod = codigoAlerta(linha.substring(c[6] + 1));
  unsigned int mascara = cod ? (1u << cod) : 0;
  return hora + "," + v + "," + v + "," + v + "," + i + "," + p + "," + e + "," + f + "," + fp +
         "," + String(mascara) + ",1";
}

// Retorna true se todos os pacotes foram confirmados ou se nao havia nada a
// enviar. Retorna false so quando havia dados e algum pacote nao foi
// confirmado (o arquivo local permanece e o reenvio de backup e agendado).
bool transmitirDiaLoRa(const String& data) {
  String path = "/data/" + data + ".csv";
  if (!LittleFS.exists(path)) {
    Serial.println("Arquivo do dia nao encontrado: " + path);
    return true;
  }
  File f = LittleFS.open(path, "r");
  if (!f) return true;

  int total = 0;
  while (f.available() && total < 300) {
    String linha = f.readStringUntil('\n');
    linha.trim();
    if (linha.length() == 0 || !isDigit(linha[0])) continue; // cabecalho
    String norm = normalizarLinha(linha);
    if (norm.length() > 0) linhas[total++] = norm;
  }
  f.close();
  if (total == 0) return true;

  // Empacotamento adaptativo: o maior numero de linhas que cabe no limite
  // do payload. Com 5 linhas fixas, o pacote passava de 255 bytes quando a
  // energia acumulada crescia e era truncado silenciosamente pela biblioteca.
  const int OVERHEAD = 40; // {"d":"AAAA-MM-DD","n":NNN,"t":NNN,"r":""}
  int numPacotes = 1;
  inicioPacote[0] = 0;
  int tamanho = OVERHEAD;
  for (int i = 0; i < total; i++) {
    bool primeira = (i == inicioPacote[numPacotes - 1]);
    int acrescimo = linhas[i].length() + (primeira ? 0 : 1);
    if (!primeira && tamanho + acrescimo > LORA_PAYLOAD_MAX) {
      inicioPacote[numPacotes++] = i;
      tamanho = OVERHEAD + linhas[i].length();
    } else {
      tamanho += acrescimo;
    }
  }
  inicioPacote[numPacotes] = total;

  Serial.println("TX diario (" + data + "): " + String(total) + " linhas, " + String(numPacotes) + " pacotes");

  bool sucessoTotal = true;
  for (int p = 0; p < numPacotes; p++) {
    esp_task_wdt_reset();
    String rows = "";
    for (int i = inicioPacote[p]; i < inicioPacote[p + 1]; i++) {
      if (i > inicioPacote[p]) rows += "|";
      rows += linhas[i];
    }
    int numeroPacote = p + 1;
    String payload = "{\"d\":\"" + data + "\",\"n\":" + String(numeroPacote) +
                     ",\"t\":" + String(numPacotes) + ",\"r\":\"" + rows + "\"}";

    bool confirmado = false;
    for (int tentativa = 1; tentativa <= LORA_MAX_TENTATIVAS && !confirmado; tentativa++) {
      enviarLoRa(payload);
      Serial.println("TX pacote " + String(numeroPacote) + "/" + String(numPacotes) +
                     " (" + String(payload.length()) + "B, tentativa " + String(tentativa) + ")");
      confirmado = aguardarAck(numeroPacote, LORA_ACK_TIMEOUT);
    }
    if (!confirmado) {
      sucessoTotal = false;
      Serial.println("AVISO: pacote " + String(numeroPacote) + " nao confirmado. Dado continua salvo localmente.");
    }
  }
  return sucessoTotal;
}

// ─── Ensaio de injecao de anomalias (MODO_ENSAIO 1) ───
#if MODO_ENSAIO == 1
struct Fase { uint32_t duracaoMs; float v, i, f, fp; uint8_t esperado; };
// "esperado" = codigo de alerta que a fase deve provocar (0 = fase de base ou
// de preparo, nao avaliada). Os degraus de tensao ficam abaixo de 10 V para
// nao disparar DELTA_V antes da classe avaliada.
const Fase roteiro[] = {
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // V_ALTA_PREC
  { 2000, 228.0f, 1.0f, 60.0f, 0.98f, 0},
  { 5000, 232.0f, 1.0f, 60.0f, 0.98f, 1},
  { 2000, 228.0f, 1.0f, 60.0f, 0.98f, 0},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // V_ALTA_CRIT
  { 2000, 228.0f, 1.0f, 60.0f, 0.98f, 0},
  { 5000, 236.0f, 1.0f, 60.0f, 0.98f, 3},
  { 2000, 228.0f, 1.0f, 60.0f, 0.98f, 0},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // V_BAIXA_PREC
  { 2000, 212.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 205.0f, 1.0f, 60.0f, 0.98f, 0},
  { 5000, 197.0f, 1.0f, 60.0f, 0.98f, 2},
  { 2000, 205.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 212.0f, 1.0f, 60.0f, 0.98f, 0},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // V_BAIXA_CRIT (desce passando pela faixa precaria, como uma queda gradual)
  { 2000, 212.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 205.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 197.0f, 1.0f, 60.0f, 0.98f, 0},
  { 5000, 188.0f, 1.0f, 60.0f, 0.98f, 4},
  { 2000, 197.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 205.0f, 1.0f, 60.0f, 0.98f, 0},
  { 2000, 212.0f, 1.0f, 60.0f, 0.98f, 0},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // FREQ_PERT (15 s: a faixa adequada e avaliada pela media de 10 s)
  {15000, 220.0f, 1.0f, 59.8f, 0.98f, 8},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // FREQ_CRIT
  { 5000, 220.0f, 1.0f, 59.3f, 0.98f, 7},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // FREQ_SUSTENTADA (fora da faixa tolerada por mais de 30 s)
  {35000, 220.0f, 1.0f, 59.3f, 0.98f, 10},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // FP_BAIXO
  { 5000, 220.0f, 1.0f, 60.0f, 0.80f, 9},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // DELTA_I (degrau de 3 A, como a partida de um compressor)
  { 5000, 220.0f, 4.0f, 60.0f, 0.98f, 6},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
  // DELTA_V (degrau de 11 V dentro da faixa adequada)
  { 5000, 209.0f, 1.0f, 60.0f, 0.98f, 5},
  {20000, 220.0f, 1.0f, 60.0f, 0.98f, 0},
};
const int NUM_FASES = sizeof(roteiro) / sizeof(roteiro[0]);
#define ENSAIO_RODADAS 30

int faseAtual = 0;
int rodada = 0;
unsigned long inicioFase = 0;
uint16_t eventoAvaliado = 0;
long tDeteccao = -1;
long tTxEvento = -1;
uint16_t seqEvento = 0;
bool ensaioConcluido = false;

// Resultado de cada fase avaliada: acerto, atraso da deteccao desde o inicio
// da fase e atraso da deteccao ate a transmissao (inclui o espacamento minimo).
void enviarResultadoFase() {
  const Fase& f = roteiro[faseAtual];
  long dd = (tDeteccao >= 0) ? tDeteccao - (long)inicioFase : -1;
  long dq = (tDeteccao >= 0 && tTxEvento >= 0) ? tTxEvento - tDeteccao : -1;
  enviarLoRa("{\"res\":" + String(eventoAvaliado) + ",\"ex\":" + String(f.esperado) +
             ",\"ok\":" + String(tDeteccao >= 0 ? 1 : 0) + ",\"dd\":" + String(dd) +
             ",\"dq\":" + String(dq) + ",\"se\":" + String(seqEvento) + "}");
}

void aplicarRoteiro() {
  if (inicioFase == 0) inicioFase = millis();
  if (!ensaioConcluido && millis() - inicioFase >= roteiro[faseAtual].duracaoMs) {
    if (roteiro[faseAtual].esperado > 0) {
      enviarResultadoFase();
      eventoAvaliado++;
    }
    faseAtual++;
    if (faseAtual >= NUM_FASES) {
      faseAtual = 0;
      rodada++;
      if (rodada >= ENSAIO_RODADAS) ensaioConcluido = true;
    }
    inicioFase = millis();
    tDeteccao = -1;
    tTxEvento = -1;
    seqEvento = 0;
  }
  const Fase& f = ensaioConcluido ? roteiro[0] : roteiro[faseAtual];
  tensaoAnt = tensao;
  correnteAnt = corrente;
  tensao = f.v;
  corrente = f.i;
  frequencia = f.f;
  fatorPotencia = f.fp;
  potencia = f.v * f.i * f.fp;
  energia = 0.0f;
  tempoAquisicaoMs = 0;
}

void registrarDeteccaoEnsaio(uint8_t codigo) {
  if (ensaioConcluido) return;
  uint8_t esperado = roteiro[faseAtual].esperado;
  if (esperado > 0 && tDeteccao < 0 && codigo == esperado) tDeteccao = millis();
}
#endif

// ─── Aquisicao ────────────────────────────────────
bool obterLeitura() {
#if MODO_ENSAIO == 1
  aplicarRoteiro();
  return true;
#else
  static LeituraPzem anterior = {0, 0, 0, 0, 0, 0};
  static uint16_t iguais = 0;
  uint32_t t0 = micros();
  LeituraPzem r;
  bool ok = lerRegistradoresPzem(r);
  tempoAquisicaoMs = (micros() - t0) / 1000;
  if (!ok) { falhasLeitura++; return false; }

  // Fora das faixas de medicao do modulo, a leitura e descartada
  if (r.v < 80.0f || r.v > 260.0f || r.f < 45.0f || r.f > 65.0f || r.fp > 1.0f) {
    leiturasInvalidas++;
    return false;
  }
  // Todos os valores iguais por 60 s: modulo travado ou sem atualizacao
  bool igual = r.v == anterior.v && r.i == anterior.i && r.p == anterior.p &&
               r.e == anterior.e && r.f == anterior.f && r.fp == anterior.fp;
  anterior = r;
  if (!igual) iguais = 0;
  else if (++iguais == LEITURAS_CONGELADAS) congelamentos++;

  tensaoAnt   = tensao;
  correnteAnt = corrente;
  tensao = r.v * CAL_V_GANHO + CAL_V_OFFSET;
  corrente = r.i * CAL_I_GANHO;
  potencia = r.p;
  energia = r.e;
  frequencia = r.f;
  fatorPotencia = r.fp;
  return true;
#endif
}

// ─── Confirmacao dos pacotes de alerta ────────────
// Pacotes de evento com alerta levam "ra":1 e ficam guardados ate o receptor
// responder {"ae":seq}. Sem confirmacao, sao reenviados com o mesmo numero
// de sequencia (o receptor descarta a copia). No ensaio preliminar, os
// alertas enviados com o receptor fora do ar se perderam.
struct AlertaPendente {
  bool     ativo;
  uint16_t seq;
  uint8_t  tentativas;
  unsigned long ultimoEnvio;
  String   payload;
};
AlertaPendente pendentes[MAX_ALERTAS_PENDENTES];
uint32_t alertasNaoConfirmados = 0;

void registrarAlertaPendente(uint16_t seq, const String& payload) {
  int alvo = 0;
  unsigned long maisAntigo = 0xFFFFFFFFUL;
  for (int k = 0; k < MAX_ALERTAS_PENDENTES; k++) {
    if (!pendentes[k].ativo) { alvo = k; break; }
    if (pendentes[k].ultimoEnvio < maisAntigo) { maisAntigo = pendentes[k].ultimoEnvio; alvo = k; }
  }
  if (pendentes[alvo].ativo) alertasNaoConfirmados++;  // fila cheia: perde o mais antigo
  pendentes[alvo].ativo = true;
  pendentes[alvo].seq = seq;
  pendentes[alvo].tentativas = 1;
  pendentes[alvo].ultimoEnvio = millis();
  pendentes[alvo].payload = payload;
}

void confirmarAlerta(long seq) {
  for (int k = 0; k < MAX_ALERTAS_PENDENTES; k++)
    if (pendentes[k].ativo && pendentes[k].seq == (uint16_t)seq) {
      pendentes[k].ativo = false;
      pendentes[k].payload = "";
    }
}

// Retorna true se a mensagem era uma confirmacao de alerta
bool tratarConfirmacaoAlerta(const String& pkt) {
  int idx = pkt.indexOf("\"ae\":");
  if (idx < 0) return false;
  confirmarAlerta(pkt.substring(idx + 5).toInt());
  return true;
}

uint32_t enviarLoRa(const String& payload);  // definida na secao do radio

// Reenvia um alerta sem confirmacao por volta do laco, respeitando o
// intervalo minimo entre eventos
void reenviarAlertasPendentes(unsigned long agora, unsigned long& ultimoTxEvento) {
  for (int k = 0; k < MAX_ALERTAS_PENDENTES; k++) {
    AlertaPendente& a = pendentes[k];
    if (!a.ativo || agora - a.ultimoEnvio < ALERTA_REENVIO_MS) continue;
    if (a.tentativas >= ALERTA_TENTATIVAS) {
      a.ativo = false;
      a.payload = "";
      alertasNaoConfirmados++;
      continue;
    }
    if (agora - ultimoTxEvento < INTERVALO_MIN_EVENTO) return;
    enviarLoRa(a.payload);
    a.tentativas++;
    a.ultimoEnvio = agora;
    ultimoTxEvento = agora;
    Serial.println("Alerta " + String(a.seq) + " reenviado (tentativa " + String(a.tentativas) + ")");
    return;
  }
}

// ─── TX LoRa em tempo real (evento ou heartbeat) ──
// s  = numero de sequencia (permite calcular a PDR no receptor)
// ev = 1 quando disparado por mudanca de estado, 0 no heartbeat
// mk = mascara de todos os alertas ocorridos desde o ultimo pacote
// ta = tempo de aquisicao Modbus (ms), tc = tempo de classificacao (us),
// tx = duracao da transmissao anterior (ms), fm = media de 10 s da
// frequencia, fe/iv/fz = falhas de leitura, leituras invalidas e
// congelamentos acumulados (so quando houver), ra = pede confirmacao
void transmitirTempoReal(bool evento) {
  String p = "{\"s\":" + String(seqTx) +
             ",\"v\":" + String(tensao, 1) +
             ",\"i\":" + String(corrente, 3) +
             ",\"p\":" + String(potencia, 1) +
             ",\"e\":" + String(energia, 3) +
             ",\"f\":" + String(frequencia, 1) +
             ",\"fm\":" + String(frequenciaMedia, 2) +
             ",\"fp\":" + String(fatorPotencia, 2) +
             ",\"al\":\"" + alertaAtual + "\"" +
             ",\"c\":" + (estadoCritico ? "1" : "0") +
             ",\"ev\":" + (evento ? "1" : "0") +
             ",\"mk\":" + String(mascaraDesdeUltimoTx) +
             ",\"ta\":" + String(tempoAquisicaoMs) +
             ",\"tc\":" + String(tempoClassificacaoUs) +
             ",\"tx\":" + String(duracaoUltimoTxMs);
  // Valores da amostra anterior, para o receptor descrever o degrau exato
  if (alertaAtual == "DELTA_V" || alertaAtual == "DELTA_I") {
    p += ",\"va\":" + String(tensaoAnt, 1) + ",\"ia\":" + String(correnteAnt, 3);
  }
  if (falhasLeitura || leiturasInvalidas || congelamentos) {
    p += ",\"fe\":" + String(falhasLeitura) + ",\"iv\":" + String(leiturasInvalidas) +
         ",\"fz\":" + String(congelamentos);
  }
#if MODO_ENSAIO == 0
  bool pedeConfirmacao = evento && estadoCritico;
  if (pedeConfirmacao) p += ",\"ra\":1";
#endif
#if MODO_ENSAIO == 1
  uint8_t esperado = ensaioConcluido ? 0 : roteiro[faseAtual].esperado;
  if (evento && tDeteccao >= 0 && tTxEvento < 0 && codigoAlerta(alertaAtual) == esperado) {
    tTxEvento = millis();
    seqEvento = seqTx;
  }
  p += ",\"tm\":1,\"ph\":" + String(eventoAvaliado) + ",\"ex\":" + String(esperado);
#elif MODO_ENSAIO == 2
  p += ",\"tm\":2";
#endif
  p += "}";

  duracaoUltimoTxMs = enviarLoRa(p) / 1000;
#if MODO_ENSAIO == 0
  if (pedeConfirmacao) registrarAlertaPendente(seqTx, p);
#endif
  seqTx++;
  mascaraDesdeUltimoTx = 0;
  Serial.println("LoRa TX [" + String(evento ? "EVENTO" : "HB") + "]: " + p);
}

// ─── Envio diario e reenvio de backup ─────────────
void processarEnvioDiario() {
  if (verificarPendentesAposSync) {
    verificarPendentesAposSync = false;
    verificarPendentes = true;
  }

  // Virada do dia: envia o dia que terminou
  if (diaParaEnviar != "") {
    String dia = diaParaEnviar;
    diaParaEnviar = "";
    oledStatus("TX diario LoRa\n" + dia);
    if (transmitirDiaLoRa(dia)) {
      marcarEnviado(dia);
    } else {
      Serial.println("Dia " + dia + " com pacotes nao confirmados, fica na fila de reenvio");
      ultimoCicloPendentes = millis();
      esperaCicloPendentes = (unsigned long)REENVIO_BACKUP_HORAS * 3600000UL;
    }
    return;
  }

  // Fila de dias pendentes: depois do sincronismo e a cada ciclo
  if (!verificarPendentes && millis() - ultimoCicloPendentes < esperaCicloPendentes) return;
  verificarPendentes = false;
  ultimoCicloPendentes = millis();
  String dias[MAX_DIAS_LISTA];
  int n = listarDiasPendentes(dias, MAX_DIAS_LISTA);
  int enviados = 0;
  for (int k = 0; k < n && k < MAX_DIAS_POR_CICLO; k++) {
    oledStatus("Reenvio\n" + dias[k]);
    Serial.println("Reenviando dia pendente " + dias[k]);
    if (transmitirDiaLoRa(dias[k])) { marcarEnviado(dias[k]); enviados++; }
  }
  // Ainda ha dias na fila e o ultimo ciclo funcionou: volta em 30 min
  bool restam = n > MAX_DIAS_POR_CICLO;
  esperaCicloPendentes = (restam && enviados > 0) ? 1800000UL
                                                  : (unsigned long)REENVIO_BACKUP_HORAS * 3600000UL;
}

// ─── OLED ─────────────────────────────────────────
void initOLED() {
  Wire.begin(OLED_SDA, OLED_SCL);
  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, LOW);  delay(20);
  digitalWrite(OLED_RST, HIGH); delay(20);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();
}

void oledStatus(String msg) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 28);
  display.println(msg);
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

  // "--:--" deixa explicito que ainda nao sincronizou
  display.setCursor(0, 0);
  display.print(horarioSincronizado ? horaAgora() : "--:--");
  desenharSinalLoRa(40, 5, loraOK);
  display.setCursor(52, 0);
  display.println("TX");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 14);
  display.print("V:"); display.print(tensao, 1); display.print("V F:");
  display.print(frequencia, 1); display.println("Hz");

  display.setCursor(0, 26);
  display.print("I:"); display.print(corrente, 3); display.print("A FP:");
  display.print(fatorPotencia, 2);

  display.setCursor(0, 38);
  display.print("P:  "); display.print(potencia, 1); display.println(" W");

  display.setCursor(0, 50);
#if MODO_ENSAIO == 1
  if (ensaioConcluido) display.print("ENSAIO CONCLUIDO");
  else display.print("ENS R" + String(rodada + 1) + "/" + String(ENSAIO_RODADAS) + " F" + String(faseAtual));
#elif MODO_ENSAIO == 2
  display.print("ENLACE SF" + String(LORA_SF) + " s=" + String(seqTx));
#else
  if (estadoCritico) {
    display.print("! "); display.print(alertaAtual);
  } else {
    display.print("E:  "); display.print(energia, 3); display.print(" kWh");
  }
#endif
  display.display();
}

// ─────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);
  int motivoReset = (int)esp_reset_reason();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  initOLED();
  oledStatus("Iniciando...");
  delay(1000);
  delay(2000); // aguarda PZEM estabilizar

  if (!LittleFS.begin(true)) Serial.println("LittleFS falhou!");
  else                       Serial.println("LittleFS OK");
  zerarJanela(-1);
  migrarControleEnvio();
  pzemSerial.begin(9600, SERIAL_8N1, PZEM_RX, PZEM_TX);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_BAND)) {
    oledStatus("LoRa falhou!");
    delay(2000);
  } else {
    loraOK = true;
    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setSyncWord(0xAB);
    LoRa.enableCrc();
    LoRa.setTxPower(LORA_TX_DBM);
    pinMode(LORA_DIO0, INPUT);
    LoRa.receive();
    Serial.println("LoRa pronto (SF" + String(LORA_SF) + ", " + String(LORA_TX_DBM) +
                   " dBm, modo " + String(MODO_ENSAIO) + ").");

    // Registro de boot: o receptor grava o motivo do reset (brownout,
    // watchdog, queda de energia) para a analise de disponibilidade.
    enviarLoRa("{\"boot\":" + String(motivoReset) + ",\"fw\":" + String(VERSAO_FW) +
               ",\"sf\":" + String(LORA_SF) + ",\"pw\":" + String(LORA_TX_DBM) +
               ",\"md\":" + String(MODO_ENSAIO) + "}");
#if MODO_ENSAIO != 2
    aguardarSincronismoInicial();
#endif
    oledStatus("Sistema pronto!");
    delay(1000);
  }

  ultimoHeartbeat = millis();
  ultimaLeitura   = millis();
}

void loop() {
  esp_task_wdt_reset();
  atualizarLed();
  verificarPacoteLoRa();

  if (!horarioSincronizado && millis() - ultimoPedidoSync >= INTERVALO_PEDIDO_SYNC) {
    enviarPedidoSincronismo();
    ultimoPedidoSync = millis();
  }

  unsigned long agora = millis();

#if MODO_ENSAIO == 2
  if (agora - ultimoHeartbeat >= INTERVALO_ENLACE) {
    tensaoAnt = tensao;
    correnteAnt = corrente;
    tensao = 220.0f; corrente = 1.0f; potencia = 215.6f; energia = 0.0f;
    frequencia = 60.0f; fatorPotencia = 0.98f;
    alertaAtual = "OK";
    estadoCritico = false;
    transmitirTempoReal(false);
    ultimoHeartbeat = agora;
    atualizarOLED();
  }
#else
  if (agora - ultimaLeitura < INTERVALO_LEITURA) return;
  ultimaLeitura = agora;

  if (!obterLeitura()) {
    Serial.println("PZEM sem resposta");
    atualizarOLED();
    return;
  }

  atualizarMediaFrequencia(frequencia);

  // A classificacao de cada leitura e estrita e vai para a mascara e para a
  // janela de 5 min. O estado transmitido passa pela temporizacao de alertas.
  uint32_t t0 = micros();
  String alertaLeitura = avaliarCriticidade();
  tempoClassificacaoUs = micros() - t0;
  uint8_t codigo = codigoAlerta(alertaLeitura);
  if (codigo) mascaraDesdeUltimoTx |= (1u << codigo);

#if MODO_ENSAIO == 0
  if (horarioSincronizado) acumularAmostra(codigo);
#else
  registrarDeteccaoEnsaio(codigo);
#endif

  alertaAtual = filtrarAlerta(alertaLeitura, agora);
  estadoCritico = (alertaAtual != "OK");

  // Verificacao de vida mais frequente perto dos limites de tensao
  unsigned long intervaloHb = INTERVALO_HEARTBEAT;
#if MODO_ENSAIO == 0
  if (tensaoPertoDeLimite()) intervaloHb = INTERVALO_HEARTBEAT_PERTO;
#endif

  // Transmissao por excecao: um pacote na mudanca de estado (entrada, troca
  // ou saida de alerta) e heartbeat periodico com o estado atual. A versao
  // anterior transmitia a cada leitura enquanto houvesse alerta, o que num
  // alerta persistente ocupava cerca de metade do canal em SF7.
  if (alertaAtual != ultimoAlertaTransmitido) eventoPendente = true;
  if (eventoPendente && agora - ultimoTxEvento >= INTERVALO_MIN_EVENTO) {
    transmitirTempoReal(true);
    ultimoAlertaTransmitido = alertaAtual;
    eventoPendente = false;
    ultimoTxEvento = agora;
    ultimoHeartbeat = agora;
  } else if (!eventoPendente && agora - ultimoHeartbeat >= intervaloHb) {
    transmitirTempoReal(false);
    ultimoHeartbeat = agora;
  }

#if MODO_ENSAIO == 0
  reenviarAlertasPendentes(agora, ultimoTxEvento);
  processarEnvioDiario();
#endif

  atualizarOLED();
#endif
}
