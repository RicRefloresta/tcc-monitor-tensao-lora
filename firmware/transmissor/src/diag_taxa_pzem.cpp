// Diagnostico da taxa de atualizacao interna do PZEM-004T.
// Consulta o modulo a cada 100 ms por 3 minutos e registra quando cada
// grandeza muda de valor. A distribuicao dos intervalos entre mudancas mostra
// de quanto em quanto tempo o modulo recalcula os registradores, o que define
// o menor intervalo de consulta util no firmware principal.
// Uso: pio run -e diagnostico_taxa -t upload, depois monitor serial a 115200.
// Para o resultado ficar claro, ligue uma carga que varie (secador, ferro).
#include <Arduino.h>

#define PZEM_RX   23
#define PZEM_TX   22
#define PZEM_ENDERECO   0xF8
#define PERIODO_MS       100
#define DURACAO_MS    180000UL

static uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t k = 0; k < n; k++) {
    crc ^= d[k];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}

// Le os registradores brutos de tensao, corrente, potencia e frequencia
static bool lerBrutos(uint32_t* v, uint32_t* i, uint32_t* p, uint32_t* f, uint32_t& duracaoUs) {
  uint8_t req[8] = {PZEM_ENDERECO, 0x04, 0x00, 0x00, 0x00, 0x0A, 0, 0};
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  while (Serial2.available()) Serial2.read();
  uint32_t t0 = micros();
  Serial2.write(req, 8);
  Serial2.flush();
  uint8_t r[25];
  size_t n = 0;
  unsigned long ini = millis();
  while (n < 25 && millis() - ini < 100) if (Serial2.available()) r[n++] = Serial2.read();
  duracaoUs = micros() - t0;
  if (n != 25 || crc16(r, 23) != (uint16_t)(r[23] | (r[24] << 8))) return false;
  auto reg = [&](int k) -> uint32_t { return ((uint32_t)r[3 + 2 * k] << 8) | r[4 + 2 * k]; };
  *v = reg(0);
  *i = reg(1) | (reg(2) << 16);
  *p = reg(3) | (reg(4) << 16);
  *f = reg(7);
  return true;
}

static uint32_t histograma[21];  // intervalos entre mudancas, em passos de 100 ms (o ultimo acumula >= 2 s)
static uint32_t falhas = 0, leituras = 0, somaDuracaoUs = 0;

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, PZEM_RX, PZEM_TX);
  delay(2000);
  Serial.println("Diagnostico da taxa de atualizacao do PZEM: 3 min, consulta a cada 100 ms");
  uint32_t va = 0, ia = 0, pa = 0, fa = 0;
  unsigned long ultimaMudanca = 0, inicio = millis(), proxima = millis();
  bool primeira = true;
  while (millis() - inicio < DURACAO_MS) {
    if ((long)(millis() - proxima) < 0) { delay(1); continue; }
    proxima += PERIODO_MS;
    uint32_t v, i, p, f, dur;
    if (!lerBrutos(&v, &i, &p, &f, dur)) { falhas++; continue; }
    leituras++;
    somaDuracaoUs += dur;
    unsigned long agora = millis();
    bool mudou = (v != va || i != ia || p != pa || f != fa);
    if (mudou && !primeira) {
      unsigned long dt = agora - ultimaMudanca;
      int classe = dt / 100;
      if (classe > 20) classe = 20;
      histograma[classe]++;
      Serial.printf("%7lu ms  mudanca apos %4lu ms  V=%.1f I=%.3f P=%.1f f=%.1f\n",
                    agora - inicio, dt, v / 10.0, i / 1000.0, p / 10.0, f / 10.0);
    }
    if (mudou || primeira) ultimaMudanca = agora;
    va = v; ia = i; pa = p; fa = f;
    primeira = false;
  }
  Serial.println("\nResultado:");
  Serial.printf("leituras validas %lu, falhas %lu, duracao media da transacao %.1f ms\n",
                leituras, falhas, leituras ? somaDuracaoUs / 1000.0 / leituras : 0.0);
  Serial.println("Intervalo entre mudancas (ms) : ocorrencias");
  for (int k = 0; k <= 20; k++)
    if (histograma[k]) Serial.printf("%s%4d a %4d : %lu\n", k == 20 ? ">=" : "  ", k * 100, k * 100 + 99, histograma[k]);
  Serial.println("O menor intervalo frequente indica o periodo de atualizacao do modulo.");
}

void loop() { delay(1000); }
