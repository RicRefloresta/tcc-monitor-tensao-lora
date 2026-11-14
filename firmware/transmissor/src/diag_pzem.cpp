// Diagnostico do PZEM-004T sem a biblioteca (pio run -e diagnostico_pzem -t upload).
// 1) Mostra o nivel de repouso das linhas: indica se o lado TTL do PZEM esta alimentado.
// 2) Envia o comando Modbus de leitura nas duas orientacoes de RX/TX e em dois
//    enderecos, mostrando os bytes crus recebidos.
// 3) Com um jumper entre GPIO13 e GPIO17 (PZEM desconectado), o comando volta como
//    eco e confirma que os pinos do ESP32 funcionam.
#include <Arduino.h>
#include "driver/gpio.h"

const int PINO_A = 17;
const int PINO_B = 13;
// GPIOs livres no Heltec V2 (sem LoRa, OLED, LED, Vext nem pinos de strapping)
const int CANDIDATOS[] = {13, 17, 22, 23};

uint16_t crcModbus(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

void nivelRepouso(int pino) {
  pinMode(pino, INPUT_PULLDOWN);
  delay(5);
  int comPulldown = digitalRead(pino);
  pinMode(pino, INPUT_PULLUP);
  delay(5);
  int comPullup = digitalRead(pino);
  const char* estado;
  if (comPulldown)     estado = "ALTO mesmo com pull-down: ha algo alimentado segurando a linha";
  else if (comPullup)  estado = "FLUTUANTE: nada ligado ou lado TTL do PZEM sem alimentacao";
  else                 estado = "BAIXO mesmo com pull-up: linha presa em zero";
  Serial.printf("GPIO%d em repouso: %s\n", pino, estado);
}

bool tentar(int rx, int tx, uint8_t endereco) {
  Serial2.begin(9600, SERIAL_8N1, rx, tx);
  delay(30);
  while (Serial2.available()) Serial2.read();

  uint8_t cmd[8] = {endereco, 0x04, 0x00, 0x00, 0x00, 0x0A, 0, 0};
  uint16_t c = crcModbus(cmd, 6);
  cmd[6] = c & 0xFF;
  cmd[7] = c >> 8;
  Serial2.write(cmd, 8);
  Serial2.flush();

  uint8_t buf[64];
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 300 && n < 64) {
    if (Serial2.available()) buf[n++] = Serial2.read();
  }
  Serial2.end();

  Serial.printf("RX=GPIO%d TX=GPIO%d end=0x%02X: %d bytes", rx, tx, endereco, n);
  for (int i = 0; i < n; i++) Serial.printf(" %02X", buf[i]);
  bool eco = (n >= 8 && memcmp(buf, cmd, 8) == 0);
  bool valido = (n == 25 && buf[1] == 0x04 &&
                 crcModbus(buf, 23) == (uint16_t)(buf[23] | (buf[24] << 8)));
  if (eco)    Serial.print("  <- ECO do proprio comando (pinos do ESP32 funcionando)");
  if (valido) Serial.printf("  <- RESPOSTA VALIDA DO PZEM: %.1f V", ((buf[3] << 8) | buf[4]) / 10.0f);
  Serial.println();
  return valido;
}

// Autoteste sem jumper: o pino transmite pela UART e le o proprio sinal pelo
// buffer de entrada do pad. Falha em um pino e sucesso nos outros aponta pad
// danificado. Se falhar em todos, o metodo nao e conclusivo.
bool autoTeste(int pino) {
  Serial2.begin(9600, SERIAL_8N1, pino, pino);
  gpio_set_direction((gpio_num_t)pino, GPIO_MODE_INPUT_OUTPUT);
  delay(20);
  while (Serial2.available()) Serial2.read();
  const uint8_t teste[4] = {0x55, 0xAA, 0x0F, 0xF0};
  Serial2.write(teste, 4);
  Serial2.flush();
  uint8_t buf[16];
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 100 && n < 16) {
    if (Serial2.available()) buf[n++] = Serial2.read();
  }
  Serial2.end();
  bool ok = (n >= 4 && memcmp(buf, teste, 4) == 0);
  Serial.printf("Autoteste GPIO%d: %s (%d bytes)\n", pino, ok ? "OK" : "FALHOU", n);
  return ok;
}

// Teste com jumper entre dois pinos: o comando enviado por um volta no outro
void testeJumper(int a, int b) {
  Serial2.begin(9600, SERIAL_8N1, b, a);
  delay(20);
  while (Serial2.available()) Serial2.read();
  const uint8_t teste[4] = {0x55, 0xAA, 0x0F, 0xF0};
  Serial2.write(teste, 4);
  Serial2.flush();
  int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (Serial2.available()) { Serial2.read(); n++; }
  }
  Serial2.end();
  if (n > 0) Serial.printf("Jumper detectado entre GPIO%d e GPIO%d (%d bytes de eco)\n", a, b, n);
}

// Teste digital sem UART: o pino e forcado a 1 e a 0 e o nivel real do pad e
// lido de volta. Um pad danificado nao acompanha o nivel comandado.
void testeDigital(int pino) {
  gpio_reset_pin((gpio_num_t)pino);
  gpio_set_pull_mode((gpio_num_t)pino, GPIO_FLOATING);
  gpio_set_direction((gpio_num_t)pino, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_level((gpio_num_t)pino, 1);
  delay(2);
  int alto = gpio_get_level((gpio_num_t)pino);
  gpio_set_level((gpio_num_t)pino, 0);
  delay(2);
  int baixo = gpio_get_level((gpio_num_t)pino);
  gpio_reset_pin((gpio_num_t)pino);
  Serial.printf("Digital GPIO%d: comandado 1 -> leu %d, comandado 0 -> leu %d  %s\n",
                pino, alto, baixo, (alto == 1 && baixo == 0) ? "OK" : "FALHOU");
}

// Jumper digital: um pino dirige, o outro le (com pull oposto para nao flutuar)
void jumperDigital(int saida, int entrada) {
  gpio_reset_pin((gpio_num_t)saida);
  gpio_reset_pin((gpio_num_t)entrada);
  gpio_set_direction((gpio_num_t)saida, GPIO_MODE_OUTPUT);
  gpio_set_direction((gpio_num_t)entrada, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)entrada, GPIO_PULLDOWN_ONLY);
  gpio_set_level((gpio_num_t)saida, 1);
  delay(2);
  int l1 = gpio_get_level((gpio_num_t)entrada);
  gpio_set_pull_mode((gpio_num_t)entrada, GPIO_PULLUP_ONLY);
  gpio_set_level((gpio_num_t)saida, 0);
  delay(2);
  int l0 = gpio_get_level((gpio_num_t)entrada);
  gpio_reset_pin((gpio_num_t)saida);
  gpio_reset_pin((gpio_num_t)entrada);
  Serial.printf("Jumper GPIO%d -> GPIO%d: %s (leu %d e %d)\n", saida, entrada,
                (l1 == 1 && l0 == 0) ? "SINAL PASSA" : "sinal nao passa", l1, l0);
}

// Localizador: com pull-up em todos os pinos livres, o pino encostado no GND
// passa a ler 0 e o log informa qual GPIO e.
const int PROCURADOS[] = {2, 12, 13, 17, 22, 23, 32, 33};
uint16_t estadoAnterior = 0;

void procurarPinoNoGnd() {
  uint16_t estado = 0;
  for (int k = 0; k < 8; k++) {
    pinMode(PROCURADOS[k], INPUT_PULLUP);
    delayMicroseconds(50);
    if (digitalRead(PROCURADOS[k]) == LOW) estado |= (1 << k);
  }
  if (estado != estadoAnterior) {
    if (estado == 0) Serial.println("[LOCALIZADOR] nenhum pino no GND");
    for (int k = 0; k < 8; k++)
      if (estado & (1 << k)) Serial.printf("[LOCALIZADOR] GPIO%d esta ligado ao GND\n", PROCURADOS[k]);
    estadoAnterior = estado;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Diagnostico PZEM-004T ===");
}

void loop() {
  procurarPinoNoGnd();
  static unsigned long ultimoCompleto = 0;
  if (millis() - ultimoCompleto < 8000) { delay(100); return; }
  ultimoCompleto = millis();

  jumperDigital(17, 13);
  jumperDigital(13, 17);
  nivelRepouso(PINO_A);
  nivelRepouso(PINO_B);
  bool ok = false;
  ok |= tentar(PINO_A, PINO_B, 0xF8);
  ok |= tentar(PINO_B, PINO_A, 0xF8);
  ok |= tentar(PINO_A, PINO_B, 0x01);
  ok |= tentar(PINO_B, PINO_A, 0x01);
  Serial.println(ok ? ">>> PZEM respondeu" : ">>> Nenhuma resposta valida do PZEM");
  Serial.println();
  delay(3000);
}
