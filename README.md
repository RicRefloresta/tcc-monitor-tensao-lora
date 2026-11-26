# Monitor de tensão com classificação local e LoRa

Código do Trabalho de Conclusão de Curso **"Monitoramento de grandezas elétricas em unidade consumidora monofásica de baixa tensão com classificação local da tensão e comunicação LoRa"**. O trabalho é de Richard Back, do curso de Engenharia Elétrica da Universidade do Vale do Itajaí (UNIVALI), com orientação do Prof. Dr. Maurício de Campos, 2026.

O sistema tem dois nós ligados por um enlace LoRa ponto a ponto em 915 MHz:

- **Transmissor**, no ponto de medição e sem internet. Ele consulta um módulo PZEM-004T v3.0 a cada 250 ms e classifica a tensão e a frequência pelas faixas do Módulo 8 do PRODIST. Também agrega as leituras em janelas de 5 minutos e só transmite quando o estado de alerta muda. Sem eventos, envia um pacote de verificação a cada 15 s.
- **Receptor**, em um local com Wi-Fi. Ele recebe os pacotes, fornece a data e a hora ao transmissor pelo próprio enlace e encaminha os dados ao Telegram (aviso ao usuário), a um broker MQTT e ao InfluxDB (histórico).

O sistema é **indicativo**. O PZEM-004T não é um analisador de qualidade de energia das classes A ou S da IEC 61000-4-30, e os indicadores DRP e DRC calculados não têm valor regulatório.

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `firmware/transmissor` | Firmware do transmissor, versão 3 (Heltec WiFi LoRa 32 V2 + PZEM-004T v3.0) |
| `firmware/receptor` | Firmware do receptor, versão 6 (Heltec WiFi LoRa 32 V3) |
| `scripts/exportar_influx.py` | Exporta do InfluxDB os dados de operação de um período para CSV (ensaio de campo E5) |
| `scripts/exportar_e1.py` | Exporta do InfluxDB os dados do ensaio de injeção de anomalias (E1) |
| `scripts/tabela_e1.py` | Calcula, a partir dos CSVs do E1, a taxa de acerto e os tempos por classe de alerta |
| `scripts/analisar_e5.py` | Calcula, a partir dos CSVs do E5, as leituras de 10 minutos, DRP e DRC, os lotes, a PDR e os tempos de aquisição |
| `scripts/verificar_drp_drc.py` | Verifica o cálculo de DRP e DRC com dados semissintéticos: injeta leituras precárias e críticas nas janelas do E5 e compara o cálculo do sistema com um cálculo independente exato (Seção 5.6 do TCC) |
| `scripts/recontar_alertas_e5.py` | Simula o limite de uma mensagem do Telegram por minuto sobre os alertas do E5 e reconta as mensagens com os filtros propostos (Seção 5.5 do TCC) |
| `scripts/analisar_e1_latencia.py` | Calcula a fração das notificações do E1 em até 10 s e lista as esperas mais longas da fila do receptor (Seção 5.3 do TCC) |

## Hardware

- Transmissor: Heltec WiFi LoRa 32 V2 (ESP32 + SX1276) e PZEM-004T v3.0 de 100 A, com TC de núcleo partido. O PZEM fica ligado à UART do ESP32 nos pinos 23 (RX do ESP32, fio TX do PZEM) e 22 (TX do ESP32, fio RX do PZEM).
- Receptor: Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262).
- Rádio: 915 MHz, largura de banda de 125 kHz, taxa de codificação 4/5, SF7 e 17 dBm.

> **Atenção:** o PZEM é ligado à rede elétrica. Faça a instalação com o circuito desenergizado.

## Como compilar e gravar

É preciso ter o [PlatformIO](https://platformio.org/), por exemplo a extensão do VS Code.

**Transmissor:**

```
cd firmware/transmissor
pio run -e heltec_wifi_lora_32_V2 -t upload
```

**Receptor:**

1. Copie `firmware/receptor/src/segredos_exemplo.h` para `segredos.h`, na mesma pasta.
2. Preencha o `segredos.h` com os seus dados: Wi-Fi, MQTT, InfluxDB e Telegram (token do bot, criado no BotFather, e ID do chat). O `segredos.h` não vai para o git.
3. Ajuste o `upload_port` do `platformio.ini` para a porta da sua placa e grave:

```
cd firmware/receptor
pio run -e heltec_v3 -t upload
```

Ligue o receptor primeiro e espere a conexão com o Wi-Fi. Depois ligue o transmissor, que recebe a hora pelo enlace.

## Ambientes do PlatformIO

| Placa | Ambiente | Uso |
|---|---|---|
| Transmissor | `heltec_wifi_lora_32_V2` | Operação normal |
| Transmissor | `diagnostico_pzem` | Teste da comunicação com o PZEM (fios e endereço) |
| Transmissor | `diagnostico_taxa` | Mede a taxa de atualização interna do PZEM (consulta a cada 100 ms por 3 min, saída no monitor serial a 115.200 bit/s) |
| Transmissor | `ensaio_anomalias` | Ensaio E1: roteiro de leituras simuladas no lugar do PZEM, que cobre todas as classes de alerta |
| Transmissor | `ensaio_enlace_sf7` e `ensaio_enlace_sf9` | Ensaio E4: um pacote a cada 2 s para medir RSSI, SNR e PDR em função da distância |
| Receptor | `heltec_v3` | Operação normal (SF7) |
| Receptor | `heltec_v3_sf9` | Ensaio E4 em SF9 |
| Receptor | `heltec_v3_ota` | Gravação pela rede. A senha vem da variável de ambiente `TCC_OTA_SENHA` |
| Receptor | `heltec_wifi_lora_32_V2` e `sf9` | Receptor anterior, na Heltec V2 |

Nos ensaios, o transmissor e o receptor precisam usar o mesmo SF.

## Exportar os dados

```
python scripts/exportar_influx.py 2026-10-26T00:00:00Z 2026-11-02T00:00:00Z
```

O script lê o host, a organização, o bucket e o token do InfluxDB do `segredos.h` do receptor. Ele grava as medidas `energia`, `sistema` e `janela_5min` em CSV na pasta `dados/`.

Para o ensaio E1, use `scripts/exportar_e1.py` com o mesmo formato de datas. Ele grava as medidas `ensaio`, `ensaio_resultado`, `notificacao` e `sistema`. Depois, `python scripts/tabela_e1.py` calcula a taxa de acerto, a mediana e o percentil 95 dos tempos por classe e grava `dados/e1_tabela.json`.

## Análises da versão final

Com os CSVs do E5 (26/10 a 02/11/2026) e do E1 (07/11/2026) na pasta `dados/`:

```
python scripts/analisar_e5.py
python scripts/verificar_drp_drc.py
python scripts/recontar_alertas_e5.py
python scripts/analisar_e1_latencia.py
```

O `verificar_drp_drc.py` usa o numpy (`pip install numpy`); os demais usam só a biblioteca padrão do Python. Os dados exportados não fazem parte do repositório.

## Versão

A tag `tcc3-v1.0` corresponde à versão entregue para a defesa: transmissor versão 3 e receptor versão 6. A tag `tcc3-v1.1` corresponde à versão final do TCC, depois da defesa: os mesmos firmwares e os scripts de análise da versão final.

## Licença

MIT. Veja o arquivo [LICENSE](LICENSE).
