// Modelo dos dados de acesso do receptor. Copie este arquivo para segredos.h,
// na mesma pasta, e troque os valores. O segredos.h esta no .gitignore.
#pragma once

const char* ssid = "NOME_DA_REDE_WIFI";
const char* password = "SENHA_DO_WIFI";
const char* mqttHost = "seu-cluster.s1.eu.hivemq.cloud";
const char* mqttUser = "USUARIO_MQTT";
const char* mqttPass = "SENHA_MQTT";
const char* influxHost = "REGIAO.cloud2.influxdata.com";  // sem https://
const char* influxOrg = "SUA_ORGANIZACAO";
const char* influxBucket = "NOME_DO_BUCKET";
const char* influxToken = "TOKEN_DO_INFLUXDB";
const char* telegramToken = "TOKEN_DO_BOT_DO_TELEGRAM";
const char* telegramChatId = "ID_DO_CHAT_DO_TELEGRAM";
const char* otaSenha = "SENHA_DA_GRAVACAO_PELA_REDE";
