# EnvCity com Gerenciamento de Energia via UART

## Sobre o projeto

Este repositório contém uma adaptação do firmware da plataforma EnvCity para permitir o recebimento, por meio de comunicação UART, de comandos enviados por uma placa Heltec WiFi LoRa 32 V2.

A EnvCity é uma plataforma embarcada destinada ao monitoramento da qualidade do ar, baseada no microcontrolador ESP32-S3 e equipada com sensores ambientais, sensores de gases, armazenamento local e comunicação LoRaWAN. Nesta versão, foi adicionada uma interface UART para possibilitar a seleção externa dos modos de economia de energia. A plataforma original realiza aquisição e transmissão periódica de dados ambientais por LoRaWAN. :contentReference[oaicite:1]{index=1}

## Objetivo

O objetivo desta implementação é permitir que a plataforma EnvCity receba de uma unidade externa a indicação do modo de operação que deverá ser utilizado após a conclusão das tarefas da aplicação.

A placa Heltec atua como unidade auxiliar de gerenciamento, monitorando a tensão da bateria e selecionando o modo de economia de energia mais adequado. O comando correspondente é então enviado para a EnvCity por meio da interface UART.

O fluxo simplificado é:

```text
Bateria
   ↓
INA219
   ↓
Heltec WiFi LoRa 32 V2
   ↓
Seleção do modo de energia
   ↓
UART
   ↓
EnvCity
   ↓
Execução das tarefas
   ↓
Aplicação do modo recebido