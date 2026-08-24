# EnvCity com Gerenciamento de Energia e modo Deep-sleep agressivo 

## Sobre o projeto

Este repositório contém uma adaptação do firmware da plataforma EnvCity

A EnvCity é uma plataforma embarcada destinada ao monitoramento da qualidade do ar, baseada no microcontrolador ESP32-S3 e equipada com sensores ambientais, sensores de gases, armazenamento local e comunicação LoRaWAN. Nesta versão, foi adicionada uma interface de gerenciamento de modos de economia de energia para possibilitar a seleção externa dos modos por meio da tensão da bateria. 

## Objetivo

O objetivo desta implementação é permitir que a plataforma EnvCity receba de uma unidade externa a indicação do modo de operação que deverá ser utilizado após a conclusão das tarefas da aplicação.


O fluxo simplificado é:

```text
Bateria
   ↓
INA219
   ↓
SystemManager
   ↓
Seleção do modo de energia
   ↓
EnvCity
   ↓
Execução das tarefas
   ↓
Aplicação do modo recebido