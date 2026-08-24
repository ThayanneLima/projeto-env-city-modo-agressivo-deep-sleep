#ifndef SYSTEM_MANAGER_H
#define SYSTEM_MANAGER_H

#include <Arduino.h>
#include <esp_timer.h>
#include <Adafruit_INA219.h>
#include <lmic.h>
#include "BatteryManager.h"

// ==========================================
// IDs numéricos dos modos de energia
// Incluídos como último byte do payload LoRaWAN.
// ==========================================
static constexpr uint8_t MODE_ID_ACTIVE      = 0;
static constexpr uint8_t MODE_ID_MODEM_SLEEP = 1;
static constexpr uint8_t MODE_ID_LIGHT_SLEEP = 2;
static constexpr uint8_t MODE_ID_DEEP_SLEEP  = 3;
//static constexpr uint8_t MODE_ID_HIBERNATION = 4;

// ==========================================
// Estrutura com todos os dados do ciclo de medição
// ==========================================
struct SensorData {
  
  // Dados do INA219 (bateria)
  uint16_t tensao_mV         = 0;    // Tensão da bateria em mV
  int16_t  corrente_x10mA    = 0;    // Corrente mA * 10
  uint16_t potencia_mW       = 0;    // Potência instantânea em mW
  uint32_t energia_mWh       = 0;    // Energia acumulada em mWh

  // Dados do framework de energia
  uint8_t  modo_energia      = 0;    // 0=Active,1=ModemSleep,2=LightSleep,3=DeepSleep,4=Hibernation

};

// ==========================================
// Orquestrador principal do sistema
// ==========================================
class SystemManager {
 public:
  SystemManager(Adafruit_INA219& ina219,
               // Adafruit_BMP280& bmp280,
                BatteryManager&  battery_manager)
      : ina219_(ina219),
        //bmp280_(bmp280),
        battery_manager_(battery_manager) {}

  // Marca o instante inicial para o cálculo de integração de energia.
  // Usa esp_timer_get_time() (microssegundos desde o boot) porque ele
  // continua contando durante LightSleep/ModemSleep, ao contrário de millis().
  void init() {
    ultimo_time_us_ = esp_timer_get_time();
  }

  // Acessores para persistir/restaurar o estado da integracao entre
  // reinicios de DeepSleep (via RTC_DATA_ATTR no main.cpp).
  uint32_t get_energia_mWh() const     { return energia_mWh_acumulada_; }
  void     set_energia_mWh(uint32_t v) { energia_mWh_acumulada_ = v; }
  int64_t  get_ultimo_time_us() const  { return ultimo_time_us_; }
  void     set_ultimo_time_us(int64_t v) { ultimo_time_us_ = v; }

  // Inicializa o BMP280 no endereço I2C padrão 0x76.
  // Retorna false se o sensor não for encontrado.
  /*
  bool init_bmp280() {
    return bmp280_.begin(0x76);
  }*/

  // Lê INA219, BMP280 e bateria; preenche a estrutura SensorData completa.
  void read_sensors(SensorData& data) {
    // --- INA219: tensão, corrente, potência e energia acumulada ---
    float bus_voltage_V   = ina219_.getBusVoltage_V();
    float shunt_voltage_V = ina219_.getShuntVoltage_mV() / 1000.0f;
    float load_voltage_V  = bus_voltage_V + shunt_voltage_V;  // Tensão real da bateria (V+)
    float current_mA      = ina219_.getCurrent_mA();
    float power_mW        = ina219_.getPower_mW();

    if (power_mW < 0.0f) {
      power_mW = 0.0f;
    }

    data.tensao_mV      = (uint16_t)roundf(load_voltage_V * 1000.0f);
    data.corrente_x10mA = (int16_t)roundf(current_mA * 10.0f);
    data.potencia_mW    = (uint16_t)roundf(power_mW);

    // Integração de energia: E(mWh) += P(mW) × Δt(h)
    // Usa esp_timer_get_time() (microssegundos monotônicos) que segue contando
    // durante LightSleep/ModemSleep — assim a integração cobre o tempo dormindo,
    // e não apenas os ~68 ms acordados por amostra.
    int64_t agora_us = esp_timer_get_time();
    int64_t delta_us = agora_us - ultimo_time_us_;
    if (delta_us < 0) delta_us = 0;
    ultimo_time_us_ = agora_us;
    float    delta_h = (float)delta_us / 3600000000.0f;
    energia_mWh_acumulada_ += (uint32_t)roundf(power_mW * delta_h);
    data.energia_mWh = energia_mWh_acumulada_;

    // --- BMP280: temperatura e pressão atmosférica ---
    /*
    float temp_C   = bmp280_.readTemperature();
    float pres_hPa = bmp280_.readPressure() / 100.0f;   // Pa → hPa
    data.temperatura_c100 = (int16_t)roundf(temp_C   * 100.0f);
    data.pressao_hPa10    = (uint16_t)roundf(pres_hPa * 10.0f);
    */
  }

  // Monta o payload compacto de 15 bytes e envia via LoRaWAN.
  //
  // Estrutura do payload (big-endian):
  //  [0..1]   temperatura_c100   int16   °C × 100
  //  [2..3]   pressao_hPa10      uint16  hPa × 10
  //  [4..5]   tensao_mV          uint16  mV
  //  [6..7]   corrente_x10mA     int16   mA × 10
  //  [8..9]   potencia_mW        uint16  mW
  //  [10..13] energia_mWh        uint32  mWh
  //  [14]     modo_energia       uint8   0–4
  void send_data(const SensorData& data, uint8_t port) {
    uint8_t payload[5];

    // Tensão da bateria (uint16)
    payload[0]  = (uint8_t)(data.tensao_mV >> 8);
    payload[1]  = (uint8_t)(data.tensao_mV & 0xFF);

    // Corrente da bateria (int16)
    payload[2]  = (uint8_t)((uint16_t)data.corrente_x10mA >> 8);
    payload[3]  = (uint8_t)((uint16_t)data.corrente_x10mA & 0xFF);

    // Potência da bateria (uint16)
    //payload[4]  = (uint8_t)(data.potencia_mW >> 8);
    //payload[5]  = (uint8_t)(data.potencia_mW & 0xFF);

    // Energia acumulada (uint32)
    /*
    payload[4] = (uint8_t)(data.energia_mWh >> 24);
    payload[5] = (uint8_t)((data.energia_mWh >> 16) & 0xFF);
    payload[6] = (uint8_t)((data.energia_mWh >>  8) & 0xFF);
    payload[7] = (uint8_t)(data.energia_mWh & 0xFF);
    */
    // Modo de energia atual (uint8)
    payload[4] = data.modo_energia;

     // Temperatura (int16)
    /*
    payload[11]  = (uint8_t)((uint16_t)data.temperatura_c100 >> 8);
    payload[12]  = (uint8_t)((uint16_t)data.temperatura_c100 & 0xFF);

    // Pressão (uint16)
    payload[13]  = (uint8_t)(data.pressao_hPa10 >> 8);
    payload[14]  = (uint8_t)(data.pressao_hPa10 & 0xFF);
    */

    LMIC_setTxData2(port, payload, sizeof(payload), 0);
  }

  // Seleciona o modo de energia lendo a tensão da bateria diretamente,
  // grava o ID numérico em data.modo_energia e retorna o modo polimórfico.
  PowerMode& update_mode(SensorData& data) {
    PowerMode& mode = battery_manager_.select_mode();

    // Mapeia o nome do modo para o ID numérico do payload.
    const char* nome = mode.name();
    if      (strcmp(nome, "Ativo")       == 0) { data.modo_energia = MODE_ID_ACTIVE;      }
    else if (strcmp(nome, "ModemSleep")  == 0) { data.modo_energia = MODE_ID_MODEM_SLEEP; }
    else if (strcmp(nome, "LightSleep")  == 0) { data.modo_energia = MODE_ID_LIGHT_SLEEP; }
    else if (strcmp(nome, "DeepSleep")   == 0) { data.modo_energia = MODE_ID_DEEP_SLEEP;  }
    else                                         { data.modo_energia = MODE_ID_DEEP_SLEEP; }

    return mode;
  }

 private:
  Adafruit_INA219& ina219_;
  //Adafruit_BMP280& bmp280_;
  BatteryManager&  battery_manager_;
  uint32_t         energia_mWh_acumulada_ = 0;
  int64_t          ultimo_time_us_        = 0;
};

#endif // SYSTEM_MANAGER_H
