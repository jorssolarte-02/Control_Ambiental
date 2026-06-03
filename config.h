#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

const size_t ZERO    = 0;
const size_t UNO     = 1;
const size_t DOS     = 2;
const size_t TRES    = 3;
const size_t CUATRO  = 4;
const size_t CINCO   = 5;
const size_t SEIS    = 6;
const size_t SIETE   = 7;
const size_t OCHO    = 8;
const size_t NUEVE   = 9;
const size_t DIEZ    = 10;

const size_t CONT_MAX_INTENTOS = TRES;    
const size_t USOS_MAX_CLAVE    = CUATRO;  
const size_t LONGITUD_CLAVE    = CUATRO;  

const uint8_t PIN_LCD_RS = DOS;
const uint8_t PIN_LCD_EN = TRES;
const uint8_t PIN_LCD_D4 = CUATRO;
const uint8_t PIN_LCD_D5 = CINCO;
const uint8_t PIN_LCD_D6 = SEIS;
const uint8_t PIN_LCD_D7 = SIETE;

const uint8_t PIN_SERVO         = OCHO;
const uint8_t PIN_BUZZER        = NUEVE;
const uint8_t PIN_RFID_SS       = DIEZ;
const uint8_t PIN_RFID_RST      = A0;
const uint8_t PIN_DHT           = A1;
const uint8_t PIN_FUEGO          = A2;
const uint8_t PIN_SENSOR_PUERTA = A3;

enum RolEmpresa {
  ROL_SEGURIDAD,
  ROL_OPERARIO,
  ROL_COORDINADOR,
  ROL_GERENTE
};

enum EstadoSistema {
  ESTADO_IDLE,
  ESTADO_ERR,
  ESTADO_OPEN,
  ESTADO_ALR
};

#endif