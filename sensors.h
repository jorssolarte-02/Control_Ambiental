#ifndef SENSORS_H
#define SENSORS_H

#include "config.h"
#include <SPI.h>
#include <MFRC522.h>

extern MFRC522 rfid;

inline void inicializarSensores() {
  pinMode(PIN_FUEGO, INPUT);
  pinMode(PIN_SENSOR_PUERTA, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  
  SPI.begin();
  rfid.PCD_Init();
}

inline bool detectarFuego() {
  return (digitalRead(PIN_FUEGO) == LOW);
}

inline bool estaPuertaAbierta() {
  return (digitalRead(PIN_SENSOR_PUERTA) == HIGH);
}

inline float leerTemperatura() {
  return 24.0f;
}

inline float leerHumedad() {
  return 50.0f;
}

#endif