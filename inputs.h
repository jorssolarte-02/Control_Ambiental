#ifndef INPUTS_H
#define INPUTS_H

#include "config.h"
#include <Keypad.h>

const byte FILAS = CUATRO;
const byte COLUMNAS = CUATRO;

extern char keys[FILAS][COLUMNAS];
extern byte pinesFilas[FILAS];
extern byte pinesColumnas[COLUMNAS];
extern Keypad teclado;

#endif