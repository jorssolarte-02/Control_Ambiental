#include "config.h"
#include "sensors.h"
#include "inputs.h"
#include "tasks.h"
#include <LiquidCrystal.h>
#include <Servo.h>

EstadoSistema estadoActual = ESTADO_IDLE;
size_t contadorIntentos = ZERO;
size_t tiempoConteoRegresivo = ZERO;

char keys[FILAS][COLUMNAS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte pinesFilas[FILAS] = {A4, A5, DOS, TRES}; 
byte pinesColumnas[COLUMNAS] = {CUATRO, CINCO, SEIS, SIETE};

Keypad teclado = Keypad(makeKeymap(keys), pinesFilas, pinesColumnas, FILAS, COLUMNAS);
LiquidCrystal lcd(PIN_LCD_RS, PIN_LCD_EN, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
Servo pestilloInteligente;
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);

char claveMaestra[CINCO] = "1234"; 
char ultimaClave[CINCO] = "0000";
size_t usosClaveActual = ZERO;

char bufferClave[CINCO] = "";
size_t indiceBuffer = ZERO;

void cbAmbiental() {
  lcd.setCursor(ZERO, UNO);
  if (detectarFuego()) { 
    lcd.print("ALERTA: FUEGO!  ");
    estadoActual = ESTADO_ALR;
    return;
  }

  lcd.print("T:");
  lcd.print((int)leerTemperatura());
  lcd.print("C H:");
  lcd.print((int)leerHumedad());
  lcd.print("% ");
}

void cbConteo() {
  if (tiempoConteoRegresivo > ZERO) {
    tiempoConteoRegresivo--;
    lcd.setCursor(DIEZ, ZERO);
    lcd.print("T-");
    lcd.print(tiempoConteoRegresivo);
    lcd.print(" ");
  } else {
    if (estadoActual == ESTADO_OPEN || estadoActual == ESTADO_ERR || estadoActual == ESTADO_ALR) {
      estadoActual = ESTADO_IDLE;
    }
  }
}

void cbAlarmaVisualSonora() {
  if (estadoActual == ESTADO_ALR) {
    digitalWrite(PIN_BUZZER, !digitalRead(PIN_BUZZER));
  } else {
    digitalWrite(PIN_BUZZER, LOW);
  }
}

AsyncTask tareaConfortAmbiental(1000, true, cbAmbiental); 
AsyncTask tareaConteoRegresivo(1000, true, cbConteo);
AsyncTask tareaControlAlarma(250, true, cbAlarmaVisualSonora);

void setup() {
  lcd.begin(16, 2);
  inicializarSensores();
  pestilloInteligente.attach(PIN_SERVO);
  pestilloInteligente.write(ZERO);
  
  tareaConfortAmbiental.Start();
  tareaConteoRegresivo.Start();
  tareaControlAlarma.Start();
  
  lcd.setCursor(ZERO, ZERO);
  lcd.print("SISTEMA CONTROL");
}

void loop() {
  tareaConfortAmbiental.Update();
  tareaConteoRegresivo.Update();
  tareaControlAlarma.Update();

  switch (estadoActual) {
    
    case ESTADO_IDLE:
      lcd.setCursor(ZERO, ZERO);
      lcd.print("IDLE: Ingrese Clv");
      
      char key = teclado.getKey();
      if (key) {
        if (key == '#') { 
          bufferClave[indiceBuffer] = '\0';
          
          bool claveCorrecta = true;
          for (size_t i = LONGITUD_CLAVE; i > ZERO; i--) {
            if (bufferClave[i - UNO] != claveMaestra[i - UNO]) {
              claveCorrecta = false;
            }
          }
          
          if (claveCorrecta && usosClaveActual < USOS_MAX_CLAVE) {
            estadoActual = ESTADO_OPEN;
            usosClaveActual++;
            contadorIntentos = ZERO;
            tiempoConteoRegresivo = DIEZ; 
          } else {
            contadorIntentos++;
            if (contadorIntentos >= CONT_MAX_INTENTOS) {
              estadoActual = ESTADO_ALR;
              tiempoConteoRegresivo = DIEZ * DOS; 
            } else {
              estadoActual = ESTADO_ERR;
              tiempoConteoRegresivo = CINCO;
            }
          }
          
          for (size_t i = LONGITUD_CLAVE; i > ZERO; i--) {
            bufferClave[i - UNO] = '\0';
          }
          indiceBuffer = ZERO;
        } 
        else if (key == '*') { 
          indiceBuffer = ZERO;
        }
        else if (indiceBuffer < LONGITUD_CLAVE) {
          bufferClave[indiceBuffer] = key;
          indiceBuffer++;
          lcd.setCursor(ZERO, ZERO);
          lcd.print("Clave: ");
        
          for (size_t i = indiceBuffer; i > ZERO; i--) {
             lcd.print("*");
          }
        }
      }
      break;

    case ESTADO_OPEN:
      lcd.setCursor(ZERO, ZERO);
      lcd.print("OPEN: ACCESO   "); 
      pestilloInteligente.write(90); 
      break;

    case ESTADO_ERR:
      lcd.setCursor(ZERO, ZERO);
      lcd.print("ERR: CLAVE INC "); 
      pestilloInteligente.write(ZERO);
      break;

    case ESTADO_ALR:
      lcd.setCursor(ZERO, ZERO);
      lcd.print("ALR: BLOQUEO   "); 
      pestilloInteligente.write(ZERO);
      break;
  }
}