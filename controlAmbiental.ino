/*********************************************************************
 * SISTEMA DE ACCESO AVANZADO - RELOJ INTERNO PERSISTENTE (EEPROM)
 * REFACTORIZADO CON AsyncTaskLib
 * 
 * Cambios principales:
 * - Eliminada clase Timer propietaria y variables millis() manuales.
 * - Migrados todos los timeouts, delays entre estados, cooldowns,
 *   cadencias de sensores y parpadeos de LED a AsyncTaskLib.
 * - Sub-estados artificiales (ST_CONFIG_DELAY, ST_RFID_BUZZER, etc.)
 *   eliminados; sus comportamientos gestionados por tareas asíncronas.
 * - Conservada máquina de estados StateMachineLib para lógica principal.
 * - Conservados: RFID, EEPROM, Serial, LCD, sensores, servos.
 * - Sin delays() bloqueantes.
 *********************************************************************/

#include <Servo.h>
#include <AsyncTaskLib.h>   ///< Librería de tareas asíncronas no bloqueantes

#define PIN_SERVO       10
#define PIN_HALL        A7
#define PIN_MICROFONO   A2

#define TIEMPO_MON_PUERTAS    2000   // 2 seg en MON PUERTAS
#define TIEMPO_MON_AMB_A_PTA  5000   // 5 seg en MON AMBIENTAL antes de saltar

#include "StateMachineLib.h"
#include <Keypad.h>
#include <LiquidCrystal.h>
#include <SPI.h>
#include <MFRC522.h>
#include <EEPROM.h>
#include <string.h>
#include <math.h>

#define PIN_AZUL        30  
#define PIN_VERDE       6  
#define PIN_ROJO        13  
#define PIN_TEMP        A0
#define PIN_LUZ         A4 
#define PIN_BTN_CONFIG  8
#define PIN_BUZZER      7

#define LCD_RS          12
#define LCD_EN          11
#define LCD_D4          5
#define LCD_D5          4
#define LCD_D6          3
#define LCD_D7          2

#define RFID_SS_PIN     53  
#define RFID_RST_PIN    9   

#define LONG_CONTRA     4
#define TIEMPO_BLOQUEO  7000

#define LED_RED_ON_TIME  300  
#define LED_RED_OFF_TIME 700  

#define ALARM_RED_ON     100  
#define ALARM_RED_OFF    200  

#define CADENCIA_TEMP   500
#define CADENCIA_LUZ    500   
#define FILTRO_SIZE     12
#define MAX_CARDS       10
#define USER_NAME_LEN   16
#define RFID_UID_LEN    4

struct RolData {
  char nombreRol[16];
  uint8_t entryHour, entryMinute;
  uint8_t exitHour, exitMinute;
};

struct CardData {
  byte uid[RFID_UID_LEN];
  char userName[USER_NAME_LEN];
  char password[LONG_CONTRA + 1]; 
  uint8_t rolID;                  
  bool isActive;
};

#define EEPROM_ADDR_ROLES_BASE  0
#define EEPROM_ADDR_CLOCK       (3 * sizeof(RolData))
#define EEPROM_ADDR_COUNT       (EEPROM_ADDR_CLOCK + 2)
#define EEPROM_ADDR_SIGNATURE   (EEPROM_ADDR_COUNT + 1)
#define EEPROM_BASE_ENTRY       (EEPROM_ADDR_SIGNATURE + 1)
#define EEPROM_MAGIC_SIGNATURE  0xA5
#define ENTRY_SIZE              sizeof(CardData)

#define COOLDOWN_MS 2000  // 2 segundos de pausa entre alarmas

// ===================================================================
// ENUM DE ESTADOS (declaración anticipada para AsyncTasks)
// ===================================================================
enum State { 
  ST_CONFIG = 0, 
  ST_INICIO, 
  ST_BLOQUEO, 
  ST_MONITOR, 
  ST_MONITOR_PUERTAS, 
  ST_ALARMA, 
  ST_GESTION
};

// ===================================================================
// FORWARD DECLARATIONS DE FUNCIONES Y VARIABLES GLOBALES
// ===================================================================
void iniciarConfiguracionSerial();
float leerTemperaturaFiltrada();
void apagarLEDs();
void onEnterConfig();
void onLeaveConfig();
void onEnterInicio();
void onEnterBloqueo();
void onLeaveBloqueo();
void onEnterMonitor();
void onLeaveMonitor();
void onEnterMonitorPuertas();
void onLeaveMonitorPuertas();
void onEnterAlarma();
void onLeaveAlarma();
void onEnterUmbral();
void onLeaveUmbral();

// Variables globales compartidas con AsyncTasks
extern bool monitorDesdeInicio;
extern bool alarmaCooldown;
extern bool alarmaCooldownPuertas;
extern uint8_t alarmaContador;
extern uint8_t alarmaContadorPuertas;
extern State estadoPrevioAlarma;
extern bool gestionParaMonitorPuertas;
extern float tempActual;
extern int rawLuzActual;
extern int porcentajeLuz;
extern int rawHallActual;
extern int rawMicroActual;
extern bool ledState;
extern bool botonConfigPulsado;
extern bool configEsperandoRFID;
extern enum ConfigStep { STEP_SET_CLOCK, STEP_ROLE_NAME, STEP_ROLE_ENTRY, STEP_ROLE_EXIT, STEP_WAIT_RFID, STEP_USER, STEP_ASSIGN_ROLE } configStep;
extern bool eepromYaEvaluada;
extern int idxConfigTeclado;
extern char configBufferTeclado[4];
extern bool gestionListaParaSalir;
extern bool transicionGestionAInicio;
extern bool transicionAConfig;
extern bool forzarBloqueo;
extern bool accesoConcedido;
extern bool configRFIDValido;
extern uint8_t rolConfigActual;
extern char serialBuffer[64];
extern int serialIdx;
extern CardData configCardTemporal;
extern float umbralHall;
extern float umbralMicro;
extern float umbralTemp;
extern int umbralLuz;
extern bool umbralEsperandoTemp;
extern int idxUmbralTeclado;
extern char umbralBuffer[8];
extern bool sistemaIniciado;

// Forward declarations de AsyncTasks (para referencias cruzadas)
extern AsyncTask tareaRfidBuzzerOff;
extern AsyncTask tareaMsgConfigDelay;
extern AsyncTask tareaFormatDelay;

// ===================================================================
// VARIABLES GLOBALES DEL SISTEMA
// ===================================================================
bool monitorDesdeInicio = false; 
bool sistemaIniciado = false;
unsigned long clockStartMillis = 0;

StateMachine stateMachine(7, 20);
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);  

uint8_t clockStartHour = 0;
uint8_t clockStartMinute = 0;
uint8_t clockCurrentHour = 0;
uint8_t clockCurrentMinute = 0;
bool clockInitialized = false;

Servo servoPuerta;

float umbralHall   = 450.0;
float umbralMicro  = 10.0;
int   rawHallActual  = 0;
int   rawMicroActual = 0;

uint8_t alarmaContadorPuertas = 0;
bool    alarmaCooldownPuertas = false;

State estadoPrevioAlarma = ST_MONITOR;
bool  gestionParaMonitorPuertas = false;

const byte ROWS = 4, COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'}, {'4','5','6','B'},
  {'7','8','9','C'}, {'*','0','#','D'}
};
byte rowPins[ROWS] = {33, 35, 37, 39};
byte colPins[COLS] = {41, 43, 45, 47};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

char globalContra[LONG_CONTRA + 1] = "542C";
char ingresado[LONG_CONTRA + 1];
int idxInput = 0;
bool ledState = false;

bool forzarBloqueo = false, accesoConcedido = false, configRFIDValido = false, configEsperandoRFID = false;
CardData configCardTemporal;
bool transicionAConfig = false, botonConfigPulsado = false;

bool gestionListaParaSalir = false;
bool transicionGestionAInicio = false;

int rawBuffer[FILTRO_SIZE] = {0};
int bufIdx = 0;
float tempActual = 24.0;
int porcentajeLuz = 0;
int rawLuzActual = 1023;

RolData listaRoles[3]; 
uint8_t rolConfigActual = 0;
char configBufferTeclado[4]; 
int idxConfigTeclado = 0;
bool eepromYaEvaluada = false; 
char serialBuffer[64];
int serialIdx = 0;

uint8_t alarmaContador = 0;
bool alarmaCooldown = false;
bool alarmaAMonitor = false;
bool alarmaAGestion = false;

float umbralTemp = 24.0;
int   umbralLuz  = 400;

char   umbralBuffer[8];
int    idxUmbralTeclado = 0;
bool   umbralEsperandoTemp = true;

ConfigStep configStep = STEP_SET_CLOCK;

// ===================================================================
// ASYNC TASKS - Tareas asíncronas que reemplazan timers manuales
// ===================================================================

/**
 * @brief Tarea de inicialización del sistema.
 * @details Espera 500ms tras el setup antes de procesar el loop principal.
 * Reemplaza: startupTimer.
 */
AsyncTask tareaInicioSistema(500, false, []() {
  sistemaIniciado = true;
});

/**
 * @brief Transición automática Monitor Ambiental -> Monitor Puertas.
 * @details Se activa en onEnterMonitor. Tras 5000ms cambia de estado.
 * Reemplaza: monitorTimer en ST_MONITOR.
 */
AsyncTask tareaMonAmbToPta(5000, false, []() {
  stateMachine.SetState((uint8_t)ST_MONITOR_PUERTAS, false, true);
});

/**
 * @brief Transición automática Monitor Puertas -> Monitor Ambiental.
 * @details Se activa en onEnterMonitorPuertas. Tras 2000ms cambia de estado.
 * Reemplaza: monitorTimer en ST_MONITOR_PUERTAS.
 */
AsyncTask tareaMonPtaToAmb(2000, false, []() {
  stateMachine.SetState((uint8_t)ST_MONITOR, false, true);
});

/**
 * @brief Cooldown post-alarma ambiental.
 * @details Se activa en onLeaveAlarma cuando el origen fue ST_MONITOR.
 * Reemplaza: cooldownTimer.
 */
AsyncTask tareaCooldownAmb(2000, false, []() {
  alarmaCooldown = false;
});

/**
 * @brief Cooldown post-alarma puertas.
 * @details Se activa en onLeaveAlarma cuando el origen fue ST_MONITOR_PUERTAS.
 * Reemplaza: cooldownTimerPuertas.
 */
AsyncTask tareaCooldownPta(2000, false, []() {
  alarmaCooldownPuertas = false;
});

/**
 * @brief Timeout de salida automática del estado BLOQUEO.
 * @details Se activa en onEnterBloqueo. Tras 7000ms retorna a ST_INICIO.
 * Reemplaza: bloqueoTimer.
 */
AsyncTask tareaSalirBloqueo(7000, false, []() {
  stateMachine.SetState((uint8_t)ST_INICIO, false, true);
});

/**
 * @brief Timeout de duración mínima de la alarma y decisión de ruta posterior.
 * @details Se activa en onEnterAlarma. Tras 3000ms decide si volver al monitor
 * o pasar a ST_GESTION según el contador de ciclos.
 * Reemplaza: alarmaTimer + condNormalizarAlarma + condIrAUmbral.
 */
AsyncTask tareaFinAlarma(3000, false, []() {
  if (estadoPrevioAlarma == ST_MONITOR) {
    if (alarmaContador >= 3) {
      gestionParaMonitorPuertas = false;
      alarmaAGestion = true;
    } else {
      alarmaAMonitor = true;
    }
  } else {
    if (alarmaContadorPuertas >= 3) {
      gestionParaMonitorPuertas = true;
      alarmaAGestion = true;
    } else {
      alarmaAMonitor = true;
    }
  }
});

/**
 * @brief Cadencia de lectura del sensor de temperatura.
 * @details Ejecuta lectura filtrada cada 500ms y actualiza LCD si está en ST_MONITOR.
 * Reemplaza: tempTimer + tareaTemperatura().
 */
AsyncTask tareaLeerTemperatura(500, true, []() {
  tempActual = leerTemperaturaFiltrada();
  if ((State)stateMachine.GetState() == ST_MONITOR) {
    lcd.setCursor(0, 1);
    lcd.print("T:");
    if (tempActual == -999.0) {
      lcd.print("ERR  ");
    } else {
      lcd.print(tempActual, 1);
      lcd.write(223);
      lcd.print("C  ");
    }
  }
});

/**
 * @brief Cadencia de lectura del sensor de luz.
 * @details Ejecuta lectura cada 500ms y actualiza LCD si está en ST_MONITOR.
 * Reemplaza: luzTimer + tareaLuz().
 */
AsyncTask tareaLeerLuz(500, true, []() {
  rawLuzActual = analogRead(PIN_LUZ);
  porcentajeLuz = constrain(map(rawLuzActual, 950, 400, 0, 100), 0, 100);
  if ((State)stateMachine.GetState() == ST_MONITOR) {
    lcd.setCursor(9, 1);
    lcd.print("L:");
    lcd.print(porcentajeLuz);
    lcd.print("%   ");
  }
});

/**
 * @brief Cadencia de lectura de sensores de puerta (Hall + Micrófono).
 * @details Ejecuta lectura cada 500ms y actualiza LCD si está en ST_MONITOR_PUERTAS.
 * Reemplaza: lastRead manual con millis() en tareaSensoresPuerta().
 */
AsyncTask tareaLeerSensoresPuerta(500, true, []() {
  State s = (State)stateMachine.GetState();
  if (s != ST_MONITOR_PUERTAS && s != ST_ALARMA) return;
  rawHallActual  = analogRead(PIN_HALL);
  rawMicroActual = analogRead(PIN_MICROFONO);
  if (s == ST_MONITOR_PUERTAS) {
    lcd.setCursor(0, 1);
    lcd.print("H:");
    lcd.print(constrain(rawHallActual, 0, 999));
    lcd.print(" M:");
    lcd.print(constrain(rawMicroActual, 0, 999));
    lcd.print("   ");
  }
});

/**
 * @brief Parpadeo no bloqueante del LED rojo.
 * @details Auto-reset con intervalo dinámico según estado (BLOQUEO o ALARMA).
 * Reemplaza: blinkTimer + tareaTemporizadoresLED() para LEDs.
 */
AsyncTask tareaBlinkLED(100, true, []() {
  State est = (State)stateMachine.GetState();
  if (est != ST_BLOQUEO && est != ST_ALARMA) return;

  ledState = !ledState;
  digitalWrite(PIN_ROJO, ledState ? HIGH : LOW);

  if (est == ST_BLOQUEO) {
    tareaBlinkLED.Interval = ledState ? LED_RED_ON_TIME : LED_RED_OFF_TIME;
  } else if (est == ST_ALARMA) {
    tareaBlinkLED.Interval = ledState ? ALARM_RED_ON : ALARM_RED_OFF;
  }
});

/**
 * @brief Actualización periódica de la cuenta regresiva en LCD durante BLOQUEO.
 * @details Cada 1000ms refresca los segundos restantes usando tareaSalirBloqueo.
 * Reemplaza: fragmento de tareaTemporizadoresLED() para cuenta regresiva.
 */
AsyncTask tareaCuentaRegresivaBloqueo(1000, true, []() {
  unsigned long restanteMs = tareaSalirBloqueo.GetRemainingTime();
  int restante = (int)(restanteMs / 1000) + 1;
  restante = constrain(restante, 0, 7);
  lcd.setCursor(0, 1);
  lcd.print("Espere ");
  lcd.print(restante);
  lcd.print(" seg...  ");
});

/**
 * @brief Debounce no bloqueante del botón de configuración.
 * @details Se inicia al detectar flanco descendente. Tras 300ms confirma si sigue presionado.
 * Reemplaza: botonConfigTimer.
 */
AsyncTask tareaDebounceConfig(300, false, []() {
  if (digitalRead(PIN_BTN_CONFIG) == LOW) {
    botonConfigPulsado = true;
  }
});

/**
 * @brief Delay no bloqueante para mensaje "TARJETA GUARDADA" en configuración.
 * @details Tras 1200ms actualiza LCD y habilita espera de nueva tarjeta.
 * Reemplaza: configDelayTimer + ST_CONFIG_MSG_DELAY.
 */
AsyncTask tareaMsgConfigDelay(1200, false, []() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("ACERQUE OTRA...");
  configStep = STEP_WAIT_RFID;
  configEsperandoRFID = true;
});

/**
 * @brief Delay no bloqueante post-formateo de EEPROM.
 * @details Tras 1500ms resetea flags de configuración y reinicia menú serial.
 * Reemplaza: configDelayTimer + ST_CONFIG_FORMAT_DELAY.
 */
AsyncTask tareaFormatDelay(1500, false, []() {
  eepromYaEvaluada = false;
  idxConfigTeclado = 0;
  memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("CONFIGURANDO");
  lcd.setCursor(0, 1);
  lcd.print("ROLES Y RELOJ");
  iniciarConfiguracionSerial();
});

/**
 * @brief Fase OFF del buzzer en acceso RFID concedido.
 * @details Mantiene buzzer inactivo 1300ms.
 * Reemplaza: rfidBuzzerTimer (fase OFF).
 * Declarada ANTES de tareaRfidBuzzerOn para estar en scope.
 */
AsyncTask tareaRfidBuzzerOff(1300, false, []() {
  // Finaliza secuencia de buzzer; transición de estado gestionada por tareaRfidToMonitor
});

/**
 * @brief Fase ON del buzzer en acceso RFID concedido.
 * @details Mantiene buzzer activo 200ms y luego inicia fase OFF.
 * Reemplaza: rfidBuzzerTimer (fase ON).
 */
AsyncTask tareaRfidBuzzerOn(200, false, []() {
  digitalWrite(PIN_BUZZER, LOW);
  tareaRfidBuzzerOff.Start();
});

/**
 * @brief Delay no bloqueante para transición RFID -> Monitor tras acceso concedido.
 * @details Tras 1500ms (200ms buzzer ON + 1300ms OFF) cambia a ST_MONITOR.
 * Reemplaza: ST_RFID_BUZZER como sub-estado artificial.
 */
AsyncTask tareaRfidToMonitor(1500, false, []() {
  monitorDesdeInicio = true;
  stateMachine.SetState((uint8_t)ST_MONITOR, false, true);
});

// ===================================================================
// FUNCIONES DEL SISTEMA
// ===================================================================

// ===== STEINHART-HART =====
float rawToCelsius(int raw) {
  if(raw <= 5 || raw >= 1020) return -999.0; 
  float r_ntc = 10000.0 * ((float)raw / (1023.0 - (float)raw));
  float tempK = 1.0 / (log(r_ntc / 10000.0) / 3950.0 + 1.0 / 298.15);
  return tempK - 273.15;
}

float leerTemperaturaFiltrada() {
  int raw = analogRead(PIN_TEMP);
  rawBuffer[bufIdx] = raw;
  bufIdx = (bufIdx + 1) % FILTRO_SIZE;
  long suma = 0;
  for(int i = 0; i < FILTRO_SIZE; i++) suma += rawBuffer[i];
  int rawProm = suma / FILTRO_SIZE;
  float temp = rawToCelsius(rawProm);
  if(temp < -20.0 || temp > 90.0) return tempActual; 
  return temp;
}

// ===== RELOJ =====
void actualizarRelojInterno() {
  if (!clockInitialized) return;
  unsigned long elapsed = millis() - clockStartMillis;
  unsigned long minutosTranscurridos = elapsed / 60000UL;
  unsigned long totalMin = (clockStartHour * 60UL) + clockStartMinute + minutosTranscurridos;
  clockCurrentHour = (totalMin / 60) % 24;
  clockCurrentMinute = totalMin % 60;
}

// ===== EEPROM =====
void eepromGuardarReloyFirma() {
  EEPROM.update(EEPROM_ADDR_CLOCK, clockStartHour);
  EEPROM.update(EEPROM_ADDR_CLOCK + 1, clockStartMinute);
  EEPROM.update(EEPROM_ADDR_SIGNATURE, EEPROM_MAGIC_SIGNATURE);
  Serial.println("[EEPROM] ✓ Reloj y firma guardados.");
}

void eepromCargarSistema() {
  clockStartHour = EEPROM.read(EEPROM_ADDR_CLOCK);
  clockStartMinute = EEPROM.read(EEPROM_ADDR_CLOCK + 1);
  byte firma = EEPROM.read(EEPROM_ADDR_SIGNATURE);
  if (firma == EEPROM_MAGIC_SIGNATURE) {
    clockCurrentHour = clockStartHour;
    clockCurrentMinute = clockStartMinute;
    clockStartMillis = millis(); // Reemplaza clockTimer.start()
    clockInitialized = true;
    Serial.print("⏰ Reloj restaurado: ");
    if (clockCurrentHour < 10) Serial.print("0");
    Serial.print(clockCurrentHour); Serial.print(":");
    if (clockCurrentMinute < 10) Serial.print("0");
    Serial.println(clockCurrentMinute);
  } else {
    clockInitialized = false;
    Serial.println("⚠️ EEPROM nueva o borrada. Configure la hora en ST_CONFIG.");
  }
  byte* ptrRoles = (byte*)&listaRoles;
  for (size_t i = 0; i < sizeof(listaRoles); i++) ptrRoles[i] = EEPROM.read(EEPROM_ADDR_ROLES_BASE + i);
  uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
  if (count > MAX_CARDS) EEPROM.update(EEPROM_ADDR_COUNT, 0);
  Serial.println("[EEPROM] ✓ Roles y contador restaurados.");
}

void eepromGuardarTodosLosRoles() {
  byte* ptr = (byte*)&listaRoles;
  for(size_t i = 0; i < sizeof(listaRoles); i++) EEPROM.update(EEPROM_ADDR_ROLES_BASE + i, ptr[i]);
  Serial.println("[EEPROM] ✓ Roles respaldados.");
}

void eepromWriteCard(int index, const CardData* data) {
  int addr = EEPROM_BASE_ENTRY + (index * ENTRY_SIZE);
  const byte* ptr = (const byte*)data;
  for(size_t i = 0; i < ENTRY_SIZE; i++) EEPROM.update(addr + i, ptr[i]);
}

void eepromReadCard(int index, CardData* data) {
  int addr = EEPROM_BASE_ENTRY + (index * ENTRY_SIZE);
  byte* ptr = (byte*)data;
  for(size_t i = 0; i < ENTRY_SIZE; i++) ptr[i] = EEPROM.read(addr + i);
}

int eepromFindCardByUID(byte* uid) {
  uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
  for(int i = 0; i < count && i < MAX_CARDS; i++) {
    CardData card;
    eepromReadCard(i, &card);
    if(card.isActive && memcmp(card.uid, uid, RFID_UID_LEN) == 0) return i;
  }
  return -1;
}

// ===== HORARIO =====
bool comprobarHorarioRol(RolData rol) {
  if (!clockInitialized) { Serial.println("✗ Reloj no configurado."); return false; }
  if (rol.entryHour == 0 && rol.entryMinute == 0 && rol.exitHour == 0 && rol.exitMinute == 0 && strlen(rol.nombreRol) == 0) {
    Serial.println("⚠️ Rol sin configurar. ACCESO DENEGADO."); return false;
  }
  int minutosAhora   = (clockCurrentHour * 60) + clockCurrentMinute;
  int minutosEntrada = (rol.entryHour * 60) + rol.entryMinute;
  int minutosSalida  = (rol.exitHour * 60) + rol.exitMinute;
  if (minutosEntrada < minutosSalida)
    return (minutosAhora >= minutosEntrada && minutosAhora <= minutosSalida);
  else
    return (minutosAhora >= minutosEntrada || minutosAhora <= minutosSalida);
}

// ===== UTILIDADES =====
inline void apagarLEDs() { digitalWrite(PIN_VERDE, LOW); digitalWrite(PIN_AZUL, LOW); digitalWrite(PIN_ROJO, LOW); }
void resetInput() { memset(ingresado, 0, sizeof(ingresado)); idxInput = 0; forzarBloqueo = false; accesoConcedido = false; lcd.clear(); lcd.setCursor(0,0); lcd.print("DIGITE CLAVE:"); apagarLEDs(); }
bool leerRFID(byte* uidOut) {
  if (!rfid.PICC_IsNewCardPresent()) return false;
  if (!rfid.PICC_ReadCardSerial()) return false;
  for (byte i = 0; i < RFID_UID_LEN; i++)
    uidOut[i] = rfid.uid.uidByte[i];
  rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
  return true;
}

// ===== CONFIG SERIAL =====
void iniciarConfiguracionSerial() {
  Serial.println("\n=============================================");
  Serial.println(">> CONFIGURACIÓN INICIAL DEL SISTEMA <<");
  Serial.println("1. INGRESE LA HORA ACTUAL (Formato HH:MM):");
  Serial.print("> ");
  configStep = STEP_SET_CLOCK;
  serialIdx = 0;
}

bool procesarEntradaSerial() {
  if (serialIdx == 0) return false;
  serialBuffer[serialIdx] = '\0';
  int h, m, rID;
  switch (configStep) {
    case STEP_SET_CLOCK:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        clockStartHour = h; clockStartMinute = m;
        clockStartMillis = millis(); // Reemplaza clockTimer.start()
        clockCurrentHour = h; clockCurrentMinute = m;
        clockInitialized = true;
        eepromGuardarReloyFirma();
        Serial.print("✓ Reloj configurado: ");
        if (h < 10) Serial.print("0");
        Serial.print(h); Serial.print(":");
        if (m < 10) Serial.print("0");
        Serial.println(m);
        Serial.println("2. Ingrese Nombre para ROL 1:");
        configStep = STEP_ROLE_NAME;
      } else Serial.println("✗ Formato inválido. Use HH:MM.");
      break;
    case STEP_ROLE_NAME:
      strncpy(listaRoles[rolConfigActual].nombreRol, serialBuffer, 15);
      listaRoles[rolConfigActual].nombreRol[15] = '\0';
      Serial.print("✓ Rol: "); Serial.println(listaRoles[rolConfigActual].nombreRol);
      Serial.println("Ingrese Hora de ENTRADA (HH:MM):"); configStep = STEP_ROLE_ENTRY; break;
    case STEP_ROLE_ENTRY:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        listaRoles[rolConfigActual].entryHour = h; listaRoles[rolConfigActual].entryMinute = m;
        Serial.println("✓ Entrada guardada. Ingrese Hora de SALIDA (HH:MM):"); configStep = STEP_ROLE_EXIT;
      } else Serial.println("✗ Formato inválido.");
      break;
    case STEP_ROLE_EXIT:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        listaRoles[rolConfigActual].exitHour = h; listaRoles[rolConfigActual].exitMinute = m;
        Serial.println("✓ Horario guardado."); rolConfigActual++;
        if (rolConfigActual < 3) {
          Serial.print("Nombre para ROL "); Serial.print(rolConfigActual + 1); Serial.println(":"); configStep = STEP_ROLE_NAME;
        } else {
          eepromGuardarTodosLosRoles();
          Serial.println("\n✓ ROLES CONFIGURADOS. Acerque tarjeta RFID:");
          lcd.clear(); lcd.setCursor(0, 0); lcd.print("ACERQUE TARJETA"); lcd.setCursor(0, 1); lcd.print("RFID PARA CONFIG");
          configStep = STEP_WAIT_RFID; configEsperandoRFID = true;
        }
      } else Serial.println("✗ Formato inválido.");
      break;
    case STEP_USER:
      strncpy(configCardTemporal.userName, serialBuffer, USER_NAME_LEN - 1);
      configCardTemporal.userName[USER_NAME_LEN - 1] = '\0';
      Serial.println("✓ Usuario. Seleccione ROL (1-3):");
      for (int i = 0; i < 3; i++) { Serial.print("  ["); Serial.print(i + 1); Serial.print("] "); Serial.println(listaRoles[i].nombreRol); }
      Serial.print("> ");
      configStep = STEP_ASSIGN_ROLE; break;
    case STEP_ASSIGN_ROLE:
      rID = atoi(serialBuffer);
      if (rID >= 1 && rID <= 3) {
        configCardTemporal.rolID = rID - 1;
        uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
        if (count < MAX_CARDS) {
          configCardTemporal.isActive = true; strcpy(configCardTemporal.password, "542C");
          eepromWriteCard(count, &configCardTemporal); EEPROM.update(EEPROM_ADDR_COUNT, count + 1);
          Serial.print("\n✓ TARJETA GUARDADA. Usuario: "); Serial.println(configCardTemporal.userName);
          Serial.println("Acerque otra o presione botón para salir.");
          lcd.clear(); lcd.setCursor(0, 0); lcd.print("TARJETA GUARDADA");
          tareaMsgConfigDelay.Start();
          return true;
        } else { Serial.println("✗ Límite alcanzado."); configStep = STEP_WAIT_RFID; configEsperandoRFID = true; }
      } else Serial.println("✗ Opción inválida (1-3).");
      break;
    default: break;
  }
  serialIdx = 0; Serial.print("> "); return true;
}

// ===== CALLBACKS DE ESTADO =====

void onEnterConfig() {
  configRFIDValido = false; configEsperandoRFID = false; rolConfigActual = 0;
  idxConfigTeclado = 0; eepromYaEvaluada = false; memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
  apagarLEDs(); digitalWrite(PIN_AZUL, HIGH);
  rfid.PCD_Init(); // Inicialización directa, sin sub-estado de delay

  if (!clockInitialized) {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("CONFIGURANDO"); 
    lcd.setCursor(0,1); lcd.print("ROLES Y RELOJ");
    iniciarConfiguracionSerial();
  } else {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("SISTEMA CARGADO");
    lcd.setCursor(0,1); lcd.print("ACERQUE TARJETA");
    Serial.println("\n=============================================");
    Serial.println(">> MODO CONFIGURACION / MANTENIMIENTO <<");
    Serial.print(" Reloj actual: ");
    if(clockCurrentHour < 10) Serial.print("0");
    Serial.print(clockCurrentHour); Serial.print(":");
    if(clockCurrentMinute < 10) Serial.print("0");
    Serial.println(clockCurrentMinute);
    Serial.println("Roles cargados desde EEPROM.");
    Serial.println("Acerque tarjeta RFID para registrar.");
    Serial.println("Presione boton CONFIG para salir.");
    Serial.println("Ingrese ABC en teclado para formatear EEPROM.");
    configStep = STEP_WAIT_RFID;
    configEsperandoRFID = true;
  }
}

void onLeaveConfig() { configRFIDValido = false; configEsperandoRFID = true; apagarLEDs(); }

void onEnterInicio() {
  resetInput(); 
  Serial.println(">> INICIO: Esperando Clave/RFID"); 
  servoPuerta.write(0);
}

void onEnterBloqueo() {
  forzarBloqueo = false; accesoConcedido = false; apagarLEDs();
  lcd.clear(); lcd.setCursor(0,0); lcd.print("ACCESO DENEGADO"); lcd.setCursor(0,1); lcd.print("Espere 7 seg...");
  servoPuerta.write(0);
  ledState = false;
  tareaBlinkLED.Interval = LED_RED_OFF_TIME;
  tareaBlinkLED.Start();
  tareaSalirBloqueo.Start();
  tareaCuentaRegresivaBloqueo.Start();
}

void onLeaveBloqueo() { 
  tareaBlinkLED.Stop();
  tareaSalirBloqueo.Stop();
  tareaCuentaRegresivaBloqueo.Stop();
  apagarLEDs(); 
  lcd.clear(); 
}

void onEnterMonitor() { 
  lcd.clear(); 
  lcd.setCursor(0,0); lcd.print("MONITOR AMBIENTAL"); 
  digitalWrite(PIN_VERDE, HIGH); 
  servoPuerta.write(90);
  int raw = analogRead(PIN_TEMP); 
  for(int i = 0; i < FILTRO_SIZE; i++) rawBuffer[i] = raw; 
  bufIdx = 0;
  tempActual = rawToCelsius(raw);
  rawLuzActual = analogRead(PIN_LUZ);
  tareaMonAmbToPta.Start();
  tareaLeerTemperatura.Start();
  tareaLeerLuz.Start();
  if (monitorDesdeInicio) {
    alarmaContador = 0;
    alarmaCooldown = false;
    alarmaAMonitor = false;
    alarmaAGestion = false;
    monitorDesdeInicio = false;
  }
}

void onLeaveMonitor() { 
  apagarLEDs(); 
  lcd.clear(); 
  tareaMonAmbToPta.Stop();
  tareaLeerTemperatura.Stop();
  tareaLeerLuz.Stop();
  estadoPrevioAlarma = ST_MONITOR;
}

void onEnterMonitorPuertas() {
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("MONITOR PUERTAS");
  digitalWrite(PIN_VERDE, HIGH);
  servoPuerta.write(90);
  tareaMonPtaToAmb.Start();
  tareaLeerSensoresPuerta.Start();
}

void onLeaveMonitorPuertas() {
  apagarLEDs();
  lcd.clear();
  tareaMonPtaToAmb.Stop();
  tareaLeerSensoresPuerta.Stop();
  estadoPrevioAlarma = ST_MONITOR_PUERTAS;
}

void onEnterAlarma() {
  tareaLeerTemperatura.Stop();
  tareaLeerLuz.Stop();
  tareaLeerSensoresPuerta.Stop();
  tareaMonAmbToPta.Stop();
  tareaMonPtaToAmb.Stop();
  apagarLEDs(); 
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("!! ALARMA !!");
  if (estadoPrevioAlarma == ST_MONITOR_PUERTAS) {
    lcd.setCursor(0,1); lcd.print("HALL/MICRO");
  } else {
    lcd.setCursor(0,1); lcd.print("T:CRITICA L:ALTA");
  }
  digitalWrite(PIN_BUZZER, HIGH);
  servoPuerta.write(0);
  ledState = false;
  tareaBlinkLED.Interval = ALARM_RED_OFF;
  tareaBlinkLED.Start();
  tareaFinAlarma.Start();

  if (estadoPrevioAlarma == ST_MONITOR) {
    alarmaContador++;
    alarmaCooldown = true;
    Serial.print("[ALARMA AMB] Ciclo "); Serial.print(alarmaContador); Serial.println("/3");
  } else {
    alarmaContadorPuertas++;
    alarmaCooldownPuertas = true;
    Serial.print("[ALARMA PTA] Ciclo "); Serial.print(alarmaContadorPuertas); Serial.println("/3");
  }
}

void onLeaveAlarma() {
  digitalWrite(PIN_BUZZER, LOW);
  tareaBlinkLED.Stop();
  tareaFinAlarma.Stop();
  apagarLEDs();
  lcd.clear();
  if (estadoPrevioAlarma == ST_MONITOR) {
    tareaCooldownAmb.Start();
  } else {
    tareaCooldownPta.Start();
  }
}

// ===== CONDICIONES DE TRANSICIÓN (solo eventos no temporizados) =====
bool condBloqueoActivo() { return forzarBloqueo; }
bool condBotonConfigPresionado() { if(botonConfigPulsado){ botonConfigPulsado = false; return true; } return false; }
bool condTeclaHashPresionada() { if(transicionAConfig){ transicionAConfig = false; return true; } return false; }

bool condAccesoConcedido() { 
  if (accesoConcedido) { monitorDesdeInicio = true; return true; }
  return false;
}

bool condDispararAlarma() { 
  State s = (State)stateMachine.GetState();
  if (s == ST_MONITOR) {
    return (!alarmaCooldown && alarmaContador < 3 && tempActual > umbralTemp && rawLuzActual < umbralLuz); 
  }
  if (s == ST_MONITOR_PUERTAS) {
    return (!alarmaCooldownPuertas && alarmaContadorPuertas < 3 && rawHallActual > umbralHall && rawMicroActual > umbralMicro);
  }
  return false;
}

bool condNormalizarAlarma() {
  if (alarmaAMonitor) { alarmaAMonitor = false; return true; }
  return false;
}

bool condIrAGestion() {
  if (alarmaAGestion) { alarmaAGestion = false; return true; }
  return false;
}

bool condGestionAInicio() {
  if (transicionGestionAInicio) {
    transicionGestionAInicio = false;
    return true;
  }
  return false;
}

// ===== TAREAS LEGACY (lógica de negocio, no temporización) =====
void tareaTeclado() {
  if(stateMachine.GetState() != ST_INICIO || idxInput >= LONG_CONTRA) return;
  char key = keypad.getKey(); 
  if(!key) return;
  if(key == '#') { transicionAConfig = true; return; }
  lcd.setCursor(idxInput, 1); lcd.print('*'); 
  ingresado[idxInput++] = key;
  if(idxInput == LONG_CONTRA) evaluarContrasena();
}

void evaluarContrasena() {
  ingresado[LONG_CONTRA] = '\0';
  if(strcmp(ingresado, globalContra) == 0) { accesoConcedido = true; forzarBloqueo = false; }
  else { forzarBloqueo = true; }
}

void tareaTecladoConfig() {
  if(stateMachine.GetState() != ST_CONFIG || eepromYaEvaluada) return;

  char key = keypad.getKey(); 
  if(!key) return;

  if(idxConfigTeclado < 3) configBufferTeclado[idxConfigTeclado++] = key;

  if(idxConfigTeclado == 3) {
    configBufferTeclado[3] = '\0'; 
    eepromYaEvaluada = true;

    if(strcmp(configBufferTeclado, "ABC") == 0) {
      lcd.clear(); lcd.setCursor(0,0); lcd.print("BORRANDO EEPROM...");
      Serial.println("\n FORMATEO TOTAL INICIADO...");
      for(int i = 0; i < EEPROM.length(); i++) EEPROM.update(i, 0);
      clockInitialized = false; 
      lcd.setCursor(0,1); lcd.print("COMPLETO"); 
      Serial.println("EEPROM limpia. Reiniciando configuracion..."); 
      tareaFormatDelay.Start();
      return;
    } else { 
      idxConfigTeclado = 0; 
      eepromYaEvaluada = false; 
      memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
    }
  }
}

void tareaRFID() {
  State est = (State)stateMachine.GetState();
  if(est != ST_CONFIG && est != ST_INICIO) return;
  if(est == ST_CONFIG && !configEsperandoRFID) return;
  byte uid[RFID_UID_LEN];
  if(leerRFID(uid)) {
    if(est == ST_CONFIG) {
      memcpy(configCardTemporal.uid, uid, RFID_UID_LEN); 
      configRFIDValido = true; 
      configEsperandoRFID = false;
      lcd.clear(); lcd.setCursor(0,0); lcd.print("TARJETA OK"); 
      lcd.setCursor(0,1); lcd.print("Escriba usuario...");
      Serial.println("\n TARJETA LEÍDA. Ingrese nombre de usuario:"); 
      Serial.print("> "); 
      configStep = STEP_USER; 
      serialIdx = 0;
    } else if(est == ST_INICIO) {
      int idx = eepromFindCardByUID(uid);
      if(idx >= 0) {
        CardData card; 
        eepromReadCard(idx, &card);
        if(comprobarHorarioRol(listaRoles[card.rolID])) {
          lcd.clear(); lcd.setCursor(0,0); lcd.print("HOLA "); 
          lcd.print(card.userName); 
          lcd.setCursor(0,1); lcd.print("ACCESO OK");
          Serial.println(" Acceso concedido.");
          tareaRfidBuzzerOn.Start();
          tareaRfidToMonitor.Start();
          return;
        } else {
          lcd.clear(); lcd.setCursor(0,0); lcd.print("FUERA HORARIO"); 
          lcd.setCursor(0,1); lcd.print("ACCESO DENEGADO");
          Serial.println("✗ Fuera de horario."); 
          forzarBloqueo = true;
        }
      } else { 
        Serial.println(" Tarjeta no registrada."); 
        forzarBloqueo = true; 
      }
    }
  }
}

void tareaConfigSerial() {
  if (stateMachine.GetState() != ST_CONFIG || configStep == STEP_WAIT_RFID) return;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (serialIdx > 0) procesarEntradaSerial(); }
    else if (serialIdx < 63) serialBuffer[serialIdx++] = c;
  }
}

void tareaBotonConfig() {
  if(stateMachine.GetState() != ST_CONFIG) return;
  static bool lastState = HIGH;
  bool currentState = digitalRead(PIN_BTN_CONFIG);
  if(lastState == HIGH && currentState == LOW) { 
    tareaDebounceConfig.Start();
  }
  lastState = currentState;
}

// ===== ST_GESTION =====
void onEnterUmbral() {
  apagarLEDs();
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("CAMBIAR UMBRALES");
  lcd.setCursor(0,1); lcd.print("T>");
  digitalWrite(PIN_AZUL, HIGH);
  memset(umbralBuffer, 0, sizeof(umbralBuffer));
  idxUmbralTeclado = 0;
  umbralEsperandoTemp = true;
  gestionListaParaSalir = false;
  transicionGestionAInicio = false;

if (gestionParaMonitorPuertas) {
    lcd.setCursor(0,1); lcd.print("H>");
    Serial.println("\n>> CAMBIO DE UMBRALES (PUERTAS)");
    Serial.print("Nuevo umbral HALL (actual: "); Serial.print(umbralHall, 0); Serial.println("):");
  } else {
    lcd.setCursor(0,1); lcd.print("T>");
    Serial.println("\n>> CAMBIO DE UMBRALES (AMBIENTAL)");
    Serial.print("Nuevo umbral TEMP C (actual: "); Serial.print(umbralTemp, 1); Serial.println("):");
  }
  Serial.println("Ingrese valor + # para confirmar. * para borrar.");
}

void onLeaveUmbral() { 
  apagarLEDs(); 
  lcd.clear(); 
  if (gestionParaMonitorPuertas) {
    alarmaContadorPuertas = 0;
    alarmaCooldownPuertas = false;
  } else {
    alarmaContador = 0;
    alarmaCooldown = false;
  }
  accesoConcedido = false;
  forzarBloqueo = false;
}

void tareaTecladoUmbral() {
  if ((State)stateMachine.GetState() != ST_GESTION) return;
  char key = keypad.getKey();
  if (!key) return;

  if (key == '#') {
    umbralBuffer[idxUmbralTeclado] = '\0';
    float val = atof(umbralBuffer);

    if (gestionParaMonitorPuertas) {
      if (umbralEsperandoTemp && val > 0) {
        umbralHall = val;
        Serial.print(" Nuevo umbral HALL: "); Serial.println(umbralHall, 0);
        umbralEsperandoTemp = false;
        idxUmbralTeclado = 0;
        memset(umbralBuffer, 0, sizeof(umbralBuffer));
        lcd.clear(); lcd.setCursor(0,0); lcd.print("H OK: "); lcd.print(umbralHall, 0);
        lcd.setCursor(0,1); lcd.print("M>");
        Serial.print("Nuevo umbral MICRO (actual: "); Serial.print(umbralMicro, 0); Serial.println("):");
      } else if (!umbralEsperandoTemp && val > 0) {
        umbralMicro = val;
        Serial.print(" Nuevo umbral MICRO: "); Serial.println(umbralMicro, 0);
        lcd.clear();
        lcd.setCursor(0,0); lcd.print("UMBRALES OK!");
        lcd.setCursor(0,1); lcd.print("T:"); lcd.print(umbralHall, 0); lcd.print(" L:"); lcd.print(umbralMicro);
        Serial.println("Presione * para volver a INICIO.");
        gestionListaParaSalir = true;
      }
    } else {
      if (umbralEsperandoTemp && val > 0) {
        umbralTemp = val;
        Serial.print("✓ Nuevo umbral TEMP: "); Serial.print(umbralTemp, 1); Serial.println(" C");
        umbralEsperandoTemp = false;
        idxUmbralTeclado = 0;
        memset(umbralBuffer, 0, sizeof(umbralBuffer));
        lcd.clear(); lcd.setCursor(0,0); lcd.print("T OK: "); lcd.print(umbralTemp, 1);
        lcd.setCursor(0,1); lcd.print("L>");
        Serial.print("Nuevo umbral LUZ raw (actual: "); Serial.print(umbralLuz); Serial.println("):");
      } else if (!umbralEsperandoTemp && val > 0) {
        umbralLuz = (int)val;
        Serial.print(" Nuevo umbral LUZ: "); Serial.println(umbralLuz);
        lcd.clear();
        lcd.setCursor(0,0); lcd.print("UMBRALES OK!");
        lcd.setCursor(0,1); lcd.print("T:"); lcd.print(umbralTemp, 0); lcd.print(" L:"); lcd.print(umbralLuz);
        Serial.println("Presione * para volver a INICIO.");
        gestionListaParaSalir = true;
      }
    }
  } 
  else if (key == '*') {
    if (gestionListaParaSalir) {
      transicionGestionAInicio = true;
    } else {
      if (idxUmbralTeclado > 0) {
        idxUmbralTeclado--;
        umbralBuffer[idxUmbralTeclado] = '\0';
        lcd.setCursor(2,1); lcd.print("        ");
        lcd.setCursor(2,1); lcd.print(umbralBuffer);
      }
    }
  } 
  else if (idxUmbralTeclado < 5) {
    char c = (key == 'D') ? '.' : key;
    if ((c >= '0' && c <= '9') || (c == '.' && strchr(umbralBuffer, '.') == NULL)) {
      umbralBuffer[idxUmbralTeclado++] = c;
      umbralBuffer[idxUmbralTeclado] = '\0';
      lcd.setCursor(2,1); lcd.print("        ");
      lcd.setCursor(2,1); lcd.print(umbralBuffer);
    }
  }
}

// ===== SETUP & LOOP =====
void setup() {
  Serial.begin(9600); 
  while(!Serial);
  lcd.begin(16,2); 
  lcd.clear(); 
  lcd.print("  INICIANDO...");

  tareaInicioSistema.Start();

  pinMode(PIN_VERDE, OUTPUT); 
  pinMode(PIN_AZUL, OUTPUT); 
  pinMode(PIN_ROJO, OUTPUT); 
  pinMode(PIN_BUZZER, OUTPUT); 
  pinMode(PIN_LUZ, INPUT_PULLUP); 
  pinMode(PIN_BTN_CONFIG, INPUT_PULLUP);

  digitalWrite(PIN_BUZZER, LOW);
  apagarLEDs(); 
  SPI.begin(); 
  rfid.PCD_Init();
  eepromCargarSistema(); 

  servoPuerta.attach(PIN_SERVO);
  servoPuerta.write(0); 

  // --- Transiciones principales (solo eventos no temporizados) ---
  stateMachine.AddTransition(ST_INICIO,  ST_BLOQUEO, condBloqueoActivo);
  stateMachine.AddTransition(ST_CONFIG,  ST_INICIO,  condBotonConfigPresionado);
  stateMachine.AddTransition(ST_INICIO,  ST_CONFIG,  condTeclaHashPresionada);
  stateMachine.AddTransition(ST_INICIO,  ST_MONITOR, condAccesoConcedido);
  stateMachine.AddTransition(ST_MONITOR, ST_ALARMA, condDispararAlarma);
  stateMachine.AddTransition(ST_MONITOR_PUERTAS, ST_ALARMA, condDispararAlarma);
  stateMachine.AddTransition(ST_ALARMA, ST_MONITOR, condNormalizarAlarma);
  stateMachine.AddTransition(ST_ALARMA, ST_GESTION, condIrAGestion);
  stateMachine.AddTransition(ST_GESTION, ST_INICIO, condGestionAInicio);

  stateMachine.SetOnEntering(ST_CONFIG,  onEnterConfig);
  stateMachine.SetOnLeaving(ST_CONFIG,   onLeaveConfig);
  stateMachine.SetOnEntering(ST_INICIO,  onEnterInicio);
  stateMachine.SetOnEntering(ST_BLOQUEO, onEnterBloqueo);
  stateMachine.SetOnLeaving(ST_BLOQUEO,  onLeaveBloqueo);
  stateMachine.SetOnEntering(ST_MONITOR, onEnterMonitor);
  stateMachine.SetOnLeaving(ST_MONITOR,  onLeaveMonitor);
  stateMachine.SetOnEntering(ST_MONITOR_PUERTAS, onEnterMonitorPuertas);
  stateMachine.SetOnLeaving(ST_MONITOR_PUERTAS,  onLeaveMonitorPuertas);
  stateMachine.SetOnEntering(ST_ALARMA,  onEnterAlarma);
  stateMachine.SetOnLeaving(ST_ALARMA,   onLeaveAlarma);
  stateMachine.SetOnEntering(ST_GESTION,  onEnterUmbral);
  stateMachine.SetOnLeaving(ST_GESTION,   onLeaveUmbral);

  stateMachine.SetState((uint8_t)ST_CONFIG, false, true);
  Serial.println("\n SISTEMA LISTO.");
}

void loop() {
  // Espera no bloqueante de inicio gestionada por AsyncTask
  if (!sistemaIniciado) {
    tareaInicioSistema.Update();
    return;
  }

  actualizarRelojInterno();

  // Actualizar todas las AsyncTasks
  tareaMonAmbToPta.Update();
  tareaMonPtaToAmb.Update();
  tareaCooldownAmb.Update();
  tareaCooldownPta.Update();
  tareaSalirBloqueo.Update();
  tareaFinAlarma.Update();
  tareaLeerTemperatura.Update();
  tareaLeerLuz.Update();
  tareaLeerSensoresPuerta.Update();
  tareaBlinkLED.Update();
  tareaDebounceConfig.Update();
  tareaRfidBuzzerOn.Update();
  tareaRfidBuzzerOff.Update();
  tareaRfidToMonitor.Update();
  tareaMsgConfigDelay.Update();
  tareaFormatDelay.Update();
  tareaCuentaRegresivaBloqueo.Update();

  stateMachine.Update();

  if (stateMachine.GetState() == ST_INICIO) rfid.PCD_Init();

  tareaTeclado();
  tareaTecladoConfig();
  tareaRFID();
  tareaConfigSerial();
  tareaBotonConfig();
  tareaTecladoUmbral();
}
