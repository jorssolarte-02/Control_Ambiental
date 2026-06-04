/**
 * @file control_acceso.ino
 * @brief Sistema de control de acceso y seguridad ambiental basado en una máquina de estados.
 *
 * @details
 * El sistema gestiona el acceso de usuarios mediante PIN (teclado matricial) y tarjetas RFID,
 * validando rol y horario de cada usuario. Una vez dentro, monitorea variables ambientales
 * (temperatura y luz) y de seguridad de puertas (sensor Hall y micrófono), disparando una
 * alarma cuando se superan los umbrales configurados. Tras 3 alarmas consecutivas se entra a
 * un modo de gestión para reconfigurar los umbrales.
 *
 * La lógica se organiza con la librería StateMachineLib (8 estados) y tareas no bloqueantes
 * con AsyncTaskLib. Los datos persistentes (reloj, roles y tarjetas) se almacenan en la EEPROM.
 *
 * Estados: CONFIG, INICIO, BLOQUEO, MONITOR, MONITOR_PUERTAS, ALARMA, GESTION, CAMBIO_CLAVE.
 *
 * @author  (Equipo de desarrollo)
 * @date    2026
 */

#include <Servo.h>
#include <AsyncTaskLib.h>   

#define PIN_SERVO       10
#define PIN_HALL        A7
#define PIN_MICROFONO   A2

#define TIEMPO_MON_PUERTAS    2000   
#define TIEMPO_MON_AMB_A_PTA  5000   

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
#define TIEMPO_BLOQUEO  8000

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

/**
 * @struct RolData
 * @brief Define un rol de usuario con su horario permitido de acceso.
 */
struct RolData {
  char nombreRol[16];                 ///< Nombre del rol (texto).
  uint8_t entryHour, entryMinute;     ///< Hora y minuto de entrada permitida.
  uint8_t exitHour, exitMinute;       ///< Hora y minuto de salida permitida.
};

/**
 * @struct CardData
 * @brief Representa una tarjeta/usuario registrado en el sistema.
 */
struct CardData {
  byte uid[RFID_UID_LEN];             ///< Identificador único (UID) de la tarjeta RFID.
  char userName[USER_NAME_LEN];       ///< Nombre del usuario.
  char password[LONG_CONTRA + 1];     ///< PIN de acceso (4 dígitos + terminador).
  uint8_t rolID;                      ///< Índice del rol asignado (0-2).
  bool isActive;                      ///< Indica si el registro está activo.
  uint8_t usosClave;                  ///< Número de veces que se ha usado el PIN.
};

#define EEPROM_ADDR_ROLES_BASE  0
#define EEPROM_ADDR_CLOCK       (3 * sizeof(RolData))
#define EEPROM_ADDR_COUNT       (EEPROM_ADDR_CLOCK + 2)
#define EEPROM_ADDR_SIGNATURE   (EEPROM_ADDR_COUNT + 1)
#define EEPROM_BASE_ENTRY       (EEPROM_ADDR_SIGNATURE + 1)
#define EEPROM_MAGIC_SIGNATURE  0xA5
#define ENTRY_SIZE              sizeof(CardData)

/**
 * @enum State
 * @brief Estados posibles de la máquina de estados principal.
 */
enum State { 
  ST_CONFIG = 0,        ///< Configuración del sistema (reloj, roles, registro de tarjetas).
  ST_INICIO,            ///< Pantalla de inicio: solicita PIN o tarjeta RFID.
  ST_BLOQUEO,           ///< Sistema bloqueado temporalmente tras fallos.
  ST_MONITOR,           ///< Monitoreo ambiental (temperatura y luz).
  ST_MONITOR_PUERTAS,   ///< Monitoreo de puertas (sensor Hall y micrófono).
  ST_ALARMA,            ///< Estado de alarma activa.
  ST_GESTION,           ///< Gestión/cambio de umbrales tras alarmas repetidas.
  ST_CAMBIO_CLAVE       ///< Cambio obligatorio de clave por expiración.
};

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
void onEnterCambioClave();
void resetInput();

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

/**
 * @enum ConfigStep
 * @brief Sub-pasos del proceso de configuración por puerto serial / teclado.
 */
extern enum ConfigStep { STEP_SET_CLOCK, STEP_ROLE_NAME, STEP_ROLE_ENTRY, STEP_ROLE_EXIT, STEP_WAIT_RFID, STEP_USER, STEP_ASSIGN_ROLE, STEP_WAIT_PIN } configStep;
extern bool eepromYaEvaluada;
extern int idxConfigTeclado;
extern char configBufferTeclado[4];
extern bool gestionListaParaSalir;
extern bool transicionGestionAInicio;
extern bool transicionAConfig;
extern bool forzarBloqueo;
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

extern AsyncTask tareaRfidBuzzerOff;
extern AsyncTask tareaMsgConfigDelay;
extern AsyncTask tareaFormatDelay;
extern AsyncTask tareaFueraHorario;

bool monitorDesdeInicio = false; 
bool sistemaIniciado = false;
unsigned long clockStartMillis = 0;

StateMachine stateMachine(8, 20);
LiquidCrystal lcd(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);  

uint8_t clockStartHour = 0;
uint8_t clockStartMinute = 0;
uint8_t clockCurrentHour = 0;
uint8_t clockCurrentMinute = 0;
bool clockInitialized = false;

Servo servoPuerta; 

float umbralHall   = 45.0;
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

char ingresado[LONG_CONTRA + 1];
int idxInput = 0;
bool ledState = false;

bool forzarBloqueo = false, configRFIDValido = false, configEsperandoRFID = false;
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

uint8_t intentosFallidos = 0;
int usuarioActualIdx = -1;
bool reqCambioClave = false;
bool forzarCierreSesion = false;
char bufferNuevaClave[LONG_CONTRA + 1];
int idxNuevaClave = 0;
int segundosBloqueo = 8;
bool accesoConcedido = false;

bool flagFinBloqueo = false;
bool flagMonAmbToPta = false;
bool flagMonPtaToAmb = false;

/// @brief Tarea de arranque: marca el sistema como iniciado tras 500 ms.
AsyncTask tareaInicioSistema(500, false, []() { sistemaIniciado = true; });
/// @brief Temporiza el paso de monitoreo ambiental a monitoreo de puertas (5 s).
AsyncTask tareaMonAmbToPta(5000, false, []() { flagMonAmbToPta = true; });
/// @brief Temporiza el regreso de monitoreo de puertas a ambiental (2 s).
AsyncTask tareaMonPtaToAmb(2000, false, []() { flagMonPtaToAmb = true; });
/// @brief Libera el cooldown de alarma ambiental tras 2 s.
AsyncTask tareaCooldownAmb(2000, false, []() { alarmaCooldown = false; });
/// @brief Libera el cooldown de alarma de puertas tras 2 s.
AsyncTask tareaCooldownPta(2000, false, []() { alarmaCooldownPuertas = false; });
/// @brief Marca el fin del bloqueo tras TIEMPO_BLOQUEO.
AsyncTask tareaSalirBloqueo(TIEMPO_BLOQUEO, false, []() { flagFinBloqueo = true; });
/// @brief Fuerza el bloqueo cuando un acceso queda fuera de horario.
AsyncTask tareaFueraHorario(2000, false, []() { forzarBloqueo = true; });

/**
 * @brief Tarea ejecutada al finalizar una alarma (3 s).
 * @details Decide si el sistema vuelve a monitoreo o escala a gestión de umbrales,
 *          según el contador de alarmas del estado de origen (ambiental o puertas).
 */
AsyncTask tareaFinAlarma(3000, false, []() {
  if (estadoPrevioAlarma == ST_MONITOR) {
    if (alarmaContador >= 3) { gestionParaMonitorPuertas = false; alarmaAGestion = true; } 
    else { alarmaAMonitor = true; }
  } else {
    if (alarmaContadorPuertas >= 3) { gestionParaMonitorPuertas = true; alarmaAGestion = true; } 
    else { alarmaAMonitor = true; }
  }
});

/// @brief Tarea periódica (500 ms): lee y muestra la temperatura filtrada en MONITOR.
AsyncTask tareaLeerTemperatura(500, true, []() {
  tempActual = leerTemperaturaFiltrada();
  if ((State)stateMachine.GetState() == ST_MONITOR) {
    lcd.setCursor(0, 1); lcd.print("T:");
    if (tempActual == -999.0) lcd.print("ERR  ");
    else { lcd.print(tempActual, 1); lcd.write(223); lcd.print("C  "); }
  }
});

/// @brief Tarea periódica (500 ms): lee y muestra el porcentaje de luz en MONITOR.
AsyncTask tareaLeerLuz(500, true, []() {
  rawLuzActual = analogRead(PIN_LUZ);
  porcentajeLuz = constrain(map(rawLuzActual, 950, 400, 0, 100), 0, 100);
  if ((State)stateMachine.GetState() == ST_MONITOR) {
    lcd.setCursor(9, 1); lcd.print("L:"); lcd.print(porcentajeLuz); lcd.print("%   ");
  }
});

/// @brief Tarea periódica (500 ms): lee Hall y micrófono en MONITOR_PUERTAS / ALARMA.
AsyncTask tareaLeerSensoresPuerta(500, true, []() {
  State s = (State)stateMachine.GetState();
  if (s != ST_MONITOR_PUERTAS && s != ST_ALARMA) return;
  rawHallActual  = analogRead(PIN_HALL);
  rawMicroActual = analogRead(PIN_MICROFONO);
  if (s == ST_MONITOR_PUERTAS) {
    lcd.setCursor(0, 1); lcd.print("H:"); lcd.print(constrain(rawHallActual, 0, 999));
    lcd.print(" M:"); lcd.print(constrain(rawMicroActual, 0, 999)); lcd.print("   ");
  }
});

/// @brief Tarea de parpadeo del LED rojo en BLOQUEO y ALARMA (con cadencias distintas).
AsyncTask tareaBlinkLED(100, true, []() {
  State est = (State)stateMachine.GetState();
  if (est != ST_BLOQUEO && est != ST_ALARMA) return;
  ledState = !ledState;
  digitalWrite(PIN_ROJO, ledState ? HIGH : LOW);
  if (est == ST_BLOQUEO) tareaBlinkLED.Interval = ledState ? LED_RED_ON_TIME : LED_RED_OFF_TIME;
  else if (est == ST_ALARMA) tareaBlinkLED.Interval = ledState ? ALARM_RED_ON : ALARM_RED_OFF;
});

/// @brief Tarea (1 s) que actualiza la cuenta regresiva mostrada durante el bloqueo.
AsyncTask tareaCuentaRegresivaBloqueo(1000, true, []() {
  if (segundosBloqueo > 0) {
    segundosBloqueo--;
  }
  lcd.setCursor(0, 1); lcd.print("Espere "); lcd.print(segundosBloqueo); lcd.print(" seg...  ");
});

/// @brief Antirrebote del botón de configuración (300 ms).
AsyncTask tareaDebounceConfig(300, false, []() { if (digitalRead(PIN_BTN_CONFIG) == LOW) botonConfigPulsado = true; });

/// @brief Mensaje y transición para acercar otra tarjeta tras registrar una (1.2 s).
AsyncTask tareaMsgConfigDelay(1200, false, []() {
  lcd.clear(); lcd.setCursor(0, 0); lcd.print("ACERQUE OTRA TRJ...");
  configStep = STEP_WAIT_RFID;
  configEsperandoRFID = true;
});

/// @brief Tarea que reinicia la configuración tras formatear la EEPROM (1.5 s).
AsyncTask tareaFormatDelay(1500, false, []() {
  eepromYaEvaluada = false;
  idxConfigTeclado = 0;
  memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
  lcd.clear(); lcd.setCursor(0, 0); lcd.print("CONFIGURANDO");
  lcd.setCursor(0, 1); lcd.print("ROLES Y HORARIOS");
  iniciarConfiguracionSerial();
});

/// @brief Marca de tiempo para apagar el buzzer de confirmación (1.3 s).
AsyncTask tareaRfidBuzzerOff(1300, false, []() {});

/// @brief Apaga el buzzer y arranca tareaRfidBuzzerOff (pitido corto de confirmación).
AsyncTask tareaRfidBuzzerOn(200, false, []() {
  digitalWrite(PIN_BUZZER, LOW);
  tareaRfidBuzzerOff.Start();
});

/// @brief Tras el saludo de bienvenida (1.5 s), concede el acceso al monitoreo.
AsyncTask tareaRfidToMonitor(1500, false, []() {
  accesoConcedido = true;
});

/// @brief Tras mostrar "PIN incorrecto" (1.5 s), reinicia la entrada de clave.
AsyncTask tareaErrorClave(1500, false, []() { resetInput(); });

/// @brief Tras error de "clave repetida" (2 s), vuelve a solicitar la nueva clave.
AsyncTask tareaErrorCambioClave(2000, false, []() {
  lcd.clear(); lcd.setCursor(0,0); lcd.print("CLAVE EXPIRADA");
  lcd.setCursor(0,1); lcd.print("NUEVA:");
  idxNuevaClave = 0;
  memset(bufferNuevaClave, 0, sizeof(bufferNuevaClave));
});

/**
 * @brief Convierte una lectura ADC cruda a grados Celsius usando la ecuación de Steinhart-Hart.
 * @param raw Valor crudo del ADC (0-1023) del termistor NTC.
 * @return Temperatura en grados Celsius, o -999.0 si la lectura está fuera de rango válido.
 */
float rawToCelsius(int raw) {
  if(raw <= 5 || raw >= 1020) return -999.0; 
  float r_ntc = 10000.0 * ((float)raw / (1023.0 - (float)raw));
  float tempK = 1.0 / (log(r_ntc / 10000.0) / 3950.0 + 1.0 / 298.15);
  return tempK - 273.15;
}

/**
 * @brief Lee la temperatura aplicando un filtro de promedio móvil.
 * @details Mantiene un buffer circular de FILTRO_SIZE muestras y descarta valores
 *          fuera del rango [-20, 90] °C devolviendo el último valor válido.
 * @return Temperatura filtrada en grados Celsius.
 */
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

/**
 * @brief Actualiza el reloj interno del sistema a partir de millis().
 * @details Calcula la hora y minuto actuales sumando el tiempo transcurrido desde el
 *          arranque a la hora base configurada. No hace nada si el reloj no está inicializado.
 */
void actualizarRelojInterno() {
  if (!clockInitialized) return;
  unsigned long elapsed = millis() - clockStartMillis;
  unsigned long minutosTranscurridos = elapsed / 60000UL;
  unsigned long totalMin = (clockStartHour * 60UL) + clockStartMinute + minutosTranscurridos;
  clockCurrentHour = (totalMin / 60) % 24;
  clockCurrentMinute = totalMin % 60;
}

/**
 * @brief Guarda en EEPROM la hora base del reloj y la firma de validez.
 */
void eepromGuardarReloyFirma() {
  EEPROM.update(EEPROM_ADDR_CLOCK, clockStartHour);
  EEPROM.update(EEPROM_ADDR_CLOCK + 1, clockStartMinute);
  EEPROM.update(EEPROM_ADDR_SIGNATURE, EEPROM_MAGIC_SIGNATURE);
  Serial.println("\nReloj guardado.");
}

/**
 * @brief Carga desde EEPROM el reloj, los roles y valida la firma del sistema.
 * @details Si la firma es válida inicializa el reloj; carga la lista de roles y
 *          corrige el contador de tarjetas si excede el máximo permitido.
 */
void eepromCargarSistema() {
  clockStartHour = EEPROM.read(EEPROM_ADDR_CLOCK);
  clockStartMinute = EEPROM.read(EEPROM_ADDR_CLOCK + 1);
  byte firma = EEPROM.read(EEPROM_ADDR_SIGNATURE);
  if (firma == EEPROM_MAGIC_SIGNATURE) {
    clockCurrentHour = clockStartHour;
    clockCurrentMinute = clockStartMinute;
    clockStartMillis = millis(); 
    clockInitialized = true;
  } else {
    clockInitialized = false;
    Serial.println("\nEEPROM vacia.");
  }
  byte* ptrRoles = (byte*)&listaRoles;
  for (size_t i = 0; i < sizeof(listaRoles); i++) ptrRoles[i] = EEPROM.read(EEPROM_ADDR_ROLES_BASE + i);
  uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
  if (count > MAX_CARDS) EEPROM.update(EEPROM_ADDR_COUNT, 0);
}

/**
 * @brief Persiste en EEPROM la totalidad del arreglo de roles.
 */
void eepromGuardarTodosLosRoles() {
  byte* ptr = (byte*)&listaRoles;
  for(size_t i = 0; i < sizeof(listaRoles); i++) EEPROM.update(EEPROM_ADDR_ROLES_BASE + i, ptr[i]);
}

/**
 * @brief Escribe un registro de tarjeta en EEPROM en la posición indicada.
 * @param index Índice del registro (0 a MAX_CARDS-1).
 * @param data Puntero a la estructura CardData a guardar.
 */
void eepromWriteCard(int index, const CardData* data) {
  int addr = EEPROM_BASE_ENTRY + (index * ENTRY_SIZE);
  const byte* ptr = (const byte*)data;
  for(size_t i = 0; i < ENTRY_SIZE; i++) EEPROM.update(addr + i, ptr[i]);
}

/**
 * @brief Lee un registro de tarjeta desde EEPROM.
 * @param index Índice del registro a leer.
 * @param data Puntero a la estructura CardData donde se almacenará el resultado.
 */
void eepromReadCard(int index, CardData* data) {
  int addr = EEPROM_BASE_ENTRY + (index * ENTRY_SIZE);
  byte* ptr = (byte*)data;
  for(size_t i = 0; i < ENTRY_SIZE; i++) ptr[i] = EEPROM.read(addr + i);
}

/**
 * @brief Busca una tarjeta activa por su UID dentro de la EEPROM.
 * @param uid Puntero al UID (RFID_UID_LEN bytes) a buscar.
 * @return Índice del registro si se encuentra; -1 si no existe.
 */
int eepromFindCardByUID(byte* uid) {
  uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
  for(int i = 0; i < count && i < MAX_CARDS; i++) {
    CardData card;
    eepromReadCard(i, &card);
    if(card.isActive && memcmp(card.uid, uid, RFID_UID_LEN) == 0) return i;
  }
  return -1;
}

/**
 * @brief Verifica si la hora actual está dentro del horario permitido de un rol.
 * @details Soporta horarios que cruzan la medianoche (entrada > salida).
 * @param rol Estructura RolData con los horarios de entrada y salida.
 * @return true si el acceso está dentro del horario; false en caso contrario.
 */
bool comprobarHorarioRol(RolData rol) {
  if (!clockInitialized) { Serial.println("\nReloj error."); return false; }
  if (rol.entryHour == 0 && rol.entryMinute == 0 && rol.exitHour == 0 && rol.exitMinute == 0 && strlen(rol.nombreRol) == 0) return false;
  int minutosAhora   = (clockCurrentHour * 60) + clockCurrentMinute;
  int minutosEntrada = (rol.entryHour * 60) + rol.entryMinute;
  int minutosSalida  = (rol.exitHour * 60) + rol.exitMinute;
  if (minutosEntrada < minutosSalida) return (minutosAhora >= minutosEntrada && minutosAhora <= minutosSalida);
  else return (minutosAhora >= minutosEntrada || minutosAhora <= minutosSalida);
}

/**
 * @brief Apaga los tres LED (verde, azul y rojo).
 */
inline void apagarLEDs() { digitalWrite(PIN_VERDE, LOW); digitalWrite(PIN_AZUL, LOW); digitalWrite(PIN_ROJO, LOW); }

/**
 * @brief Reinicia el buffer de entrada de PIN y prepara la pantalla de inicio.
 */
void resetInput() { 
  memset(ingresado, 0, sizeof(ingresado)); 
  idxInput = 0; forzarBloqueo = false; accesoConcedido = false; 
  lcd.clear(); lcd.setCursor(0,0); lcd.print("DIGITE CONTRASENA:"); apagarLEDs(); 
}

/**
 * @brief Lee el UID de una tarjeta RFID si hay una nueva presente.
 * @param uidOut Buffer de salida donde se copia el UID leído.
 * @return true si se leyó una tarjeta; false si no había tarjeta disponible.
 */
bool leerRFID(byte* uidOut) {
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return false;
  for (byte i = 0; i < RFID_UID_LEN; i++) uidOut[i] = rfid.uid.uidByte[i];
  rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
  return true;
}

/**
 * @brief Imprime por serial el encabezado de configuración e inicia el primer paso.
 */
void iniciarConfiguracionSerial() {

  Serial.println("\n=============================================");
  Serial.println(">> CONFIGURACION <<");
  Serial.println("1. HORA ACTUAL (HH:MM):");
  Serial.print("> ");
  configStep = STEP_SET_CLOCK;
  serialIdx = 0;
}

/**
 * @brief Procesa una línea recibida por serial según el paso de configuración actual.
 * @details Máquina de pasos que configura el reloj, los 3 roles (nombre y horarios),
 *          y el nombre/rol del usuario asociado a una tarjeta. Cada caso valida la
 *          entrada y avanza al siguiente paso.
 * @return true si la entrada fue procesada; false si el buffer estaba vacío.
 */
bool procesarEntradaSerial() {
  if (serialIdx == 0) return false;
  serialBuffer[serialIdx] = '\0';
  int h, m, rID;
  switch (configStep) {
    case STEP_SET_CLOCK:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        clockStartHour = h; clockStartMinute = m;
        clockStartMillis = millis(); 
        clockCurrentHour = h; clockCurrentMinute = m;
        clockInitialized = true;
        eepromGuardarReloyFirma();
        Serial.println("\n2. Nombre ROL 1:");
        configStep = STEP_ROLE_NAME;
      } else Serial.println("\nInvalido.");
      break;
    case STEP_ROLE_NAME:
      strncpy(listaRoles[rolConfigActual].nombreRol, serialBuffer, 15);
      listaRoles[rolConfigActual].nombreRol[15] = '\0';
      Serial.println("\nHora ENTRADA (HH:MM):"); configStep = STEP_ROLE_ENTRY; break;
    case STEP_ROLE_ENTRY:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        listaRoles[rolConfigActual].entryHour = h; listaRoles[rolConfigActual].entryMinute = m;
        Serial.println("\nHora SALIDA (HH:MM):"); configStep = STEP_ROLE_EXIT;
      } else Serial.println("\nInvalido.");
      break;
    case STEP_ROLE_EXIT:
      if (sscanf(serialBuffer, "%d:%d", &h, &m) == 2 && h >= 0 && h <= 23 && m >= 0 && m <= 59) {
        listaRoles[rolConfigActual].exitHour = h; listaRoles[rolConfigActual].exitMinute = m;
        rolConfigActual++;
        if (rolConfigActual < 3) {
          Serial.print("\nNombre ROL "); Serial.print(rolConfigActual + 1); Serial.println(":"); configStep = STEP_ROLE_NAME;
        } else {
          eepromGuardarTodosLosRoles();
          Serial.println("\nROLES LISTOS. Tarjeta RFID:");
          lcd.clear(); lcd.setCursor(0, 0); lcd.print("ACERQUE TARJETA"); lcd.setCursor(0, 1); lcd.print("RFID PARA CONFIG");
          configStep = STEP_WAIT_RFID; configEsperandoRFID = true;
        }
      } else Serial.println("\nInvalido.");
      break;
    case STEP_USER:
      strncpy(configCardTemporal.userName, serialBuffer, USER_NAME_LEN - 1);
      configCardTemporal.userName[USER_NAME_LEN - 1] = '\0';
      Serial.println("\nROL (1-3):");
      for (int i = 0; i < 3; i++) { Serial.print("  ["); Serial.print(i + 1); Serial.print("] "); Serial.println(listaRoles[i].nombreRol); }
      Serial.print("> ");
      configStep = STEP_ASSIGN_ROLE; break;
    case STEP_ASSIGN_ROLE:
      rID = atoi(serialBuffer);
      if (rID >= 1 && rID <= 3) {
        uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
        if (count < MAX_CARDS) {
          configCardTemporal.rolID = rID - 1;
          Serial.println("\n>> INGRESE PIN DE 4 DIGITOS EN TECLADO <<");
          lcd.clear(); lcd.setCursor(0,0); lcd.print("DIGITE NUEVO PIN");
          configStep = STEP_WAIT_PIN; 
          idxConfigTeclado = 0;
          return true;
        } else { Serial.println("\nLimite maximo."); configStep = STEP_WAIT_RFID; configEsperandoRFID = true; }
      } else Serial.println("\nInvalido.");
      break;
    default: break;
  }
  serialIdx = 0; Serial.print("> "); return true;
}

/**
 * @brief Procesa el acceso de un usuario validando horario y vigencia de la clave.
 * @details Si está dentro de horario: concede acceso (incrementando usosClave) o exige
 *          cambio de clave si superó los usos. Si está fuera de horario, deniega y bloquea.
 * @param idx Índice del registro de tarjeta/usuario en EEPROM.
 */
void procesarAccesoUsuario(int idx) {
  usuarioActualIdx = idx;
  CardData card;
  eepromReadCard(idx, &card);

  if (comprobarHorarioRol(listaRoles[card.rolID])) {
    intentosFallidos = 0;
    if (card.usosClave >= 4) {
      reqCambioClave = true;
    } else {
      card.usosClave++;
      eepromWriteCard(idx, &card);
      lcd.clear(); lcd.setCursor(0,0); lcd.print("Bienvenido "); lcd.print(card.userName);
      lcd.setCursor(0,1); lcd.print("ACCESO OK");
      Serial.println("\nOtorgado.");
      tareaRfidBuzzerOn.Start();
      tareaRfidToMonitor.Start();
    }
  } else {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("FUERA DE HORARIO");
    lcd.setCursor(0,1); lcd.print("ACCESO DENEGADO");
    Serial.println("\nFuera  de horario.");
    tareaFueraHorario.Start();
  }
}

/**
 * @brief Callback de entrada al estado CONFIG.
 * @details Reinicia variables de configuración, enciende el LED azul y reinicia el RFID.
 *          Si no hay reloj guardado arranca la configuración por serial; de lo contrario
 *          muestra el menú e indica que se espera una tarjeta.
 */
void onEnterConfig() {
  configRFIDValido = false; configEsperandoRFID = false; rolConfigActual = 0;
  idxConfigTeclado = 0; eepromYaEvaluada = false; memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
  apagarLEDs(); digitalWrite(PIN_AZUL, HIGH);
  rfid.PCD_Init();

  if (!clockInitialized) {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("CONFIGURANDO"); 
    lcd.setCursor(0,1); lcd.print("ROLES Y HORARIOS");
    iniciarConfiguracionSerial();
  } else {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("SISTEMA CARGADO");
    lcd.setCursor(0,1); lcd.print("ACERCAR TARJETA");
    Serial.println("\n=============================================");
    Serial.println("\n Bienvenido al sistema");
    Serial.println(" Control de acceso y seguirdad ambiental");
    Serial.println("\n lea todas las instrucciones para manejar");
    Serial.println(" el sistema, dijita lo que se te pide por pantalla(Serial Monitor)");
    Serial.println(" y presiona enter para continuar");
    Serial.println("\n>> MODO CONFIGURACION <<");
    Serial.println("1. Tarjeta RFID");
    Serial.println("2. Boton(para salir)");
    Serial.println("3. A-B-C en teclado borrar");
    Serial.println("\n una vez dentro del sistema preciona por teclado matricial dijite");
    Serial.println(" Boton D para cerarr sesion");
    Serial.println(" Boton # para volver a la configuracion del sistema");
    configStep = STEP_WAIT_RFID;
    configEsperandoRFID = true;
  }
}

/**
 * @brief Callback de salida del estado CONFIG: restablece banderas y apaga LEDs.
 */
void onLeaveConfig() { configRFIDValido = false; configEsperandoRFID = true; apagarLEDs(); }

/**
 * @brief Callback de entrada al estado INICIO: limpia la entrada y cierra la puerta.
 */
void onEnterInicio() {
  resetInput(); 
  Serial.println("\n>> INICIO SISTEMA <<"); 
  servoPuerta.write(0);
  rfid.PCD_Init();
}

/**
 * @brief Callback de entrada al estado BLOQUEO.
 * @details Muestra el mensaje de bloqueo, inicia el parpadeo del LED rojo y la cuenta
 *          regresiva de 8 segundos antes de volver a INICIO.
 */
void onEnterBloqueo() {
  apagarLEDs();
  lcd.clear(); lcd.setCursor(0,0); lcd.print("SISTEMA BLOQUEADO"); 
  segundosBloqueo = 8;
  lcd.setCursor(0,1); lcd.print("Espere 8 seg... ");
  servoPuerta.write(0);
  ledState = false;
  tareaBlinkLED.Interval = LED_RED_OFF_TIME;
  tareaBlinkLED.Start();
  tareaSalirBloqueo.Start();
  tareaCuentaRegresivaBloqueo.Start();
}

/**
 * @brief Callback de salida del estado BLOQUEO: detiene las tareas asociadas.
 */
void onLeaveBloqueo() { 
  tareaBlinkLED.Stop();
  tareaSalirBloqueo.Stop();
  tareaCuentaRegresivaBloqueo.Stop();
  apagarLEDs(); lcd.clear(); 
}

/**
 * @brief Callback de entrada al estado MONITOR (ambiental).
 * @details Abre la puerta (servo a 90°), enciende el LED verde, precarga el filtro de
 *          temperatura e inicia las tareas de lectura. Reinicia contadores de alarma si
 *          se llega desde el inicio de sesión.
 */
void onEnterMonitor() { 
  lcd.clear(); lcd.setCursor(0,0); lcd.print("MONITOR AMBIENTAL"); 
  digitalWrite(PIN_VERDE, HIGH); servoPuerta.write(90);
  int raw = analogRead(PIN_TEMP); 
  for(int i = 0; i < FILTRO_SIZE; i++) rawBuffer[i] = raw; 
  bufIdx = 0; tempActual = rawToCelsius(raw);
  rawLuzActual = analogRead(PIN_LUZ);
  tareaMonAmbToPta.Start(); tareaLeerTemperatura.Start(); tareaLeerLuz.Start();
  if (monitorDesdeInicio) {
    alarmaContador = 0; alarmaCooldown = false; alarmaAMonitor = false; alarmaAGestion = false;
    monitorDesdeInicio = false;
  }
}

/**
 * @brief Callback de salida del estado MONITOR: detiene tareas y registra el estado previo.
 */
void onLeaveMonitor() { 
  apagarLEDs(); lcd.clear(); 
  tareaMonAmbToPta.Stop(); tareaLeerTemperatura.Stop(); tareaLeerLuz.Stop();
  estadoPrevioAlarma = ST_MONITOR;
}

/**
 * @brief Callback de entrada al estado MONITOR_PUERTAS: lee sensores Hall y micrófono.
 */
void onEnterMonitorPuertas() {
  lcd.clear(); lcd.setCursor(0,0); lcd.print("MONITOR PUERTAS");
  digitalWrite(PIN_VERDE, HIGH); servoPuerta.write(90);
  tareaMonPtaToAmb.Start(); tareaLeerSensoresPuerta.Start();
}

/**
 * @brief Callback de salida del estado MONITOR_PUERTAS: detiene tareas y guarda estado previo.
 */
void onLeaveMonitorPuertas() {
  apagarLEDs(); lcd.clear();
  tareaMonPtaToAmb.Stop(); tareaLeerSensoresPuerta.Stop();
  estadoPrevioAlarma = ST_MONITOR_PUERTAS;
}

/**
 * @brief Callback de entrada al estado ALARMA.
 * @details Detiene las tareas de monitoreo, activa buzzer y parpadeo rápido del LED rojo,
 *          cierra la puerta y muestra el origen de la alarma. Incrementa el contador
 *          correspondiente (ambiental o de puertas) y activa su cooldown.
 */
void onEnterAlarma() {
  tareaLeerTemperatura.Stop(); tareaLeerLuz.Stop(); tareaLeerSensoresPuerta.Stop();
  tareaMonAmbToPta.Stop(); tareaMonPtaToAmb.Stop();
  apagarLEDs(); lcd.clear();
  lcd.setCursor(0,0); lcd.print("XX!! ALARMA !!XX");
  if (estadoPrevioAlarma == ST_MONITOR_PUERTAS) {
    lcd.setCursor(0,1); 
    lcd.print("HALL/MICRO");
  } else {
    lcd.setCursor(0,1); 
    lcd.print("T:ALTA L:ALTA");
  }
  digitalWrite(PIN_BUZZER, HIGH); servoPuerta.write(0);
  ledState = false; tareaBlinkLED.Interval = ALARM_RED_OFF;
  tareaBlinkLED.Start(); tareaFinAlarma.Start();

  if (estadoPrevioAlarma == ST_MONITOR) {
    alarmaContador++; alarmaCooldown = true;
  } else {
    alarmaContadorPuertas++; alarmaCooldownPuertas = true;
  }
}

/**
 * @brief Callback de salida del estado ALARMA: apaga buzzer/LED e inicia el cooldown.
 */
void onLeaveAlarma() {
  digitalWrite(PIN_BUZZER, LOW);
  tareaBlinkLED.Stop(); tareaFinAlarma.Stop(); apagarLEDs(); lcd.clear();
  if (estadoPrevioAlarma == ST_MONITOR) tareaCooldownAmb.Start();
  else tareaCooldownPta.Start();
}

/**
 * @brief Callback de entrada al estado CAMBIO_CLAVE: solicita la nueva clave.
 */
void onEnterCambioClave() {
  lcd.clear(); lcd.setCursor(0,0); lcd.print("LA CLAVE EXPIRO");
  lcd.setCursor(0,1); lcd.print("NUEVA:");
  idxNuevaClave = 0; memset(bufferNuevaClave, 0, sizeof(bufferNuevaClave));
  apagarLEDs(); digitalWrite(PIN_AZUL, HIGH);
}

/**
 * @brief Condición de transición a BLOQUEO; consume la bandera forzarBloqueo.
 * @return true si se debe bloquear el sistema.
 */
bool condBloqueoActivo() { if (forzarBloqueo) { forzarBloqueo = false; return true; } return false; }

/**
 * @brief Condición de fin de bloqueo; consume la bandera flagFinBloqueo.
 * @return true cuando el tiempo de bloqueo ha finalizado.
 */
bool condFinBloqueo() { if (flagFinBloqueo) { flagFinBloqueo = false; return true; } return false; }

/**
 * @brief Condición de paso de monitoreo ambiental a monitoreo de puertas.
 * @return true cuando expira el temporizador correspondiente.
 */
bool condMonAmbToPta() { if (flagMonAmbToPta) { flagMonAmbToPta = false; return true; } return false; }

/**
 * @brief Condición de regreso de monitoreo de puertas a ambiental.
 * @return true cuando expira el temporizador correspondiente.
 */
bool condMonPtaToAmb() { if (flagMonPtaToAmb) { flagMonPtaToAmb = false; return true; } return false; }

/**
 * @brief Condición de transición CONFIG -> INICIO por pulsación del botón.
 * @return true si se pulsó el botón de configuración.
 */
bool condBotonConfigPresionado() { if(botonConfigPulsado){ botonConfigPulsado = false; return true; } return false; }

/**
 * @brief Condición de transición INICIO -> CONFIG por la tecla '#'.
 * @return true si se solicitó entrar a configuración.
 */
bool condTeclaHashPresionada() { if(transicionAConfig){ transicionAConfig = false; return true; } return false; }

/**
 * @brief Condición de disparo de alarma según el estado de monitoreo actual.
 * @details En MONITOR compara temperatura/luz; en MONITOR_PUERTAS compara Hall/micrófono,
 *          respetando el cooldown y el límite de 3 alarmas.
 * @return true si se deben superar los umbrales para activar la alarma.
 */
bool condDispararAlarma() { 
  State s = (State)stateMachine.GetState();
  if (s == ST_MONITOR) return (!alarmaCooldown && alarmaContador < 3 && tempActual > umbralTemp && rawLuzActual < umbralLuz); 
  if (s == ST_MONITOR_PUERTAS) return (!alarmaCooldownPuertas && alarmaContadorPuertas < 3 && rawHallActual > umbralHall && rawMicroActual > umbralMicro);
  return false;
}

/**
 * @brief Condición de regreso de ALARMA a MONITOR (alarma normalizada).
 * @return true si la alarma debe normalizarse.
 */
bool condNormalizarAlarma() { if (alarmaAMonitor) { alarmaAMonitor = false; return true; } return false; }

/**
 * @brief Condición de transición de ALARMA a GESTION (tras 3 alarmas).
 * @return true si se debe entrar a gestión de umbrales.
 */
bool condIrAGestion() { if (alarmaAGestion) { alarmaAGestion = false; return true; } return false; }

/**
 * @brief Condición de transición GESTION -> INICIO.
 * @return true si se finalizó la gestión de umbrales.
 */
bool condGestionAInicio() { if (transicionGestionAInicio) { transicionGestionAInicio = false; return true; } return false; }

/**
 * @brief Condición de transición a CAMBIO_CLAVE por clave expirada.
 * @return true si se requiere cambiar la clave.
 */
bool condReqCambioClave() { if (reqCambioClave) { reqCambioClave = false; return true; } return false; }

/**
 * @brief Condición de cierre de sesión (MONITOR -> INICIO).
 * @return true si el usuario cerró sesión.
 */
bool condCierreSesion() { if (forzarCierreSesion) { forzarCierreSesion = false; monitorDesdeInicio = false; return true; } return false; }

/**
 * @brief Condición de acceso concedido (INICIO/CAMBIO_CLAVE -> MONITOR).
 * @return true si el acceso fue concedido.
 */
bool condAccesoConcedido() { if (accesoConcedido) { accesoConcedido = false; monitorDesdeInicio = true; return true; } return false; }

/**
 * @brief Lee el teclado en INICIO para capturar el PIN o entrar a configuración.
 * @details Acumula dígitos enmascarados en el LCD; la tecla '#' solicita ir a CONFIG.
 *          Al completar LONG_CONTRA dígitos evalúa la contraseña.
 */
void tareaTeclado() {
  if(stateMachine.GetState() != ST_INICIO || idxInput >= LONG_CONTRA || tareaErrorClave.IsActive() || tareaRfidToMonitor.IsActive() || tareaFueraHorario.IsActive()) return;
  char key = keypad.getKey(); 
  if(!key) return;
  if(key == '#') { transicionAConfig = true; return; }
  lcd.setCursor(idxInput, 1); lcd.print('*'); 
  ingresado[idxInput++] = key;
  if(idxInput == LONG_CONTRA) evaluarContrasena();
}

/**
 * @brief Compara el PIN ingresado contra las tarjetas registradas.
 * @details Si encuentra coincidencia procesa el acceso; si no, incrementa los intentos
 *          fallidos y fuerza el bloqueo al tercer intento.
 */
void evaluarContrasena() {
  ingresado[LONG_CONTRA] = '\0';
  int idxEncontrado = -1;
  uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
  for (int i=0; i<count; i++) {
    CardData c; eepromReadCard(i, &c);
    if (c.isActive && strcmp(c.password, ingresado) == 0) { idxEncontrado = i; break; }
  }

  if (idxEncontrado != -1) {
     procesarAccesoUsuario(idxEncontrado);
  } else {
     intentosFallidos++;
     if (intentosFallidos >= 3) {
        forzarBloqueo = true;
        intentosFallidos = 0;
     } else {
        lcd.clear(); lcd.setCursor(0,0); lcd.print("PIN INCORRECTO");
        lcd.setCursor(0,1); lcd.print("INTENTO: "); lcd.print(intentosFallidos); lcd.print("/3");
        tareaErrorClave.Start();
     }
  }
}

/**
 * @brief Gestiona el teclado durante el estado CONFIG.
 * @details Captura el PIN al registrar una tarjeta (STEP_WAIT_PIN) y la guarda en EEPROM;
 *          también detecta la secuencia "ABC" para formatear la EEPROM.
 */
void tareaTecladoConfig() {
  if(stateMachine.GetState() != ST_CONFIG || eepromYaEvaluada) return;

  char key = keypad.getKey(); 
  if(!key) return;

  if (configStep == STEP_WAIT_PIN) {
    if (idxConfigTeclado < LONG_CONTRA) {
       configCardTemporal.password[idxConfigTeclado++] = key;
       lcd.setCursor(idxConfigTeclado - 1, 1); lcd.print('*');
       if (idxConfigTeclado == LONG_CONTRA) {
         configCardTemporal.password[LONG_CONTRA] = '\0';
         configCardTemporal.isActive = true;
         configCardTemporal.usosClave = 0;

         uint8_t count = EEPROM.read(EEPROM_ADDR_COUNT);
         eepromWriteCard(count, &configCardTemporal);
         EEPROM.update(EEPROM_ADDR_COUNT, count + 1);

         Serial.print("\nGUARDADO: "); Serial.println(configCardTemporal.userName);
         lcd.clear(); lcd.setCursor(0, 0); lcd.print("¡TARJETA GUARDADA!");
         tareaMsgConfigDelay.Start();
         idxConfigTeclado = 0; 
       }
    }
    return;
  }

  if(idxConfigTeclado < 3) configBufferTeclado[idxConfigTeclado++] = key;
  if(idxConfigTeclado == 3) {
    configBufferTeclado[3] = '\0'; eepromYaEvaluada = true;
    if(strcmp(configBufferTeclado, "ABC") == 0) {
      lcd.clear(); lcd.setCursor(0,0); lcd.print("BORRANDO EEPROM");
      Serial.println("\nFORMATEO SISTEMA...");
      for(int i = 0; i < EEPROM.length(); i++) EEPROM.update(i, 0);
      clockInitialized = false; 
      lcd.setCursor(0,1); lcd.print("COMPLETO"); 
      tareaFormatDelay.Start(); return;
    } else { 
      idxConfigTeclado = 0; eepromYaEvaluada = false; 
      memset(configBufferTeclado, 0, sizeof(configBufferTeclado));
    }
  }
}

/**
 * @brief Gestiona la lectura RFID en los estados CONFIG e INICIO.
 * @details En CONFIG asocia el UID a la tarjeta temporal en registro; en INICIO busca la
 *          tarjeta y procesa el acceso, bloqueando si no está registrada.
 */
void tareaRFID() {
  State est = (State)stateMachine.GetState();
  if(est != ST_CONFIG && est != ST_INICIO) return;
  if(est == ST_CONFIG && !configEsperandoRFID) return;
  if(est == ST_INICIO && (tareaRfidToMonitor.IsActive() || tareaFueraHorario.IsActive())) return;

  byte uid[RFID_UID_LEN];
  if(leerRFID(uid)) {
    if(est == ST_CONFIG) {
      memcpy(configCardTemporal.uid, uid, RFID_UID_LEN); 
      configRFIDValido = true; configEsperandoRFID = false;
      lcd.clear(); lcd.setCursor(0,0); lcd.print(">TARJETA OK<"); 
      lcd.setCursor(0,1); lcd.print("Escriba usuario...");
      Serial.println("\nTARJETA LEIDA."); 
      Serial.print("> "); 
      configStep = STEP_USER; serialIdx = 0;
    } else if(est == ST_INICIO) {
      int idx = eepromFindCardByUID(uid);
      if(idx >= 0) procesarAccesoUsuario(idx);
      else { Serial.println("\nNo registrada."); forzarBloqueo = true; }
    }
  }
}

/**
 * @brief Gestiona el teclado en el estado CAMBIO_CLAVE.
 * @details Captura la nueva clave; si coincide con la anterior muestra error, de lo
 *          contrario la guarda en EEPROM y concede acceso al monitoreo.
 */
void tareaTecladoCambioClave() {
  if (stateMachine.GetState() != ST_CAMBIO_CLAVE || tareaErrorCambioClave.IsActive() || tareaRfidToMonitor.IsActive()) return;
  char key = keypad.getKey();
  if (!key) return;

  bufferNuevaClave[idxNuevaClave++] = key;
  lcd.setCursor(5 + idxNuevaClave, 1); lcd.print('*');

  if (idxNuevaClave == LONG_CONTRA) {
    bufferNuevaClave[LONG_CONTRA] = '\0';
    CardData c; eepromReadCard(usuarioActualIdx, &c);
    
    if (strcmp(bufferNuevaClave, c.password) == 0) {
       lcd.clear(); lcd.setCursor(0,0); lcd.print("ERROR: MISMA");
       lcd.setCursor(0,1); lcd.print("CLAVE ANTERIOR");
       tareaErrorCambioClave.Start();
    } else {
       strcpy(c.password, bufferNuevaClave);
       c.usosClave = 1; 
       eepromWriteCard(usuarioActualIdx, &c);
       lcd.clear(); lcd.setCursor(0,0); lcd.print("CLAVE GUARDADA");
       reqCambioClave = false;
       tareaRfidBuzzerOn.Start();
       tareaRfidToMonitor.Start();
    }
  }
}

/**
 * @brief Detecta la tecla 'D' para cerrar sesión durante el monitoreo.
 */
void tareaTecladoSesion() {
  State s = (State)stateMachine.GetState();
  if (s == ST_MONITOR || s == ST_MONITOR_PUERTAS) {
    char key = keypad.getKey();
    if (key == 'D') {
      forzarCierreSesion = true;
      Serial.println("\n>> SESION CERRADA <<");
    }
  }
}

/**
 * @brief Lee el puerto serial durante la configuración y arma líneas completas.
 * @details Acumula caracteres hasta recibir salto de línea y delega el procesamiento
 *          a procesarEntradaSerial(). Se inhibe en los pasos que esperan RFID o PIN.
 */
void tareaConfigSerial() {
  if (stateMachine.GetState() != ST_CONFIG || configStep == STEP_WAIT_RFID || configStep == STEP_WAIT_PIN) return;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (serialIdx > 0) procesarEntradaSerial(); }
    else if (serialIdx < 63) serialBuffer[serialIdx++] = c;
  }
}

/**
 * @brief Detecta el flanco de pulsación del botón de configuración e inicia el antirrebote.
 */
void tareaBotonConfig() {
  if(stateMachine.GetState() != ST_CONFIG) return;
  static bool lastState = HIGH;
  bool currentState = digitalRead(PIN_BTN_CONFIG);
  if(lastState == HIGH && currentState == LOW) tareaDebounceConfig.Start();
  lastState = currentState;
}

/**
 * @brief Callback de entrada al estado GESTION (cambio de umbrales).
 * @details Prepara la pantalla para introducir el primer umbral, ya sea de temperatura
 *          o de Hall según el origen de las alarmas repetidas.
 */
void onEnterUmbral() {
  apagarLEDs(); lcd.clear(); lcd.setCursor(0,0); lcd.print("CAMBIA UMBRALES");
  digitalWrite(PIN_AZUL, HIGH); memset(umbralBuffer, 0, sizeof(umbralBuffer));
  idxUmbralTeclado = 0; umbralEsperandoTemp = true; gestionListaParaSalir = false; transicionGestionAInicio = false;

  if (gestionParaMonitorPuertas) { lcd.setCursor(0,1); lcd.print("H>"); } 
  else { lcd.setCursor(0,1); lcd.print("T>"); }
}

/**
 * @brief Callback de salida del estado GESTION: reinicia contadores de alarma del grupo gestionado.
 */
void onLeaveUmbral() { 
  apagarLEDs(); lcd.clear(); 
  if (gestionParaMonitorPuertas) { alarmaContadorPuertas = 0; alarmaCooldownPuertas = false; } 
  else { alarmaContador = 0; alarmaCooldown = false; }
  forzarBloqueo = false;
}

/**
 * @brief Gestiona el teclado para introducir los nuevos umbrales en GESTION.
 * @details Con '#' confirma cada valor (temp/luz o Hall/micro), 'D' inserta el punto
 *          decimal y '*' sale del estado una vez completados ambos umbrales.
 */
void tareaTecladoUmbral() {
  if ((State)stateMachine.GetState() != ST_GESTION) return;
  char key = keypad.getKey();
  if (!key) return;

  if (key == '#') {
    umbralBuffer[idxUmbralTeclado] = '\0';
    float val = atof(umbralBuffer);

    if (gestionParaMonitorPuertas) {
      if (umbralEsperandoTemp && val > 0) {
        umbralHall = val; umbralEsperandoTemp = false; idxUmbralTeclado = 0;
        memset(umbralBuffer, 0, sizeof(umbralBuffer));
        lcd.clear(); lcd.setCursor(0,0); lcd.print("H OK: "); lcd.print(umbralHall, 0); lcd.setCursor(0,1); lcd.print("M>");
      } else if (!umbralEsperandoTemp && val > 0) {
        umbralMicro = val; lcd.clear(); lcd.setCursor(0,0); lcd.print("UMBRALES OK");
        lcd.setCursor(0,1); lcd.print("H:"); lcd.print(umbralHall, 0); lcd.print(" M:"); lcd.print(umbralMicro, 0);
        gestionListaParaSalir = true;
      }
    } else {
      if (umbralEsperandoTemp && val > 0) {
        umbralTemp = val; umbralEsperandoTemp = false; idxUmbralTeclado = 0;
        memset(umbralBuffer, 0, sizeof(umbralBuffer));
        lcd.clear(); lcd.setCursor(0,0); lcd.print("T OK: "); lcd.print(umbralTemp, 1); lcd.setCursor(0,1); lcd.print("L>");
      } else if (!umbralEsperandoTemp && val > 0) {
        umbralLuz = (int)val; lcd.clear(); lcd.setCursor(0,0); lcd.print("UMBRALES OK");
        lcd.setCursor(0,1); lcd.print("T:"); lcd.print(umbralTemp, 0); lcd.print(" L:"); lcd.print(umbralLuz);
        gestionListaParaSalir = true;
      }
    }
  } 
  else if (key == '*') { if (gestionListaParaSalir) transicionGestionAInicio = true; } 
  else if (idxUmbralTeclado < 5) {
    char c = (key == 'D') ? '.' : key;
    if ((c >= '0' && c <= '9') || (c == '.' && strchr(umbralBuffer, '.') == NULL)) {
      umbralBuffer[idxUmbralTeclado++] = c; umbralBuffer[idxUmbralTeclado] = '\0';
      lcd.setCursor(2,1); lcd.print("        "); lcd.setCursor(2,1); lcd.print(umbralBuffer);
    }
  }
}

/**
 * @brief Configuración inicial del sistema (se ejecuta una vez al arrancar).
 * @details Inicializa periféricos (LCD, pines, SPI, RFID, servo), carga la EEPROM,
 *          define las transiciones y callbacks de la máquina de estados y fija el
 *          estado inicial en CONFIG.
 */
void setup() {
  Serial.begin(9600); 
  while(!Serial);
  lcd.begin(16,2); lcd.clear(); lcd.print("  INICIANDO...");

  tareaInicioSistema.Start();

  pinMode(PIN_VERDE, OUTPUT); pinMode(PIN_AZUL, OUTPUT); pinMode(PIN_ROJO, OUTPUT); 
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_LUZ, INPUT_PULLUP); pinMode(PIN_BTN_CONFIG, INPUT_PULLUP);

  digitalWrite(PIN_BUZZER, LOW); apagarLEDs(); SPI.begin(); rfid.PCD_Init(); eepromCargarSistema(); 
  servoPuerta.attach(PIN_SERVO); servoPuerta.write(0); 

  stateMachine.AddTransition(ST_INICIO,  ST_BLOQUEO, condBloqueoActivo);
  stateMachine.AddTransition(ST_INICIO,  ST_CAMBIO_CLAVE, condReqCambioClave);
  stateMachine.AddTransition(ST_INICIO,  ST_MONITOR, condAccesoConcedido);
  stateMachine.AddTransition(ST_CAMBIO_CLAVE, ST_MONITOR, condAccesoConcedido);
  
  stateMachine.AddTransition(ST_BLOQUEO, ST_INICIO, condFinBloqueo);
  stateMachine.AddTransition(ST_MONITOR, ST_MONITOR_PUERTAS, condMonAmbToPta);
  stateMachine.AddTransition(ST_MONITOR_PUERTAS, ST_MONITOR, condMonPtaToAmb);

  stateMachine.AddTransition(ST_CONFIG,  ST_INICIO,  condBotonConfigPresionado);
  stateMachine.AddTransition(ST_INICIO,  ST_CONFIG,  condTeclaHashPresionada);
  
  stateMachine.AddTransition(ST_MONITOR, ST_ALARMA, condDispararAlarma);
  stateMachine.AddTransition(ST_MONITOR_PUERTAS, ST_ALARMA, condDispararAlarma);
  stateMachine.AddTransition(ST_ALARMA, ST_MONITOR, condNormalizarAlarma);
  stateMachine.AddTransition(ST_ALARMA, ST_GESTION, condIrAGestion);
  stateMachine.AddTransition(ST_GESTION, ST_INICIO, condGestionAInicio);
  stateMachine.AddTransition(ST_MONITOR, ST_INICIO, condCierreSesion);
  stateMachine.AddTransition(ST_MONITOR_PUERTAS, ST_INICIO, condCierreSesion);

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
  stateMachine.SetOnEntering(ST_CAMBIO_CLAVE, onEnterCambioClave);

  stateMachine.SetState((uint8_t)ST_CONFIG, false, true);
  Serial.println("\n >>SISTEMA LISTO.<<");
}

/**
 * @brief Bucle principal (se ejecuta continuamente).
 * @details Actualiza el reloj interno, todas las tareas asíncronas y la máquina de
 *          estados, y luego ejecuta las tareas de teclado, RFID, serial y botón.
 */
void loop() {
  if (!sistemaIniciado) { tareaInicioSistema.Update(); return; }

  actualizarRelojInterno();

  tareaMonAmbToPta.Update(); tareaMonPtaToAmb.Update(); tareaCooldownAmb.Update(); tareaCooldownPta.Update();
  tareaSalirBloqueo.Update(); tareaFinAlarma.Update(); tareaLeerTemperatura.Update(); tareaLeerLuz.Update();
  tareaLeerSensoresPuerta.Update(); tareaBlinkLED.Update(); tareaDebounceConfig.Update();
  tareaRfidBuzzerOn.Update(); tareaRfidBuzzerOff.Update(); tareaRfidToMonitor.Update();
  tareaMsgConfigDelay.Update(); tareaFormatDelay.Update(); tareaCuentaRegresivaBloqueo.Update();
  tareaErrorClave.Update(); tareaErrorCambioClave.Update(); tareaFueraHorario.Update();

  stateMachine.Update();

  tareaTeclado();
  tareaTecladoCambioClave();
  tareaTecladoSesion();
  tareaTecladoConfig();
  tareaRFID();
  tareaConfigSerial();
  tareaBotonConfig();
  tareaTecladoUmbral();
}