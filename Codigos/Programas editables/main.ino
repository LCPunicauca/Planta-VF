/*
  ===========================================================================
  M-DUINO / ARDUINO MEGA PRINCIPAL
  CONTROL POWERFLEX 4M + LECTURA ENCODER + HMI PYTHON

  FUNCIONES:
    - Controla variador PowerFlex 4M:
        * Marcha adelante
        * Marcha reversa
        * Stop
        * Referencia de frecuencia 0-10 V
    - Lee encoder incremental:
        * Pulsos por segundo
        * RPM calculadas según PPR
    - Comunica con la interfaz Python por USB Serial.

  CONFIGURACIÓN DEL VARIADOR:
    P104 = 0    Frecuencia mínima
    P105 = 60   Frecuencia máxima
    P106 = 2    Fuente arranque por terminales
    P108 = 2    Referencia velocidad por entrada analógica 0-10 V

  CONEXIONES VFD:
    PIN_FWD    -> PowerFlex borne 02, marcha adelante
    PIN_REV    -> PowerFlex borne 03, marcha reversa
    PIN_ANALOG -> PowerFlex borne 13, referencia 0-10 V
    GND        -> PowerFlex borne 04, común digital
    GND        -> PowerFlex borne 14, común analógico

  CONEXIÓN ENCODER:
    Encoder señal A/Z -> PIN_ENCODER, pin 2 o pin 3
    Encoder GND       -> GND
    Encoder 5 V       -> 5 V, según tu cableado

  COMANDOS DESDE HMI:
    PING
    CTRL_REF,20.00
    CTRL_START,1
    CTRL_START,0
    CTRL_REV,1
    CTRL_REV,0
    CTRL_DIST,1
    CTRL_DIST,0
    PID,1.5000,0.8000,0.0500
    STATUS
    HELP

  RESPUESTAS HACIA HMI:
    PONG,M_DUINO_POWERFLEX_ENCODER
    ACK,...
    ERR,...
    ENC,PPS,RPM,PULSOS,VENTANA_MS
    STAT,refHz,pwm,voltaje,estado,marcha,reversa,disturbio,kc,ti,td,pps,rpm

  ===========================================================================
*/


// ===========================================================================
// PINES M-DUINO / MEGA
// ===========================================================================

// Pines de control del variador
#define PIN_FWD     37   // Salida digital -> PowerFlex borne 02, adelante
#define PIN_REV     36   // Salida digital -> PowerFlex borne 03, reversa
#define PIN_ANALOG   4   // Salida analógica 0-10 V -> PowerFlex borne 13

// Pin del encoder.
// Puedes usar 2 o 3.
// Cambia aquí si necesitas usar el pin 3.
const byte PIN_ENCODER = 2;


// ===========================================================================
// CONFIGURACIÓN DEL VARIADOR
// ===========================================================================
const float FREQ_MAX_HZ = 60.0;
const float FREQ_MIN_HZ = 0.0;


// ===========================================================================
// CONFIGURACIÓN DEL ENCODER
// ===========================================================================

// Encoder de 1000 pulsos por revolución
const unsigned int PPR_ENCODER = 950;

// Tiempo de muestreo del encoder.
// Tú lo dejaste en 20 ms para lectura más rápida.
const unsigned long INTERVALO_MUESTREO_MS = 20;

// Filtro antirruido en microsegundos.
// Para señales esperadas alrededor de 10 kHz, el periodo ronda 100 us.
// Este filtro de 7 us rechaza ruido rápido sin afectar la señal útil.
const unsigned long MIN_INTERVALO_PULSO_US = 7;

/*
  Factor de cálculo de pulsos por segundo.

  Matemáticamente lo ideal sería:
      PPS = pulsosVentana * 1000 / intervalo_ms

  Pero tú ajustaste a 950.0 para calibrar mejor la lectura.
  Si más adelante quieres volver al cálculo exacto, cambia 950.0 por 1000.0.
*/
const float FACTOR_ESCALA_PPS = 950.0;


// ===========================================================================
// CONFIGURACIÓN DE ENVÍO A HMI
// ===========================================================================

// Cada cuánto se envía el estado completo STAT hacia Python.
const unsigned long INTERVALO_STATUS_MS = 200;


// ===========================================================================
// VARIABLES DEL ENCODER
// ===========================================================================
volatile unsigned long contadorPulsos = 0;
volatile unsigned long ultimoPulsoUs = 0;

unsigned long tiempoAnteriorEncoderMs = 0;

float encoderPPS = 0.0;
float encoderRPM = 0.0;
unsigned long encoderPulsosVentana = 0;
unsigned long encoderVentanaMs = 0;


// ===========================================================================
// VARIABLES DEL VARIADOR
// ===========================================================================
float frecuenciaReferenciaHz = 0.0;
String estadoVariador = "PARADO";

bool marchaActiva = false;
bool reversaActiva = false;
bool disturbioActivo = false;


// ===========================================================================
// VARIABLES PID
// ===========================================================================
float pidKc = 0.0;
float pidTi = 0.0;
float pidTd = 0.0;


// ===========================================================================
// VARIABLES DE TIEMPO Y COMUNICACIÓN
// ===========================================================================
unsigned long tiempoAnteriorStatusMs = 0;

String bufferUSB = "";


// ===========================================================================
// PROTOTIPOS
// ===========================================================================
void isrEncoder();

void actualizarEncoder();
void enviarDatosEncoder();

void procesarComandoHMI(String cmd);
void leerComandosUSB();

void setFrecuencia(float hz);
void arrancarAdelante();
void arrancarReversa();
void pararVariador();

void aplicarPID(float kc, float ti, float td);

void enviarEstadoHMI();
void mostrarStatus();
void mostrarAyuda();

void enviarACK(String mensaje);
void enviarERR(String mensaje);


// ===========================================================================
// SETUP
// ===========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_FWD, OUTPUT);
  pinMode(PIN_REV, OUTPUT);
  pinMode(PIN_ANALOG, OUTPUT);

  pinMode(PIN_ENCODER, INPUT);

  // Estado seguro al arrancar
  digitalWrite(PIN_FWD, LOW);
  digitalWrite(PIN_REV, LOW);
  analogWrite(PIN_ANALOG, 0);

  // Verificación del pin de encoder
  if (digitalPinToInterrupt(PIN_ENCODER) == NOT_AN_INTERRUPT) {
    Serial.println("ERROR:PIN_ENCODER_NO_INTERRUPT");
    while (true) {
      // Detener si el pin no soporta interrupción
    }
  }

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENCODER),
    isrEncoder,
    RISING
  );

  frecuenciaReferenciaHz = 0.0;
  estadoVariador = "PARADO";
  marchaActiva = false;
  reversaActiva = false;
  disturbioActivo = false;

  tiempoAnteriorEncoderMs = millis();
  tiempoAnteriorStatusMs = millis();

  Serial.println("READY,M_DUINO_POWERFLEX_ENCODER");
  Serial.print("PIN_ENCODER,");
  Serial.println(PIN_ENCODER);

  mostrarAyuda();
}


// ===========================================================================
// LOOP
// ===========================================================================
void loop() {
  leerComandosUSB();
  actualizarEncoder();

  unsigned long ahoraMs = millis();

  if (ahoraMs - tiempoAnteriorStatusMs >= INTERVALO_STATUS_MS) {
    tiempoAnteriorStatusMs = ahoraMs;
    enviarEstadoHMI();
  }
}


// ===========================================================================
// INTERRUPCIÓN DEL ENCODER
// ===========================================================================
void isrEncoder() {
  unsigned long ahoraUs = micros();

  if (ahoraUs - ultimoPulsoUs >= MIN_INTERVALO_PULSO_US) {
    contadorPulsos++;
    ultimoPulsoUs = ahoraUs;
  }
}


// ===========================================================================
// ACTUALIZACIÓN DEL ENCODER
// ===========================================================================
void actualizarEncoder() {
  unsigned long tiempoActualMs = millis();

  if (tiempoActualMs - tiempoAnteriorEncoderMs >= INTERVALO_MUESTREO_MS) {
    unsigned long intervaloRealMs = tiempoActualMs - tiempoAnteriorEncoderMs;
    tiempoAnteriorEncoderMs = tiempoActualMs;

    unsigned long pulsosVentana = 0;

    noInterrupts();
    pulsosVentana = contadorPulsos;
    contadorPulsos = 0;
    interrupts();

    encoderPulsosVentana = pulsosVentana;
    encoderVentanaMs = intervaloRealMs;

    encoderPPS = (pulsosVentana * FACTOR_ESCALA_PPS) / intervaloRealMs;
    encoderRPM = (encoderPPS * 60.0) / PPR_ENCODER;

    enviarDatosEncoder();
  }
}


void enviarDatosEncoder() {
  /*
    Formato enviado a la HMI:

      ENC,PPS,RPM,PULSOS,VENTANA_MS

    Ejemplo:

      ENC,9740.0,584.4,205,20
  */

  Serial.print("ENC,");
  Serial.print(encoderPPS, 1);
  Serial.print(",");
  Serial.print(encoderRPM, 1);
  Serial.print(",");
  Serial.print(encoderPulsosVentana);
  Serial.print(",");
  Serial.println(encoderVentanaMs);
}


// ===========================================================================
// LECTURA DE COMANDOS USB DESDE HMI
// ===========================================================================
void leerComandosUSB() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      bufferUSB.trim();

      if (bufferUSB.length() > 0) {
        procesarComandoHMI(bufferUSB);
      }

      bufferUSB = "";
    } else if (c != '\r') {
      bufferUSB += c;
    }
  }
}


// ===========================================================================
// PROCESAMIENTO DE COMANDOS HMI
// ===========================================================================
void procesarComandoHMI(String cmd) {
  cmd.trim();

  // -------------------------------------------------------------------------
  // PING
  // -------------------------------------------------------------------------
  if (cmd == "PING") {
    Serial.println("PONG,M_DUINO_POWERFLEX_ENCODER");
  }

  // -------------------------------------------------------------------------
  // CTRL_REF,35.50
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("CTRL_REF,")) {
    String valorStr = cmd.substring(String("CTRL_REF,").length());
    valorStr.trim();

    float hz = valorStr.toFloat();

    if (hz < FREQ_MIN_HZ || hz > FREQ_MAX_HZ) {
      enviarERR("CTRL_REF fuera de rango");
    } else {
      setFrecuencia(hz);
      enviarACK("CTRL_REF");
    }
  }

  // -------------------------------------------------------------------------
  // CTRL_START,1 o CTRL_START,0
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("CTRL_START,")) {
    int valor = cmd.substring(String("CTRL_START,").length()).toInt();

    if (valor == 1) {
      marchaActiva = true;

      if (reversaActiva) {
        arrancarReversa();
      } else {
        arrancarAdelante();
      }

      enviarACK("CTRL_START,1");
    } else {
      marchaActiva = false;
      pararVariador();
      enviarACK("CTRL_START,0");
    }
  }

  // -------------------------------------------------------------------------
  // CTRL_REV,1 o CTRL_REV,0
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("CTRL_REV,")) {
    int valor = cmd.substring(String("CTRL_REV,").length()).toInt();

    reversaActiva = (valor == 1);

    if (marchaActiva) {
      if (reversaActiva) {
        arrancarReversa();
      } else {
        arrancarAdelante();
      }
    } else {
      enviarACK(reversaActiva ? "CTRL_REV,1" : "CTRL_REV,0");
    }
  }

  // -------------------------------------------------------------------------
  // CTRL_DIST,1 o CTRL_DIST,0
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("CTRL_DIST,")) {
    int valor = cmd.substring(String("CTRL_DIST,").length()).toInt();

    disturbioActivo = (valor == 1);

    enviarACK(disturbioActivo ? "CTRL_DIST,1" : "CTRL_DIST,0");
  }

  // -------------------------------------------------------------------------
  // PID,Kc,Ti,Td
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("PID,")) {
    int p1 = cmd.indexOf(',');
    int p2 = cmd.indexOf(',', p1 + 1);
    int p3 = cmd.indexOf(',', p2 + 1);

    if (p1 > 0 && p2 > p1 && p3 > p2) {
      float kc = cmd.substring(p1 + 1, p2).toFloat();
      float ti = cmd.substring(p2 + 1, p3).toFloat();
      float td = cmd.substring(p3 + 1).toFloat();

      aplicarPID(kc, ti, td);
      enviarACK("PID");
    } else {
      enviarERR("PID formato incorrecto");
    }
  }

  // -------------------------------------------------------------------------
  // STATUS
  // -------------------------------------------------------------------------
  else if (cmd == "STATUS" || cmd == "status") {
    mostrarStatus();
  }

  // -------------------------------------------------------------------------
  // HELP
  // -------------------------------------------------------------------------
  else if (cmd == "HELP" || cmd == "help") {
    mostrarAyuda();
  }

  // -------------------------------------------------------------------------
  // Compatibilidad manual: F
  // -------------------------------------------------------------------------
  else if (cmd == "F" || cmd == "f") {
    marchaActiva = true;
    reversaActiva = false;
    arrancarAdelante();
    enviarACK("F");
  }

  // -------------------------------------------------------------------------
  // Compatibilidad manual: R
  // -------------------------------------------------------------------------
  else if (cmd == "R" || cmd == "r") {
    marchaActiva = true;
    reversaActiva = true;
    arrancarReversa();
    enviarACK("R");
  }

  // -------------------------------------------------------------------------
  // Compatibilidad manual: S
  // -------------------------------------------------------------------------
  else if (cmd == "S" || cmd == "s") {
    marchaActiva = false;
    pararVariador();
    enviarACK("S");
  }

  // -------------------------------------------------------------------------
  // Compatibilidad manual: Hz:35.5
  // -------------------------------------------------------------------------
  else if (cmd.startsWith("Hz:") || cmd.startsWith("hz:") || cmd.startsWith("HZ:")) {
    String valorStr = cmd.substring(3);
    valorStr.trim();

    float hz = valorStr.toFloat();

    if (hz < FREQ_MIN_HZ || hz > FREQ_MAX_HZ) {
      enviarERR("Hz fuera de rango");
    } else {
      setFrecuencia(hz);
      enviarACK("Hz");
    }
  }

  // -------------------------------------------------------------------------
  // Comando desconocido
  // -------------------------------------------------------------------------
  else {
    enviarERR("Comando no reconocido: " + cmd);
  }
}


// ===========================================================================
// CONTROL DEL VARIADOR
// ===========================================================================
void setFrecuencia(float hz) {
  hz = constrain(hz, FREQ_MIN_HZ, FREQ_MAX_HZ);

  int pwm = (int)((hz / FREQ_MAX_HZ) * 255.0);
  float voltaje = (hz / FREQ_MAX_HZ) * 10.0;

  analogWrite(PIN_ANALOG, pwm);

  frecuenciaReferenciaHz = hz;

  Serial.print("ACK,FREQ,");
  Serial.print(hz, 2);
  Serial.print(",");
  Serial.print(pwm);
  Serial.print(",");
  Serial.println(voltaje, 2);
}


void arrancarAdelante() {
  digitalWrite(PIN_REV, LOW);
  digitalWrite(PIN_FWD, HIGH);

  estadoVariador = "ADELANTE";
  marchaActiva = true;
  reversaActiva = false;

  Serial.println("ACK,MARCHA,ADELANTE");
}


void arrancarReversa() {
  digitalWrite(PIN_FWD, LOW);
  digitalWrite(PIN_REV, HIGH);

  estadoVariador = "REVERSA";
  marchaActiva = true;
  reversaActiva = true;

  Serial.println("ACK,MARCHA,REVERSA");
}


void pararVariador() {
  digitalWrite(PIN_FWD, LOW);
  digitalWrite(PIN_REV, LOW);
  analogWrite(PIN_ANALOG, 0);

  frecuenciaReferenciaHz = 0.0;
  estadoVariador = "PARADO";
  marchaActiva = false;

  Serial.println("ACK,VARIADOR,PARADO");
}


// ===========================================================================
// PID
// ===========================================================================
void aplicarPID(float kc, float ti, float td) {
  if (kc < 0) kc = 0;
  if (ti < 0) ti = 0;
  if (td < 0) td = 0;

  pidKc = kc;
  pidTi = ti;
  pidTd = td;

  Serial.print("ACK,PID,");
  Serial.print(pidKc, 4);
  Serial.print(",");
  Serial.print(pidTi, 4);
  Serial.print(",");
  Serial.println(pidTd, 4);
}


// ===========================================================================
// STATUS HACIA HMI
// ===========================================================================
void enviarEstadoHMI() {
  /*
    Formato:

      STAT,refHz,pwm,voltaje,estado,marcha,reversa,disturbio,kc,ti,td,pps,rpm

    Ejemplo:

      STAT,20.00,85,3.33,ADELANTE,1,0,0,1.0000,0.0000,0.0000,9740.0,584.4
  */

  int pwm = (int)((frecuenciaReferenciaHz / FREQ_MAX_HZ) * 255.0);
  float voltaje = (frecuenciaReferenciaHz / FREQ_MAX_HZ) * 10.0;

  Serial.print("STAT,");
  Serial.print(frecuenciaReferenciaHz, 2);
  Serial.print(",");
  Serial.print(pwm);
  Serial.print(",");
  Serial.print(voltaje, 2);
  Serial.print(",");
  Serial.print(estadoVariador);
  Serial.print(",");
  Serial.print(marchaActiva ? 1 : 0);
  Serial.print(",");
  Serial.print(reversaActiva ? 1 : 0);
  Serial.print(",");
  Serial.print(disturbioActivo ? 1 : 0);
  Serial.print(",");
  Serial.print(pidKc, 4);
  Serial.print(",");
  Serial.print(pidTi, 4);
  Serial.print(",");
  Serial.print(pidTd, 4);
  Serial.print(",");
  Serial.print(encoderPPS, 1);
  Serial.print(",");
  Serial.println(encoderRPM, 1);
}


void mostrarStatus() {
  int pwm = (int)((frecuenciaReferenciaHz / FREQ_MAX_HZ) * 255.0);
  float voltaje = (frecuenciaReferenciaHz / FREQ_MAX_HZ) * 10.0;

  Serial.println("========== STATUS M-DUINO ==========");
  Serial.print("Estado variador: ");
  Serial.println(estadoVariador);

  Serial.print("Referencia Hz: ");
  Serial.println(frecuenciaReferenciaHz, 2);

  Serial.print("PWM: ");
  Serial.println(pwm);

  Serial.print("Voltaje 0-10 V: ");
  Serial.println(voltaje, 2);

  Serial.print("Marcha: ");
  Serial.println(marchaActiva ? "SI" : "NO");

  Serial.print("Reversa: ");
  Serial.println(reversaActiva ? "SI" : "NO");

  Serial.print("Disturbio: ");
  Serial.println(disturbioActivo ? "SI" : "NO");

  Serial.print("PID Kc: ");
  Serial.println(pidKc, 4);

  Serial.print("PID Ti: ");
  Serial.println(pidTi, 4);

  Serial.print("PID Td: ");
  Serial.println(pidTd, 4);

  Serial.print("Encoder PPS: ");
  Serial.println(encoderPPS, 1);

  Serial.print("Encoder RPM: ");
  Serial.println(encoderRPM, 1);

  Serial.print("Pulsos ventana: ");
  Serial.println(encoderPulsosVentana);

  Serial.print("Ventana encoder ms: ");
  Serial.println(encoderVentanaMs);

  Serial.println("====================================");
}


void mostrarAyuda() {
  Serial.println("--------------------------------------------");
  Serial.println("COMANDOS DISPONIBLES:");
  Serial.println("PING");
  Serial.println("CTRL_REF,35.50");
  Serial.println("CTRL_START,1");
  Serial.println("CTRL_START,0");
  Serial.println("CTRL_REV,1");
  Serial.println("CTRL_REV,0");
  Serial.println("CTRL_DIST,1");
  Serial.println("CTRL_DIST,0");
  Serial.println("PID,1.5000,0.8000,0.0500");
  Serial.println("STATUS");
  Serial.println("HELP");
  Serial.println("");
  Serial.println("Compatibilidad manual:");
  Serial.println("F");
  Serial.println("R");
  Serial.println("S");
  Serial.println("Hz:35.5");
  Serial.println("--------------------------------------------");
}


// ===========================================================================
// RESPUESTAS
// ===========================================================================
void enviarACK(String mensaje) {
  Serial.print("ACK,");
  Serial.println(mensaje);
}


void enviarERR(String mensaje) {
  Serial.print("ERR,");
  Serial.println(mensaje);
}