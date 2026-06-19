/*
  Arduino Mega contador de encoder

  Objetivo:
    - Contar pulsos del encoder.
    - Calcular pulsos por segundo.
    - Calcular RPM según PPR.
    - Enviar datos al Mega principal por Serial1.

  Encoder:
    1000 pulsos por revolución.

  Entrada:
    Encoder señal A -> pin 2 o pin 3 del Arduino Mega.

  Comunicación:
    Mega contador TX1 pin 18 -> Mega principal RX1 pin 19.
    GND Mega contador        -> GND Mega principal.

  Formato enviado:
    ENC,PPS,RPM,PULSOS,VENTANA_MS

  Ejemplo:
    ENC,9740.0,584.4,487,50
*/

// ======================================================
// CONFIGURACIÓN PRINCIPAL
// ======================================================

// Cambia este valor según el pin que puedas usar:
// Opciones válidas en este código: 2 o 3
const byte PIN_ENCODER = 2;

// Encoder de 1000 pulsos por revolución
const unsigned int PPR_ENCODER = 1000;

// Tiempo de muestreo
const unsigned long INTERVALO_MUESTREO_MS = 20;

// Filtro antirruido en microsegundos.
// Para 40 kHz, el periodo es 25 us.
// Un filtro entre 5 us y 15 us ayuda a rechazar ruido rápido.
// Si cuenta de más, prueba subirlo a 12 o 15.
const unsigned long MIN_INTERVALO_PULSO_US = 7;

// ======================================================
// VARIABLES INTERNAS
// ======================================================

volatile unsigned long contadorPulsos = 0;
volatile unsigned long ultimoPulsoUs = 0;

unsigned long tiempoAnteriorMs = 0;

void setup() {
  pinMode(PIN_ENCODER, INPUT);

  Serial.begin(115200);    // USB para monitor serial
  Serial1.begin(115200);   // TX1 pin 18 hacia Mega principal RX1 pin 19

  // Verificación básica del pin
  if (digitalPinToInterrupt(PIN_ENCODER) == NOT_AN_INTERRUPT) {
    Serial.println("ERROR: El pin seleccionado no soporta interrupción.");
    Serial1.println("ERROR:PIN_NO_INTERRUPT");
    while (true) {
      // Detener programa si el pin no sirve
    }
  }

  attachInterrupt(
    digitalPinToInterrupt(PIN_ENCODER),
    isrEncoder,
    RISING
  );

  tiempoAnteriorMs = millis();

  Serial.println("READY,MEGA_CONTADOR_ENCODER");
  Serial.print("Pin encoder configurado: ");
  Serial.println(PIN_ENCODER);

  Serial1.println("READY,MEGA_CONTADOR_ENCODER");
}

void loop() {
  unsigned long tiempoActualMs = millis();

  if (tiempoActualMs - tiempoAnteriorMs >= INTERVALO_MUESTREO_MS) {
    unsigned long intervaloRealMs = tiempoActualMs - tiempoAnteriorMs;
    tiempoAnteriorMs = tiempoActualMs;

    unsigned long pulsosVentana = 0;

    noInterrupts();
    pulsosVentana = contadorPulsos;
    contadorPulsos = 0;
    interrupts();

    float pulsosPorSegundo = (pulsosVentana * 950.0) / intervaloRealMs;
    float rpm = (pulsosPorSegundo * 60.0) / PPR_ENCODER;

    enviarDatos(pulsosPorSegundo, rpm, pulsosVentana, intervaloRealMs);
  }

  leerComandos();
}

void isrEncoder() {
  unsigned long ahoraUs = micros();

  // Filtro para ignorar pulsos demasiado cercanos.
  // Sirve para reducir conteos falsos por ruido.
  if (ahoraUs - ultimoPulsoUs >= MIN_INTERVALO_PULSO_US) {
    contadorPulsos++;
    ultimoPulsoUs = ahoraUs;
  }
}

void enviarDatos(
  float pulsosPorSegundo,
  float rpm,
  unsigned long pulsosVentana,
  unsigned long intervaloRealMs
) {
  /*
    Formato:
      ENC,PPS,RPM,PULSOS,VENTANA_MS

    Ejemplo:
      ENC,9740.0,584.4,487,50
  */

  // Enviar al Mega principal
  Serial1.print("ENC,");
  Serial1.print(pulsosPorSegundo, 1);
  Serial1.print(",");
  Serial1.print(rpm, 1);
  Serial1.print(",");
  Serial1.print(pulsosVentana);
  Serial1.print(",");
  Serial1.println(intervaloRealMs);

  // Imprimir también por USB para depuración
  Serial.print("ENC,");
  Serial.print(pulsosPorSegundo, 1);
  Serial.print(",");
  Serial.print(rpm, 1);
  Serial.print(",");
  Serial.print(pulsosVentana);
  Serial.print(",");
  Serial.println(intervaloRealMs);

  Serial.print("Pulsos/s: ");
  Serial.println(pulsosPorSegundo, 1);

  Serial.print("RPM: ");
  Serial.println(rpm, 1);

  Serial.print("Pulsos ventana: ");
  Serial.println(pulsosVentana);

  Serial.print("Ventana real ms: ");
  Serial.println(intervaloRealMs);

  Serial.println("------------------------------");
}

void leerComandos() {
  // Comandos desde USB
  if (Serial.available() > 0) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();

    if (comando == "PING") {
      Serial.println("PONG,MEGA_CONTADOR_ENCODER");
    }
  }

  // Comandos desde Mega principal
  if (Serial1.available() > 0) {
    String comando = Serial1.readStringUntil('\n');
    comando.trim();

    if (comando == "PING") {
      Serial1.println("PONG,MEGA_CONTADOR_ENCODER");
    }
  }
}