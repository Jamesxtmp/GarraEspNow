#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║                                                                           ║
// ║               ⚠️  ADVERTENCIA CRÍTICA DE SEGURIDAD  ⚠️                   ║
// ║                                                                           ║
// ║  SERVO CANAL 5 (GARRA/FLEXÓMETRO):                                       ║
// ║  • LÍMITE MÍNIMO ABSOLUTO: 110°                                          ║
// ║  • Cualquier valor menor puede QUEMAR EL MOTOR                           ║
// ║  • Protección implementada en múltiples capas del código                 ║
// ║                                                                           ║
// ║  🛑 NO MODIFICAR O DESACTIVAR LAS PROTECCIONES DE SEGURIDAD 🛑           ║
// ║  🛑 PROTEGIDO CONTRA ERRORES HUMANOS Y DE IA 🛑                          ║
// ║                                                                           ║
// ║  Protecciones activas:                                                   ║
// ║  1. setServoAngle() - Validación en tiempo de ejecución                 ║
// ║  2. processCalibrationCommand() - Validación de comandos seriales       ║
// ║  3. setup() - Posición inicial segura                                    ║
// ║  4. Variables globales - Valor mínimo predeterminado seguro             ║
// ║                                                                           ║
// ╚═══════════════════════════════════════════════════════════════════════════╝

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver();

#define USMIN 500
#define USMAX 2400
#define SERVO_FREQ 50
#define VERBOSE true

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║  ⚠️  PROTECCIÓN CRÍTICA DE SEGURIDAD - SERVO CANAL 5 (GARRA)  ⚠️        ║
// ║                                                                           ║
// ║  LÍMITE MÍNIMO ABSOLUTO: 110 GRADOS                                      ║
// ║  CUALQUIER VALOR MENOR PUEDE QUEMAR EL MOTOR                             ║
// ║                                                                           ║
// ║  ⛔ NO MODIFICAR BAJO NINGUNA CIRCUNSTANCIA ⛔                            ║
// ║  ⛔ PROTEGIDO CONTRA ERRORES HUMANOS Y DE IA ⛔                           ║
// ╚═══════════════════════════════════════════════════════════════════════════╝
#define SERVO_5_MIN_SAFETY 110  // ⚠️ CRÍTICO: NO CAMBIAR - PROTECCIÓN DE HARDWARE

typedef struct struct_message {
  int flexor;
  float oscX;
  float oscY;
  float oscZ;
  float aceX;
  float aceY;
  float aceZ;
} struct_message;

struct_message incomingData;

// Variables de calibración globales (modificables vía serial)
float g_s0min = 0,     g_s0max = 180; //S0
float g_s1min = 90,     g_s1max = 180; //S1
float g_s2min = 90,     g_s2max = 180; //S2
float g_s3min = 90,     g_s3max = 180; //S3
float g_s4min = 0,     g_s4max = 180; //S4
// ⚠️ PROTECCIÓN CRÍTICA: S5 (GARRA) - MÍNIMO ABSOLUTO 110° ⚠️
float g_s5min = 110,    g_s5max = 180; //S5 - ⛔ NUNCA MENOR A 110° ⛔

// Rangos de sensores
float g_axmin = 0,    g_axmax = 8;   // aceX
float g_aymin = -4,    g_aymax = 4;   // aceY
float g_azmin = -2,    g_azmax = 5;   // aceZ
float g_oxmin = -50.0,   g_oxmax = 0.0;   // oscX
float g_oymin = -30.0,   g_oymax = 110.0;   // oscY
float g_fmin = 1360.0,   g_fmax = 650.0;   // flexor

// ╔═══════════════════════════════════════════════════════════════════════════╗
// ║  Sistema de Acumulación de Posición Basado en Cambios de Movimiento     ║
// ║  Para mantener la posición de los servos cuando la mano está quieta     ║
// ╚═══════════════════════════════════════════════════════════════════════════╝

// Posiciones acumuladas para cada servo (rango 0-180)
float accumulated_pos_0 = 0.0;    // Servo 0 (aceY)
float accumulated_pos_1 = 150.0;  // Servo 1 (aceX)
float accumulated_pos_2 = 180.0;  // Servo 2 (aceZ)

// Valores de referencia (auto-calibración de offset en reposo)
float offset_aceX = 0.0;  // Se auto-calibra al inicio (~2.5)
float offset_aceY = 0.0;  // Se auto-calibra al inicio (~1.0)
float offset_aceZ = 0.0;  // Se auto-calibra al inicio (~0.0)

// Valores anteriores de aceleración para detectar cambios
float prev_aceX = 0.0;
float prev_aceY = 0.0;
float prev_aceZ = 0.0;

// Control de calibración automática
bool is_calibrated = false;
int calibration_samples = 0;
const int CALIBRATION_SAMPLES_NEEDED = 10;  // Promediar primeras 10 muestras

// Configuración del sistema de acumulación
float ACCEL_THRESHOLD = 0.3;      // Umbral mínimo de cambio para considerar movimiento (m/s²) - Más bajo = más sensible
float SENSITIVITY = 20.0;         // Factor de sensibilidad: más alto = más movimiento por delta - Aumentado para movimientos suaves
float SMOOTHING = 0.5;            // Suavizado de movimiento (0.0 = sin suavizar, 1.0 = suavizado máximo) - Menos suavizado = más respuesta

static double mapDouble(double x, double in_min, double in_max, double out_min, double out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Función para mover servo e imprimir en serial
void setServoAngle(uint8_t n, double angle) {
  // ╔═══════════════════════════════════════════════════════════════════╗
  // ║  ⚠️  PROTECCIÓN DE SEGURIDAD HARDWARE - SERVO 5 (GARRA)  ⚠️      ║
  // ║  LÍMITE CRÍTICO: Canal 5 NUNCA puede ser < 110°                  ║
  // ║  Reducir este límite PUEDE QUEMAR EL MOTOR                        ║
  // ║  ⛔ NO MODIFICAR ESTA PROTECCIÓN ⛔                                ║
  // ╚═══════════════════════════════════════════════════════════════════╝
  if (n == 5 && angle < SERVO_5_MIN_SAFETY) {
    angle = SERVO_5_MIN_SAFETY;  // ⚠️ PROTECCIÓN CRÍTICA: Forzar mínimo seguro
    Serial.printf("⚠️  ADVERTENCIA: Canal 5 limitado a %.0f° (mínimo seguro)\n", angle);
  }
  
  // Límites generales para otros servos
  if (angle < 0) {
    angle = 0;
  }
  if (angle > 180) {
    angle = 180;
  }
  
  double pulse = mapDouble(angle, 0, 180, USMIN, USMAX);
  pca.writeMicroseconds(n, static_cast<uint16_t>(pulse));
}

// CALLBACK: Recepción de datos
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingBytes, int len) {
  (void)mac;
  
  // Debug: mostrar tamaño de estructura esperada
  static bool first_time = true;
  if (first_time) {
    Serial.printf("DEBUG: Tamaño estructura esperada: %d bytes\n", (int)sizeof(struct_message));
    Serial.printf("DEBUG: Bytes recibidos: %d\n", len);
    first_time = false;
  }
  
  memcpy(&incomingData, incomingBytes, sizeof(incomingData));

  // Debug: mostrar datos crudos recibidos
  Serial.printf("DEBUG RAW: flexor=%d, oscX=%.2f, oscY=%.2f, oscZ=%.2f, aceX=%.2f, aceY=%.2f, aceZ=%.2f\n",
    incomingData.flexor, incomingData.oscX, incomingData.oscY, incomingData.oscZ,
    incomingData.aceX, incomingData.aceY, incomingData.aceZ);

  // ╔═════════════════════════════════════════════════════════════════════════╗
  // ║  AUTO-CALIBRACIÓN DE OFFSET (primeras muestras con mano en reposo)    ║
  // ╚═════════════════════════════════════════════════════════════════════════╝
  if (!is_calibrated) {
    // Acumular muestras para promediar el offset de reposo
    offset_aceX += incomingData.aceX;
    offset_aceY += incomingData.aceY;
    offset_aceZ += incomingData.aceZ;
    calibration_samples++;
    
    if (calibration_samples >= CALIBRATION_SAMPLES_NEEDED) {
      // Calcular promedios
      offset_aceX /= CALIBRATION_SAMPLES_NEEDED;
      offset_aceY /= CALIBRATION_SAMPLES_NEEDED;
      offset_aceZ /= CALIBRATION_SAMPLES_NEEDED;
      
      // Inicializar valores anteriores con los offsets
      prev_aceX = offset_aceX;
      prev_aceY = offset_aceY;
      prev_aceZ = offset_aceZ;
      
      is_calibrated = true;
      
      Serial.println("\n╔══════════════════════════════════════════════════════╗");
      Serial.println("║     ✓ AUTO-CALIBRACIÓN DE OFFSET COMPLETADA         ║");
      Serial.println("╚══════════════════════════════════════════════════════╝");
      Serial.printf("  Offset aceX: %.2f m/s²\n", offset_aceX);
      Serial.printf("  Offset aceY: %.2f m/s²\n", offset_aceY);
      Serial.printf("  Offset aceZ: %.2f m/s²\n", offset_aceZ);
      Serial.println("  Sistema listo para detectar movimientos\n");
    } else {
      Serial.printf("Calibrando... (%d/%d)\n", calibration_samples, CALIBRATION_SAMPLES_NEEDED);
      return; // No procesar servos durante calibración
    }
  }

  // ╔═════════════════════════════════════════════════════════════════════════╗
  // ║  SISTEMA DE ACUMULACIÓN - Mantiene posición cuando la mano está quieta ║
  // ╚═════════════════════════════════════════════════════════════════════════╝
  
  // 1. Restar offsets para obtener valores relativos al reposo
  float aceX_rel = incomingData.aceX - offset_aceX;
  float aceY_rel = incomingData.aceY - offset_aceY;
  float aceZ_rel = incomingData.aceZ - offset_aceZ;
  
  // 2. Calcular cambios (deltas) en la aceleración relativa
  float delta_aceX = aceX_rel - (prev_aceX - offset_aceX);
  float delta_aceY = aceY_rel - (prev_aceY - offset_aceY);
  float delta_aceZ = aceZ_rel - (prev_aceZ - offset_aceZ);
  
  // Invertir eje X para que la dirección coincida con el movimiento natural
  delta_aceX = -delta_aceX;
  
  // 3. Aplicar suavizado a los deltas para evitar jitter
  delta_aceX *= (1.0 - SMOOTHING);
  delta_aceY *= (1.0 - SMOOTHING);
  delta_aceZ *= (1.0 - SMOOTHING);
  
  // 4. Actualizar posiciones acumuladas solo si hay movimiento significativo
  if (fabs(delta_aceY) > ACCEL_THRESHOLD) {
    accumulated_pos_0 += delta_aceY * SENSITIVITY;
    accumulated_pos_0 = constrain(accumulated_pos_0, g_s0min, g_s0max);
  }
  
  if (fabs(delta_aceX) > ACCEL_THRESHOLD) {
    accumulated_pos_1 += delta_aceX * SENSITIVITY;
    accumulated_pos_1 = constrain(accumulated_pos_1, g_s1min, g_s1max);
  }
  
  if (fabs(delta_aceZ) > ACCEL_THRESHOLD) {
    accumulated_pos_2 += delta_aceZ * SENSITIVITY;
    accumulated_pos_2 = constrain(accumulated_pos_2, g_s2min, g_s2max);
  }
  
  // 5. Guardar valores actuales para el próximo ciclo
  prev_aceX = incomingData.aceX;
  prev_aceY = incomingData.aceY;
  prev_aceZ = incomingData.aceZ;
  
  // 5. Giroscopios y flexor siguen usando mapeo directo (son valores absolutos)
  float ch4 = mapDouble(incomingData.oscX, g_oxmin, g_oxmax, g_s3min, g_s3max);    // oscX -> S3
  float ch3 = mapDouble(incomingData.oscY, g_oymin, g_oymax, g_s4min, g_s4max);    // oscY -> S4
  float ch5 = mapDouble(incomingData.flexor, g_fmin, g_fmax, g_s5min, g_s5max);    // flexor -> S5

  // ═══════════════════════════════════════════════════════════════════
  // APLICAR POSICIONES A LOS SERVOS
  // ═══════════════════════════════════════════════════════════════════
  
  // Canal 0: Acelerometro Y (con acumulación)
  setServoAngle(0, accumulated_pos_0);

  // Canal 1: Acelerometro X (con acumulación) - DESCOMENTADO
  setServoAngle(1, accumulated_pos_1);

  // Canal 2: Acelerometro Z (con acumulación) - DESCOMENTADO
  setServoAngle(2, accumulated_pos_2);

  // Canal 3: Giroscopio Y (mapeo directo)
  setServoAngle(3, ch3); 

  // Canal 4: Giroscopio X (mapeo directo)
  setServoAngle(4, ch4);

  // Canal 5: Flexometro (Garra) (mapeo directo)
  setServoAngle(5, ch5);

  if (VERBOSE) {
    // Enviar valores de sensores en formato parseable para Python
    // Formato: SENSOR:RAW_VALUE:CANAL_VALUE
    Serial.printf("aceX:%.2f:%.1f (rel:%.2f, delta:%.2f)\n", incomingData.aceX, accumulated_pos_1, aceX_rel, delta_aceX);
    Serial.printf("aceY:%.2f:%.1f (rel:%.2f, delta:%.2f)\n", incomingData.aceY, accumulated_pos_0, aceY_rel, delta_aceY);
    Serial.printf("aceZ:%.2f:%.1f (rel:%.2f, delta:%.2f)\n", incomingData.aceZ, accumulated_pos_2, aceZ_rel, delta_aceZ);
    Serial.printf("oscX:%.2f:%.1f\n", incomingData.oscX, ch4);
    Serial.printf("oscY:%.2f:%.1f\n", incomingData.oscY, ch3);
    Serial.printf("flexor:%.0f:%.1f\n", (float)incomingData.flexor, ch5);
  }
  

}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);

  // --- VALORES INICIALES SOLICITADOS (HOME POS) ---
  Serial.println("Estableciendo posiciones iniciales...");
  setServoAngle(0, 0);   // Canal 0: 0 grados
  setServoAngle(1, 150); // Canal 1: 150 grados
  setServoAngle(2, 180); // Canal 2: 180 grados
  setServoAngle(3, 50);  // Canal 3: 50 grados
  setServoAngle(4, 0);   // Canal 4: 0 grados
  // ╔═══════════════════════════════════════════════════════════════════╗
  // ║  ⚠️  PROTECCIÓN CRÍTICA - SERVO 5 (GARRA)  ⚠️                    ║
  // ║  🛑 NUNCA USAR VALOR MENOR A 110° - PUEDE QUEMAR EL MOTOR 🛑     ║
  // ╚═══════════════════════════════════════════════════════════════════╝
  setServoAngle(5, 110); // Canal 5: 110 grados 🛑 MÍNIMO ABSOLUTO - NO REDUCIR 🛑
  // ------------------------------------------------

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Bucle de seguridad para asegurar MAC válida (evitar 00:00:00...)
  while (WiFi.macAddress() == "00:00:00:00:00:00") {
    Serial.println("Iniciando radio WiFi...");
    delay(500);
  }

  // Sincronización de canal con el emisor
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error en ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(OnDataRecv);
  Serial.print("Receptor listo. MAC: ");
  Serial.println(WiFi.macAddress());
  
  // Confirmar que las protecciones de seguridad están activas
  Serial.println("╔════════════════════════════════════════════════════════╗");
  Serial.println("║  ✓ PROTECCIÓN CRÍTICA ACTIVA: Servo 5 (Garra)        ║");
  Serial.printf("║  ✓ Límite mínimo de seguridad: %d°                    ║\n", SERVO_5_MIN_SAFETY);
  Serial.println("║  ✓ Sistema protegido contra errores                  ║");
  Serial.println("╚════════════════════════════════════════════════════════╝");
  
  Serial.println("\n╔════════════════════════════════════════════════════════╗");
  Serial.println("║     SISTEMA DE ACUMULACIÓN DE POSICIÓN ACTIVO         ║");
  Serial.println("╚════════════════════════════════════════════════════════╝");
  Serial.println("El sistema mantiene la posición cuando la mano está quieta");
  Serial.printf("  Threshold: %.2f m/s² | Sensitivity: %.1f | Smoothing: %.2f\n", 
                ACCEL_THRESHOLD, SENSITIVITY, SMOOTHING);
  Serial.println("  Comandos: RESET (resetear) | HELP (ayuda)\n");
}

// Función para procesar comandos de calibración
void processCalibrationCommand(String data) {
  // Formato esperado: CAL:NOMBRE:MIN:MAX
  // Ejemplo: CAL:S0:0:180 o CAL:ACEX:-10.5:6.5
  
  if (!data.startsWith("CAL:")) {
    return;
  }
  
  data.remove(0, 4); // Quitar "CAL:"
  
  int sep1 = data.indexOf(':');
  if (sep1 == -1) return;
  
  String paramName = data.substring(0, sep1);
  data.remove(0, sep1 + 1);
  
  int sep2 = data.indexOf(':');
  if (sep2 == -1) return;
  
  float minVal = data.substring(0, sep2).toFloat();
  float maxVal = data.substring(sep2 + 1).toFloat();
  
  // Actualizar la variable correspondiente
  if (paramName == "S0") {
    g_s0min = minVal; g_s0max = maxVal;
    Serial.printf("CAL: S0 -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "S1") {
    g_s1min = minVal; g_s1max = maxVal;
    Serial.printf("CAL: S1 -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "S2") {
    g_s2min = minVal; g_s2max = maxVal;
    Serial.printf("CAL: S2 -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "S3") {
    g_s3min = minVal; g_s3max = maxVal;
    Serial.printf("CAL: S3 -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "S4") {
    g_s4min = minVal; g_s4max = maxVal;
    Serial.printf("CAL: S4 -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "S5") {
    // ╔═══════════════════════════════════════════════════════════════════╗
    // ║  ⚠️  PROTECCIÓN CRÍTICA DE SEGURIDAD - SERVO 5 (GARRA)  ⚠️       ║
    // ║  El mínimo NUNCA puede ser menor a 110° (daño del motor)         ║
    // ║  🛑 PROTECCIÓN AUTOMÁTICA ACTIVADA 🛑                             ║
    // ╚═══════════════════════════════════════════════════════════════════╝
    if (minVal < SERVO_5_MIN_SAFETY) {
      Serial.printf("⚠️  ERROR CRÍTICO: S5 mínimo rechazado (%.1f°). Límite de seguridad: %.0f°\n", 
                    minVal, (float)SERVO_5_MIN_SAFETY);
      minVal = SERVO_5_MIN_SAFETY;  // Forzar valor seguro
    }
    g_s5min = minVal; 
    g_s5max = maxVal;
    Serial.printf("CAL: S5 -> min=%.1f° (protegido ≥%.0f°), max=%.1f°\n", 
                  minVal, (float)SERVO_5_MIN_SAFETY, maxVal);
  }
  else if (paramName == "ACEX") {
    g_axmin = minVal; g_axmax = maxVal;
    Serial.printf("CAL: aceX -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "ACEY") {
    g_aymin = minVal; g_aymax = maxVal;
    Serial.printf("CAL: aceY -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "ACEZ") {
    g_azmin = minVal; g_azmax = maxVal;
    Serial.printf("CAL: aceZ -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "OSCX") {
    g_oxmin = minVal; g_oxmax = maxVal;
    Serial.printf("CAL: oscX -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "OSCY") {
    g_oymin = minVal; g_oymax = maxVal;
    Serial.printf("CAL: oscY -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "FLEXOR") {
    g_fmin = minVal; g_fmax = maxVal;
    Serial.printf("CAL: flexor -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "THRESHOLD") {
    ACCEL_THRESHOLD = minVal;
    Serial.printf("CAL: THRESHOLD -> %.2f (umbral de detección de movimiento)\n", minVal);
  }
  else if (paramName == "SENSITIVITY") {
    SENSITIVITY = minVal;
    Serial.printf("CAL: SENSITIVITY -> %.2f (factor de sensibilidad del movimiento)\n", minVal);
  }
  else if (paramName == "SMOOTHING") {
    SMOOTHING = constrain(minVal, 0.0, 1.0);
    Serial.printf("CAL: SMOOTHING -> %.2f (suavizado 0=sin suavizar, 1=suavizado máximo)\n", SMOOTHING);
  }
  else {
    Serial.printf("CAL: Parámetro desconocido: %s\n", paramName.c_str());
  }
}

// Función para resetear posiciones acumuladas a valores iniciales
void resetAccumulatedPositions() {
  accumulated_pos_0 = 0.0;    // Servo 0 (aceY) -> posición inicial
  accumulated_pos_1 = 150.0;  // Servo 1 (aceX) -> posición inicial
  accumulated_pos_2 = 180.0;  // Servo 2 (aceZ) -> posición inicial
  
  prev_aceX = offset_aceX;
  prev_aceY = offset_aceY;
  prev_aceZ = offset_aceZ;
  
  // Mover servos a posiciones iniciales
  setServoAngle(0, accumulated_pos_0);
  setServoAngle(1, accumulated_pos_1);
  setServoAngle(2, accumulated_pos_2);
  
  Serial.println("✓ Posiciones acumuladas reseteadas a valores iniciales");
  Serial.printf("  S0=%.1f°, S1=%.1f°, S2=%.1f°\n", accumulated_pos_0, accumulated_pos_1, accumulated_pos_2);
}

// Función para recalibrar offsets
void recalibrateOffsets() {
  is_calibrated = false;
  calibration_samples = 0;
  offset_aceX = 0.0;
  offset_aceY = 0.0;
  offset_aceZ = 0.0;
  
  Serial.println("⟳ Recalibrando offsets... Mantén la mano quieta!");
}

void loop() {
  // Lógica para Python: control manual de servos y calibración
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    data.trim();
    
    // Comando RESET: resetear posiciones acumuladas
    if (data == "RESET") {
      resetAccumulatedPositions();
    }
    // Comando RECALIBRATE: recalibrar offsets de reposo
    else if (data == "RECALIBRATE") {
      recalibrateOffsets();
    }
    // Comando HELP: mostrar información del sistema de acumulación
    else if (data == "HELP") {
      Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
      Serial.println("║          SISTEMA DE ACUMULACIÓN DE POSICIÓN                   ║");
      Serial.println("╚════════════════════════════════════════════════════════════════╝");
      Serial.println("\nComandos disponibles:");
      Serial.println("  RESET              - Resetear posiciones acumuladas");
      Serial.println("  RECALIBRATE        - Recalibrar offsets (mantén mano quieta)");
      Serial.println("  HELP               - Mostrar esta ayuda");
      Serial.println("  CAL:THRESHOLD:X    - Ajustar umbral de movimiento (actual: " + String(ACCEL_THRESHOLD, 2) + ")");
      Serial.println("  CAL:SENSITIVITY:X  - Ajustar sensibilidad (actual: " + String(SENSITIVITY, 2) + ")");
      Serial.println("  CAL:SMOOTHING:X    - Ajustar suavizado 0-1 (actual: " + String(SMOOTHING, 2) + ")");
      Serial.println("\nOffsets calibrados (reposo):");
      Serial.printf("  Offset aceX: %.2f m/s²\n", offset_aceX);
      Serial.printf("  Offset aceY: %.2f m/s²\n", offset_aceY);
      Serial.printf("  Offset aceZ: %.2f m/s²\n", offset_aceZ);
      Serial.println("\nEstado actual:");
      Serial.printf("  Posición S0 (aceY): %.1f°\n", accumulated_pos_0);
      Serial.printf("  Posición S1 (aceX): %.1f°\n", accumulated_pos_1);
      Serial.printf("  Posición S2 (aceZ): %.1f°\n", accumulated_pos_2);
      Serial.printf("  Threshold: %.2f m/s²\n", ACCEL_THRESHOLD);
      Serial.printf("  Sensitivity: %.2f\n", SENSITIVITY);
      Serial.printf("  Smoothing: %.2f\n\n", SMOOTHING);
    }
    // Verificar si es un comando de calibración
    else if (data.startsWith("CAL:")) {
      processCalibrationCommand(data);
    }
    // Si no, es un comando de control directo de servo
    else {
      int sep = data.indexOf(':');
      if (sep != -1) {
        int ch = data.substring(0, sep).toInt();
        int ang = data.substring(sep + 1).toInt();
        if (ch >= 0 && ch < 16) {
          // ⚠️ PROTECCIÓN: Validar antes si es canal 5 con ángulo inseguro
          if (ch == 5 && ang < SERVO_5_MIN_SAFETY) {
            Serial.printf("⚠️  ERROR: Canal 5 no acepta ángulos < %d° (solicitado: %d°)\n",
                          SERVO_5_MIN_SAFETY, ang);
            Serial.printf("⚠️  Usando límite de seguridad: %d°\n", SERVO_5_MIN_SAFETY);
          }
          setServoAngle(ch, ang);  // setServoAngle() también tiene protección redundante
        }
      }
    }
  }
}