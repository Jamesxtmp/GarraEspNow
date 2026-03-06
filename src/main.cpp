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
float g_oxmin = -50.0,   g_oxmax = 0.0;   // oscX
float g_oymin = -30.0,   g_oymax = 110.0;   // oscY
float g_ozmin = -200.0,  g_ozmax = 200.0;  // oscZ
float g_fmin = 1360.0,   g_fmax = 650.0;   // flexor

// Posiciones fijas para zonas de gy
const float GY_HIGH_S1 = 100.0;
const float GY_HIGH_S2 = 180.0;
const float GY_HIGH_S3 = 70.0;

const float GY_LOW_S1 = 50.0;
const float GY_LOW_S2 = 180.0;
const float GY_LOW_S3 = 30.0;

// Variables para detección de cambios bruscos en Z (servo 0)
float prev_oscZ = 0.0;
bool servo0_state_high = false;  // false=30°, true=150°
float Z_DELTA_MIN = 15.0;        // Solo se acepta cambio brusco si |delta_z| >= 30
float Z_DELTA_MAX = 60.0;        // y |delta_z| <= 40
int z_valid_delta_count = 0;     // Debe cumplirse por 2 lecturas consecutivas
int z_last_valid_sign = 0;       // 1=positivo, -1=negativo, 0=sin signo válido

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
  (void)len;
  
  memcpy(&incomingData, incomingBytes, sizeof(incomingData));

  // Servo 0: solo cambia si |delta_z| esta en [30,40] por 2 lecturas consecutivas
  float current_oscZ = incomingData.oscZ;
  float delta_z = current_oscZ - prev_oscZ;
  float abs_delta_z = (delta_z >= 0.0) ? delta_z : -delta_z;
  int delta_sign = (delta_z > 0.0) ? 1 : ((delta_z < 0.0) ? -1 : 0);
  float ch0;

  bool is_valid_abrupt_change = (abs_delta_z >= Z_DELTA_MIN) && (abs_delta_z <= Z_DELTA_MAX) && (delta_sign != 0);

  if (is_valid_abrupt_change) {
    if (delta_sign == z_last_valid_sign) {
      z_valid_delta_count++;
    } else {
      z_valid_delta_count = 1;
      z_last_valid_sign = delta_sign;
    }

    if (z_valid_delta_count >= 2) {
      servo0_state_high = (delta_sign > 0);
      z_valid_delta_count = 0;
      z_last_valid_sign = 0;
    }
  } else {
    z_valid_delta_count = 0;
    z_last_valid_sign = 0;
  }
  
  ch0 = servo0_state_high ? 150.0 : 30.0;  // Mantiene estado actual
  prev_oscZ = current_oscZ;  // Guardar valor actual para próximo ciclo
  
  // Mapeo solicitado: gx->servo4, gy por zonas para servos 1-3.
  float ch4 = mapDouble(incomingData.oscX, g_oxmin, g_oxmax, g_s4min, g_s4max);    // gx -> S4
  float ch5 = mapDouble(incomingData.flexor, g_fmin, g_fmax, g_s5min, g_s5max);    // flexor -> S5

  // Regla de 3 para gy: 0% -> zona baja, 100% -> zona alta.
  float gy_percent = mapDouble(incomingData.oscY, g_oymin, g_oymax, 0.0, 100.0);
  gy_percent = constrain(gy_percent, 0.0f, 100.0f);
  float gy_ratio = gy_percent / 100.0f;

  float ch1 = GY_LOW_S1 + (GY_HIGH_S1 - GY_LOW_S1) * gy_ratio;
  float ch2 = GY_LOW_S2 + (GY_HIGH_S2 - GY_LOW_S2) * gy_ratio;
  float ch3 = GY_LOW_S3 + (GY_HIGH_S3 - GY_LOW_S3) * gy_ratio;

  // ═══════════════════════════════════════════════════════════════════
  // APLICAR POSICIONES A LOS SERVOS
  // ═══════════════════════════════════════════════════════════════════
  
  // Canal 0: Giroscopio Z (mapeo directo)
  setServoAngle(0, ch0);

  // Canal 1-3: Giroscopio Y proporcional (0..100%)
  setServoAngle(1, ch1);
  setServoAngle(2, ch2);
  setServoAngle(3, ch3);

  // Canal 4: Giroscopio X (mapeo directo)
  setServoAngle(4, ch4);

  // Canal 5: Flexometro (Garra) (mapeo directo)
  setServoAngle(5, ch5);

  if (VERBOSE) {
    Serial.printf("X:%.2f Y:%.2f Z:%.2f F:%d S0:%.1f\tS1:%.1f\tS2:%.1f\tS3:%.1f\tS4:%.1f\tS5:%.1f\n",
                  incomingData.oscX,
                  incomingData.oscY,
                  incomingData.oscZ,
                  incomingData.flexor,
                  ch0,
                  ch1,
                  ch2,
                  ch3,
                  ch4,
                  ch5);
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
  setServoAngle(0, 30);  // Canal 0: 30 grados (estado bajo inicial)
  setServoAngle(1, GY_LOW_S1); // Canal 1: zona baja gy
  setServoAngle(2, GY_LOW_S2); // Canal 2: zona baja gy
  setServoAngle(3, GY_LOW_S3); // Canal 3: zona baja gy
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
  Serial.println("║         CONTROL SOLO CON GIROSCOPIO ACTIVO            ║");
  Serial.println("╚════════════════════════════════════════════════════════╝");
  Serial.println("Mapeo:");
  Serial.println("  gx -> servo4 (0-180)");
  Serial.println("  gz -> servo0 (0-180)");
  Serial.println("  gy proporcional 0..100%:");
  Serial.println("    0% -> s1=50, s2=180, s3=50");
  Serial.println("    100% -> s1=100, s2=180, s3=60");
  Serial.println("  Comandos: HELP | CAL:* | control directo ch:ang\n");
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
    Serial.println("CAL: ACEX ignorado (acelerómetro desactivado)");
  }
  else if (paramName == "ACEY") {
    Serial.println("CAL: ACEY ignorado (acelerómetro desactivado)");
  }
  else if (paramName == "ACEZ") {
    Serial.println("CAL: ACEZ ignorado (acelerómetro desactivado)");
  }
  else if (paramName == "OSCX") {
    g_oxmin = minVal; g_oxmax = maxVal;
    Serial.printf("CAL: oscX -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "OSCY") {
    g_oymin = minVal; g_oymax = maxVal;
    Serial.printf("CAL: oscY -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "OSCZ") {
    g_ozmin = minVal; g_ozmax = maxVal;
    Serial.printf("CAL: oscZ -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else if (paramName == "FLEXOR") {
    g_fmin = minVal; g_fmax = maxVal;
    Serial.printf("CAL: flexor -> min=%.1f, max=%.1f\n", minVal, maxVal);
  }
  else {
    Serial.printf("CAL: Parámetro desconocido: %s\n", paramName.c_str());
  }
}

void loop() {
  // Lógica para Python: control manual de servos y calibración
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    data.trim();
    
    // Comando HELP: mostrar información del control con giroscopio
    if (data == "HELP") {
      Serial.println("\n╔════════════════════════════════════════════════════════════════╗");
      Serial.println("║             CONTROL BASADO EN GIROSCOPIO                      ║");
      Serial.println("╚════════════════════════════════════════════════════════════════╝");
      Serial.println("\nMapeo activo:");
      Serial.println("  gx -> servo4 (0-180)");
      Serial.println("  gz -> servo0 (0-180)");
      Serial.println("  gy proporcional (regla de 3):");
      Serial.println("    0%   -> s1=50, s2=180, s3=50");
      Serial.println("    100% -> s1=100, s2=180, s3=60");
      Serial.println("\nNormalización de gy:");
      Serial.printf("  gy_min=%.2f, gy_max=%.2f => gy%% entre 0 y 100\n", g_oymin, g_oymax);
      Serial.println("\nComandos disponibles:");
      Serial.println("  HELP               - Mostrar esta ayuda");
      Serial.println("  CAL:OSCX:MIN:MAX   - Calibrar rango de gx");
      Serial.println("  CAL:OSCY:MIN:MAX   - Calibrar rango de gy para 0..100%");
      Serial.println("  CAL:OSCZ:MIN:MAX   - Calibrar rango de gz");
      Serial.println("  CAL:FLEXOR:MIN:MAX - Calibrar rango de flexor");
      Serial.println("  ch:ang             - Control manual directo de servo\n");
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