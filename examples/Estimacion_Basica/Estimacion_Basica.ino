/*
  Ejemplo: Estimacion_Basica
  Libreria: SoftActuator_EKF

  Muestra como configurar los parametros del actuador y ejecutar el
  Filtro de Kalman Extendido de 4 estados usando un sensor de presion
  y una valvula binaria (u = 1 inflado, u = 0 venteo).
*/

#include <SoftActuator_EKF.h>

// Frecuencia de ejecucion del EKF 
const float FRECUENCIA_HZ      = 60.0f;
const float DT                 = 1.0f / FRECUENCIA_HZ;
const unsigned long PERIODO_US = (unsigned long)(1000000.0f / FRECUENCIA_HZ);

// Condiciones neumaticas locales
const float P_ATM = 101.325f; // Presion atmosferica local (kPa absolutos)
const float P_SUM = 34.50f;   // Presion de suministro (kPa manometricos)

SoftActuator_EKF ekf;

uint8_t u = 0;                // Comando binario de valvula: 1 = inflado, 0 = venteo
unsigned long tCiclo = 0;
unsigned long tPrint = 0;

// Plantilla de lectura de presion: reemplaza el contenido por la lectura real de tu sensor en kPa absolutos
// Ejemplo: return presionManometrica + P_ATM;
float leerPresionAbsoluta() {
  return P_ATM; // Sin sensor conectado simula presion atmosferica en reposo
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // 1) Configurar parametros (por defecto usa los del modelo base; descomenta lo que necesites)
  ParametrosEKF cfg;

  // --- Entorno neumatico ---
  cfg.pAtm = P_ATM;
  cfg.pSum = P_SUM;

  // --- Fisica del actuador ---
  // cfg.V0         = 5.20e-6f; // Volumen base en reposo (m^3)
  // cfg.c          = 2.09e-8f; // Expansion volumetrica (m^3/deg)
  // cfg.a1         = 18.50f;   // Amortiguamiento viscoso (s^-1)
  // cfg.a0Ini      = 115.00f;  // Rigidez efectiva inicial (s^-2)
  // cfg.b0         = 209.13f;  // Ganancia neumatica (deg / (kPa * s^2))
  // cfg.tauP       = 0.080f;   // Constante de tiempo de linea neumatica (s)
  // cfg.gamma      = 1.4f;     // Coeficiente politropico del aire
  // cfg.thetaEqMax = 90.0f;    // Tope angular de equilibrio en ley de flujo (deg)

  // --- Covarianzas de ruido (Q diagonal y R escalar) ---
  // cfg.q11        = 1.0e-6f;  // deg^2
  // cfg.q22        = 1.0e-4f;  // (deg/s)^2
  // cfg.q33        = 1.0e-3f;  // kPa^2
  // cfg.q44        = 1.8e-3f;  // (s^-2)^2
  // cfg.R          = 3.6e-3f;  // kPa^2

  // --- Reglas de supervision (gating adaptativo y clamping fisico) ---
  // cfg.usarGating   = true;   // true = habilita gating en Q44 | false = Q44 siempre activo
  // cfg.umbralP      = 0.5f;   // Umbral |dP/dt| para el gating (kPa/s)
  // cfg.usarClamping = true;   // true = acota angulo >= 0 y a0 en [a0Min, a0Max]
  // cfg.a0Min        = 50.0f;  // Limite inferior de rigidez (s^-2)
  // cfg.a0Max        = 300.0f; // Limite superior de rigidez (s^-2)

  // 2) Inicializar el estimador
  ekf.configurar(cfg);

  Serial.println("SoftActuator_EKF listo.");
  tCiclo = micros();
  tPrint = millis();
}

void loop() {
  // Lazo periodico no bloqueante a FRECUENCIA_HZ
  if (micros() - tCiclo >= PERIODO_US) {
    tCiclo += PERIODO_US;

    float pAbs = leerPresionAbsoluta();

    // Si tu sensor entrega dato nuevo en cada ciclo:
    ekf.actualizar(pAbs, u, DT);

    // Si tu sensor es mas lento que FRECUENCIA_HZ:
    //   ekf.predecir(u, DT);
    //   if (hayDatoNuevo) ekf.corregir(pAbs);
  }

  // Mostrar los 4 estados estimados cada 100 ms
  if (millis() - tPrint >= 100) {
    tPrint = millis();
    Serial.print("Ang: ");        Serial.print(ekf.angulo(), 2);
    Serial.print(" deg | Vel: "); Serial.print(ekf.velocidad(), 2);
    Serial.print(" deg/s | P: "); Serial.print(ekf.presion(), 2);
    Serial.print(" kPa | a0: ");  Serial.print(ekf.rigidez(), 2);
    Serial.println(" s^-2");
  }
}