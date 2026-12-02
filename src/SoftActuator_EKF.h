#ifndef SOFTACTUATOR_EKF_H
#define SOFTACTUATOR_EKF_H

#include <Arduino.h>

struct ParametrosEKF {
  // Parametros fisicos del actuador (valores nominales del modelo base)
  float V0         = 5.20e-6f; // Volumen base en reposo (m^3)
  float c          = 2.09e-8f; // Factor de expansion volumetrica (m^3/deg)
  float a1         = 18.50f;   // Coeficiente de amortiguamiento viscoso (s^-1)
  float a0Ini      = 115.00f;  // Rigidez efectiva inicial (s^-2)
  float b0         = 209.13f;  // Ganancia neumatica (deg / (kPa * s^2))
  float tauP       = 0.080f;   // Constante de tiempo de la linea neumatica (s)
  float gamma      = 1.4f;     // Coeficiente politropico del aire
  float thetaEqMax = 90.0f;    // Tope angular de equilibrio en la ley de flujo (deg)

  // Condiciones pneumaticas locales (kPa)
  float pAtm       = 101.325f; // Presion atmosferica absoluta local (nivel del mar por defecto)
  float pSum       = 34.50f;   // Presion manometrica de suministro (editable)

  // Matrices de ruido de proceso (Q diagonal) y medicion (R escalar)
  float q11        = 1.0e-6f;  // Confianza cinematica (deg^2)
  float q22        = 1.0e-4f;  // Incertidumbre dinamica / histeresis ((deg/s)^2)
  float q33        = 1.0e-3f;  // Fluctuaciones de presion (kPa^2)
  float q44        = 1.8e-3f;  // Difusion estocastica de rigidez ((s^-2)^2)
  float R          = 3.6e-3f;  // Varianza del ruido del sensor de presion (kPa^2)

  // Supervisión: gating adaptativo y clamping fisico
  float umbralP    = 0.5f;     // Umbral |dP/dt| para habilitar Q44 (kPa/s)
  float a0Min      = 50.0f;    // Limite inferior de rigidez efectiva (s^-2)
  float a0Max      = 300.0f;   // Limite superior de rigidez efectiva (s^-2)
  bool  usarGating   = true;   // Activa/desactiva gating adaptativo en Q44
  bool  usarClamping = true;   // Activa/desactiva proyeccion fisica de estados
};

class SoftActuator_EKF {
  public:
    void configurar(const ParametrosEKF& params = ParametrosEKF());
    void reiniciar();

    // Ejecucion separada (ideal cuando sensor y lazo corren a distinta frecuencia)
    void predecir(uint8_t u, float dt);
    void corregir(float pAbs);

    // Ejecucion combinada (cuando hay medicion nueva en cada ciclo)
    void actualizar(float pAbs, uint8_t u, float dt);

    // Lectura de los 4 estados estimados
    float angulo()    const { return x[0]; } // theta (deg)
    float velocidad() const { return x[1]; } // theta_punto (deg/s)
    float presion()   const { return x[2]; } // P absoluta (kPa)
    float rigidez()   const { return x[3]; } // a0 (s^-2)

    // Acceso opcional a la varianza de rigidez (P44) y tasa de presion
    float varianzaRigidez() const { return P[3][3]; }
    float tasaPresion()     const { return dpdt; }

  private:
    ParametrosEKF cfg;
    float x[4];      // Vector de estado: [theta, vel, P, a0]
    float P[4][4];   // Matriz de covarianza 4x4

    // Memoria causal para calcular |dP/dt| en el gating
    bool  tieneMed = false;
    float pAnt     = 0.0f;
    float dtMed    = 0.0f;
    float dpdt     = 0.0f;
};

#endif