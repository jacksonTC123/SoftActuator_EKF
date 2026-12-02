#include "SoftActuator_EKF.h"
#include <math.h>

void SoftActuator_EKF::configurar(const ParametrosEKF& params) {
  cfg = params;
  reiniciar();
}

void SoftActuator_EKF::reiniciar() {
  x[0] = 0.0f;
  x[1] = 0.0f;
  x[2] = cfg.pAtm;
  x[3] = cfg.a0Ini;

  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      P[i][j] = 0.0f;

  // Covarianza inicial P0
  P[0][0] = 1.0e-2f;
  P[1][1] = 1.0e-1f;
  P[2][2] = 1.0e-2f;
  P[3][3] = 1.0f;

  tieneMed = false;
  pAnt     = cfg.pAtm;
  dtMed    = 0.0f;
  dpdt     = 0.0f;
}

void SoftActuator_EKF::predecir(uint8_t u, float dt) {
  dtMed += dt;

  // 1) Ley de flujo neumatico: u = 1 (inflado), u = 0 (venteo)
  float pObj = (u == 1) ? (cfg.pAtm + cfg.pSum) : cfg.pAtm;

  float alpha     = 0.0f;
  float dAlpha_dP = 0.0f;

  // Ramas limitadas por presion (evita flujo inverso sobre pObj o bajo pAtm)
  bool limitado = (u == 1 && x[2] >= pObj) || (u == 0 && x[2] <= cfg.pAtm);

  if (!limitado) {
    float thEqBruto = cfg.b0 * (x[2] - cfg.pAtm) / cfg.a0Ini;
    float thEq = thEqBruto;
    if (thEq < 0.0f)           thEq = 0.0f;
    if (thEq > cfg.thetaEqMax) thEq = cfg.thetaEqMax;

    float volEq = cfg.V0 + cfg.c * thEq;
    alpha = (volEq / cfg.tauP) * (pObj - x[2]);

    // Derivada analitica d(alpha)/dP respetando la saturacion de thEq
    if (thEqBruto > 0.0f && thEqBruto < cfg.thetaEqMax) {
      dAlpha_dP = (cfg.c * (cfg.b0 / cfg.a0Ini) * (pObj - x[2]) - volEq) / cfg.tauP;
    } else {
      dAlpha_dP = -volEq / cfg.tauP;
    }
  }

  float D = cfg.V0 + cfg.c * x[0];
  if (D < 1.0e-9f) D = 1.0e-9f;
  float q = alpha - cfg.gamma * x[2] * cfg.c * x[1];

  // 2) Jacobiano discreto F = I + dt * Ac evaluado en el estado actual
  float F[4][4] = {
    {1.0f, dt, 0.0f, 0.0f},
    {-x[3] * dt, 1.0f - cfg.a1 * dt, cfg.b0 * dt, -x[0] * dt},
    {-(cfg.c * q / (D * D)) * dt,
     -(cfg.gamma * x[2] * cfg.c / D) * dt,
     1.0f + ((dAlpha_dP - cfg.gamma * cfg.c * x[1]) / D) * dt,
     0.0f},
    {0.0f, 0.0f, 0.0f, 1.0f}
  };

  // 3) Propagacion del estado (Euler hacia adelante)
  float f0 = x[1];
  float f1 = -x[3] * x[0] - cfg.a1 * x[1] + cfg.b0 * (x[2] - cfg.pAtm);
  float f2 = q / D;

  x[0] += f0 * dt;
  x[1] += f1 * dt;
  x[2] += f2 * dt;
  // x[3] (rigidez a0) se mantiene constante en la etapa de prediccion

  // 4) Propagacion de covarianza: P = F * P * F^T + Q (con gating adaptativo en Q44)
  float FP[4][4];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j]
               + F[i][2] * P[2][j] + F[i][3] * P[3][j];
    }
  }

  float q44Efectivo = (!cfg.usarGating || fabsf(dpdt) >= cfg.umbralP) ? cfg.q44 : 0.0f;
  float qDiag[4] = { cfg.q11, cfg.q22, cfg.q33, q44Efectivo };

  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      P[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1]
              + FP[i][2] * F[j][2] + FP[i][3] * F[j][3];
    }
    P[i][i] += qDiag[i];
  }
}

void SoftActuator_EKF::corregir(float pAbs) {
  // Actualizar tasa causal dP/dt para el gating del siguiente paso
  if (tieneMed && dtMed > 0.0f) {
    dpdt = (pAbs - pAnt) / dtMed;
  } else {
    dpdt = 0.0f;
    tieneMed = true;
  }
  pAnt  = pAbs;
  dtMed = 0.0f;

  // 1) Ganancia de Kalman escalar (H = [0, 0, 1, 0], sin inversion matricial)
  float inn = pAbs - x[2];
  float S   = P[2][2] + cfg.R;
  float K[4] = { P[0][2] / S, P[1][2] / S, P[2][2] / S, P[3][2] / S };

  // 2) Correccion del vector de estado
  for (int i = 0; i < 4; i++) x[i] += K[i] * inn;

  // 3) Actualizacion de covarianza en forma simetrica de Joseph
  float IKH[4][4] = {
    {1.0f, 0.0f, -K[0], 0.0f},
    {0.0f, 1.0f, -K[1], 0.0f},
    {0.0f, 0.0f, 1.0f - K[2], 0.0f},
    {0.0f, 0.0f, -K[3], 1.0f}
  };

  float tmp[4][4];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      tmp[i][j] = IKH[i][0] * P[0][j] + IKH[i][1] * P[1][j]
                + IKH[i][2] * P[2][j] + IKH[i][3] * P[3][j];
    }
  }

  float Pnueva[4][4];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      Pnueva[i][j] = tmp[i][0] * IKH[j][0] + tmp[i][1] * IKH[j][1]
                   + tmp[i][2] * IKH[j][2] + tmp[i][3] * IKH[j][3]
                   + K[i] * cfg.R * K[j];
    }
  }

  // Preservar simetria exacta en float de 32 bits
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      P[i][j] = 0.5f * (Pnueva[i][j] + Pnueva[j][i]);
    }
  }

  // 4) Proyeccion fisica de estados (clamping)
  if (cfg.usarClamping) {
    if (x[0] < 0.0f)      x[0] = 0.0f;
    if (x[3] < cfg.a0Min) x[3] = cfg.a0Min;
    if (x[3] > cfg.a0Max) x[3] = cfg.a0Max;
  }
}

void SoftActuator_EKF::actualizar(float pAbs, uint8_t u, float dt) {
  predecir(u, dt);
  corregir(pAbs);
}