# SoftActuator_EKF

[![Version](https://img.shields.io/badge/version-1.0.0-blue.svg)](https://github.com/jacksonTC123/SoftActuator_EKF/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/platform-Arduino%20%7C%20ESP32%20%7C%20STM32-lightgrey.svg)](https://www.arduino.cc/)

Librería ligera en C++ para Arduino, ESP32 y SMT32 que implementa un **Filtro de Kalman Extendido (EKF) aumentado de 4 estados** para actuadores neumáticos blandos (*Soft Pneumatic Actuators*, SPA) utilizando **únicamente un sensor de presión interna** y el comando binario de válvula ($u \in \{0, 1\}$).

Basada en el modelo físico con acoplamiento volumétrico-angular de *Tarifa Calizaya y Quiroga Turdera (2026)*, estima simultáneamente el **ángulo de flexión**, la **velocidad angular**, la **presión interna** y la **rigidez efectiva variable en el tiempo ($a_0$)** en aritmética `float` de 32 bits sin invertir matrices.

---

## Características principales

* **Percepción sin sensores de flexión embebidos:** Reconstruye el ángulo de curvatura $\hat{\theta}$ y el ablandamiento por fatiga $\hat{a}_0(t)$ utilizando el acoplamiento volumétrico $V(\theta) = V_0 + c\,\theta$.
* **Ultra ligero en tiempo real:** Al tener una observación escalar ($\mathbf{H} = [0, 0, 1, 0]$), la ganancia de Kalman se calcula con una sola división escalar (sin inversión matricial).
* **Estabilidad numérica en 32 bits:** Actualización de covarianza mediante la **forma simétrica de Joseph** y simetrización explícita de $\mathbf{P}_{4\times 4}$.
* **Soporte para sensores síncronos y asíncronos:** Permite ejecutar el paso combinado `actualizar()` o separar `predecir()` y `corregir()` cuando el sensor opera a menor frecuencia que el lazo de control.
* **Supervisión configurable:** Incluye *gating* adaptativo sobre $Q_{44}$ y *clamping* físico de estados, ambos activables o desactivables para pruebas y estudios de ablación.

---

## Modelo matemático implementado

El vector de estado aumentado es $\mathbf{x} = [\theta,\; \dot{\theta},\; P,\; a_0]^\top$, gobernado por:

$$\dot{x}_1 = \dot{\theta}$$

$$\ddot{\theta} = -a_0\,\theta - a_1\,\dot{\theta} + b_0\,(P - P_{\text{atm}})$$

$$\dot{P} = \frac{\alpha(u, P) - \gamma\,P\,c\,\dot{\theta}}{V_0 + c\,\theta}$$

$$\dot{a}_0 = 0 + w_{a_0}(t)$$

donde $u = 1$ corresponde a inflado hacia $P_{\text{tar}}(1) = P_{\text{atm}} + P_{\text{sum}}$, $u = 0$ a venteo hacia $P_{\text{tar}}(0) = P_{\text{atm}}$, y $\alpha(u, P)$ incorpora ramas limitadas por presión para evitar flujo inverso por encima de $P_{\text{tar}}(1)$ o por debajo de $P_{\text{atm}}$.

> **Nota sobre frecuencia de muestreo:** Al emplear discretización de Euler hacia adelante, se recomienda operar entre **40 Hz y 100 Hz** (60 Hz por defecto). Frecuencias muy bajas respecto a $\tau_p$ pueden afectar la estabilidad numérica.

---

## Instalación

### Opción 1: Gestor de Bibliotecas de Arduino IDE
1. Abre **Arduino IDE** y ve a **Programa → Incluir Librería → Administrar Bibliotecas**.
2. Busca **`SoftActuator_EKF`** e instálala.

### Opción 2: Instalación manual (.ZIP)
1. Descarga este repositorio en **Code → Download ZIP**.
2. En Arduino IDE ve a **Programa → Incluir Librería → Añadir biblioteca .ZIP** y selecciona el archivo descargado.

---

## Uso rápido

```cpp
#include <SoftActuator_EKF.h>

const float FRECUENCIA_HZ      = 60.0f;
const float DT                 = 1.0f / FRECUENCIA_HZ;
const unsigned long PERIODO_US = (unsigned long)(1000000.0f / FRECUENCIA_HZ);

SoftActuator_EKF ekf;
uint8_t u = 0; // 1 = inflado, 0 = venteo
unsigned long tCiclo = 0;

void setup() {
  Serial.begin(115200);

  ParametrosEKF cfg;
  cfg.pAtm = 101.325f; // Presion atmosferica local (kPa absolutos)
  cfg.pSum = 34.50f;   // Presion de suministro (kPa manometricos)

  ekf.configurar(cfg);
  tCiclo = micros();
}

void loop() {
  if (micros() - tCiclo >= PERIODO_US) {
    tCiclo += PERIODO_US;

    float pAbs = leerPresionAbsoluta(); // kPa absolutos (P_gauge + P_atm)
    ekf.actualizar(pAbs, u, DT);

    // Si tu sensor es mas lento que el lazo de control:
    // ekf.predecir(u, DT);
    // if (hayDatoNuevo) ekf.corregir(pAbs);
  }
}
```

---

## Parámetros configurables (`ParametrosEKF`)

Todos los campos tienen valores nominales precargados (correspondientes al actuador de biogel caracterizado en el artículo base) y pueden editarse antes de llamar a `configurar()`:

| Grupo | Parámetro | Valor por defecto | Unidad / Descripción |
| :--- | :--- | :---: | :--- |
| **Entorno** | `pAtm` | `101.325f` | kPa — Presión atmosférica absoluta local |
| | `pSum` | `34.50f` | kPa — Presión manométrica de suministro |
| **Física** | `V0` | `5.20e-6f` | $\text{m}^3$ — Volumen de cámara en reposo |
| | `c` | `2.09e-8f` | $\text{m}^3/\text{deg}$ — Expansión volumétrica angular |
| | `a1` | `18.50f` | $\text{s}^{-1}$ — Amortiguamiento viscoso |
| | `a0Ini` | `115.00f` | $\text{s}^{-2}$ — Rigidez efectiva inicial |
| | `b0` | `209.13f` | $\text{deg}/(\text{kPa}\cdot\text{s}^2)$ — Ganancia neumática |
| | `tauP` | `0.080f` | s — Constante de tiempo de la línea neumática |
| | `gamma` | `1.4f` | Coeficiente politrópico del aire |
| | `thetaEqMax` | `90.0f` | deg — Tope angular de $\theta_{\text{eq}}(P)$ en $\alpha(u, P)$ |
| **Ruido** | `q11`, `q22`, `q33`, `q44` | `1e-6`, `1e-4`, `1e-3`, `1.8e-3` | Diagonal de la covarianza de proceso $\mathbf{Q}$ |
| | `R` | `3.6e-3f` | $\text{kPa}^2$ — Varianza de ruido del sensor de presión |
| **Supervisión** | `usarGating` / `umbralP` | `true` / `0.5f` | Habilita *gating* de $Q_{44}$ cuando $|\dot{P}| < \epsilon_P$ (kPa/s) |
| | `usarClamping` / `a0Min` / `a0Max` | `true` / `50.0f` / `300.0f` | Acota $\hat{\theta} \ge 0^\circ$ y $\hat{a}_0 \in [a_{0,\min}, a_{0,\max}]$ |

---

## Referencia de la API

| Método | Descripción |
| :--- | :--- |
| `configurar(params)` | Carga la estructura `ParametrosEKF` (opcional) e inicializa estados y covarianza. |
| `reiniciar()` | Restablece $\hat{\mathbf{x}} = [0, 0, P_{\text{atm}}, a_{0,0}]^\top$ y la covarianza inicial $\mathbf{P}_0$. |
| `predecir(u, dt)` | Ejecuta solo la etapa de predicción (Euler + Jacobiano + propagación de $\mathbf{P}$). |
| `corregir(pAbs)` | Ejecuta la corrección escalar con forma de Joseph, *gating* y *clamping* usando presión absoluta (kPa). |
| `actualizar(pAbs, u, dt)` | Ejecuta `predecir(u, dt)` seguido de `corregir(pAbs)`. |
| `angulo()` / `velocidad()` / `presion()` / `rigidez()` | Devuelven los 4 estados estimados ($\hat{\theta}, \hat{\dot{\theta}}, \hat{P}, \hat{a}_0$). |
| `varianzaRigidez()` / `tasaPresion()` | Devuelven $P_{44}$ y la tasa causal $\dot{P}$ (kPa/s) para diagnóstico o telemetría. |

---

## Referencia académica

Si utilizas esta librería en un proyecto académico o investigación, por favor cita el artículo base:

> Tarifa Calizaya, J. C., & Quiroga Turdera, B. (2026). *State and Effective Stiffness Estimation in Biodegradable Soft Pneumatic Actuators via Frugal Pressure-Only Extended Kalman Filtering*. 2026 International Conference on Humanoid Robotics, Innovation and Leadership (HRFEST), pp. 1–6.


---

## Autor y licencia

Desarrollado por **Jason Cristopher Tarifa Calizaya** ([@jacksonTC123](https://github.com/jacksonTC123)).  
Distribuido bajo la licencia **MIT**. Consulta el archivo [LICENSE](LICENSE) para más información.