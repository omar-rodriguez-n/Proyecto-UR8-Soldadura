---
layout: default
title: 5. Control cinemático
nav_order: 6
---

# 5. Control cinemático

El control cinemático hace que el robot **siga** la trayectoria: en cada instante calcula qué tan rápido debe girar cada articulación para que la punta llegue al **punto deseado** con la orientación deseada. Es la ley de clase (`ctrl_cin_ur3.m`), extendida a posición **y** orientación.

## La ley de control

$$
\dot q = J^{+}\left(\dot X_d - K \begin{bmatrix} X - X_d \\ -e_o \end{bmatrix}\right),
\qquad
\dot X_d = \begin{bmatrix} \hat d\,\dot s \\ 0 \\ 0 \\ 0 \end{bmatrix},
\qquad
K = \mathrm{diag}(1,1,1,1,1,1)
$$

| Término | Qué hace |
|---|---|
| $$J^{+}$$ | Pseudoinversa del Jacobiano geométrico 6×6 (`pinv(J)`) |
| $$\dot X_d$$ | Velocidad deseada: 3 componentes lineales y 3 angulares en **cero**, porque la antorcha no debe girar |
| $$X - X_d$$ | Error de posición de la punta |
| $$e_o$$ | Error de orientación (el mismo del LM) |
| $$K$$ | Ganancias: qué tan rápido se corrige el error |

## ¿Por qué funciona?

Como $$\dot X = J\dot q$$ y $$J J^{+} = I$$, al sustituir la ley queda:

$$
\dot e = -K e \quad\Rightarrow\quad e(t) = e(0)\, e^{-Kt}
$$

El error **siempre decae a cero**, exponencialmente. Con $$K = 1$$ se reduce a la mitad cada 0.69 s. El término $$\dot X_d$$ hace que el robot se mueva a la velocidad de la trayectoria, y el término $$-Ke$$ corrige cualquier desviación.

## ¿Por qué el Jacobiano 6×6?

En clase el Jacobiano era de 3×6 y solo controlaba x, y, z. El UR8 tiene 6 articulaciones: con 3 cosas controladas, la orientación queda libre y la antorcha podría girar mientras avanza. Con el **Jacobiano geométrico 6×6** se controlan posición y orientación al mismo tiempo:

$$
J_i = \begin{bmatrix} z_{i-1} \times (o - o_{i-1}) \\ z_{i-1} \end{bmatrix}
$$

## Llegar a un punto

Cada recta de las fases 2 a 6 lleva la punta a un **punto cartesiano** (aproximación, inicio del cordón, fin del cordón, retiro y salida). Al final de cada tramo $$\dot X_d = 0$$ y el control mantiene la punta en el punto.

## En el código

La función `cc_UR8L` se integra con `ode45` (Runge-Kutta 4-5), con tolerancias de $$10^{-8}$$ para que la velocidad quede constante:

```matlab
[t,q]=ode45(@(t,q) cc_UR8L(t,q,tr,C,P_a,d_r,Rd,T_tool),ts,q1(end,:),opciones);
```

```matlab
%Definir la ecuación de control cinemático
dq = Ji*(dXd - K*[X-Xd; -eo]);
```
