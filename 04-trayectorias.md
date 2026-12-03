---
layout: default
title: 4. Trayectorias
nav_order: 5
---

# 4. Planificación de trayectorias

Se usan **dos métodos de clase combinados** (`planificacion_ejemplo`, `trayectorias.m`, `trayectoria_angular.m`):

| Método | Qué decide | Dónde se usa |
|---|---|---|
| **Método 3: polinomio quíntico** (obligatorio) | **Cómo avanza en el tiempo**: arranca y frena suave, y a velocidad constante al soldar | Fases 1 y 7 (por articulación) y la distancia $$s(t)$$ en las fases 2 a 6 |
| **Método 2: curva paramétrica (recta)** | **Por dónde va** la punta: en línea recta | Fases 2 a 6 |

## Método 3: polinomio quíntico

Un movimiento que arranca y termina en reposo tiene **6 condiciones**: posición, velocidad y aceleración al inicio y al final. Un polinomio de grado 5 tiene justo 6 coeficientes:

$$
x(t) = a_5t^5 + a_4t^4 + a_3t^3 + a_2t^2 + a_1t + a_0
$$

Evaluando $$x$$, $$\dot x$$ y $$\ddot x$$ en $$t_o$$ y $$t_f$$ sale el sistema de clase, con la **matriz de tiempos** $$A$$ y el **vector de condiciones** $$B$$:

$$
\underbrace{\begin{bmatrix}
t_o^5 & t_o^4 & t_o^3 & t_o^2 & t_o & 1 \\
5t_o^4 & 4t_o^3 & 3t_o^2 & 2t_o & 1 & 0 \\
20t_o^3 & 12t_o^2 & 6t_o & 2 & 0 & 0 \\
t_f^5 & t_f^4 & t_f^3 & t_f^2 & t_f & 1 \\
5t_f^4 & 4t_f^3 & 3t_f^2 & 2t_f & 1 & 0 \\
20t_f^3 & 12t_f^2 & 6t_f & 2 & 0 & 0
\end{bmatrix}}_{A}
\begin{bmatrix} a_5 \\ a_4 \\ a_3 \\ a_2 \\ a_1 \\ a_0 \end{bmatrix}
=
\underbrace{\begin{bmatrix} x_o \\ v_o \\ ac_o \\ x_f \\ v_f \\ ac_f \end{bmatrix}}_{B}
\quad\Rightarrow\quad X = A^{-1}B
$$

**¿Por qué quíntico?** Un cúbico solo fija posición y velocidad, y la aceleración salta de golpe al arrancar. El quíntico también fija la aceleración, así que no hay golpes en los motores.

## Método 2: curva paramétrica (recta)

En clase la recta era $$x = x_0 + (x_1 - x_0)\,t$$. Aquí el parámetro, en lugar del tiempo, es la distancia $$s(t)$$ que da el quíntico:

$$
X_d(t) = P_a + \hat d\, s(t), \qquad \dot X_d(t) = \hat d\, \dot s(t)
$$

$$P_a$$ es donde empieza la recta y $$\hat d$$ su dirección (unitaria). La punta siempre está sobre la recta, y su rapidez es directamente $$\dot s(t)$$.

## La combinación: velocidad constante usando quínticos

La soldadura se divide en tres tramos quínticos sobre la misma recta:

| Tramo | Inicio ($$s$$, $$\dot s$$) | Final ($$s$$, $$\dot s$$) | Duración |
|---|---|---|---|
| Acelera | 0, 0 | 3.39 mm, 6.77 mm/s | 1 s |
| **Velocidad constante** | 3.39 mm, 6.77 mm/s | 296.61 mm, 6.77 mm/s | 43.29 s |
| Frena | 296.61 mm, 6.77 mm/s | 300 mm, 0 | 1 s |

En el tramo central, el quíntico entra y sale con la misma velocidad $$v$$ y sin aceleración. La única solución del sistema es:

$$
s(t) = s_r + v\,t \quad\Rightarrow\quad \dot s(t) = v
$$

O sea, el quíntico **se convierte en la recta paramétrica de clase**, con velocidad exactamente constante. Las rampas de 1 s hacen que arranque y frene suave.

![Quíntico por tramos en la soldadura]({{ '/assets/img/quintico_soldadura.png' | relative_url }})

## ¿Por qué no otros métodos?

| Método | Problema para soldar |
|---|---|
| Método 1: heurístico (escalones) | La posición salta: velocidad infinita |
| Solo curva paramétrica | La velocidad salta de 0 a $$v$$ al arrancar: aceleración infinita |
| Polinomio cúbico | La aceleración salta en los extremos |

## En el código

```matlab
% Metodo 3: polinomio quintico
s  = a5*tl^5 + a4*tl^4 + a3*tl^3 + a2*tl^2 + a1*tl + a0;
ds = 5*a5*tl^4 + 4*a4*tl^3 + 3*a3*tl^2 + 2*a2*tl + a1;

% Metodo 2: curva parametrica (recta) X = Xo + d*s
xd = P_a(1,k) + d_r(1,k)*s;
```
