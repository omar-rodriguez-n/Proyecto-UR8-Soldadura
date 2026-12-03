---
layout: default
title: 1. Planteamiento
nav_order: 2
---

# 1. Planteamiento del problema

## La aplicación industrial

En una línea de producción, un robot suelda piezas en T: dos placas de acero unidas en ángulo recto. Para que el cordón salga bien, la antorcha tiene que:

- apuntar a la esquina con un **ángulo fijo**;
- avanzar en **línea recta** a una **velocidad constante**;
- mantener **siempre la misma distancia** a la pieza.

Si la velocidad cambia, el cordón sale más grueso o más delgado. Si la antorcha gira, el metal no se funde parejo. Por eso el problema es de **control cinemático**: controlar posición, orientación y velocidad de la punta de la antorcha.

![Celda de soldadura en RoboDK]({{ '/assets/img/robodk_celda.png' | relative_url }})

## La celda

| Elemento | Descripción |
|---|---|
| Robot | UR8 Long (alcance ≈ 1.75 m), sobre un pedestal de 600 mm |
| Efector final | *Generic Welding Gun (Over-arm)* de la librería de RoboDK |
| Pieza | T de acero de 1/4" (6.35 mm) sobre una mesa de soldadura |
| Fijación | Dos soportes laterales que prensan la placa parada por sus dos caras, y dos puntos de soldadura en los extremos de la junta |
| Seguridad | Reja perimetral de 1.8 m |

**¿Cómo se queda parada la placa?** Como en una celda real, antes del cordón la placa vertical se puntea en los extremos de la junta y se sujeta con una prensa en cada extremo. Los soportes van fuera del tramo que se suelda, así la antorcha trabaja libre.

## Estándar de soldadura

Los parámetros no se inventaron: salen del póster de Miller Electric *GMAW Spray Transfer* (#263870), hecho con equipo automatizado. Por eso la celda **solo aplica a este material y este espesor**.

| Parámetro | Valor |
|---|---|
| Material y espesor | Acero al carbono, 1/4" (6.35 mm) |
| Proceso | MIG (GMAW) en modo spray, alambre ER70S-6, gas 90 % Ar / 10 % CO₂ |
| Velocidad de avance | 16 in/min = **6.77 mm/s** |
| Distancia punta de contacto–pieza (CTWD) | 3/4" = **19.05 mm** |
| Ángulo de trabajo | **45°** (a la mitad entre la placa y la pared) |
| Ángulo de avance | **10°** empujando |
| Longitud del cordón | 300 mm |

## La tarea en 7 fases

| Fase | Movimiento | Método |
|---|---|---|
| 1 | HOME → punto seguro, 25 cm arriba de la pieza | Levenberg-Marquardt + quíntico por articulación |
| 2 | Bajar a la aproximación | Recta + quíntico + control cinemático |
| 3 | Acercar la antorcha a la esquina (10 cm sobre su eje) | Recta + quíntico + control cinemático |
| 4 | **Soldar 300 mm a 6.77 mm/s** | Recta + quíntico + control cinemático |
| 5 | Retirarse (10 cm de reversa sobre su eje) | Recta + quíntico + control cinemático |
| 6 | Subir 25 cm | Recta + quíntico + control cinemático |
| 7 | Regresar a HOME | Quíntico por articulación |

**¿Por qué un punto seguro?** El movimiento desde HOME es articular y su camino no es recto. Si termina en el aire, lejos de la pieza, no hay riesgo de chocar. Cerca de la pieza, todo se mueve en línea recta y controlado.

**¿Por qué acercarse sobre el eje de la antorcha?** Así la antorcha entra "de punta" a la junta, como lo haría un soldador, y la boquilla no roza la pared.
