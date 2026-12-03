---
layout: default
title: 7. Resultados
nav_order: 8
---

# 7. Resultados

El robot suelda el cordón de 300 mm en **45.3 s**, con la velocidad y los ángulos del estándar y **sin colisiones**.

| Medida | Deseado | Obtenido (MATLAB + RoboDK) |
|---|---|---|
| Velocidad en el tramo constante | 6.77 mm/s | 6.7731 – 6.7743 mm/s |
| Ángulo de trabajo | 45° | 45.000° |
| Ángulo de avance | 10° | 10.000° |
| Desviación de la línea del cordón | 0 | 0.000022 mm |
| Error de orientación | 0 | 0.000001° |
| Cinemática inversa (LM) | error < 10⁻⁸ | 1.74×10⁻⁹ en 12 iteraciones |
| Colisiones | ninguna | ninguna |
| Posición final | HOME | [0, −90, −90, 0, 90, 0]° |

## Soldadura

![Velocidad, ángulos y errores durante la soldadura]({{ '/assets/img/soldadura.png' | relative_url }})

La velocidad sube en 1 s, se queda plana en 6.77 mm/s y baja en 1 s. Los ángulos se mantienen en 45° y 10° todo el cordón.

## Rapidez de la punta en toda la tarea

![Rapidez del TCP]({{ '/assets/img/velocidad_tcp.png' | relative_url }})

Los picos de la bajada (≈ 94 mm/s) y del acercamiento (≈ 47 mm/s) coinciden con la teoría del quíntico de reposo a reposo, cuyo pico es 1.875 veces la velocidad promedio: 250 mm en 5 s da 50 mm/s × 1.875 = 93.75 mm/s.

## Trayectoria y articulaciones

![Trayectoria 3D de la punta]({{ '/assets/img/trayectoria_3d.png' | relative_url }})

![Posiciones articulares]({{ '/assets/img/articulaciones.png' | relative_url }})

> Las gráficas se generaron con el mismo código y el mismo modelo; los números de la tabla son los de la corrida en MATLAB con RoboDK.

## Limitaciones

- No se modela el proceso de soldadura (arco, calor, penetración): solo aplica al estándar de Miller para acero de 1/4".
- El control es cinemático: no considera la dinámica ni los pares de los motores.
