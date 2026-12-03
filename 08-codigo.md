---
layout: default
title: 8. Código
nav_order: 9
---

# 8. Código y cómo correrlo

## Archivos

| Archivo | Qué es |
|---|---|
| [`codigo/proyecto_soldadura_UR8L.m`](https://github.com/omar-rodriguez-n/Proyecto-UR8-Soldadura/blob/main/codigo/proyecto_soldadura_UR8L.m) | Programa principal: cinemática directa, LM, trayectorias, control cinemático, resultados y simulación |
| [`codigo/armar_celda_UR8L.m`](https://github.com/omar-rodriguez-n/Proyecto-UR8-Soldadura/blob/main/codigo/armar_celda_UR8L.m) | Arma la celda en RoboDK (se corre una sola vez) |
| `codigo/objetos_estacion/` | STL de la mesa, la pieza en T, los soportes laterales, los puntos de soldadura, el pedestal, la reja y el cordón |
| `estacion/celda_soldadura_UR8L.rdk` | Estación de RoboDK lista |
| `estacion/UR8-Long.robot`, `estacion/Generic-Welding-Gun-Over-arm.tool` | Robot y antorcha de la librería de RoboDK |

## Cómo correrlo

**Requisitos:** MATLAB y RoboDK con la API de MATLAB (`Robolink`). No se necesitan toolboxes extra.

1. Abre `estacion/celda_soldadura_UR8L.rdk` en RoboDK.
2. Abre MATLAB en la carpeta `codigo/` y corre `proyecto_soldadura_UR8L.m`.
3. En la Command Window salen la tabla de orientaciones del LM, los resultados de la soldadura y la revisión de colisiones; después el robot suelda en RoboDK.

Si no tienes la estación, carga en RoboDK el UR8 Long con la antorcha, corre `armar_celda_UR8L.m` y guarda la estación.

## Estructura del programa

| Sección (`%%`) | Qué hace |
|---|---|
| Parametros de la soldadura | Velocidad, CTWD y ángulos de Miller |
| Conexion a RoboDK | `Robolink`, robot y antorcha |
| Cordon a soldar | Lee los targets del cordón |
| Efector final | TCP en la punta del alambre (`T_tool`) |
| Orientacion de la antorcha | Eje de la antorcha con 45° y 10° |
| Puntos de la trayectoria | Punto seguro, aproximación y retiro |
| Cinematica inversa (Levenberg-Marquardt) | Resuelve 24 giros, imprime los que convergen y escoge el de mayor holgura |
| Fase 1 | Quíntico por articulación de HOME al punto seguro |
| Fases 2 a 6 | Rectas con quíntico y control cinemático (`ode45`) |
| Fase 7 | Quíntico por articulación de regreso a HOME |
| Resultados de la soldadura | Velocidad, ángulos, errores y gráficas |
| Revision de colisiones | `MoveJ_Test` de toda la trayectoria |
| Mover robot | Reproducción en tiempo real en RoboDK |
| Funciones | `cc_UR8L` (control), `CD_UR8L` (cinemática directa y Jacobiano), `CI_LM_UR8L` y `funcionCD_UR8L_IK_Engine` (LM), conversiones de orientación UR |
