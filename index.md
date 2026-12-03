---
layout: default
title: Inicio
nav_order: 1
---

# Control cinemático de un UR8 Long para soldadura

**Control Avanzado y Robótica · IBERO · Omar**

Un robot **UR8 Long** suelda un cordón de filete recto de 300 mm sobre una pieza en T. La antorcha llega a la pieza ya orientada, avanza a **velocidad constante (6.77 mm/s) sin cambiar su orientación** y al terminar se retira. Todo se calcula en **MATLAB** y se simula en **RoboDK**.

<video controls width="720">
  <source src="{{ '/assets/videos/soldadura.mp4' | relative_url }}" type="video/mp4">
  Tu navegador no soporta video HTML5.
</video>

## ¿Qué hace el robot?

1. Sale de **HOME** y sube a un **punto seguro** arriba de la pieza.
2. Baja y acerca la antorcha a la esquina de la T.
3. **Suelda** los 300 mm en línea recta a 6.77 mm/s, con la antorcha a 45° y 10°.
4. Se **retira** sobre el eje de la antorcha, sube y regresa a HOME.

## Requisitos del proyecto

| Requisito | Cómo se resolvió | Página |
|---|---|---|
| Cinemática directa | Matrices Denavit-Hartenberg del UR8 Long más la antorcha | [Cinemática directa](02-cinematica-directa.md) |
| Control cinemático a un punto | $$\dot q = J^{+}(\dot X_d - K e)$$ con el Jacobiano 6×6 | [Control cinemático](05-control-cinematico.md) |
| Cinemática inversa con al menos 2 orientaciones | Levenberg-Marquardt: resuelve 17 orientaciones distintas de la antorcha | [Cinemática inversa](03-cinematica-inversa.md) |
| Trayectorias con al menos 2 métodos (quíntico obligatorio) | Método 3, polinomio quíntico, combinado con el Método 2, curva paramétrica (recta) | [Trayectorias](04-trayectorias.md) |
| Enfoque industria/innovación | Celda de soldadura MIG con parámetros reales de Miller | [Planteamiento](01-planteamiento.md) |

## Contenido

- [1. Planteamiento del problema](01-planteamiento.md)
- [2. Cinemática directa](02-cinematica-directa.md)
- [3. Cinemática inversa (Levenberg-Marquardt)](03-cinematica-inversa.md)
- [4. Planificación de trayectorias](04-trayectorias.md)
- [5. Control cinemático](05-control-cinematico.md)
- [6. Simulación en RoboDK](06-simulacion-robodk.md)
- [7. Resultados](07-resultados.md)
- [8. Código y cómo correrlo](08-codigo.md)
