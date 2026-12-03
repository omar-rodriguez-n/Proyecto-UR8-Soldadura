# Proyecto UR8 Long: control cinemático para soldadura

Control cinemático de un robot **UR8 Long** que suelda un cordón de filete recto de 300 mm sobre una pieza en T, a velocidad constante y sin cambiar la orientación de la antorcha. MATLAB + RoboDK.

**Sitio del proyecto:** https://omar-rodriguez-n.github.io/Proyecto-UR8-Soldadura/

Control Avanzado y Robótica · IBERO · Omar

## Qué incluye

| Requisito | Solución |
|---|---|
| Cinemática directa | Denavit-Hartenberg del UR8 Long + antorcha |
| Control cinemático | Jacobiano geométrico 6×6, posición y orientación |
| Cinemática inversa (≥ 2 orientaciones) | Levenberg-Marquardt, 17 orientaciones resueltas |
| Trayectorias (≥ 2 métodos) | Polinomio quíntico + curva paramétrica (recta) |
| Industria | Celda de soldadura MIG con parámetros de Miller |

## Estructura

```
.
├─ _config.yml, _includes/, assets/   sitio Just the Docs (plantilla de Huber Giron)
├─ index.md, 01-…08-*.md, uso-ia.md   páginas del sitio
├─ assets/videos/                     videos de la simulación en RoboDK
├─ codigo/                            programas de MATLAB y STL de la celda
└─ estacion/                          estación de RoboDK, robot y antorcha
```

## Cómo correrlo

1. Abre `estacion/celda_soldadura_UR8L.rdk` en RoboDK.
2. En MATLAB, corre `codigo/proyecto_soldadura_UR8L.m`.

## Publicar el sitio

En GitHub: **Settings → Pages → Build and deployment → Deploy from a branch → `main` / `(root)`**. Si el repositorio o el usuario cambian, edita `url` y `baseurl` en `_config.yml`.
