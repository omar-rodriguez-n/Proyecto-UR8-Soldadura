---
layout: default
title: 3. Cinemática inversa
nav_order: 4
---

# 3. Cinemática inversa (Levenberg-Marquardt)

La cinemática inversa es la pregunta al revés: **quiero la punta en este lugar y con esta orientación, ¿qué ángulos necesito?** Aquí se resuelve para el **punto seguro**, 25 cm arriba de la pieza, con la antorcha ya orientada para soldar. Se usa **Levenberg-Marquardt (LM)**, con el mismo algoritmo de `LMFINAL_PAPER.m` de clase.

## La orientación deseada

La soldadura pide 45° de trabajo y 10° de avance. Con la dirección del cordón $$u$$ y las normales de la placa ($$n_{piso}$$) y de la pared ($$n_{pared}$$), el eje de la antorcha es:

$$
a_t = -\left(\sin 45^\circ\, n_{piso} + \cos 45^\circ\, n_{pared}\right), \qquad
a = \cos 10^\circ\, a_t + \sin 10^\circ\, u
$$

El resultado es $$a = [0.6964,\; 0.1736,\; -0.6964]$$: el eje z que debe tener la antorcha.

## El algoritmo

El error tiene una parte de posición y otra de orientación:

$$
e = \begin{bmatrix} e_p \\ e_o \end{bmatrix}, \qquad
e_p = P_d - P, \qquad
e_o = \tfrac{1}{2}\left(n \times n_d + s \times s_d + a \times a_d\right)
$$

En cada iteración se corrigen los ángulos con:

$$
\Delta q = \left(J^T J + \mu I\right)^{-1} J^T e
$$

- Si el paso **mejora** el error, se acepta y $$\mu$$ se divide entre 10: el método se parece a Newton (rápido).
- Si lo **empeora**, se rechaza y $$\mu$$ se multiplica por 10: pasos más cortos y seguros.
- Parámetros de clase: $$\mu_0 = 10^{-3}$$, tolerancia $$10^{-8}$$, máximo 1000 iteraciones, semilla en HOME.

## Varias orientaciones: el giro de la antorcha

La soldadura solo fija **hacia dónde apunta** la antorcha. Si gira sobre su propio eje, la punta queda igual. El código prueba **24 giros** (cada 15°) y resuelve el LM para cada uno. Así el LM satisface **muchas orientaciones distintas**, no solo una:

| Giro [°] | Iteraciones | Error final | Vector de rotación UR [°] |
|---|---|---|---|
| 0 | 9 | 7.6e-09 | [−62.03, 119.69, −13.21] |
| 45 | 8 | 2.5e-15 | [−11.47, 133.96, 9.00] |
| 90 | 10 | 7.3e-16 | [41.71, 131.43, 30.57] |
| 210 | 12 | 2.7e-11 | [−160.79, −35.34, −69.62] |
| 270 | 10 | 7.4e-14 | [−140.28, 44.51, −53.03] |
| **315** | **12** | **1.7e-09** | **[−106.31, 89.54, −34.47]** |
| 345 | 13 | 4.2e-10 | [−77.67, 111.36, −20.48] |

En total resuelve **17 de las 24** orientaciones; la tabla completa se imprime en la Command Window. Los giros que faltan son los que no convergían o quedaban cerca de una singularidad.

**¿Con cuál se queda?** Con la que deja la muñeca **más lejos de la pieza y de la mesa** (mayor holgura). Gana el giro de **315°**, con 143 mm de holgura. Con el giro de 0°, la muñeca quedaba 69 mm por debajo de la placa, demasiado cerca de la mesa.

**Solución:** $$q_{seg} = [-33.672,\; -94.604,\; -102.111,\; -92.127,\; 151.256,\; -74.763]^\circ$$, en 12 iteraciones con error $$1.74\times10^{-9}$$.

## ¿Por qué LM y no otro método?

| Método visto en clase | Por qué no se usó |
|---|---|
| Geométrico (`CI_UR3_Geo_posicion.m`) | Resuelve la brida, no la punta de una antorcha doblada a 45°; da hasta 8 soluciones que hay que escoger a mano, y habría que despejar todo de nuevo para el UR8 Long |
| Newton (`CI_Newton_Julio.m`) | Necesita invertir $$J$$: cerca de una singularidad o lejos de la semilla, el paso explota |
| Metaheurísticas (PSO, GWO…) | Miles de evaluaciones, resultado distinto en cada corrida y menos precisas; en los papers del profe, LM es la referencia |
| **Levenberg-Marquardt** | **Funciona con cualquier herramienta, $$J^TJ + \mu I$$ siempre tiene inversa y converge en ~10 iteraciones** |
