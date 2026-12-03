---
layout: default
title: 2. Cinemática directa
nav_order: 3
---

# 2. Cinemática directa

La cinemática directa responde: **si conozco los 6 ángulos del robot, ¿dónde está la punta de la antorcha y hacia dónde apunta?** Se resuelve con el método de **Denavit-Hartenberg (DH)**, igual que en clase con el UR3.

## Parámetros DH del UR8 Long

Son los parámetros oficiales de Universal Robots. La estructura es la misma del UR3 (mismos $$\alpha$$); solo cambian las longitudes.

| Eslabón | $$a$$ [m] | $$d$$ [m] | $$\alpha$$ | $$\theta$$ |
|---|---|---|---|---|
| 1 | 0 | 0.2186 | $$\pi/2$$ | $$q_1$$ |
| 2 | −0.8989 | 0 | 0 | $$q_2$$ |
| 3 | −0.7149 | 0 | 0 | $$q_3$$ |
| 4 | 0 | 0.1824 | $$\pi/2$$ | $$q_4$$ |
| 5 | 0 | 0.1361 | $$-\pi/2$$ | $$q_5$$ |
| 6 | 0 | 0.1434 | 0 | $$q_6$$ |

Cada eslabón tiene su matriz de transformación:

$$
^{i-1}T_i = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Al multiplicarlas en cadena se llega a la brida del robot (marco 6):

$$
^{0}T_6 = {}^{0}T_1\,{}^{1}T_2\,{}^{2}T_3\,{}^{3}T_4\,{}^{4}T_5\,{}^{5}T_6
$$

## La antorcha: el punto que suelda

El punto que suelda no es la brida, sino la **punta del alambre**. RoboDK da el TCP de la antorcha en la boquilla, a [−4, 0, 371.3] mm de la brida y con el eje z inclinado 45°. A eso se le suman los 19.05 mm del CTWD **sobre el eje de la propia boquilla**:

$$
^{0}T_{TCP} = {}^{0}T_6 \; {}^{6}T_{boquilla} \begin{bmatrix} I_3 & [0\;\;0\;\;d_c]^T \\ 0 & 1 \end{bmatrix}
$$

El TCP de soldadura queda en **[9.5, 0, 384.8] mm** respecto a la brida.

## En el código

La función `CD_UR8L` escribe las 6 matrices igual que `CD_UR3_DH` de clase y al final multiplica por la herramienta:

```matlab
T02 = T01*T12; T03 = T02*T23; T04 = T03*T34; T05 = T04*T45; T06 = T05*T56;
T = T06*T_tool;
```

```matlab
H_tcp = antorcha.PoseTool();
T_tool = H_tcp; T_tool(1:3,4) = H_tcp(1:3,4)/1000;
T_tool = T_tool*[eye(3), [0; 0; d_contacto]; 0 0 0 1];
```

De `T` se toma la posición (`T(1:3,4)`) y la orientación (`T(1:3,1:3)`). Esta misma función se usa en la cinemática inversa, en el control y en los resultados, para que todo calcule la punta exactamente igual.

**Verificación:** se comparó con RoboDK y coincide en la posición y orientación de la brida, con menos de 0.003° de diferencia.
