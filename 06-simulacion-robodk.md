---
layout: default
title: 6. Simulación en RoboDK
nav_order: 7
---

# 6. Simulación en RoboDK

MATLAB calcula toda la trayectoria y se la manda a RoboDK a través de la API `Robolink`. La estación (`estacion/celda_soldadura_UR8L.rdk`) trae el robot, la antorcha, la celda, la pieza con sus soportes laterales y punteos, y dos targets, `Inicio cordon` y `Fin cordon`. El control lee de ellos dónde está el cordón, así que si se mueve la pieza basta con mover los targets.

## Revisión de colisiones

Antes de mover el robot, el código revisa **toda** la trayectoria con `MoveJ_Test`: RoboDK simula cada movimiento entre dos muestras seguidas y avisa si algo choca. Si hay choque, el programa se detiene y deja el robot en esa postura. Así se valida el programa antes de ejecutarlo, como en una celda real.

<video controls width="720">
  <source src="{{ '/assets/videos/colisiones.mp4' | relative_url }}" type="video/mp4">
  Tu navegador no soporta video HTML5.
</video>

## Soldadura

Durante la fase 4, cada vez que la antorcha avanza 20 mm se enciende un segmento del cordón (15 en total), para que se vea cómo va quedando soldado.

<video controls width="720">
  <source src="{{ '/assets/videos/soldadura.mp4' | relative_url }}" type="video/mp4">
  Tu navegador no soporta video HTML5.
</video>

![Antorcha soldando en RoboDK]({{ '/assets/img/robodk_soldando.png' | relative_url }})

## Reproducción fluida

El control entrega una postura cada 0.1 s. Para que la animación se vea fluida y en tiempo real, el código interpola entre muestras según el reloj (`tic`/`toc`) y coloca al robot con `setJoints` en cada cuadro. La tarea completa dura **83.3 s**.
