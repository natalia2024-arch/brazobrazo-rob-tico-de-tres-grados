# Modelo de Simulink del manipulador 3R

El archivo [robot3r_controles_s9.slx](robot3r_controles_s9.slx) es el modelo original del equipo, guardado en **R2026b**. Usa MATLAB, Simulink y Control System Toolbox. Mantén `datos/`, `modelo_base/`, `bloques/` y `referencias_python/` junto a los archivos `.m`.

## Ejecutar desde esta carpeta

```matlab
iniciar_robot
validar_robot_s9
```

`iniciar_robot` abre el modelo. La ejecución directa con **Run** carga el caso nominal tal como quedó guardado, con trayectoria de 38,27 s. `validar_robot_s9` contrasta las funciones de planta y control y ejecuta pruebas de 0,20 s en los tres modos. En una copia de trabajo sin el archivo `.slx`, `iniciar_robot` lo reconstruye a partir de los scripts y datos empaquetados.

Cada comando ejecuta un caso y exporta sus resultados.

```matlab
salida = ejecutar_robot_s9('PID','trayectoria');
salida = ejecutar_robot_s9('LQR','trayectoria');
salida = ejecutar_robot_s9('LQG','trayectoria');
comparacion = comparar_robot_s9('trayectoria');
```

El escenario `regulacion` parte de una desviación inicial y mantiene una referencia constante. Los argumentos 3 y 4 activan el ruido de medición y la perturbación de torque, respectivamente.

```matlab
salida = ejecutar_robot_s9('LQG','regulacion',true,true);
[t,q] = extraer_robot_s9(salida,'q_real');
plot(t,q*180/pi), grid on
```

## Datos y comparación

- `datos/referencias.csv` contiene las posiciones y velocidades de referencia. Los otros dos CSV aportan ruido de medición y perturbación de torque al modelo.
- `referencias_python/` contiene las curvas nominales de Python que se usan para contrastar las corridas. `comparar_robot_s9` interpola las posiciones de Python al tiempo de Simulink y reporta diferencias máximas por controlador con un umbral de 0,10°.
- `resultados/` se crea al ejecutar el modelo con los scripts. Guarda series CSV, estructuras MAT y la tabla comparativa.
- La comparación punto a punto corresponde al caso nominal sin ruido. Simulink aplica la perturbación a la entrada de torque. Python aplica un incremento al estado en cada transición.

Los archivos y el modelo se revisaron como paquete. La ejecución de los comandos anteriores requiere una instalación con MATLAB y Simulink.
