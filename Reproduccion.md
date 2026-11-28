# Reproducción de los resultados

## Rutas de ejecución

`python reproducir_python.py` ejecuta las etapas desde la raíz del repositorio y escribe en `resultados_generados/`. En MATLAB, abre cada etapa desde **su propia carpeta `matlab/`** para que se resuelvan las funciones de esa versión. Las funciones con el mismo nombre están agrupadas con el programa que las usa.

| Etapa | Entrada Python dentro de la etapa | Entrada desde su carpeta MATLAB |
|---|---|---|
| [01 · Definición](../algoritmos/01_definicion/) | Ficha de geometría y vistas. | — |
| [02 · Cinemática directa](../algoritmos/02_cinematica_directa/) | `verificacion/verificar_python.py` | `verificar_paso2` |
| [03 · Cinemática inversa](../algoritmos/03_cinematica_inversa/) | `verificacion/verificar_python.py` | `demo_cinematica_inversa` y `verificar_paso3` |
| [04 · Espacio de trabajo](../algoritmos/04_espacio_de_trabajo/) | `verificacion/verificar_python.py` | `demo_paso4` y `verificar_paso4` |
| [05 · Trayectoria](../algoritmos/05_trayectoria/) | `verificacion/verificar_python.py` | `demo_paso5` y `verificar_paso5` |
| [06 · Dinámica](../algoritmos/06_dinamica/) | `verificacion/verificar_python.py` | `demo_paso6` y `verificar_paso6` |
| [07 · PI y PID](../algoritmos/07_pi_pid/) | `verificacion/simular_python.py` | `demo_paso7` y `verificar_paso7` |
| [08 · LQR y LQG](../algoritmos/08_lqr_lqg/) | `verificacion/lqg_python.py` y `verificacion/reducido_2gdl.py` | `demo_paso8`, `demo_paso8_2gdl` y `verificar_paso8` |

Las fichas PDF de cada etapa explican la formulación y las convenciones. Los programas de Python individuales escriben dentro de su etapa. Para probarlos por separado conservando la referencia entregada, ejecuta una copia de trabajo. El ejemplo [PUMA de 2 GDL](../algoritmos/referencia_puma_2gdl/) es un antecedente de curso. La reducción a dos ejes del brazo de pinturas se obtiene en la etapa 08 con el codo fijo en −90°.

## Entradas y salidas

- [Referencias de trayectoria](../algoritmos/05_trayectoria/resultados_python/) contiene los ángulos, velocidades, aceleraciones y posición del punto de herramienta. `puntos.csv` enumera las posturas. `fases.csv` y `eventos.csv` documentan las esperas y los instantes de garra.
- Las etapas 06 a 08 traen una copia de las entradas originales en `datos_referencia/` para abrirlas por separado. El lanzador encadena las etapas mediante los CSV regenerados de trayectoria.
- [Dinámica](../algoritmos/06_dinamica/resultados_python/) contiene los torques inversos para las cargas de 0, 60 y 80 g. El [registro CAD no asignado](../algoritmos/06_dinamica/datos_referencia/registros_CAD_no_asignados.csv) conserva los datos de masa e inercia reportados. La simulación reproducida usa barras equivalentes y la inercia de base adoptada.
- [Resultados LQR/LQG](../algoritmos/08_lqr_lqg/resultados_python/) conserva las series temporales, las curvas de valores singulares y los datos del caso con codo fijo. Los JSON de [PID](../algoritmos/07_pi_pid/verificacion/resultados.json) y [LQG](../algoritmos/08_lqr_lqg/verificacion/resultados.json) registran métricas, matrices y ganancias.
- En los CSV de control, `t_s` es el tiempo en segundos, `q` y `qr` son posiciones real simulada y de referencia en radianes, `v` es velocidad en rad/s y `tau` es torque en N·m. En frecuencia se guardan las magnitudes lineales. Las figuras usan `20 log10(σ)` en dB.

## Valores de control

La trayectoria nominal dura **38,27 s** y tiene **3828 muestras**. El control usa 10 ms y la integración RK4 nominal paso de 5 ms. Las covarianzas de ruido de control son supuestas y la semilla de las corridas Python con ruido es 20261128.

| Controlador | RMSE base | RMSE hombro | RMSE codo |
|---|---:|---:|---:|
| PID con gravedad | 0,0130° | 0,0096° | 0,0233° |
| LQR de estado completo | 1,5225° | 1,0053° | 0,8126° |
| LQG con medición de posición | 1,5231° | 1,3453° | 0,9664° |

La tabla corresponde a la trayectoria con carga nominal de 60 g. El modelo reducido continuo da [`Ms = 1,47336` y `Mt = 1,29709`](../algoritmos/08_lqr_lqg/resultados_python/resumen_2gdl_continuo.json) al evaluar la malla de frecuencia. Los últimos decimales pueden variar según la plataforma numérica.

## Comprobación del paquete

El lanzador se ejecutó con Python 3.12.14 y las versiones de `requirements.txt`. Regeneró las etapas 02 a 08, incluido el caso reducido de 2 GDL. El CSV de trayectoria coincidió numéricamente muestra por muestra con la referencia. Las posiciones, velocidades y RMSE de los tres controles nominales, los torques de dinámica inversa a 60 g y los picos de sensibilidad reducidos coincidieron dentro de la tolerancia numérica de comparación.

## Evidencia del montaje

Las [fotos del brazo y la placa](evidencias/prototipo/) documentan el ensamble. La [captura de la interfaz](evidencias/interfaz/) muestra el panel de mando, y las [capturas del modelo](evidencias/simulink/) muestran el diagrama y una prueba breve de Scope. Los gráficos de seguimiento y sensibilidad se obtienen de simulaciones. Las observaciones de banco del informe corresponden a movimiento por consignas y lectura parcial de encoders.
