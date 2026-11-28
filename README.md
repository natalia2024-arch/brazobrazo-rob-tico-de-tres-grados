# Manipulador 3R para el traslado de frascos de pintura

Proyecto de **Control de Manipuladores Robóticos**, Universidad Católica San Pablo, Arequipa, Perú.

- **Equipo** — Claudio Paolo Gonzales Lazo, Rodrigo Mormontoy Ruelas, Natalia Siqueira Moraes y Jesus Mauricio Zamata Yquiapaza.
- **Docente** — Juan Carlos Cutipa Luque.

El prototipo tiene tres articulaciones rotativas y una garra para manipular frascos pequeños. El proyecto reúne la geometría de la revisión 2.0, el modelo dinámico de Lagrange, la trayectoria de traslado y la comparación de PI/PID, LQR y LQG.

## Contenido

| Carpeta | Qué contiene |
|---|---|
| [diseno/](diseno/README.md) | Once planos 2.0 en PDF, vistas CAD, dimensiones, actuadores y lista de materiales. |
| [algoritmos/](docs/Reproduccion.md) | Código Python y MATLAB por etapa, datos de entrada, figuras y resultados de referencia. |
| [simulink/](simulink/README.md) | Modelo `robot3r_controles_s9.slx`, funciones de MATLAB, referencias y scripts de comprobación. |
| [implementacion/](implementacion/README.md) | Fuentes C del STM32, interfaz de PC, asignación de señales y protocolo USB. |
| [docs/](docs/) | [Informe final](docs/Informe_Final_Manipulador_3R.pdf), [artículo IEEE](docs/Articulo_IEEE_Manipulador_3R.pdf) y evidencias del montaje. |

## Reproducir en Python

Ejecuta la instalación y la simulación desde la raíz del repositorio con Python 3.12.

```shell
python -m pip install -r requirements.txt
python reproducir_python.py
```

El programa regenera la cinemática, el espacio de trabajo, la trayectoria, la dinámica y los casos de control en `resultados_generados/`. Utiliza la trayectoria recién calculada como entrada de los casos posteriores y conserva los resultados de referencia en `algoritmos/`. La [guía de reproducción](docs/Reproduccion.md) indica los comandos de cada etapa y los valores con los que se pueden comparar las corridas.

## Abrir el modelo de Simulink

En MATLAB con Simulink y Control System Toolbox, cambia a la carpeta [simulink/](simulink/).

```matlab
iniciar_robot
validar_robot_s9
comparar_robot_s9('trayectoria');
```

El modelo original está guardado en R2026b. La [guía de Simulink](simulink/README.md) describe los escenarios, los archivos que se exportan y cómo reconstruir el modelo.

## Reproducir el montaje

Empieza por el [plano de conjunto](diseno/planos/01_conjunto.pdf), el [explosionado](diseno/planos/02_explosionado.pdf) y la [ficha de diseño](diseno/README.md). Para la electrónica, usa la [guía de integración](implementacion/README.md). Las simulaciones aplican torques articulares. En el prototipo se probó el movimiento de los ejes y la lectura parcial de encoders mediante un firmware de pulsos STEP/DIR.

## Publicar la carpeta

Al descomprimir el ZIP, usa el contenido de `manipulador-3r/` como raíz del repositorio. El archivo `README.md` y las carpetas `algoritmos/`, `diseno/`, `simulink/`, `implementacion/` y `docs/` deben quedar en el primer nivel.
