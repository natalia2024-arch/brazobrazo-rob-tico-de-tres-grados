# Paso 7: diseño y comparación PI/PID para el brazo 3R

## Abrir

- Overleaf: subir ZIP, compilar main.tex con pdfLaTeX.
- MATLAB: carpeta actual matlab/, ejecutar demo_paso7 y verificar_paso7.
- Python: ejecutar `python verificacion/simular_python.py`. Requiere NumPy, SciPy y Matplotlib.

## Qué se compara

PI + gravedad, PID sin gravedad, PID + gravedad. Las tres leyes usan iguales Kp y Ki. Una prueba adicional usa PID + G nominal de 60 g sobre una planta con 80 g, sin retocar ganancias.

Kp = [2.131119974848; 2.732690445696; 0.503570445696]
Ki = [2.841493299797; 3.643587260928; 0.671427260928]
Kd = [0.399584995284; 0.512379458568; 0.094419458568]

Entradas en radianes y segundos, salida en torque ARTICULAR N m. Ts=10 ms; filtro de velocidad estimada 30 ms; anti-windup por retrocálculo Tt=0.20 s. Límites SUPUESTOS [0.30,3.00,0.60] N m.

Las ganancias se obtienen por coincidencia de coeficientes con polos -8,-8,-2 en tres aproximaciones diagonales; se verifica además el modelo acoplado. El diseño ideal no incluye el filtro: el mapa muestreado completo se comprueba por separado.

## Límites de interpretación

Se conserva la distribución de barras del paso 6: masas informadas 1.070/0.300 kg, distribución y reparto dinámico supuestos; J0=0.0005 kg m² supuesto, Bv=0. El pedestal completo no se toma como masa móvil. La carga de 60/80 g es constante por ensayo, no cambia con la garra. No es un modelo identificado del prototipo.

Sin fricción y con compensación de gravedad, un PI de posición puro no estabiliza el doble integrador: su cúbica no tiene término s². La comparación PI se detiene al salir de límites articulares, no se recortan posiciones. Sus métricas truncadas no se comparan con las medias de un ciclo completo.

No se ejecutó MATLAB ni Simulink aquí. Las cifras y figuras del informe son de la reproducción Python, con verificación de polos, mapa discreto, saturación y refinamiento RK4. No hay archivo .slx en este paso ni código de mando a hardware.

No copiar estas ganancias como si fueran ganancias de salida STEP/DIR. Debe identificarse la arquitectura real (posición/velocidad/corriente), las unidades de salida y el acondicionamiento de encoders antes de diseñar su conversión. La formulación es de torque ideal.

## Datos

`datos_referencia/`: cuatro CSV del paso 5, sin cambios. Trayectoria 38.27 s, 3828 muestras.

`resultados_python/`: PI_G.csv (truncado), PID.csv, PID_G.csv, PID_G_80g.csv.

28 columnas, con cabecera Python; MATLAB escribe las mismas columnas sin cabecera:

1 tiempo [s]; 2–4 q [rad]; 5–7 qd [rad/s]; 8–10 referencia q [rad]; 11–13 error [rad]; 14–16 torque saturado [N m]; 17–19 torque previo a saturación [N m]; 20–22 integral z [rad s]; 23–25 velocidad estimada filtrada [rad/s]; 26–28 indicador de saturación.

`verificacion/resultados.json`: ganancias, polos, métricas y refinamiento. `figuras/`: PDF vectorial y PNG. Los CSV no son mediciones de encoders.

Autoría: Claudio Paolo Gonzales Lazo, Rodrigo Mormontoy Ruelas, Natalia Siqueira Moraes y Jesus Mauricio Zamata Yquiapaza. UCSP, Control de Manipuladores Robóticos. Docente: Juan Carlos Cutipa.
