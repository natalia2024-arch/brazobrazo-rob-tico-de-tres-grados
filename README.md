# Paso 8: LQR, Kalman y LQG del manipulador 3R

Autores: Claudio Paolo Gonzales Lazo; Rodrigo Mormontoy Ruelas; Natalia Siqueira Moraes; Jesus Mauricio Zamata Yquiapaza. UCSP, Control de Manipuladores Robóticos. Docente: Juan Carlos Cutipa.

## Abrir

- Overleaf: subir el ZIP, seleccionar main.tex, compilar con pdfLaTeX.
- MATLAB: abrir matlab/, ejecutar demo_paso8 y verificar_paso8. Requiere Control System Toolbox. No requiere Robust Control Toolbox.
- Para solo base/hombro con codo ideal fijo: demo_paso8_2gdl. La reducción conserva la masa de los cuerpos y reduce M antes de invertir.
- Python: `python verificacion/lqg_python.py`. Requiere NumPy, SciPy y Matplotlib.

MATLAB y Simulink NO se ejecutaron durante la preparación. Las cifras, matrices y figuras publicadas se calcularon en Python. No se entrega un .slx en este módulo.

## Diseño

Estado [q1,q2,q3,v1,v2,v3]; sensores de posición C=[I,0]; torque ARTICULAR en N m. Ángulos en radianes.

Equilibrio q0=[0,45,-90] grados; tau0=[0,1.3812645123,0.2637593193] N m.

Modelo no lineal de barras ilustrativas del paso 6: m2=1.070 kg, m3=0.300 kg, J0 supuesto 0.0005 kg m², carga nominal 60 g constante. No incorpora identificación de inercia de motores/transmisión, fricción, holguras ni ruido real del encoder. Los datos CAD aún no están asignados por cuerpo. No copiar estos torques directamente a STEP/DIR.

Diseño CONTINUO: LQR mediante CARE; Kalman-Bucy mediante CARE dual. Gn(s)K(s), sensibilidad S y complemento T se analizan con las ganancias continuas F,L.

Diseño DISCRETO de 10 ms: planta ZOH exacta; LQR mediante DARE con Qd=Ts Qx y Rd=Ts Ru (costo discreto elegido, no costo continuo exacto); Kalman predictor con proceso Qwd calculado por integral exacta del modelo lineal. Las simulaciones comparativas usan Fd,Ld,Nd, no F,L.

Covarianza de posición Rv=(0.10 grados en radianes)^2 I. Intensidad de torque W=diag([0.005,0.020,0.005]^2), en N² m² s. Para el diseño continuo se adopta Vc=Ts Rv como convención de promediado. Son supuestos, no mediciones. Semilla 20261128.

El predictor usa estimación a priori: xhat[k+1]=Ad xhat[k]+Bd du_aplicado[k]+Ld(y[k]-q0-C xhat[k]). No intercambiar Ld con la ganancia de corrección actual. Arranca con xhat=0 en coordenadas de desviación; la perturbación inicial es desconocida para él.

Límites SUPUESTOS de torque total: [0.30,3.00,0.60] N m. No se agregan integradores a LQR/LQG. Un cambio de carga puede dejar error estacionario. Los prefiltros eliminan error constante solo en el modelo lineal nominal.

## Simulaciones

12 casos: regulación no lineal PID/LQR/LQG, los tres con ruido, trayectoria amplia de 38.27 s con los tres, regulación lineal LQR/LQG y trayectoria LQG nominal 60 g con planta 80 g. El LQR ideal recibe todos los estados exactos; LQG y PID usan posiciones. Las saturaciones de arranque del LQG se conservan.

La prueba con ruido añade por transición un incremento de estado gaussiano Qwd y ruido de medición Rv. En la planta no lineal es una aproximación aditiva basada en la linealización. MATLAB carga la misma secuencia numérica guardada en datos_referencia/ruidos.csv.

El PID + G es el del paso 7 con su referencia de velocidad original. No se retoca para favorecer el LQR. El seguimiento amplio revela las limitaciones de un regulador local con precompensador estático; no se declara superioridad universal de ningún controlador.

## Archivos de datos

- datos_referencia/: cuatro CSV originales del paso 5 sin cambios, más ruidos.csv.
- resultados_python/: 12 CSV temporales, dos CSV frecuenciales.
- verificacion/resultados.json: matrices, covarianzas, ganancias, verificaciones y métricas con precisión completa.
- figuras/: cinco figuras en PDF vectorial y PNG.

Los CSV temporales tienen 28 columnas: tiempo; estado real 6; estimación 6; referencia de posición 3; error de posición 3; torque total saturado 3; banderas de saturación 3; medición 3. Tiempo en s, posiciones en rad, velocidades en rad/s y torque en N m. MATLAB exporta el mismo orden sin cabecera.

Los CSV frecuenciales tienen omega [rad/s], tres valores singulares del lazo, tres de S, tres de T; las singularidades se guardan en magnitud lineal. Los gráficos muestran 20 log10 en dB.

ruidos.csv: tiempo; ruido de posición n1,n2,n3 [rad]; incremento de estado wq1,wq2,wq3 [rad], wv1,wv2,wv3 [rad/s]. Se usa la fila k para la medición k y la transición k a k+1. No son registros físicos.

## Comprobaciones

Jacobianos independientes, controlabilidad/observabilidad, CARE/DARE, polos continuos/discretos, prefiltros, S+T=I, refinamiento RK4 y comparación Monte Carlo de covarianza del predictor. Los máximos Ms/Mt son aproximaciones sobre una malla: el Mt observado en su extremo inferior no se declara resonancia ni norma H-infinito certificada.

Fuentes: documentos del proyecto y documentación oficial de MathWorks lqr, dlqr, kalman y loopsens, citadas en el informe. La rutina de sensibilidad usa SVD directamente.
