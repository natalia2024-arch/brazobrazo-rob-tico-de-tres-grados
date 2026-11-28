# Paso 6 — Modelo dinámico por Lagrange del robot 3R

Autores: Claudio Paolo Gonzales Lazo; Rodrigo Mormontoy Ruelas; Natalia Siqueira Moraes; Jesus Mauricio Zamata Yquiapaza.
UCSP — Control de Manipuladores Robóticos. Docente: Juan Carlos Cutipa.

## Alcance

Modelo paramétrico rígido M(q) qdd + C(q,qd) qd + G(q) + Bv qd = tau, con tres articulaciones rotativas. MATLAB acepta centros de masa y tensores completos expresados en marcos locales coherentes.

El ejemplo numérico NO es un modelo identificado del prototipo: distribuye uniformemente las masas de 1.070 y 0.300 kg en dos barras; J0=0.0005 kg m² se asume explícitamente. El conjunto de 0.880 kg contiene partes fijas y móviles y no se agrega como una masa móvil completa. El SG90 ya está incluido en 0.300 kg. No se incluyen inercias relativas de rotores, fricción, holgura ni pérdidas de transmisión.

Las cargas de 0/60/80 g son supuestos de masa puntual en la referencia terminal. Cada carga se conserva durante todo un ensayo; la orden de garra NO cambia la carga del modelo. Los datos CAD recibidos se conservan sin asignación automática.

## Overleaf

Subir el ZIP como proyecto, seleccionar `main.tex` y compilar con pdfLaTeX. No requiere shell escape ni herramientas externas para las figuras. El PDF compilado está incluido.

## MATLAB

Ubicar la carpeta actual en `matlab/`, ejecutar `demo_paso6` y después `verificar_paso6`. No ejecutar funciones que requieren argumentos con Run sin suministrarlos. El demo exporta CSV a `resultados_matlab/` y dibuja tres figuras.

El paquete contiene 15 archivos .m. MATLAB y Simulink no se ejecutaron en la preparación de este módulo. No se incluye un .slx. Las cifras publicadas provienen de la reproducción independiente en Python.

La función `robot3r_estado(t,x,tau,p,d)` calcula la planta no lineal de seis estados. Sus torques son articulares ideales en N m, no consignas eléctricas. No se conecta a hardware.

Para introducir propiedades CAD: verificar selección, reparto de masas, postura, marcos, unidades y convención del tensor; sustituir masas/COM/tensores/J0 en `d`; ejecutar `validar_dinamica_robot3r`. Cambiar `d.etiqueta` al dejar de usar barras. Usar `dinamica_robot3r`, no la fórmula cerrada `barras_analitico_robot3r`, si se modifica la distribución.

## Python y verificación

Dependencias: NumPy, SymPy y Matplotlib. Desde la raíz:

```sh
python verificacion/verificar_python.py
```

Regenera cuatro figuras PDF/PNG, tres CSV de torques y el JSON de comprobaciones. Comprueba 2000 posturas de barras en ocho geometrías, 200 casos de tensores sintéticos, expresiones simbólicas, gravedad, Euler–Lagrange, positividad de M en las muestras, identidad de energía y dinámica inversa/directa. No es validación experimental.

`datos_referencia/` conserva sin cambios los cuatro CSV de la trayectoria del paso 5 (38.27 s, 3828 muestras). Los signos axiales +38/-32 mm y a=180 mm proyectados se adoptan para las curvas; existen pruebas para las otras combinaciones y para la alternativa de longitud espacial de 180 mm.

Los CSV `resultados_python/torques_mp000.csv`, `torques_mp060.csv`, `torques_mp080.csv` tienen 3828 filas de datos y 17 columnas con tiempo, torques totales/inerciales/de velocidad/de gravedad, energías y potencia.

## Siguiente etapa

Comparar PI/PID y compensación de gravedad sobre referencias iguales; después linealizar en un equilibrio para LQR/LQG. Separar modelos ilustrativos, simulaciones y ensayos físicos. Antes de atribuir capacidad de carga al prototipo, identificar su dinámica y accionamientos.
