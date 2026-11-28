PASO 2 - MARCOS, DENAVIT-HARTENBERG Y CINEMATICA DIRECTA

OVERLEAF
Importar el ZIP, seleccionar main.tex y compilar con pdfLaTeX.
La seccion reutilizable esta en secciones/paso2.tex.
Este archivo se entrega como continuacion independiente del Paso 1.
Para integrarlo en el informe general, adaptar numeracion y bibliografia.

MATLAB
Abrir la carpeta matlab/ y ejecutar verificar_paso2.
El script prueba los cuatro escenarios de signos de desplazamiento.
Las funciones no requieren toolboxes especializados y no envian comandos al robot.
No se ha ejecutado MATLAB/Octave en este entorno. Las formulas fueron comprobadas
independientemente en Python/SymPy y en 1000 configuraciones numericas.

ARCHIVOS DE VERIFICACION
verificacion/verificar_python.py: comprobacion reproducible y figura de marcos.
Requiere numpy, sympy, matplotlib. Ejecutar desde cualquier carpeta.
verificacion/resultados.json: resultados reales de la comprobacion en Python.
verificacion/casos_numericos.csv: 20 casos, cinco por combinacion de signos.

MODELO PROPUESTO Y SUPUESTOS
Base vertical. Hombro y codo con ejes paralelos y positivos que elevan el brazo.
Cero: extension horizontal en proyeccion hacia +x0.
h=0.0982 m adoptado; a2=0.180 m como separacion perpendicular entre ejes.
LT=0.181065 m a la referencia terminal marcada, sobre el eje del ultimo segmento.
Hipotesis axial: los desplazamientos 38 y 32 mm estan en los ejes de hombro/codo.
delta38 y delta32 son CON SIGNO respecto a +z1; d=delta38+delta32.
Los signos se pasan explicitamente: ningun escenario se declara medido en el CAD.
Si la direccion de alguno de los offsets no es axial, se debe modificar la cadena.
Si 180 mm es una distancia 3D hombro-codo y el offset axial es 32 mm,
se puede activar a2=sqrt(0.180^2-0.032^2)=0.1771327186 m.
La postura cero de calculo no equivale al cero de arranque del firmware.
Los extremos angulares son provisionales y no son limites fisicos certificados.

EJEMPLO
p = parametros_robot3r(1,-1,false);
[T,info] = fk_robot3r([20;30;-60]*pi/180,p);
T(1:3,4)*1000  devuelve milimetros.
Este ejemplo adopta d=+6 mm solo para ilustrar un escenario.

SIGUIENTE PASO
Cinematica inversa con ramas, limites y verificacion por sustitucion en la directa.
