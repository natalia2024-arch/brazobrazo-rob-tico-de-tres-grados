PASO 5 - PLANIFICACION DE TRAYECTORIAS DEL MODELO PROPUESTO 3R

OVERLEAF
Importar el ZIP, seleccionar main.tex y compilar con pdfLaTeX.
La seccion reutilizable es secciones/paso5.tex.

MATLAB
Abrir la carpeta matlab/ y ejecutar demo_paso5; despues verificar_paso5.
La demostracion genera cuatro figuras y la carpeta resultados_matlab/ con CSV.
Las funciones requieren argumentos. No se necesita ningun toolbox especializado.
La expansion implicita de matrices requiere MATLAB R2016b o posterior.
MATLAB/Octave no se ejecutaron aqui. Las verificaciones se hicieron en Python.
No se abre ningun puerto, no se cambia el firmware y no se mueve hardware.

RESULTADO NOMINAL
7 movimientos quinticos de reposo a reposo y 2 pausas de un segundo.
Duracion de referencia: 38.27 s; Ts=0.01 s; 3828 muestras incluidos extremos.
P0/P7=[0,45,-90] grados; recogida=[-35,20,-65]; entrega=[35,20,-65].
Los puntos cartesianos se generan de posturas compatibles, no se midieron.
Beta=q2+q3=-45 grados en todo el ciclo. Esto no establece que el frasco este
vertical: falta calibrar la relacion entre los ejes del modelo y la garra.
El camino es recto en angulos por tramo, no necesariamente en coordenadas xyz.
Los descensos/elevaciones no son estrictamente verticales.

LIMITES ELEGIDOS PARA SIMULAR (NO PRESTACIONES REALES IDENTIFICADAS)
Velocidad maxima [15,10,10] grados/s; aceleracion [30,20,20] grados/s^2.
Tmin=0.5 s. Las duraciones usan picos analiticos 15/8 y 10/sqrt(3).
El quinto grado da continuidad C2; el jerk puede saltar en las uniones.
No se limita jerk ni se optimiza globalmente el tiempo del ciclo.

GARRA
garra_ref=0 solicita apertura; 1 solicita cierre.
Eventos: apertura en 0 s, cierre en 9.07 s, apertura en 28.20 s.
Las esperas de 1 s son propuestas, no tiempos medidos del SG90.
No hay confirmacion de captura ni conversion calibrada a pulsos del servo.
La variable no significa que exista una carga efectivamente sujeta.

GEOMETRIA
Se conservan h=98.2 mm adoptado, a2=180 mm proyectados y LT=181.065 mm.
d=+6 mm es el escenario ilustrativo (+38-32), no un signo confirmado en CAD.
Offsets axiales supuestos; con el tercer argumento true de parametros_robot3r
se usa a2=sqrt(180^2-32^2) mm si 180 mm es una distancia 3D.
Intervalos simetricos provisionales: +/-150, +/-67.5, +/-135 grados.
No se han evaluado colisiones, torque, carga util ni precision experimental.
La altura positiva del punto terminal no comprueba espacio libre de las piezas.

ARCHIVOS Y EXPORTACION
Se conservan parametros_robot3r, fk_robot3r, ik_robot3r, jacobiano_robot3r,
dibujar_robot3r. Se agregan nueve archivos MATLAB: 14 en total.
resultados_python/ contiene referencias.csv (3828 filas de datos, 24 columnas),
puntos.csv, fases.csv y eventos.csv. Los nombres identifican las unidades SI.
Una fila CSV equivale a una muestra; MATLAB guarda una muestra por columna.
Los archivos son referencias; no son firmware ni un protocolo para el STM32.

REPRODUCIR VERIFICACION Y FIGURAS
python3 verificacion/verificar_python.py
Requiere numpy, sympy, matplotlib; usa modelo_base.py de esta misma carpeta.
Semilla 20261128. Se verifican 8 planes (30624 muestras), 2000 posturas para
Jdot y 400 aceleraciones directamente mediante matrices DH.
verificacion/resultados.json conserva el registro real de ejecucion en Python.
No confundir residuos numericos de ecuaciones con errores de seguimiento.

SIGUIENTE PASO
Modelo dinamico por Lagrange y, despues, comparacion de controles sobre la
misma referencia. Los parametros de masa/COM/inercia deben quedar consistentes.
