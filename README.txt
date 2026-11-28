PASO 3 - CINEMATICA INVERSA DEL MODELO 3R PROPUESTO

OVERLEAF
Importar el ZIP, seleccionar main.tex y compilar con pdfLaTeX.
La seccion reutilizable esta en secciones/paso3.tex.
El documento continua el Paso 2 y conserva sus parametros y supuestos.

MATLAB
Abrir la carpeta matlab/ como carpeta actual.
Ejecutar demo_cinematica_inversa y despues verificar_paso3.
Las funciones necesitan argumentos: no ejecutar ik_robot3r sin entradas.
No requiere toolboxes especializados. Usa expansion implicita (R2016b o posterior).
Los archivos MATLAB no se ejecutaron en este entorno. Las ecuaciones y el
algoritmo se verificaron independientemente mediante Python/SymPy/NumPy.
No se envian comandos al robot ni se modifica su firmware.

ENTRADAS Y SALIDAS
Posicion: metros; angulos: radianes. Q: una solucion por columna.
p = parametros_robot3r(1,-1,false); % Escenario ilustrativo d=+6 mm.
pos = [295.885980676;101.308623068;97.6675]/1000;
[Q,info] = ik_robot3r(pos,p);
Q*180/pi
info.estado

Opciones: qref (postura de referencia), aplicar_limites (true), Rd (orientacion
opcional de SO(3)), tol_pos (1e-9 m), tol_rot (1e-6 rad).
Las ramas aceptadas se ordenan por la distancia articular cuadratica a qref.
info.candidatas conserva las ramas geometricas antes de filtrar restricciones.
Se consideran equivalentes modulo 2*pi que entren en los intervalos.
En base libre (d=0, r=0), se devuelven representantes de una familia y se informa.
El caso excepcional a2=LT y plegado al origen tiene hombro libre; se detecta pero
no se enumera. No corresponde a las longitudes de este brazo.

SUPUESTOS GEOMETRICOS
Hipotesis axial para los desplazamientos de 38 y 32 mm. Signos no confirmados.
El caso inicial usa a2=180 mm proyectados. Con el tercer argumento true se usa
a2=sqrt(180^2-32^2) mm si 180 mm fuese una distancia tridimensional.
h=98.2 mm adoptado, pendiente de verificar. LT=181.065 mm a la referencia CAD.
El punto de agarre fisico y los ceros de encoder requieren calibracion.
Limites simetricos provisionales: +/-150, +/-67.5, +/-135 grados.
No hay comprobacion de colisiones ni validacion experimental de precision.

VERIFICACION REPRODUCIBLE
python3 verificacion/verificar_python.py
Requiere numpy, sympy, matplotlib.
Se probaron 2000 posturas aleatorias (8 escenarios), 3342 soluciones aceptadas
por FK y 14 casos especificos. Semilla 20261128.
resultados.json contiene los resultados de la ejecucion real en Python.
ejemplo_ramas.csv contiene las cuatro ramas del ejemplo del informe.
Las tolerancias y la fusion de ramas evitan duplicados por redondeo en fronteras.

SIGUIENTE PASO
Espacio de trabajo y Jacobiano; despues trayectorias, dinamica y comparacion de
controles. La conversion a motores pertenece a otra etapa.
