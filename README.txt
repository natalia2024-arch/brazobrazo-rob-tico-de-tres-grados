PASO 4 - ESPACIO DE TRABAJO Y JACOBIANO DEL MODELO PROPUESTO 3R

OVERLEAF
Importar el ZIP, seleccionar main.tex y compilar con pdfLaTeX.
La seccion reutilizable es secciones/paso4.tex.
Se conservan el formato y las convenciones de los pasos 2 y 3.

MATLAB
Seleccionar la carpeta matlab/ como carpeta actual.
Ejecutar demo_paso4 y despues verificar_paso4.
Las funciones no se ejecutan sin argumentos.
No se necesita Robotics Toolbox ni Symbolic Math Toolbox.
El codigo conservado usa expansion implicita: MATLAB R2016b o posterior.
MATLAB/Octave no se ejecuto en este entorno. Los resultados cuantitativos del
informe provienen de una ejecucion independiente en Python/SymPy/NumPy.
Ningun archivo abre puertos ni modifica el firmware o envia ordenes al robot.

ARCHIVOS
Conservados: parametros_robot3r, fk_robot3r, ik_robot3r, dibujar_robot3r.
Nuevos: jacobiano_robot3r, malla_espacio_robot3r, graficar_espacio_robot3r,
velocidad_inversa_robot3r, demo_paso4, verificar_paso4 (todos .m).
La malla predeterminada tiene 61*61*81=301401 posturas. Puede reducirse:
p = parametros_robot3r(1,-1,false);
datos = malla_espacio_robot3r(p,[31,41,51]);
graficar_espacio_robot3r(datos,p);

UNIDADES Y CONVENCIONES
q: rad; qd: rad/s; posiciones: m; velocidad lineal: m/s.
Jv 3x3: m/rad. Jw 3x3: relacion de velocidad angular.
J=[Jv;Jw] 6x3: todos los vectores expresados en la base.
Se analiza el condicionamiento de Jv, sin mezclar unidades lineales y angulares.
El umbral numerico para rango de Jv es 1e-12 m/rad.
La inversa amortiguada utiliza lambda en m/rad; 0.01 es solo un ejemplo.
El Jacobiano completo tiene rango 3, incluso en las singularidades de POSICION.

SUPUESTOS
h=98.2 mm adoptado; a2=180 mm proyectados; LT=181.065 mm al punto CAD.
Signos 38 y 32 mm no confirmados; hipotesis de offsets axiales.
Escenario ilustrativo principal: s38=+1, s32=-1, d=+6 mm.
Con parametros_robot3r(1,-1,true) se corrige a2 si 180 mm es una distancia 3D.
Limites simetricos provisionales: +/-150, +/-67.5 y +/-135 grados.
Las nubes son muestras, no fronteras exactas ni estimaciones de volumen.
Incluyen puntos z<0. El filtro datos.indice_z_no_negativo comprueba solamente
la altura del punto terminal, no colisiones del resto del robot.
No se declaran precision experimental, limites fisicos calibrados o carga util.

VERIFICACION
python3 verificacion/verificar_python.py
Requiere numpy, sympy, matplotlib. Semilla 20261128.
Se verifican 2000 posturas en 8 escenarios; se auditan 600 puntos de la malla
contra matrices DH y cinemática inversa. Tambien se prueban cotas, rangos,
derivadas, velocidades y conservacion de potencia para cargas externas.
resultados.json, cotas_geometricas.csv y comparacion_dls.csv son resultados de
ejecucion real en Python. Las figuras se regeneran con el mismo script.
La comprobacion diferencial usa un paso de 1e-6 rad.

SIGUIENTE PASO
Planificacion de trayectorias con ramas continuas, velocidades y aceleraciones.
Despues, dinamica y comparacion de los controles del curso.
