PASO 1 - DEFINICION GEOMETRICA Y FICHA DE PARAMETROS

Para Overleaf: importar el ZIP y compilar main.tex con pdfLaTeX.
El proyecto incluye las imagenes CAD originales, los esquemas editables en TikZ,
la seccion en secciones/paso1.tex y una copia del PDF compilado.

Para integrar la seccion en otro informe: copiar figuras/ y secciones/,
adaptar los paquetes del preambulo y usar \input{secciones/paso1}.
Los encabezados y autores pertenecen a main.tex y se pueden sustituir por
la caratula del informe final. La bibliografia esta al final de la seccion;
integrarla en la bibliografia general al ensamblar el informe completo.

ALCANCE
Este entregable cubre el esquema, la postura cero propuesta, los parametros,
la procedencia de los datos y el estado comunicado del prototipo.
El paso 2 es la asignacion de marcos D-H y la cinematica directa.

HIPOTESIS PRINCIPALES
- Altura 98.2 mm adoptada como referencia de hombro; verificar correspondencia.
- TCP provisional en la referencia acotada a 181.065 mm desde el codo.
- Extremos angulares simetricos propuestos, no limites fisicos comprobados.
- Masas de recipientes 60 y 80 g supuestas, incluyendo envase y tapa.
- Direccion y signo de desplazamientos 38 y 32 mm pendientes de fijar.
- Masas de conjuntos confirmadas: 880, 1070 y 300 g.
- El conjunto de base tiene partes fijas: no asignar sus 880 g como masa movil.
- Centros de masa e inercias CAD requieren asociacion y marcos inequívocos.
- Configuracion actual: NEMA17/NEMA23/NEMA17, TMC2209, 19:1/23:1/19:1.
- STEP/DIR en drivers e I2C en encoders, conforme al firmware recibido.
- El firmware recibido aun contiene reducciones 1/21/1 y comentarios A4988.
- No se declara validacion experimental del control realimentado.
