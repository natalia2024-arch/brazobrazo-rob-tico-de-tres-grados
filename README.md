# Diseño mecánico 2.0

El brazo usa perfiles rectangulares de aluminio y piezas impresas en PLA para el pedestal y las uniones. El montaje tiene una base giratoria, un hombro, un codo y una garra con servo SG90. Las [vistas con garra](vistas/) muestran la disposición y el [presupuesto de referencia](presupuesto.csv) registra los componentes con sus precios. Las dos filas de aluminio representan opciones de compra, por lo que se elige una de ellas al totalizar.

## Planos de fabricación y ensamble

Usa el conjunto para ubicar los ejes, el explosionado para identificar cómo se relacionan las piezas y las láminas individuales para reconstruir la geometría. El [índice](planos/indice_planos.json) relaciona cada lámina con su archivo original.

| Lámina | Pieza o función |
|---|---|
| [01](planos/01_conjunto.pdf) | Conjunto del manipulador. |
| [02](planos/02_explosionado.pdf) | Ensamble explosionado. |
| [03](planos/03_base_inferior.pdf) | Base inferior. |
| [04](planos/04_base_media.pdf) | Base media. |
| [05](planos/05_soporte_motor_base.pdf) | Soporte del motor de base. |
| [06](planos/06_union_motor.pdf) | Unión del soporte de motor. |
| [07](planos/07_codo_inferior.pdf) | Codo inferior. |
| [08](planos/08_codo_superior.pdf) | Codo superior. |
| [09](planos/09_soporte_motor_superior.pdf) | Soporte de motor superior. |
| [10](planos/10_soporte.pdf) | Soporte. |
| [11](planos/11_adaptador.pdf) | Adaptador. |

La reproducción de la geometría parte de las láminas acotadas en PDF. Para abrir las piezas paramétricas o exportarlas directamente a STEP o STL se requiere el ensamble CAD editable.

## Parámetros del modelo

La coordenada `q1` gira la base alrededor de la vertical. Los ejes paralelos del hombro y del codo corresponden a `q2` y `q3`. En el cero geométrico del modelo, ambos eslabones se extienden horizontalmente hacia `+x`. La postura de equilibrio del ensayo de control es `[0, 45, -90]°`.

| Parámetro | Valor | Uso |
|---|---:|---|
| Altura adoptada del eje de hombro | 98,2 mm | Geometría respecto de la mesa. |
| Separación hombro–codo | 180 mm | Longitud proyectada del eslabón. |
| Codo a la referencia de herramienta | 181,065 mm | [Cota CAD](vistas/04_cota_terminal_181mm.png). |
| Desplazamientos axiales | +38 y −32 mm | Convención nominal. El desplazamiento neto es +6 mm. |
| Masa total pesada | 2,25 kg | Conjunto con pedestal. |
| Masa del eslabón de hombro | 1,070 kg | Barra equivalente en el modelo. |
| Masa del tramo terminal | 0,300 kg | Incluye la garra. |
| Inercia equivalente de base | 0,0005 kg·m² | Valor supuesto en la dinámica. |
| Cargas puntuales | 0, 60 y 80 g | Escenarios de simulación en la referencia de herramienta. |
| Abertura de garra reportada | 10–45 mm | Admite geométricamente los diámetros de referencia de 35 y 38 mm. |

## Accionamiento del montaje 2.0

La reducción se expresa en vueltas del motor por una vuelta de la articulación. El giro total describe lo reportado para cada eje. Para las simulaciones se adoptó un intervalo simétrico alrededor del cero geométrico.

| Eje | Motor | Reducción | Giro total reportado | Intervalo de simulación |
|---|---|---:|---:|---:|
| Base | NEMA 17 | 19:1 | 300° | [−150°, 150°] |
| Hombro | NEMA 23 | 23:1 | 135° | [−67,5°, 67,5°] |
| Codo | NEMA 17 | 19:1 | 270° | [−135°, 135°] |

Los tres ejes usan drivers TMC2209 en el montaje reportado. La [guía de implementación](../implementacion/README.md) registra las diferencias entre los parámetros del montaje y los de las revisiones del código.
