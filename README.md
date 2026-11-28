# Implementación en el prototipo

## Interfaz de PC

Abre una terminal en la raíz del repositorio con Python 3.12 y Tkinter disponibles.

```shell
python -m pip install -r implementacion/interfaz/requirements.txt
python implementacion/interfaz/interfaz_pinturas.py
```

La interfaz [Ordenador de Pinturas](interfaz/interfaz_pinturas.py) selecciona el puerto serie USB, envía objetivos en grados, ajusta ganancias y grafica la telemetría de los ejes. La configuración local, incluidas las poses que se guardan desde el programa, queda en `interfaz/config_pinturas.json`.

## Fuentes STM32

| Archivo | Función |
|---|---|
| [main_stm32_pulsos.c](firmware/main_stm32_pulsos.c) | Revisión con posición estimada mediante el conteo de pasos. |
| [main_stm32_encoders.c](firmware/main_stm32_encoders.c) | Revisión con lectura AS5600, filtro y control de posición de los tres ejes. |
| [fragmento_control.c](firmware/fragmento_control.c) | Extracto explicativo de la ley de control, para consulta. |

Cada revisión completa se integra como `main.c` en su propio proyecto STM32 HAL. Para compilar se necesita el proyecto base de la placa con los archivos de inicio, CMSIS, HAL y USB Device CDC. El código usa `main.h`, `usb_device.h` y `usbd_cdc_if.h`. La revisión con encoders usa I²C con interrupciones y define los manejadores de eventos y errores I²C, además de `TIM3_IRQHandler`, así que el proyecto generado debe conservar una sola definición para cada manejador. Los archivos disponibles son las fuentes de aplicación, por lo que la configuración de CubeMX y el entorno del microcontrolador se completan al integrarlas.

## Señales documentadas en la revisión con encoder

| Eje | STEP | DIR | Encoder | SCL | SDA |
|---|---|---|---|---|---|
| Base | PA7 | PA6 | I²C1 | PB6 | PB7 |
| Hombro | PA3 | PA4 | I²C2 | PB10 | PB3 |
| Codo | PA2 | PA1 | I²C3 | PA8 | PB4 |

La señal de habilitación se comparte en PA5 y es activa en bajo en el código. El LED de estado está en PC13. El AS5600 se configura con dirección I²C de siete bits `0x36`. Esta tabla transcribe la revisión del programa. Al generar el proyecto se cotejan la función alterna de cada pin, el reloj HSE y las interrupciones con la placa elegida.

### Parámetros de integración

| Dato | Revisión C con encoder | Montaje 2.0 |
|---|---|---|
| Driver descrito en la cabecera | A4988 | TMC2209 |
| Reducción base, hombro y codo | 1:1, 21:1, 1:1 | 19:1, 23:1, 19:1 |
| Pasos por vuelta de motor | 3200, según el ajuste de micropasos en el código | Se determina con el microstepping real |
| Límites del programa en grados | ±180°, ±90°, ±120° | Se calibra el cero y se fijan las cotas de la máquina montada |

La revisión con conteo de pulsos usa una relación de 1:1 en los tres canales.

El factor de conversión es **pasos por grado = pasos por vuelta de motor × reducción / 360**. Verifica la escala y el sentido de cada eje para ajustar `PASOS_REV`, `REDUCCION`, `SENTIDO`, `ENC_RELACION` y `ENC_SENTIDO` a tu montaje. Coordina `ANG_MIN` y `ANG_MAX` entre el STM32 y la interfaz. La revisión con encoders arranca con habilitación activa, de modo que la comprobación inicial del enlace y de los encoders se hace con la potencia de los motores desconectada.

El código actualiza el control cada **10 ms**, aplica un filtro de referencia inicial de **0,30 s** y arranca como PI con `Kp = 3`, `Ki = 0,5` y `Kd = 0` en los tres canales. La salida se convierte en pasos STEP/DIR. La secuencia de simulación registra la orden `garra_ref`. El accionamiento PWM del SG90 se integra por separado.

## Protocolo USB CDC

Los mensajes son líneas de texto terminadas con salto de línea. Los índices 0, 1 y 2 corresponden a base, hombro y codo, respectivamente.

| Mensaje | Acción |
|---|---|
| `R,a0,a1,a2` | Enviar referencias articulares en grados. |
| `P,i,kp,ki,kd` | Cambiar ganancias del eje `i`. |
| `F,tau` | Ajustar la constante de tiempo del filtro de referencia. |
| `Z` | Fijar la posición actual como cero. |
| `X` | Detener la trayectoria y mantener la posición actual. |
| `E,1` / `E,0` | Habilitar / deshabilitar drivers. |
| `D,ms,r0,y0,r1,y1,r2,y2` | Telemetría del STM32, con referencias y mediciones en grados. |

El montaje y el código se describen en el [informe final](../docs/Informe_Final_Manipulador_3R.pdf). Las pruebas de PID con gravedad, LQR y LQG se realizaron sobre la planta simulada con entrada de torque.
