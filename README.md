# Mini invernadero inteligente

Proyecto de curso de **Fundamentos de Mecatrónica (780012C)**, Universidad del Valle, 2026.
Docente: Jhon Fernando Pazos Ospina.

Equipo: Juan Camilo López Melo (2223585), Juan Esteban Vela Ausecha (2226245) y Alan David Lourido Sandoval (2178023).

Control PID de la humedad del sustrato de una plántula de aguacate (*Persea americana*) en una maceta de 1.3 L. Un ESP32 lee un sensor capacitivo de humedad y un sensor ultrasónico HC-SR04 que mide el nivel del tanque. Con esas lecturas riega por pulsos mediante una servoválvula por gravedad. Un programa de MATLAB registra los datos en el PC, y otro script los analiza.

## Contenido

```
firmware/
  mini_invernadero/mini_invernadero.ino   firmware final del ESP32 (versión revisada del 22/12)
  version_21dic/mini_invernadero/         versión con la que empezó la prueba (21/12)
  LEEME_carga.txt                         carga, conexiones y primeras pruebas
matlab/
  registro_invernadero_MATLAB_CORREGIDO.m registro de datos en el PC (TXT y CSV)
  analisis_invernadero.m                  procesamiento de los registros y figuras del informe
simulacion/
  sim.cpp, stubs/                         simulación del firmware en el PC (maceta simulada)
  correr_simulaciones.py                  reproduce la Tabla IV y el escalón del informe
datos/
  registro_invernadero.txt                registro completo de la prueba (cada 5 s)
  registro_72h.csv                        resumen cada 60 s
  LEEME_datos.md                          formato de los archivos de la prueba
docs/
  informe_final.pdf                       informe final (IEEE)
  bitacora_entrega_final.pdf              bitácora de decisiones de diseño
  LEEME.md                                informe final, bitácora y video
```

## Hardware

| Elemento | Conexión |
|---|---|
| Sensor capacitivo de humedad v2.0 (salida AO) | GPIO34 (ADC1) |
| HC-SR04: TRIG | GPIO5 |
| HC-SR04: ECHO | GPIO18, a través de un divisor resistivo (nunca 5 V directo) |
| Servo de la válvula (señal) | GPIO19; fuente externa de 5 V con tierra común |

El servo está montado al revés: 0° abre la válvula y 85° la cierra. El tanque tiene un área efectiva de 55 cm², y la reserva es de 3 cm (165 mL).

## Firmware

1. Instalar en el Arduino IDE la placa **esp32** (Espressif) y la biblioteca **ESP32Servo**.
2. Abrir `firmware/mini_invernadero/mini_invernadero.ino`, elegir *ESP32 Dev Module* y subir el programa.
3. Abrir el monitor serie a 115200 baudios.

En la prueba corrieron dos versiones del firmware:

- `firmware/version_21dic/`: la versión con la que empezó la prueba el 21/12/2026. Sus cambios frente a la versión original están marcados `[CORREGIDO]` en la cabecera.
- `firmware/mini_invernadero/`: la versión revisada, cargada el 22/12/2026 a las 13:21 y usada hasta el final de la prueba. Es la versión final.

Las dos usan las mismas ganancias y la misma banda muerta. Sus parámetros principales son:

- **Humedad:** índice relativo de 0 a 100 (no es % V/V), calculado con los puntos de referencia 2981.75 cuentas (seco) y 1192.2 cuentas (lectura más húmeda observada). Se lee cada 5 s.
- **PID:** en forma de posición, ejecutado cada 10 min (`PID_PERIOD_MS = 600000`). La salida es en mL. Usa Kp = 0.75 y Ki = 1×10⁻⁵ fijos en el código, Kd = 0 y una banda muerta de ±0.5 puntos. La consigna es 38.
- **Pulsos:** entre 0.5 y 4 s, con un máximo de 10 mL estimados por pulso. La duración se calcula con la tabla de caudal según el volumen del tanque.
- **Protecciones:**
  - tope de agua cada 24 h: 50 mL en la versión del 21/12 y 150 mL en la revisada;
  - no riega con el tanque en la reserva;
  - apaga el automático si el sensor de humedad falla;
  - cierra la válvula al arrancar.
- **Ultrasonido:** si una lectura falla, usa la última lectura válida menos el agua que ha salido desde entonces. Esta memoria no caduca.

Cambios de la versión revisada (22/12), por lo que se vio en las primeras horas de la prueba:

- el tope diario sube de 50 a 150 mL, porque la planta consumió unos 150 mL/día y el tope se agotaba en pocas horas;
- la reserva solo se declara con tres lecturas bajas seguidas del ultrasonido (`LECTURAS_BAJAS_PARA_RESERVA = 3`), y solo se aceptan distancias de hasta 17 cm (antes 35 cm), porque las lecturas falsas de 0 mL apagaban el automático;
- el riego se bloquea cuando lo que queda del tope no alcanza para un pulso mínimo;
- el primer cálculo del PID se hace 1 min después de activar el automático (`PRIMER_PID_MS`), y repetir el comando `a` ya no reinicia el reloj del PID.

El comentario de la cabecera del `.ino` dice que el PID corre "cada 60 s", pero el valor que usa el código es `PID_PERIOD_MS = 600000`, es decir, 10 min.

### Comandos por el puerto serie

| Comando | Acción |
|---|---|
| `sp38` | Cambiar la consigna (0 a 100) |
| `kp0.75`, `ki0.00001`, `kd0` | Cambiar las ganancias (vuelven a las del código si el ESP32 se reinicia) |
| `a` | Activar el automático |
| `m`, `x` o `85` | Detener el PID y cerrar la válvula |
| `0` | Abrir la válvula y mantenerla abierta (modo manual) |
| `abre1` | Abrir 1 s y cerrar |
| `dosis10` | Dosificar hasta 10 mL estimados |
| `h`, `d`, `estado` | Leer la humedad, leer el tanque, diagnóstico (incluye `#Kp Ki Kd`) |
| `ayuda` | Lista de comandos |

Cada 5 s el ESP32 envía una línea `DATA;` con 25 campos. Los eventos (servo, pulsos, alarmas, cambios de consigna y de ganancias) salen como líneas `EVT;`.

## Registro de datos (MATLAB)

`matlab/registro_invernadero_MATLAB_CORREGIDO.m` recibe las líneas del ESP32 con `serialport` y no envía comandos.

1. Cerrar el monitor serie del Arduino IDE.
2. Ajustar `COM_PORT` en el script (por defecto `COM8`).
3. Ejecutar el script.

El programa escribe en `Escritorio\MiniInvernadero`:

- `registro_invernadero.txt`: todas las líneas del ESP32, con la hora del PC, en 29 columnas.
- `registro_72h.csv`: un resumen cada 60 s con el formato del enunciado.

Mantener el programa abierto durante toda la prueba y desactivar la suspensión del PC. Abrir el puerto serie reinicia el ESP32, y cada reinicio corta el registro continuo y pone en cero el contador del tope diario.

## Análisis (MATLAB)

`matlab/analisis_invernadero.m` necesita MATLAB R2016b o posterior y no usa toolboxes.

1. Dejar el TXT de la prueba en `datos/` (el de esta prueba ya está ahí).
2. Ejecutar el script con `matlab/` como carpeta actual.

En la sección 0 del script se eligen las partes que se ejecutan y el intervalo que se analiza. El script hace lo siguiente:

1. Caracteriza la válvula con el ajuste de Torricelli de los aforos.
2. Lee el registro: reinicios, ganancias, pulsos y agua por la caída del tanque.
3. Calcula la calibración por dos puntos y su incertidumbre.
4. Identifica la planta con los pulsos del PID (modelos M1 y M2).
5. Calcula la evapotranspiración por ventanas de 24 h y la tasa de secado.
6. Hace el análisis y diseño del lazo: Routh, Jury, LGR, Bode, Nyquist y error en estado estacionario.
7. Simula 72 h con la lógica del firmware, comparando el PID con un todo-nada y un escalón de consigna.
8. Mide el desempeño en la operación continua (P3, P4, P5 y P6).
9. Analiza las señales: filtros, ruido, espectros y perfil horario del riego.
10. Analiza el cambio de la planta con el crecimiento (opcional).
11. Arma la tabla de verificación E1 a E11 y lista los valores que van en el informe.

Resultados:

- Las figuras quedan en `matlab/figuras_png/`.
- La tabla de verificación queda en `datos/verificacion.csv`.

## Simulación del firmware en el PC

```
cd simulacion
python3 correr_simulaciones.py
```

Necesita `g++` (C++17) y Python 3.

El script compila sin cambios el `.ino` de `firmware/version_21dic/` (la versión de la Tabla IV del informe) junto con `sim.cpp`, que contiene la maceta simulada:

- integrador con Ky = 0.29 puntos/mL;
- infiltración con constante de 2 min y respuesta del sensor de 1 min;
- ruido del ADC;
- evapotranspiración con ciclo diario de ±50 %.

`stubs/` reemplaza a `Arduino.h` y `ESP32Servo.h` (reloj, ADC, ultrasonido, servo y puerto serie). A partir del mismo archivo se generan tres variantes:

- las ganancias iniciales de la versión original (Kp = 0.15, banda de ±2);
- un todo-nada de pulsos de 4 s con histéresis de ±2;
- el tope de agua en 150 mL.

La salida es la Tabla IV del informe (72 h, cinco realizaciones del ruido) y el escalón de consigna de 33 a 38.

## Datos

Los archivos de la prueba (21/12/2026 08:19 a 22/12/2026 20:33) están en `datos/`, sin editar. El formato de cada columna está en [`datos/LEEME_datos.md`](datos/LEEME_datos.md).

## Documentos

El informe final (formato IEEE), la bitácora de decisiones de diseño y el enlace al video están en [`docs/`](docs/LEEME.md).
