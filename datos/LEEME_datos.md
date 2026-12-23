# Datos de la prueba

Prueba continua con la consigna en 38, del 21/12/2026 a las 08:19 al 22/12/2026 a las 20:33 (36 h de registro). Hasta el 22/12 a las 13:21 corrió el firmware de `firmware/version_21dic/` y desde entonces la versión revisada de `firmware/mini_invernadero/`. Los archivos los genera `matlab/registro_invernadero_MATLAB_CORREGIDO.m` y se copian aquí sin editar:

- `registro_invernadero.txt`: todas las líneas del ESP32, separadas por `;`.
- `registro_72h.csv`: un resumen cada 60 s, en el formato del enunciado.

Hay dos cosas que tener en cuenta al analizar estos datos:

- **Antes del 21/12 a las 12:30**, el índice marca de 70 a 75. Es la humedad local de la maceta recién regada, antes de mezclar el sustrato, y hubo fallas del sensor mientras se ajustaba el montaje. El análisis empieza a las 12:30 (`rango_p3` en `matlab/analisis_invernadero.m`).
- **El ESP32 se reinició varias veces durante la prueba.** Los reinicios se reconocen porque `millis_ESP32` vuelve a cero y por los eventos de arranque.

La humedad es un **índice relativo de 0 a 100** (0 = sustrato seco al aire, 2981.75 cuentas; 100 = lectura más húmeda observada, 1192.2 cuentas). **No es humedad volumétrica (% V/V).**

## registro_invernadero.txt

La primera fila es el encabezado. La hora es la del PC, en el formato `yyyy-mm-dd HH:MM:SS.FFF`. La columna 2 dice qué tipo de fila es:

- `DATA`: telemetría cada 5 s. Usa las columnas 3 a 27.
- `EVENTO`: un evento del ESP32. La columna 3 trae `millis` y la 28 trae `TIPO | VALOR | DETALLE`.
- `MENSAJE`: el resto de líneas del ESP32 (diagnóstico, ayuda, mensajes de arranque) en la columna 28. Por ejemplo, la respuesta del comando `estado` trae `#Kp Ki Kd: 0.75| 0.00001| 0`.

En todas las filas, la columna 29 es la línea original del ESP32, con los `;` cambiados por `|`.

| Col. | Nombre | Unidad / valores |
|---|---|---|
| 1 | fecha_hora_PC | hora del PC |
| 2 | tipo_registro | DATA, EVENTO, MENSAJE |
| 3 | millis_ESP32 | ms desde el arranque del ESP32 |
| 4 | modo | AUTO o MANUAL |
| 5 | ADC_medio_cuentas | promedio de 32 lecturas del ADC (0 a 4095) |
| 6 | ADC_desv_cuentas | desviación estándar de esas 32 lecturas |
| 7 | indice_humedad_relativo_0a100 | índice de humedad, la variable controlada |
| 8 | consigna_indice | consigna (38) |
| 9 | error_indice | consigna − índice, después de la banda muerta |
| 10–12 | P_mL, I_mL, D_mL | términos del PID [mL] |
| 13 | PID_salida_mL | salida del PID, limitada a 0–10 mL |
| 14 | servo_angulo_ordenado_deg | 0 = abierta, 85 = cerrada |
| 15 | servo_estado_ordenado | ABIERTO_ORDENADO o CERRADO_ORDENADO |
| 16 | ultrasonido_crudo_cm | distancia medida [cm] |
| 17 | ultrasonido_corregido_cm | distancia + 2 cm [cm] |
| 18 | altura_agua_cm | 17.8 − distancia corregida, limitada a 0–12.5 cm |
| 19 | volumen_tanque_estimado_mL | 55 × altura [mL] |
| 20 | caudal_estimado_mL_s | caudal de la tabla para ese volumen [mL/s] |
| 21 | ultimo_pulso_s | duración del último pulso [s] |
| 22 | ultima_dosis_estimada_mL | agua estimada del último pulso [mL] |
| 23 | agua_total_estimada_mL | agua estimada desde el arranque del ESP32 [mL] |
| 24 | pulso_activo | 1 durante un pulso |
| 25 | fallo_humedad | 1 si la lectura de humedad no es válida |
| 26 | fallo_ultrasonido | 1 si el ultrasonido no tiene lectura válida |
| 27 | tanque_bajo | 1 con el tanque en la reserva (3 cm, 165 mL) |
| 28 | detalle_evento | texto del evento o del mensaje |
| 29 | linea_serial_original | línea tal como la envió el ESP32 |

Si en una fila `DATA` no hay una lectura nueva, el firmware repite la última lectura válida. Las columnas 25 a 27 indican si el dato está vigente.

**Eventos principales:**

| Evento | Qué indica |
|---|---|
| `SERVO_ORDEN` | Movimiento de la válvula: 0 abre, 85 cierra; el detalle dice el origen, por ejemplo `pulso_PID` |
| `PULSO_FIN` | Fin de un pulso, con su duración y el agua estimada |
| `DOSIS_OMITIDA` | Demanda menor que el pulso mínimo |
| `RIEGO_BLOQUEADO` | Tope diario alcanzado |
| `AUTO_OFF` | El automático se apagó por un sensor en falla o el tanque en la reserva |
| `MODO` | Cambio de modo |
| `SETPOINT`, `KP`, `KI`, `KD` | Cambios por comando |
| `LECTURA_HUMEDAD`, `LECTURA_TANQUE` | Lecturas pedidas por comando |

## registro_72h.csv

| Columna | Contenido |
|---|---|
| fecha_hora | hora del PC |
| humedad_suelo_pct | índice de humedad de 0 a 100 (relativo, no % V/V) |
| consigna_pct | consigna en la misma escala |
| bomba_on | 1 si la válvula estaba abierta (el prototipo usa una servoválvula, no una bomba) |
