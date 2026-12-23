/*
  MINI INVERNADERO - FIRMWARE INTEGRADO PARA ESP32
  Hardware actual del usuario: sensor capacitivo + HC-SR04 + servovalvula.

  PINES:
    Sensor capacitivo AO -> GPIO34
    HC-SR04 TRIG        -> GPIO5
    HC-SR04 ECHO        -> GPIO18 (usar divisor resistivo; nunca 5 V directo)
    Servo señal         -> GPIO19

  [CORREGIDO]
   - Memoria de ultima lectura valida del ultrasonido SIN caducidad a 90 s.
   - Kp = 0.75f fijo (antes 0.15f).
   - PID_DEADBAND = 0.5f (antes 2.0f) para contar ya en 36.0.
   - Se conserva todo lo demas: servo invertido, calibracion, limites, telemetria.

  SERVO (ANGULOS FISICOS CONFIRMADOS POR EL USUARIO):
    0 grados  = ABIERTO
    85 grados = CERRADO
  En el arranque se cierra: estado 85, senal enviada al servo 0.
  El comando "0" mueve a 0 grados y PERMANECE ABIERTO hasta recibir "85".
  El comando "85" o "m" cierra inmediatamente y desactiva el PID.
  Para una prueba breve de 1 segundo use "abre1"; luego cierra solo.

  TANQUE (CALIBRADO):
    Area efectiva de seccion = 55 cm2 (500 mL leidos como 9.1 cm).
    Distancia corregida al fondo con tanque vacio = 17.8 cm.
    Altura util = 12.5 cm -> volumen maximo calculado = 55*12.5 = 687.5 mL.
    El usuario estima capacidad nominal ~600 mL; solo se informa.
    Correccion aproximada del ultrasonido = +2 cm (d_corregida=d_cruda+2).
    Altura de agua = limitar(17.8-d_corregida,0,12.5).
    Volumen = 55*altura (mL). Reserva: 3 cm = 165 mL.

  HUMEDAD:
    ADC seco medio usado como referencia = 2981.75
    ADC minimo observado = 1192.2
    Se calcula INDICE RELATIVO 0..100, NO porcentaje V/V.
    Los datos de ambas macetas son no monotonico y de volumenes distintos; no
    permiten una curva absoluta fiable. Se registran ADC, desviacion e indice.

  CAUDAL:
    Tabla aproximada reconstruida de aforos de 5 s, a partir de un volumen inicial
    aproximado de 570 mL. Se interpola segun volumen estimado del tanque.
    La geometria actual estima maximo 500 mL; por tanto la tabla se usa en su
    rango solapado. No es una calibracion certificada de pulsos cortos.

  PID:
    PID posicional discreto cada 60 s. Salida en mL solicitados por ciclo.
    Kp/Ki/Kd son INICIALES y ajustables por Serial; no estan identificados en la
    servovalvula. Kd inicia en cero por el ruido del sensor.
    AUTO arranca solo si los sensores y el tanque estan bien.

  TELEMETRIA:
    DATA;... cada 5 s. Los eventos de servo y alarmas se envian como EVT;...
    En DATA y en el comando "estado" (tambien "d" y "h"), si un dato no tiene
    lectura nueva se repite la ULTIMA CAPTURA VALIDA
    (solo imprime "NA" si todavia nunca hubo una lectura). Las columnas
    fallo_humedad, fallo_ultrasonido y tanque_bajo siguen indicando la verdad.

  VERSION PARA PRUEBAS - protecciones:
    - "0" mantiene abierto hasta 85. Si habia agua y el tanque llega a la
      reserva, cierra solo. Limite de tiempo opcional: LIMITE_APERTURA_0_MS.
    - Limite de agua por cada 24 h (antes: por sesion).
    - El agua de las aperturas manuales tambien se contabiliza.
    - No se leen sensores durante un pulso (no alarga el cierre).
    - Numeros mal escritos se rechazan.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <math.h>

// ---------------- Pines ----------------
const uint8_t PIN_HUMEDAD = 34;
const uint8_t PIN_TRIG = 5;
const uint8_t PIN_ECHO = 18;
const uint8_t PIN_SERVO = 19;

// ---------------- Geometria tanque ----------------
const float AREA_TANQUE_CM2 = 55.0f;
const float ALTURA_UTIL_CM = 12.5f;
const float VOLUMEN_GEOMETRICO_MAX_ML = AREA_TANQUE_CM2 * ALTURA_UTIL_CM;
const float VOLUMEN_NOMINAL_APROX_ML = 600.0f;
const float CORRECCION_US_CM = 2.0f;
const float DIST_FONDO_VACIO_CORREGIDA_CM = 17.8f;
const float RESERVA_CM = 3.0f;
const float RESERVA_ML = AREA_TANQUE_CM2 * RESERVA_CM; // 165 mL

// ---------------- Servo ----------------
const int SERVO_ABIERTO_DEG = 0;
const int SERVO_CERRADO_DEG = 85;
const unsigned long APERTURA_MANUAL_MS = 1000UL; // solo comando abre1
const unsigned long LIMITE_APERTURA_0_MS = 0UL; // 0 = sin limite; ej. 8000UL
unsigned long inicioAperturaMs = 0;
float caudalApertura = 0.0f;
unsigned long tVigilancia = 0;
Servo servo;
// MONTAJE INVERTIDO: en los comandos 85 = cerrado y 0 = abierto (reposo),
// pero la senal que recibe el servo es la contraria. Se convierte solo aqui.
int senalServo(int angulo) { return SERVO_CERRADO_DEG - angulo; }
bool servoListo = false;
int servoOrdenadoDeg = SERVO_CERRADO_DEG;
bool valvulaAbierta = false;

// ---------------- Sensor de humedad ----------------
const int ADC_N_LECTURAS = 32;
const float ADC_SECO_REF = 2981.75f;
const float ADC_HUMEDO_MIN_OBS = 1192.2f;
const float ADC_VALID_MIN = 100.0f;
const float ADC_VALID_MAX = 4090.0f;
const float ADC_DESV_MAX = 250.0f;
float adcMedio = NAN;
float adcDesv = NAN;
float indiceHumedad = NAN;
bool falloHumedad = true;

// ---------------- PID (salida: mL solicitados por ciclo) ----------------
float setpoint = 38.0f;        // puntos del indice relativo, NO %V/V
float Kp = 0.75f;              // [CORREGIDO] antes 0.15f
float Ki = 0.00001f;
float Kd = 0.0f;
const float PID_DEADBAND = 0.5f; // [CORREGIDO] antes 2.0f; con 0.5 cuenta ya en 36.0
const float D_FILTER_TAU_S = 30.0f;
const unsigned long PID_PERIOD_MS = 600000UL; // 10 min
float integralI = 0.0f;
float humedadAnterior = NAN;
float errorPID = NAN;
float salidaP = 0.0f, salidaI = 0.0f, salidaD = 0.0f, salidaPID = 0.0f;
float derivadaFiltrada = 0.0f;
float dosisPendienteML = 0.0f;
bool modoAuto = false;
const bool AUTO_AL_ARRANCAR = true;
bool autoDeseado = AUTO_AL_ARRANCAR;

// ---------------- Limites de seguridad de dosificacion ----------------
const float MAX_DOSIS_PULSO_ML = 10.0f;
const float MAX_PULSO_S = 4.0f;
const float MIN_PULSO_S = 0.50f;
const float MAX_AGUA_DIA_ML = 150.0f;  // antes 50: se agotaba en pocas horas
const unsigned long PRIMER_PID_MS = 60000UL; // primer calculo 1 min tras activar AUTO
const int LECTURAS_BAJAS_PARA_RESERVA = 3;   // descarta ecos falsos sueltos
int lecturasBajas = 0;
const unsigned long DIA_MS = 86400000UL;
float aguaDiaML = 0.0f;
unsigned long tDia = 0;

// ---------------- Potenciometro de consigna (opcional) ----------------
const bool USAR_POTENCIOMETRO = false;
const uint8_t PIN_POT = 35;

// ---------------- Aforos: volumen antes del pulso y caudal ----------------
const int N_AFOROS = 16;
const float V_AFORO[N_AFOROS] = {
  59, 78, 97, 119, 144, 170, 200, 236,
  271, 307, 346, 386, 429, 475, 521, 570
};
const float Q_AFORO[N_AFOROS] = {
  3.2f, 3.8f, 3.8f, 4.4f, 5.0f, 5.2f, 6.0f, 7.2f,
  7.0f, 7.2f, 7.8f, 8.0f, 8.6f, 9.2f, 9.2f, 9.8f
};

// ---------------- Ultrasonido / tanque ----------------
float distanciaCrudaCM = NAN;
float distanciaCorregidaCM = NAN;
float alturaAguaCM = NAN;
float volumenTanqueML = NAN;
float caudalMLs = NAN;
bool falloUltrasonido = true;
bool tanqueBajo = true;

// ---------------- Pulso no bloqueante ----------------
bool pulsoActivo = false;
unsigned long inicioPulsoMs = 0;
unsigned long duracionPulsoMs = 0;
float ultimoPulsoS = 0.0f;
float ultimaDosisEstimadaML = NAN;
float totalAguaEstimadaML = 0.0f;

// ---------------- Temporizacion ----------------
const unsigned long HUMEDAD_CADA_MS = 5000UL;
const unsigned long TANQUE_CADA_MS = 10000UL;
const unsigned long TELEMETRIA_CADA_MS = 5000UL;
unsigned long tHumedad = 0;
unsigned long tTanque = 0;
unsigned long tPID = 0;
unsigned long tTelemetria = 0;

// ---------------- Utilidades ----------------
float limitar(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

void imprimirFloat(float x, uint8_t decimales) {
  if (isfinite(x)) Serial.print(x, decimales);
  else Serial.print("NA");
}

float uAdc = NAN, uDesv = NAN, uIndice = NAN, uError = NAN;
float uDistRaw = NAN, uDistCorr = NAN, uAltura = NAN;
float uVolumen = NAN, uCaudal = NAN, uDosisEst = NAN;

void imprimirUltimo(float x, float &ultimo, uint8_t decimales) {
  if (isfinite(x)) ultimo = x;
  imprimirFloat(ultimo, decimales);
}

void evento(const char *tipo, const char *valor, const char *detalle) {
  Serial.print("EVT;");
  Serial.print(millis()); Serial.print(';');
  Serial.print(tipo); Serial.print(';');
  Serial.print(valor); Serial.print(';');
  Serial.println(detalle);
}

float mediana(float *v, int n) {
  for (int i = 1; i < n; i++) {
    float x = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  return v[n / 2];
}

// ---------------- Servo: grados fisicos directos ----------------
void ordenarServo(int anguloFisico, const char *detalle) {
  if (!servoListo) {
    evento("SERVO_ERROR", "NA", "servo_no_adjuntado");
    return;
  }
  anguloFisico = constrain(anguloFisico, SERVO_ABIERTO_DEG, SERVO_CERRADO_DEG);
  servo.write(senalServo(anguloFisico));
  bool abrir = (anguloFisico == SERVO_ABIERTO_DEG);
  if (abrir && !valvulaAbierta) {
    inicioAperturaMs = millis();
    caudalApertura = (!falloUltrasonido && !tanqueBajo && isfinite(caudalMLs)) ? caudalMLs : 0.0f;
  } else if (!abrir && valvulaAbierta) {
    float ml = caudalApertura * (millis() - inicioAperturaMs) / 1000.0f;
    totalAguaEstimadaML += ml;
    aguaDiaML += ml;
  }
  servoOrdenadoDeg = anguloFisico;
  valvulaAbierta = (anguloFisico == SERVO_ABIERTO_DEG);
  char valor[8];
  snprintf(valor, sizeof(valor), "%d", anguloFisico);
  evento("SERVO_ORDEN", valor, detalle);
}

void cerrarValvula(const char *detalle) {
  pulsoActivo = false;
  duracionPulsoMs = 0;
  modoAuto = false;
  dosisPendienteML = 0.0f;
  ordenarServo(SERVO_CERRADO_DEG, detalle);
}

// ---------------- Lectura sensor capacitivo ----------------
void leerHumedad() {
  double suma = 0.0;
  double suma2 = 0.0;
  for (int i = 0; i < ADC_N_LECTURAS; i++) {
    float x = (float)analogRead(PIN_HUMEDAD);
    suma += x;
    suma2 += (double)x * x;
    delayMicroseconds(250);
  }
  adcMedio = (float)(suma / ADC_N_LECTURAS);
  double var = (suma2 - ADC_N_LECTURAS * (double)adcMedio * adcMedio) / (ADC_N_LECTURAS - 1);
  adcDesv = (var > 0.0) ? sqrt((float)var) : 0.0f;

  falloHumedad = !isfinite(adcMedio) || adcMedio < ADC_VALID_MIN ||
                 adcMedio > ADC_VALID_MAX || adcDesv > ADC_DESV_MAX;
  if (falloHumedad) {
    indiceHumedad = NAN;
    return;
  }

  indiceHumedad = 100.0f * (ADC_SECO_REF - adcMedio) /
                  (ADC_SECO_REF - ADC_HUMEDO_MIN_OBS);
  indiceHumedad = limitar(indiceHumedad, 0.0f, 100.0f);
}

// ---------------- Lectura ultrasonido ----------------
float leerDistanciaUna() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (us == 0) return NAN;
  return (float)us * 0.0343f / 2.0f;
}

float caudalSegunVolumen(float v) {
  if (!isfinite(v)) return NAN;
  if (v <= V_AFORO[0]) return Q_AFORO[0];
  if (v >= V_AFORO[N_AFOROS - 1]) return Q_AFORO[N_AFOROS - 1];
  for (int i = 0; i < N_AFOROS - 1; i++) {
    if (v >= V_AFORO[i] && v <= V_AFORO[i + 1]) {
      float f = (v - V_AFORO[i]) / (V_AFORO[i + 1] - V_AFORO[i]);
      return Q_AFORO[i] + f * (Q_AFORO[i + 1] - Q_AFORO[i]);
    }
  }
  return Q_AFORO[N_AFOROS - 1];
}

// [CORREGIDO] Memoria SIN caducidad a 90 s.
// Una vez que hubo lectura valida, se estima con volumenValidoML - agua gastada.
const unsigned long MEMORIA_US_MS = 0UL; // 0 = sin caducidad (se conserva el nombre por compatibilidad)
float volumenValidoML = NAN;
float aguaAlLeerML = 0.0f;
unsigned long tLecturaValida = 0;

float aguaGastadaML() {
  float ml = totalAguaEstimadaML;
  if (valvulaAbierta) ml += caudalApertura * (millis() - inicioAperturaMs) / 1000.0f;
  return ml;
}

void leerTanque() {
  float muestras[7];
  int n = 0;
  for (int i = 0; i < 7; i++) {
    float d = leerDistanciaUna();
    if (isfinite(d) && d >= 2.0f && d <= 17.0f) muestras[n++] = d;
    delay(45);
  }
  if (n < 4) {
    // [CORREGIDO] Si alguna vez hubo lectura valida, usar memoria indefinida
    if (isfinite(volumenValidoML)) {
      volumenTanqueML = max(0.0f, volumenValidoML - (aguaGastadaML() - aguaAlLeerML));
      alturaAguaCM = volumenTanqueML / AREA_TANQUE_CM2;
      distanciaCrudaCM = distanciaCorregidaCM = NAN; // NA = dato estimado
      caudalMLs = caudalSegunVolumen(volumenTanqueML);
      falloUltrasonido = false;
      tanqueBajo = (alturaAguaCM <= RESERVA_CM || volumenTanqueML <= RESERVA_ML);
      return;
    }
    falloUltrasonido = true;
    tanqueBajo = true;
    distanciaCrudaCM = distanciaCorregidaCM = alturaAguaCM = NAN;
    volumenTanqueML = caudalMLs = NAN;
    return;
  }

  float crudaNueva = mediana(muestras, n);
  float alturaNueva = DIST_FONDO_VACIO_CORREGIDA_CM - (crudaNueva + CORRECCION_US_CM);
  // Si el tanque estaba bien, exigir varias lecturas bajas seguidas
  // antes de creerle; mientras tanto se conserva la lectura anterior.
  if (alturaNueva <= RESERVA_CM && !tanqueBajo) {
    if (++lecturasBajas < LECTURAS_BAJAS_PARA_RESERVA) return;
  } else {
    lecturasBajas = 0;
  }

  distanciaCrudaCM = crudaNueva;
  distanciaCorregidaCM = distanciaCrudaCM + CORRECCION_US_CM;
  alturaAguaCM = limitar(DIST_FONDO_VACIO_CORREGIDA_CM - distanciaCorregidaCM,
                         0.0f, ALTURA_UTIL_CM);
  volumenTanqueML = limitar(AREA_TANQUE_CM2 * alturaAguaCM,
                            0.0f, VOLUMEN_GEOMETRICO_MAX_ML);
  caudalMLs = caudalSegunVolumen(volumenTanqueML);
  falloUltrasonido = false;
  tanqueBajo = (alturaAguaCM <= RESERVA_CM || volumenTanqueML <= RESERVA_ML);
  volumenValidoML = volumenTanqueML;
  aguaAlLeerML = aguaGastadaML();
  tLecturaValida = millis();
}

// ---------------- Actuacion por pulso limitado ----------------
bool iniciarPulsoSegundos(float segundos, const char *detalle) {
  if (pulsoActivo || valvulaAbierta || !servoListo) return false;
  segundos = limitar(segundos, MIN_PULSO_S, MAX_PULSO_S);
  ultimoPulsoS = segundos;
  ultimaDosisEstimadaML = (isfinite(caudalMLs) ? caudalMLs * segundos : NAN);
  inicioPulsoMs = millis();
  duracionPulsoMs = (unsigned long)(segundos * 1000.0f);
  pulsoActivo = true;
  ordenarServo(SERVO_ABIERTO_DEG, detalle);
  return true;
}

bool iniciarDosisML(float ml, const char *detalle) {
  if (pulsoActivo) {
    evento("RIEGO_BLOQUEADO", "NA", "ya_hay_un_pulso_activo");
    return false;
  }
  if (falloUltrasonido || tanqueBajo || !isfinite(caudalMLs) || caudalMLs <= 0.0f) {
    evento("RIEGO_BLOQUEADO", "NA", "tanque_sin_lectura_o_en_reserva");
    return false;
  }
  float disponible = max(0.0f, volumenTanqueML - RESERVA_ML);
  float restanteDia = max(0.0f, MAX_AGUA_DIA_ML - aguaDiaML);
  if (restanteDia < caudalMLs * MIN_PULSO_S) { // ya no cabe ni el pulso minimo
    evento("RIEGO_BLOQUEADO", "NA", "limite_diario_de_agua_alcanzado");
    return false;
  }
  float dosisMax = min(MAX_DOSIS_PULSO_ML,
                       min(disponible, min(caudalMLs * MAX_PULSO_S, restanteDia)));
  float dosis = limitar(ml, 0.0f, dosisMax);
  float segundos = dosis / caudalMLs;
  if (segundos < MIN_PULSO_S) {
    evento("DOSIS_OMITIDA", "NA", "dosis_menor_que_pulso_minimo");
    return false;
  }
  if (segundos > MAX_PULSO_S) segundos = MAX_PULSO_S;
  return iniciarPulsoSegundos(segundos, detalle);
}

void atenderPulso() {
  if (pulsoActivo && (millis() - inicioPulsoMs >= duracionPulsoMs)) {
    pulsoActivo = false;
    ordenarServo(SERVO_CERRADO_DEG, "cierre_automatico_fin_pulso");
    char detalle[80];
    snprintf(detalle, sizeof(detalle), "pulso_finalizado_t=%.2fs_dosis_est_mL=%.2f",
             ultimoPulsoS, isfinite(ultimaDosisEstimadaML) ? ultimaDosisEstimadaML : -1.0f);
    evento("PULSO_FIN", "85", detalle);
  }
}

// ---------------- PID discreto ----------------
void reiniciarPID() {
  integralI = 0.0f;
  derivadaFiltrada = 0.0f;
  humedadAnterior = isfinite(indiceHumedad) ? indiceHumedad : NAN;
  errorPID = NAN;
  salidaP = salidaI = salidaD = salidaPID = 0.0f;
  dosisPendienteML = 0.0f;
}

void calcularPID(float dt) {
  if (!modoAuto || pulsoActivo || dt <= 0.0f) return;
  if (falloHumedad || falloUltrasonido || tanqueBajo || !isfinite(indiceHumedad)) {
    modoAuto = false;
    reiniciarPID();
    ordenarServo(SERVO_CERRADO_DEG, "proteccion_sensor_o_tanque");
    evento("AUTO_OFF", "NA", "sensor_fallido_o_tanque_en_reserva");
    return;
  }

  errorPID = setpoint - indiceHumedad;
  if (fabs(errorPID) <= PID_DEADBAND) errorPID = 0.0f;
  salidaP = Kp * errorPID;

  float derivada = 0.0f;
  if (isfinite(humedadAnterior)) derivada = -(indiceHumedad - humedadAnterior) / dt;
  float alpha = dt / (D_FILTER_TAU_S + dt);
  derivadaFiltrada += alpha * (derivada - derivadaFiltrada);
  salidaD = Kd * derivadaFiltrada;

  float iCandidata = integralI + Ki * errorPID * dt;
  iCandidata = limitar(iCandidata, 0.0f, MAX_DOSIS_PULSO_ML);
  float salidaSinLimitar = salidaP + iCandidata + salidaD;
  bool saturacionArriba = (salidaSinLimitar > MAX_DOSIS_PULSO_ML && errorPID > 0.0f);
  bool saturacionAbajo = (salidaSinLimitar < 0.0f && errorPID < 0.0f);
  if (!saturacionArriba && !saturacionAbajo) integralI = iCandidata;
  if (errorPID < 0.0f) {
    integralI = 0.0f;
    dosisPendienteML = 0.0f;
  }

  salidaI = integralI;
  salidaPID = limitar(salidaP + salidaI + salidaD, 0.0f, MAX_DOSIS_PULSO_ML);
  humedadAnterior = indiceHumedad;

  if (errorPID > 0.0f) {
    dosisPendienteML = min(MAX_DOSIS_PULSO_ML, dosisPendienteML + salidaPID);
    if (dosisPendienteML > 0.0f) {
      float maxDisponible = max(0.0f, volumenTanqueML - RESERVA_ML);
      float dosis = min(dosisPendienteML, min(MAX_DOSIS_PULSO_ML, maxDisponible));
      if (dosis >= caudalMLs * MIN_PULSO_S) {
        if (iniciarDosisML(dosis, "pulso_PID")) {
          float aplicada = isfinite(ultimaDosisEstimadaML) ? ultimaDosisEstimadaML : dosis;
          dosisPendienteML = max(0.0f, dosisPendienteML - aplicada);
        }
      }
    }
  }
}

// ---------------- Diagnostico / comandos ----------------
void imprimirEstado() {
  Serial.println("#ESTADO");
  Serial.print("#Servo ordenado: "); Serial.print(servoOrdenadoDeg);
  Serial.println(servoOrdenadoDeg == 85 ? " grados, CERRADO" : " grados, ABIERTO/PULSO");
  Serial.print("#ADC medio: "); imprimirUltimo(adcMedio, uAdc, 1);
  Serial.print("; desviacion: "); imprimirUltimo(adcDesv, uDesv, 2); Serial.println();
  Serial.print("#Indice humedad relativo (NO %V/V): "); imprimirUltimo(indiceHumedad, uIndice, 2); Serial.println();
  Serial.print("#Distancia cruda: "); imprimirUltimo(distanciaCrudaCM, uDistRaw, 2);
  Serial.print(" cm; corregida: "); imprimirUltimo(distanciaCorregidaCM, uDistCorr, 2); Serial.println(" cm");
  Serial.print("#Altura agua: "); imprimirUltimo(alturaAguaCM, uAltura, 2);
  Serial.print(" cm; volumen: "); imprimirUltimo(volumenTanqueML, uVolumen, 1); Serial.println(" mL");
  Serial.print("#Caudal estimado: "); imprimirUltimo(caudalMLs, uCaudal, 2); Serial.println(" mL/s");
  Serial.print("#AUTO: "); Serial.println(modoAuto ? "ACTIVO" : "DESACTIVADO");
  Serial.print("#Kp Ki Kd: "); Serial.print(Kp, 6); Serial.print("; ");
  Serial.print(Ki, 9); Serial.print("; "); Serial.println(Kd, 6);
}

bool leerValor(const String &s, int inicio, float &valor) {
  String t = s.substring(inicio);
  t.trim();
  int puntos = 0, digitos = 0;
  for (unsigned int i = 0; i < t.length(); i++) {
    char c = t.charAt(i);
    if (c >= '0' && c <= '9') digitos++;
    else if (c == '.') puntos++;
    else return false;
  }
  if (digitos == 0 || puntos > 1) return false;
  valor = t.toFloat();
  return true;
}

void ayuda() {
  Serial.println("#SERVO: 85 = CERRAR y mantener; 0 = ABRIR y mantener hasta recibir 85.");
  Serial.println("#abre1 = abrir 1 segundo y cerrar automaticamente (prueba breve).");
  Serial.println("#m o x = detener PID y cerrar; a = activar PID (solo tras validar humedad).");
  Serial.println("#dosis10 = dosificar hasta 10 mL estimados; h = leer ADC; d = leer tanque; estado = diagnostico.");
  Serial.println("#sp38; kp0.08; ki0.00005; kd0.0; ayuda = esta lista.");
}

void procesarComando(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  cmd.replace(',', '.');
  if (cmd.length() == 0) return;

  if (pulsoActivo && (cmd == "a" || cmd == "d" || cmd == "h")) {
    Serial.println("Espere a que termine el pulso (o envie 85).");
    return;
  }

  if (cmd == "85" || cmd == "m" || cmd == "cerrar" || cmd == "x") {
    autoDeseado = false;
    modoAuto = false;
    reiniciarPID();
    pulsoActivo = false;
    duracionPulsoMs = 0;
    dosisPendienteML = 0.0f;
    ordenarServo(SERVO_CERRADO_DEG, "comando_serial_85_cerrar");
    evento("MODO", "MANUAL", "PID_desactivado_valvula_cerrada_85");
    Serial.println("OK: servo ordenado a 85 grados - CERRADO.");
  }
  else if (cmd == "0" || cmd == "abrir") {
    autoDeseado = false;
    modoAuto = false;
    reiniciarPID();
    pulsoActivo = false;
    duracionPulsoMs = 0;
    dosisPendienteML = 0.0f;
    ordenarServo(SERVO_ABIERTO_DEG, "comando_serial_0_abrir_mantener_hasta_85");
    evento("APERTURA_MANUAL", "0", "permanece_abierto_hasta_comando_85");
    Serial.println("OK: servo ordenado a 0 grados - ABIERTO. Escriba 85 para cerrar.");
  }
  else if (cmd == "abre1" || cmd == "pulso1") {
    autoDeseado = false;
    modoAuto = false;
    reiniciarPID();
    if (valvulaAbierta || pulsoActivo) {
      evento("COMANDO_RECHAZADO", "abre1", "primero_cierre_con_85");
      Serial.println("Primero escriba 85 para cerrar.");
      return;
    }
    if (iniciarPulsoSegundos(1.0f, "prueba_manual_1_segundo")) {
      Serial.println("Prueba: abierto 1 segundo; luego cierre automatico a 85.");
    } else {
      Serial.println("No se pudo iniciar abre1; revise estado del servo.");
    }
  }
  else if (cmd == "a") {
    autoDeseado = true;
    leerHumedad();
    leerTanque();
    if (falloHumedad || falloUltrasonido || tanqueBajo || pulsoActivo || valvulaAbierta) {
      modoAuto = false;
      cerrarValvula("AUTO_no_habilitado_proteccion");
      evento("AUTO_BLOQUEADO", "NA", "verifique_sensores_reserva_y_valvula_cerrada");
    } else {
      if (!modoAuto) { // repetir "a" ya no reinicia el reloj del PID
        modoAuto = true;
        reiniciarPID();
        tPID = millis() - (PID_PERIOD_MS - PRIMER_PID_MS);
      }
      evento("MODO", "AUTO", "PID_habilitado_por_comando_explicito");
    }
  }
  else if (cmd == "d") {
    leerTanque();
    evento("LECTURA_TANQUE", isfinite(volumenTanqueML) ? "VALIDA" : "NA", "lectura_bajo_demanda");
    imprimirEstado();
  }
  else if (cmd == "h") {
    leerHumedad();
    evento("LECTURA_HUMEDAD", isfinite(adcMedio) ? "VALIDA" : "NA", "lectura_bajo_demanda");
    imprimirEstado();
  }
  else if (cmd == "estado") imprimirEstado();
  else if (cmd == "ayuda" || cmd == "?") ayuda();
  else if (cmd.startsWith("sp") || cmd.startsWith("kp") || cmd.startsWith("ki") ||
           cmd.startsWith("kd") || cmd.startsWith("dosis")) {
    float v = 0.0f;
    if (!leerValor(cmd, cmd.startsWith("dosis") ? 5 : 2, v)) {
      evento("COMANDO_RECHAZADO", "NA", "numero_no_valido");
      Serial.println("Numero no valido. Ejemplos: sp38, kp0.08, dosis5");
      return;
    }
    if (cmd.startsWith("sp")) {
      setpoint = limitar(v, 0.0f, 100.0f);
      evento("SETPOINT", "ACTUALIZADO", "consigna_indice_actualizada");
      if (USAR_POTENCIOMETRO) Serial.println("Aviso: el potenciometro manda sobre sp.");
    } else if (cmd.startsWith("kp")) {
      Kp = limitar(v, 0.0f, 5.0f);
      evento("KP", "ACTUALIZADO", "ganancia_P_actualizada");
    } else if (cmd.startsWith("ki")) {
      Ki = limitar(v, 0.0f, 0.01f);
      if (Ki == 0.0f) integralI = 0.0f;
      evento("KI", "ACTUALIZADO", "ganancia_I_actualizada");
    } else if (cmd.startsWith("kd")) {
      Kd = limitar(v, 0.0f, 100.0f);
      derivadaFiltrada = 0.0f;
      evento("KD", "ACTUALIZADO", "ganancia_D_actualizada");
    } else if (valvulaAbierta || pulsoActivo) {
      evento("COMANDO_RECHAZADO", "dosis", "primero_cierre_con_85");
    } else {
      autoDeseado = false;
      modoAuto = false;
      reiniciarPID();
      leerTanque();
      iniciarDosisML(limitar(v, 0.0f, MAX_DOSIS_PULSO_ML), "dosis_manual");
    }
  }
  else {
    evento("COMANDO_DESCONOCIDO", "NA", "escriba_ayuda");
  }
}

// ---------------- Telemetria DATA para MATLAB ----------------
void enviarDatos() {
  Serial.print("DATA;");
  Serial.print(millis()); Serial.print(';');
  Serial.print(modoAuto ? "AUTO" : "MANUAL"); Serial.print(';');
  imprimirUltimo(adcMedio, uAdc, 1); Serial.print(';');
  imprimirUltimo(adcDesv, uDesv, 2); Serial.print(';');
  imprimirUltimo(indiceHumedad, uIndice, 2); Serial.print(';');
  Serial.print(setpoint, 2); Serial.print(';');
  imprimirUltimo(errorPID, uError, 2); Serial.print(';');
  Serial.print(salidaP, 4); Serial.print(';');
  Serial.print(salidaI, 4); Serial.print(';');
  Serial.print(salidaD, 4); Serial.print(';');
  Serial.print(salidaPID, 4); Serial.print(';');
  Serial.print(servoOrdenadoDeg); Serial.print(';');
  Serial.print(valvulaAbierta ? "ABIERTO_ORDENADO" : "CERRADO_ORDENADO"); Serial.print(';');
  imprimirUltimo(distanciaCrudaCM, uDistRaw, 2); Serial.print(';');
  imprimirUltimo(distanciaCorregidaCM, uDistCorr, 2); Serial.print(';');
  imprimirUltimo(alturaAguaCM, uAltura, 2); Serial.print(';');
  imprimirUltimo(volumenTanqueML, uVolumen, 1); Serial.print(';');
  imprimirUltimo(caudalMLs, uCaudal, 2); Serial.print(';');
  Serial.print(ultimoPulsoS, 2); Serial.print(';');
  imprimirUltimo(ultimaDosisEstimadaML, uDosisEst, 2); Serial.print(';');
  Serial.print(totalAguaEstimadaML, 2); Serial.print(';');
  Serial.print(pulsoActivo ? 1 : 0); Serial.print(';');
  Serial.print(falloHumedad ? 1 : 0); Serial.print(';');
  Serial.print(falloUltrasonido ? 1 : 0); Serial.print(';');
  Serial.println(tanqueBajo ? 1 : 0);
}

// ---------------- Setup y loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_HUMEDAD, ADC_11db);
  pinMode(PIN_HUMEDAD, INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, 500, 2400);
  servoListo = servo.attached();
  if (servoListo) {
    servo.write(senalServo(SERVO_CERRADO_DEG));
    servoOrdenadoDeg = SERVO_CERRADO_DEG;
    valvulaAbierta = false;
    delay(700);
    servo.write(senalServo(SERVO_CERRADO_DEG));
  }

  leerHumedad();
  leerTanque();
  unsigned long ahora = millis();
  tHumedad = tTanque = tPID = tTelemetria = tDia = ahora;

  Serial.println("EVT;0;BOOT;MANUAL;cerrado_85_senal_0");
  Serial.println("OK: ARRANQUE -> estado 85: CERRADO. Comandos: 0=ABRIR mantener, 85=CERRAR.");
  if (servoListo) Serial.println("EVT;0;SERVO_ORDEN;85;CERRADO;orden_de_arranque");
  else Serial.println("EVT;0;SERVO_ERROR;NA;attach_fallo;verifique_GPIO19");
  Serial.println("EVT;0;TANQUE;GEOMETRIA;area_efectiva=55cm2_fondo=17.8cm;calibrado_con_500mL");
  Serial.println("EVT;0;HUMEDAD;INDICE_RELATIVO;no_es_porcentaje_VV;curva_no_monotona");
  ayuda();
}

void loop() {
  unsigned long ahora = millis();

  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    procesarComando(cmd);
  }

  atenderPulso();
  ahora = millis();

  if (ahora - tDia >= DIA_MS) {
    tDia = ahora;
    aguaDiaML = 0.0f;
    evento("AGUA_DIA", "0", "nuevo_periodo_de_24h");
  }

  if (valvulaAbierta && !pulsoActivo) {
    if (LIMITE_APERTURA_0_MS > 0 && ahora - inicioAperturaMs >= LIMITE_APERTURA_0_MS) {
      cerrarValvula("limite_de_apertura_manual");
    } else if (caudalApertura > 0.0f && ahora - tVigilancia >= 1000UL) {
      tVigilancia = ahora;
      leerTanque();
      if (!falloUltrasonido && tanqueBajo) cerrarValvula("tanque_en_reserva");
    }
  }

  if (autoDeseado && !modoAuto && !pulsoActivo && !valvulaAbierta &&
      !falloHumedad && !falloUltrasonido && !tanqueBajo) {
    modoAuto = true;
    reiniciarPID();
    tPID = ahora - (PID_PERIOD_MS - PRIMER_PID_MS);
    evento("MODO", "AUTO", "activado_automaticamente");
  }

  if (USAR_POTENCIOMETRO) setpoint = 100.0f * analogRead(PIN_POT) / 4095.0f;

  if (!pulsoActivo && (ahora - tHumedad >= HUMEDAD_CADA_MS)) {
    tHumedad = ahora;
    leerHumedad();
  }

  if (!pulsoActivo && (ahora - tTanque >= TANQUE_CADA_MS)) {
    tTanque = ahora;
    leerTanque();
  }

  if (modoAuto && (ahora - tPID >= PID_PERIOD_MS)) {
    float dt = (ahora - tPID) / 1000.0f;
    tPID = ahora;
    calcularPID(dt);
  }

  if (ahora - tTelemetria >= TELEMETRIA_CADA_MS) {
    tTelemetria = ahora;
    enviarDatos();
  }
}