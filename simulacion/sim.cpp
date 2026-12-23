// Simulacion en el PC del firmware del mini invernadero (el .ino se incluye tal cual).
// Planta SUPUESTA, solo para probar la logica del firmware:
//   indice = 72.7 + S*W, con W = agua (mL) respecto a la humedad retenida y
//   S = 0.29 puntos/mL (datos del companero: +65 mL -> ADC 1680.5 a 1345.1).
//   Encima de la humedad retenida el exceso drena (tau 30 min).
//   ET diaria E0 con ciclo dia-noche de +-50 %. Ruido del sensor parecido al registro.
#include "Arduino.h"
#include "ESP32Servo.h"
#include <random>
#include <vector>
#include <cstdlib>
SerialStub Serial;
int g_senal_servo = 0;
static double us_now = 0;            // reloj simulado en microsegundos
unsigned long millis() { return (unsigned long)(us_now / 1000.0); }
void delay(unsigned long ms) { us_now += ms * 1000.0; }
void delayMicroseconds(unsigned int us) { us_now += us; }
void analogReadResolution(int) {}
void analogSetPinAttenuation(uint8_t, int) {}
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}

// ---- estado de la planta ----
static std::mt19937 rng(getenv("SEED") ? atoi(getenv("SEED")) : 1);
static std::normal_distribution<double> N01(0.0, 1.0);
static double W = 1.0;        // mL respecto al indice 72.7 (se fija con el argumento idx0)
static double Wsup = 0.0;     // agua en la superficie que aun no llega al sensor
static double idx_s = 73.0;   // indice "visto" por el sensor (con retardo)
static double V = 500.0;      // tanque (mL)
static double E0 = 60.0;      // mL/dia
static double S = 0.29;       // puntos por mL
static double factorQ = 1.0;  // caudal real / caudal de la tabla
static double agua_real = 0;  // mL que salieron del tanque
static double off_adc = 0, us_ult_adc = -1e9;
static double t_relleno = -1; // segundos: rellenar el tanque cuando entra en reserva
static double t_reserva = -1;

float qtabla(float v);  // del .ino
double idx_verdad() { return std::min(100.0, std::max(0.0, 72.7 + S * W)); }
bool valvula_abierta_fisica() { return (85 - g_senal_servo) == 0; }

int analogRead(uint8_t pin) {
  if (us_now - us_ult_adc > 5000) off_adc = 14.0 * N01(rng);   // deriva entre lecturas
  us_ult_adc = us_now;
  double adc = 2981.75 - idx_s * (2981.75 - 1192.2) / 100.0 + off_adc + 25.0 * N01(rng);
  return (int)std::lround(std::min(4095.0, std::max(0.0, adc)));
}
unsigned long pulseIn(uint8_t, uint8_t, unsigned long) {
  double h = V / 55.0;
  double raw = (17.8 - h) - 2.0 + 0.05 * N01(rng);
  return (unsigned long)(raw * 2.0 / 0.0343);
}
#include FIRMWARE
float qtabla(float v) { return caudalSegunVolumen(v); }

static void avanzar_planta(double dt) {
  double t = us_now / 1e6;
  double et = E0 / 86400.0 * (1.0 + 0.5 * sin(2 * M_PI * (t / 3600.0 - 6.0) / 24.0));
  if (valvula_abierta_fisica() && V > 0) {
    double q = factorQ * qtabla((float)V) * dt;
    q = std::min(q, V);
    V -= q; Wsup += q; agua_real += q;
  }
  double paso = Wsup * dt / 120.0;  Wsup -= paso; W += paso;   // infiltracion
  W -= et * dt;
  if (W > 0) W -= W * dt / 1800.0;                            // drenaje sobre la retenida
  idx_s += (idx_verdad() - idx_s) * dt / 60.0;                 // retardo del sensor
}

int main(int argc, char **argv) {
  double horas = atof(argv[1]);
  E0 = atof(argv[2]);
  V = atof(argv[3]);
  factorQ = argc > 4 ? atof(argv[4]) : 1.0;
  bool rellenar = argc > 5 ? atoi(argv[5]) : 0;
  // comandos: "sp62.7@0,sp67.7@24" (comando@hora, separados por coma)
  std::vector<std::pair<double, std::string>> cmds;
  if (argc > 6) { std::string c = argv[6]; size_t i = 0;
    while (i < c.size()) { size_t j = c.find(',', i); if (j == std::string::npos) j = c.size();
      std::string it = c.substr(i, j - i); size_t at = it.find('@');
      cmds.push_back({atof(it.substr(at + 1).c_str()) * 3600.0, it.substr(0, at)}); i = j + 1; } }
  size_t ic = 0;
  double K_ARG = argc > 7 ? atof(argv[7]) : 0.29; S = K_ARG;
  if (argc > 8) { double i0 = atof(argv[8]); W = (i0 - 72.7) / S; idx_s = i0; }
  Serial.out = fopen("serial.txt", "w");
  FILE *fv = fopen("verdad.csv", "w");
  setup();
  double t_ult = 0, t_log = 0;
  while (us_now / 1e6 < horas * 3600.0) {
    if (ic < cmds.size() && us_now / 1e6 >= cmds[ic].first && Serial.entrada.empty()) { Serial.entrada = cmds[ic].second + "\n"; ic++; }
    loop();
    us_now += 20000;  // 20 ms por vuelta del loop
    double t = us_now / 1e6;
    avanzar_planta(t - t_ult); t_ult = t;
    if (rellenar && tanqueBajo && !falloUltrasonido) {
      if (t_reserva < 0) t_reserva = t;
      if (t - t_reserva > 1800) { V = 500; t_reserva = -1; fprintf(fv, "#relleno %.0f\n", t); }
    }
    if (t - t_log >= 5) { t_log = t; fprintf(fv, "%.0f,%.3f,%.1f,%.2f\n", t, idx_verdad(), V, agua_real); }
  }
  fclose(Serial.out); fclose(fv);
  return 0;
}
