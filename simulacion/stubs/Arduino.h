// Stubs minimos del API de Arduino-ESP32 para compilar y simular en el PC.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>
#include <algorithm>
#include <cctype>
using std::min; using std::max;
using std::isfinite;
#define INPUT 0
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define ADC_11db 3
#define constrain(x,lo,hi) ((x)<(lo)?(lo):((x)>(hi)?(hi):(x)))
unsigned long millis();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
int analogRead(uint8_t pin);
void analogReadResolution(int);
void analogSetPinAttenuation(uint8_t, int);
void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
unsigned long pulseIn(uint8_t pin, uint8_t state, unsigned long timeout);

class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c) {}
  String(const std::string &x) : s(x) {}
  unsigned int length() const { return s.size(); }
  char charAt(unsigned int i) const { return s[i]; }
  String substring(unsigned int i) const { return i >= s.size() ? String("") : String(s.substr(i)); }
  void trim() { size_t a = s.find_first_not_of(" \t\r\n"); size_t b = s.find_last_not_of(" \t\r\n");
                s = (a == std::string::npos) ? "" : s.substr(a, b - a + 1); }
  void toLowerCase() { for (auto &c : s) c = std::tolower(c); }
  void replace(char a, char b) { for (auto &c : s) if (c == a) c = b; }
  bool startsWith(const char *p) const { return s.rfind(p, 0) == 0; }
  float toFloat() const { return (float)atof(s.c_str()); }
  bool operator==(const char *o) const { return s == o; }
};

class SerialStub {
 public:
  FILE *out = stdout;
  std::string entrada;
  void begin(unsigned long) {}
  void setTimeout(unsigned long) {}
  int available() { return entrada.empty() ? 0 : 1; }
  String readStringUntil(char t) { size_t k = entrada.find(t); std::string r = entrada.substr(0, k);
                                   entrada = (k == std::string::npos) ? "" : entrada.substr(k + 1); return String(r); }
  void print(const char *x) { fputs(x, out); }
  void print(const String &x) { fputs(x.s.c_str(), out); }
  void print(char c) { fputc(c, out); }
  void print(int x) { fprintf(out, "%d", x); }
  void print(unsigned int x) { fprintf(out, "%u", x); }
  void print(long x) { fprintf(out, "%ld", x); }
  void print(unsigned long x) { fprintf(out, "%lu", x); }
  void print(double x, int d = 2) { fprintf(out, "%.*f", d, x); }
  template <typename T> void println(T x) { print(x); fputc('\n', out); }
  template <typename T> void println(T x, int d) { print(x, d); fputc('\n', out); }
  void println() { fputc('\n', out); }
};
extern SerialStub Serial;
