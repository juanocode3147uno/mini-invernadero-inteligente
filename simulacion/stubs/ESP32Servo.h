#pragma once
extern int g_senal_servo;
class Servo {
 public:
  bool at = false;
  void setPeriodHertz(int) {}
  int attach(int, int, int) { at = true; return 1; }
  bool attached() { return at; }
  void write(int v) { g_senal_servo = v; }
};
