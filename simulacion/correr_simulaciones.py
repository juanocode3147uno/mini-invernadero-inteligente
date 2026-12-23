"""Simulacion del firmware del mini invernadero en el PC (Tabla IV del informe).

Compila ../firmware/version_21dic/mini_invernadero/mini_invernadero.ino (la version
que corrio en la prueba hasta el 22/12 a las 13:21) SIN CAMBIOS junto con
sim.cpp (maceta simulada) y stubs/ (sustitutos de Arduino.h y ESP32Servo.h), mas
tres variantes que se generan aqui a partir del mismo archivo:
  - inicial:   Kp = 0.15 y banda muerta de 2 puntos (version original del codigo)
  - todo-nada: calcularPID() reemplazado por un todo-nada de pulsos de 4 s con
               histeresis de +-2 puntos y los mismos limites
  - tope 150:  MAX_AGUA_DIA_ML = 150 (para ver el controlador sin el tope)
Requiere g++ (C++17) y Python 3. Uso:  python3 correr_simulaciones.py
"""
import math, os, re, subprocess, sys, tempfile

AQUI = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(AQUI, '..', 'firmware', 'version_21dic', 'mini_invernadero', 'mini_invernadero.ino')
TMP = os.path.join(AQUI, 'build')
SEMILLAS = [1, 2, 3, 4, 5]


def reemplazar(txt, viejo, nuevo):
    if txt.count(viejo) != 1:
        sys.exit('No se encontro una sola vez en el firmware: %r' % viejo)
    return txt.replace(viejo, nuevo)


def variantes():
    base = open(FW, encoding='utf-8').read().replace('\r\n', '\n')
    inicial = reemplazar(base, 'float Kp = 0.75f;', 'float Kp = 0.15f;')
    inicial = reemplazar(inicial, 'const float PID_DEADBAND = 0.5f;', 'const float PID_DEADBAND = 2.0f;')
    ini = base.index('  errorPID = setpoint - indiceHumedad;\n')
    fin = base.index('\n}\n', ini)
    onoff = base[:ini] + '''  static bool regando = false;
  errorPID = setpoint - indiceHumedad;
  if (indiceHumedad <= setpoint - 2.0f) regando = true;
  if (indiceHumedad >= setpoint + 2.0f) regando = false;
  if (regando) {
    float restante = MAX_AGUA_DIA_ML - aguaDiaML;
    if (restante <= 0.0f) { evento("RIEGO_BLOQUEADO", "NA", "limite_diario_de_agua_alcanzado"); return; }
    float seg = min(MAX_PULSO_S, restante / caudalMLs);
    if (seg >= MIN_PULSO_S) iniciarPulsoSegundos(seg, "pulso_ONOFF");
  }''' + base[fin:]
    tope = lambda t: reemplazar(t, 'const float MAX_AGUA_DIA_ML = 50.0f;', 'const float MAX_AGUA_DIA_ML = 150.0f;')
    return {'prueba': base, 'inicial': inicial, 'todonada': onoff,
            'prueba150': tope(base), 'inicial150': tope(inicial), 'todonada150': tope(onoff)}


def compilar():
    os.makedirs(TMP, exist_ok=True)
    for nombre, txt in variantes().items():
        ino = os.path.join(TMP, nombre + '.ino')
        open(ino, 'w', encoding='utf-8').write(txt)
        exe = os.path.join(TMP, 'sim_' + nombre)
        cmd = ['g++', '-O2', '-std=c++17', '-I', os.path.join(AQUI, 'stubs'),
               '-DFIRMWARE="%s"' % ino.replace('\\', '/'), os.path.join(AQUI, 'sim.cpp'), '-o', exe]
        subprocess.run(cmd, check=True)


def correr(var, horas, et, cmds, semilla, k=0.29, idx0=33.0):
    """Corre una simulacion y devuelve las lineas DATA, los eventos y el agua real."""
    with tempfile.TemporaryDirectory() as d:
        env = dict(os.environ, SEED=str(semilla))
        subprocess.run([os.path.join(TMP, 'sim_' + var), str(horas), str(et), '500', '1', '0', cmds, str(k), str(idx0)],
                       cwd=d, env=env, check=True, stdout=subprocess.DEVNULL)
        lin = open(os.path.join(d, 'serial.txt')).read().splitlines()
        verdad = [l.split(',') for l in open(os.path.join(d, 'verdad.csv')) if not l.startswith('#')]
    data = [l.split(';') for l in lin if l.startswith('DATA;')]
    ev = [l.split(';') for l in lin if l.startswith('EVT;')]
    return data, ev, float(verdad[-1][3])


def metricas(data, ev, agua_real):
    """Metricas desde la primera entrada a la banda de +-5 (como la Tabla IV)."""
    t = [int(p[1]) / 3.6e6 for p in data]
    y = [float(p[5]) for p in data]
    r = [float(p[6]) for p in data]
    e = [a - b for a, b in zip(y, r)]
    ent = next(i for i in range(len(e)) if abs(e[i]) <= 5)
    e = e[ent:]
    tp = [float(re.search(r't=([\d.]+)s', p[4]).group(1)) for p in ev if p[2] == 'PULSO_FIN']
    dias = t[-1] / 24
    return [100 * sum(abs(x) <= 5 for x in e) / len(e), 100 * sum(abs(x) <= 3 for x in e) / len(e),
            sum(e) / len(e), math.sqrt(sum(x * x for x in e) / len(e)), max(e),
            len(tp) / dias, sum(tp) / len(tp) if tp else float('nan'), agua_real / dias]


def escalon(data, t0=36.0, sp1=38.0, banda=3.0):
    """Tiempo de establecimiento (+-banda) y sobrepaso de la media movil de 5 min."""
    t = [int(p[1]) / 3.6e6 for p in data]
    x = [float(p[5]) for p in data]
    n = 30
    xf = [sum(x[max(0, i - n):i + n + 1]) / len(x[max(0, i - n):i + n + 1]) for i in range(len(x))]
    idx = [i for i in range(len(t)) if t[i] >= t0]
    fuera = [t[i] for i in idx if abs(xf[i] - sp1) > banda]
    return (fuera[-1] - t0) if fuera else 0.0, max(xf[i] for i in idx) - sp1


def media(filas):
    return [sum(c) / len(c) for c in zip(*filas)]


if __name__ == '__main__':
    print('Compilando el firmware y sus variantes...')
    compilar()
    casos = [('Todo-nada', 'todonada', 'estado@0'), ('Iniciales', 'inicial', 'estado@0'),
             ('Prueba', 'prueba', 'estado@0'), ('Diseno', 'prueba', 'kp1.0@0')]
    print('\nTabla IV: 72 h, demanda de 35 mL/dia, tope de 50 mL/dia, %d realizaciones del ruido' % len(SEMILLAS))
    res = [media([metricas(*correr(v, 72, 35, c, s)) for s in SEMILLAS]) for _, v, c in casos]
    nombres = ['Dentro de +-5 puntos [%]', 'Con |e| <= 3 puntos [%]', 'Desviacion media y - r', 'Error RMS [puntos]',
               'Maximo de y - r [puntos]', 'Pulsos por dia', 'Duracion media del pulso [s]', 'Agua [mL/dia]']
    print('%-30s' % '' + ''.join('%12s' % c[0] for c in casos))
    for j, nom in enumerate(nombres):
        print('%-30s' % nom + ''.join('%12.2f' % r[j] for r in res))
    for tope in ('', '150'):
        fila = [metricas(*correr(v + tope, 72, 50, c, 1))[0] for _, v, c in casos]
        print('%-30s' % ('50 mL/dia, tope %s mL [%%]' % (tope or '50')) + ''.join('%12.1f' % x for x in fila))
    print('\nEscalon de consigna 33 -> 38 a las 36 h, tope de 150 mL, %d realizaciones' % len(SEMILLAS))
    for nom, v, c in casos[1:]:
        r = [escalon(correr(v + '150', 60, 35, c + ',sp33@0.02,sp38@36', s)[0]) for s in SEMILLAS]
        mp = [x[1] for x in r]
        print('%-10s ts(+-3) = %.2f h, sobrepaso medio %.2f puntos (de %.2f a %.2f)' %
              (nom, sum(x[0] for x in r) / len(r), sum(mp) / len(mp), min(mp), max(mp)))
