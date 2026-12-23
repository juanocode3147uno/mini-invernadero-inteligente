%% Mini invernadero inteligente - Procesamiento de datos (entrega final)
% Fundamentos de Mecatronica (780012C) - Univalle
% Juan Camilo Lopez, Juan Esteban Vela, Alan David Lourido
%
% Version para el firmware mini_invernadero.ino usado en la prueba (version
% [CORREGIDO] del 21/12/2026: servovalvula por gravedad, indice relativo de
% humedad, PID por pulsos cada 10 min, Kp = 0.75 y Ki = 1e-5 fijos en el codigo,
% banda muerta de 0.5 puntos, memoria del ultrasonido sin caducidad) y para los archivos
% que guarda registro_invernadero_MATLAB_CORREGIDO.m:
%   registro_invernadero.txt  todas las lineas del ESP32 (DATA cada 5 s, EVENTO, MENSAJE)
%   registro_72h.csv          resumen cada 60 s (fecha_hora, humedad, consigna, bomba_on)
%
% Partes (cada una sale en la seccion del informe que se indica):
%   1. Caracterizacion de la valvula: ajuste de Torricelli de los aforos (A, Sec. V-C)
%   2. Lectura del registro: datos, eventos, ganancias, pulsos y volumen real
%   3. Calibracion del sensor por dos puntos e incertidumbre (P1, Sec. V-A y V-B)
%   4. Identificacion con los pulsos del registro (Sec. III-B, Tabla II, fig-ident)
%   5. Evapotranspiracion por ventanas de 24 h y tasa de secado (Sec. III-C, fig-secado)
%   6. Analisis y diseno: Routh, Jury, LGR, error en estado estacionario,
%      Bode y Nyquist con tres juegos de ganancias (Sec. IV-A a IV-G, Tabla III)
%   7. Simulacion de 72 h con la logica del firmware: PID vs todo-nada y escalon
%      (Sec. IV-H, Tabla IV)
%   8. Desempeno en la operacion continua: P3, P2/P4, P5 y P6 (Sec. VI, Tablas VI
%      y VII, fig-registro-pid)
%   9. Senales y tendencias: filtros, ruido, espectros, consumo, perfil horario y
%      energia (Sec. VII, fig-espectros, fig-perfil-diario)
%  10. Cambio de la planta con el crecimiento (Sec. VII-C)
%  11. Verificacion E1 a E11 y resumen de los valores que van en el informe
%
% Figuras (carpeta figuras_png): las que inserta el informe son fig-ident,
% fig-secado, fig-registro-pid, fig-espectros y fig-perfil-diario (copiarlas a
% figuras/ del LaTeX). fig-valvula, fig-diseno-controlador y fig-simulacion-72h
% son para revisar: en el informe esas figuras ya van en PDF.
% Al final se imprime la tabla de verificacion (tambien en datos/verificacion.csv)
% y los valores que reemplazan los \pend del informe.
%
% En la seccion 0 se eligen las partes y los archivos. Conviene correrlas en
% orden: la 4 actualiza Ky para las partes 5 a 7, y la 2 la necesitan casi todas.
% La humedad se trabaja en la escala del firmware: indice relativo de 0 a 100
% ("puntos"), NO % V/V.

clear; clc; close all;

%% 0. Configuracion
correr.valvula     = true;
correr.registro    = true;    % parte 2 (la necesitan las partes 3, 4, 5, 8, 9 y 10)
correr.calibracion = true;
correr.ident       = true;
correr.secado      = true;
correr.diseno      = true;    % funciona sin datos (usa los valores nominales)
correr.simulacion  = true;    % tarda unos minutos (rep_sim repeticiones)
correr.desempeno   = true;
correr.senales     = true;
correr.crecimiento = false;
guardar_fig = true;
carpeta_fig = 'figuras_png';  % aqui quedan las figuras; copiar las que pide el informe a figuras/

% Archivos. El programa de registro los guarda en Escritorio\MiniInvernadero. En el
% repositorio van en la carpeta datos/, al lado de matlab/: correr este script con
% matlab/ como carpeta actual, o poner aqui la ruta donde esten los archivos.
carpeta = fullfile('..', 'datos');
arch.registro = {'registro_invernadero.txt'};  % uno o varios TXT del programa de registro
arch.onoff    = {};          % TXT de una corrida con todo-nada, si se hace (el firmware actual no tiene ese modo)
arch.pesadas  = '';          % opcional: CSV con fecha_hora,masa_g si se peso la maceta sin riego
% Intervalo que se analiza: {'inicio', 'fin'} con 'yyyy-mm-dd HH:MM'; fin '' = hasta el
% final del archivo; {} = todo. Antes de las 12:30 del 21/12 el indice marcaba 70 a 75
% (humedad local de la maceta recien regada, antes de mezclar el sustrato) y hubo
% fallas del sensor mientras se ajustaba el montaje: esas filas no se analizan.
rango_p3 = {'2026-12-21 12:30', ''};

% ---- Constantes del firmware: deben ser IGUALES a las de mini_invernadero.ino ----
ADC_SECO   = 2981.75;        % ADC_SECO_REF (indice 0)
ADC_HUMEDO = 1192.2;         % ADC_HUMEDO_MIN_OBS (indice 100)
AREA_TANQUE = 55;            % AREA_TANQUE_CM2
DIST_FONDO  = 17.8;          % DIST_FONDO_VACIO_CORREGIDA_CM
RESERVA_CM  = 3;             % RESERVA_CM
RESERVA_ML  = AREA_TANQUE*RESERVA_CM;
V_AFORO = [59 78 97 119 144 170 200 236 271 307 346 386 429 475 521 570];             % mL
Q_AFORO = [3.2 3.8 3.8 4.4 5.0 5.2 6.0 7.2 7.0 7.2 7.8 8.0 8.6 9.2 9.2 9.8];          % mL/s
MAX_DOSIS_ML = 10;           % MAX_DOSIS_PULSO_ML
MAX_PULSO_S  = 4;            % MAX_PULSO_S
MIN_PULSO_S  = 0.5;          % MIN_PULSO_S
MAX_AGUA_DIA = 50;           % MAX_AGUA_DIA_ML (cada 24 h desde el arranque)
Ts           = 600;          % PID_PERIOD_MS/1000 [s]
BANDA_MUERTA = 0.5;          % PID_DEADBAND [puntos] (2 en la version original)
BANDA_MUERTA_ORIGINAL = 2;   % para simular el juego "Iniciales" como estaba
HIST_TODO_NADA = 2;          % histeresis del todo-nada de referencia (simulacion) [puntos]
Kp_codigo = 0.15;  Ki_codigo = 1e-5;  Kd_codigo = 0;    % version original del codigo (juego "Iniciales")
consigna  = 38;              % setpoint del codigo [puntos]
T_TELEMETRIA = 5;            % TELEMETRIA_CADA_MS/1000 [s]
% Ganancias de la prueba (fijas en el codigo de la version usada); si el registro trae
% lineas "#Kp Ki Kd" se toman de ahi
Kp_prueba = 0.75;  Ki_prueba = 1e-5;

% Calibracion por adicion de agua (datos de los comentarios del .ino)
cal1300.agua = [0 NaN 65 130 195 260];               % NaN = humedad retenida
cal1300.adc  = [3015.6 1680.5 1345.1 1292.7 1339 1638];
cal500.agua  = [0 52 104 156 208];
cal500.adc   = [2947.9 1240.9 1192.2 1253 1228.8];
cal500.desv  = [3.8 2.7 2.2 2.5 0.8];
sigma_adc_manual = 14;       % ruido de una lectura [cuentas] si no hay registro

% Planta (valores nominales; la parte 4 reemplaza Ky, L y T1)
Vm  = 1300;                  % volumen de sustrato [mL]
Ky  = 100*(1680.5 - 1345.1)/(ADC_SECO - ADC_HUMEDO)/65;  % 0.29 puntos/mL (65 mL sobre la humedad retenida)
L   = 60;  T1 = 0;           % retardo e infiltracion nominales [s]
ET_nominal = 50;             % demanda estimada [mL/dia] (informe de avance)
usar_Ky_identificado = true; % la parte 4 cambia Ky si la identificacion es buena

% Simulacion (parte 7)
rep_sim   = 5;               % repeticiones con distinto ruido (promedio)
ET_sim    = 35;              % mL/dia, dentro del intervalo estimado (el tope de 50 no actua)
ruido_sim = NaN;             % puntos por lectura; NaN = el medido en el registro (o 0.8)

% Consumo electrico (medirlo con un medidor USB y reemplazar)
V_alim      = 5;             % [V]
I_base      = 0.12;          % ESP32, sensores y servo quieto sin carga [A]
I_servo_rep = 0.01;          % servo sosteniendo la valvula [A]
I_servo_mov = 0.25;          % servo moviendose [A]
t_servo_60  = 0.12;          % tiempo del servo para girar 60 grados [s] (hoja de datos)

% Crecimiento (parte 10): sesiones de distintas fechas dentro del registro o en otros TXT
%   nombre, archivos (o {} = arch.registro), {inicio, fin} (o {} = todo)
sesiones = {
    'Sesion 1', {}, {'2026-12-21 00:00', '2026-12-23 00:00'};
    'Sesion 2', {}, {'2026-12-23 00:00', '2026-12-25 00:00'}};
planta = {   % fecha, altura [cm], hojas (medidas a mano)
    '2026-12-21', NaN, NaN;
    '2026-12-24', NaN, NaN};

% Especificaciones (Tabla I del informe)
espec.banda      = 5;      % E3 [puntos]
espec.dentro_min = 90;     % E3 [% del tiempo]
espec.e_lim      = 3;      % E4 [puntos]
espec.ts_max_h   = 6;      % E5 [h]
espec.ts_banda   = 3;      % E5 en el prototipo: banda de +-3 puntos sobre la senal filtrada
espec.Mp_max     = 5;      % E6 [%]
espec.MG_min     = 6;      % E7 [dB]
espec.MF_min     = 45;     % E7 [grados]
espec.robustez_K = 3;      % E7 con Ky multiplicado por este factor (MG >= 6 dB)
espec.V_max      = 40;     % E8 [mL por apertura]
espec.horas_min  = 72;     % E9 [h]
espec.hueco_max  = 5;      % E9: mayor hueco sin datos [min]
espec.tol_periodo = 0.05;  % E10: tolerancia de los periodos (5 %)
espec.agua_max   = 150;    % E11 [mL/dia]
espec.energia_max = 24;    % E11 [Wh/dia]
t_filtro = 300;            % media movil (ventana) y filtro de primer orden (Tf) [s]

% Derivados (no tocar)
ADC_RANGO = ADC_SECO - ADC_HUMEDO;
fQ = @(V) interp1(V_AFORO, Q_AFORO, min(max(V, V_AFORO(1)), V_AFORO(end)));  % caudalSegunVolumen()
fw = struct('Ts', Ts, 'db', BANDA_MUERTA, 'dosis_max', MAX_DOSIS_ML, 'pulso_max', MAX_PULSO_S, ...
            'pulso_min', MIN_PULSO_S, 'agua_dia', MAX_AGUA_DIA, 'reserva', RESERVA_ML, ...
            'V_aforo', V_AFORO, 'Q_aforo', Q_AFORO);
if ~exist(carpeta, 'dir'), mkdir(carpeta); end
if guardar_fig && ~exist(carpeta_fig, 'dir'), mkdir(carpeta_fig); end
figs = @(nombre) fullfile(carpeta_fig, nombre);
ver = [];                  % tabla de verificacion
vinf = struct();           % valores que van en el informe (se imprimen al final)
sigma_y = NaN;             % ruido de una lectura [puntos] (parte 2)
G3 = [];                   % juegos de ganancias (parte 6)
ET_med = NaN;  u_ET = NaN;  Ky_id = NaN;
R = [];

%% 1. Caracterizacion de la valvula (prueba A)
% Descargas de 5 s desde ~570 mL: caudal medio de cada una frente a la altura
% del agua. Por gravedad, Torricelli: Q = Cd*a*sqrt(2 g h) = c*sqrt(h).
if correr.valvula
    h_af = V_AFORO/AREA_TANQUE;
    c1 = sum(Q_AFORO.*sqrt(h_af))/sum(h_af);                 % minimos cuadrados de Q = c*sqrt(h)
    r1 = Q_AFORO - c1*sqrt(h_af);
    s1 = sqrt(sum(r1.^2)/(numel(Q_AFORO) - 1));
    R2_1 = 1 - sum(r1.^2)/sum((Q_AFORO - mean(Q_AFORO)).^2);
    pl = polyfit(h_af, Q_AFORO, 1);
    rl = Q_AFORO - polyval(pl, h_af);
    sl = sqrt(sum(rl.^2)/(numel(Q_AFORO) - 2));
    R2_l = 1 - sum(rl.^2)/sum((Q_AFORO - mean(Q_AFORO)).^2);
    Cda = c1/sqrt(2*981);                                    % cm^2
    fprintf('\n=== VALVULA (A) ===\n');
    fprintf('Torricelli: Q = %.3f*sqrt(h) [mL/s, h en cm]; error estandar %.2f mL/s, R2 = %.3f\n', c1, s1, R2_1);
    fprintf('Recta:      error estandar %.2f mL/s, R2 = %.3f\n', sl, R2_l);
    fprintf('Orificio equivalente Cd*a = %.3f cm2 (diametro %.1f mm si Cd = 0.6)\n', Cda, 10*sqrt(4*Cda/0.6/pi));
    Q500 = fQ(500);  Qres = fQ(RESERVA_ML);
    fprintf('Pulso minimo (%.1f s): %.1f mL con 500 mL en el tanque y %.1f mL en la reserva\n', ...
            MIN_PULSO_S, Q500*MIN_PULSO_S, Qres*MIN_PULSO_S);
    fprintf('Un pulso de %g mL dura %.2f a %.2f s; %g s con el caudal maximo dan %.1f mL (E8: <= %g mL)\n', ...
            MAX_DOSIS_ML, MAX_DOSIS_ML/Q500, MAX_DOSIS_ML/Qres, MAX_PULSO_S, MAX_PULSO_S*max(Q_AFORO), espec.V_max);
    vinf.valvula = sprintf('Q = %.2f*sqrt(h), s = %.2f mL/s, R2 = %.3f (recta %.3f), Cd*a = %.3f cm2', c1, s1, R2_1, R2_l, Cda);
    vinf.pulso_min_pt = [Q500 Qres]*MIN_PULSO_S*Ky;
    ver = verif(ver, 'E8', 'Volumen maximo de una apertura automatica (diseno)', ...
                sprintf('%.1f mL (%g s al caudal maximo)', MAX_PULSO_S*max(Q_AFORO), MAX_PULSO_S), ...
                sprintf('<= %g mL', espec.V_max), MAX_PULSO_S*max(Q_AFORO) <= espec.V_max);
    if guardar_fig
        figure('Color', 'w', 'Position', [100 100 800 560]);
        hh = linspace(0, 11, 200);
        plot(h_af, Q_AFORO, 'bo', hh, c1*sqrt(hh), 'r-'); hold on;
        plot([RESERVA_CM RESERVA_CM], [0 11], 'k--');
        grid on; xlabel('Altura del agua en el tanque h [cm]'); ylabel('Caudal [mL/s]');
        legend('Aforos de 5 s', sprintf('Q = %.2f sqrt(h)', c1), 'Reserva (3 cm)', 'Location', 'southeast');
        print(gcf, figs('fig-valvula.png'), '-dpng', '-r200');
    end
end

%% 2. Lectura del registro
if correr.registro
    [R, EV, GAN] = leer_registro(carpeta, arch.registro);
    if ~isempty(rango_p3)
        t1 = fecha_texto(rango_p3{1});
        if isempty(rango_p3{2}), t2 = Inf; else, t2 = fecha_texto(rango_p3{2}); end
        [R, EV, GAN] = recortar(R, EV, GAN, t1, t2);
    end
    PUL = pulsos(R, EV, fQ);
    fprintf('\n=== REGISTRO ===\n');
    fprintf('%s a %s: %.1f h, %d lineas DATA, %d eventos\n', datestr(R.t(1), 'dd/mm/yyyy HH:MM'), ...
            datestr(R.t(end), 'dd/mm/yyyy HH:MM'), 24*(R.t(end) - R.t(1)), numel(R.t), numel(EV.t));
    fprintf('Arranques del ESP32 dentro del registro: %d (cada uno reinicia las ganancias a las del codigo)\n', max(R.seg) - 1);
    fprintf('Filas en automatico: %.1f %%; consignas usadas: %s\n', 100*mean(R.auto), mat2str(unique(R.sp(~isnan(R.sp)))'));
    if ~isempty(GAN.t)
        [~, iu] = unique(GAN.K, 'rows');
        iu = sort(iu);
        for j = iu'
            fprintf('Ganancias desde %s: Kp = %g, Ki = %g, Kd = %g\n', datestr(GAN.t(j), 'dd/mm HH:MM'), GAN.K(j,1), GAN.K(j,2), GAN.K(j,3));
        end
        Kmod = mode_filas(GAN.K);
        Kp_prueba = Kmod(1);  Ki_prueba = Kmod(2);
        fprintf('Ganancias de la prueba (las mas reportadas): Kp = %g, Ki = %g\n', Kp_prueba, Ki_prueba);
    else
        fprintf('El registro no trae lineas "#Kp Ki Kd" (comando estado): se usan Kp = %g y Ki = %g de la seccion 0\n', Kp_prueba, Ki_prueba);
    end
    np = numel(PUL.t_ini);
    nPID = sum(strcmp(PUL.origen, 'pulso_PID'));
    fprintf('Pulsos: %d (%d del PID); duracion %.2f a %.2f s; volumen estimado %.1f a %.1f mL\n', ...
            np, nPID, min([PUL.dur; NaN]), max([PUL.dur; NaN]), min([PUL.V_est; NaN]), max([PUL.V_est; NaN]));
    ok = ~isnan(PUL.V_real);
    if sum(ok) >= 3
        dif = PUL.V_real(ok) - PUL.V_est(ok);
        if std(dif) > mean(PUL.V_est(ok))
            % el nivel del tanque varia mas que el agua de un pulso: no se usa pulso a pulso
            fprintf('Volumen real pulso a pulso: no se usa; la caida del nivel difiere del estimado en %.1f mL (desv. estandar),\n', std(dif));
            fprintf('  mas que el pulso medio (%.1f mL). El agua de los pulsos se toma del estimado del ESP32.\n', mean(PUL.V_est(ok)));
            PUL.V_real(:) = NaN;
        else
            rv = sum(PUL.V_real(ok))/sum(PUL.V_est(ok));
            fprintf('Volumen real por caida del nivel (%d pulsos): %.1f mL en promedio, %.2f veces el estimado\n', ...
                    sum(ok), mean(PUL.V_real(ok)), rv);
            vinf.V_real = sprintf('%.1f mL en promedio frente a %.1f estimados (relacion %.2f, %d pulsos)', ...
                                 mean(PUL.V_real(ok)), mean(PUL.V_est(ok)), rv, sum(ok));
        end
    end
    CT = caida_tanque(R, PUL);
    if CT.horas > 0
        fprintf('Caida del nivel del tanque (medianas de 30 min, %d tramos sin rellenos, %.1f h): %.0f mL, frente a %.0f mL estimados por el ESP32 (relacion %.2f)\n', ...
                CT.n, CT.horas, CT.caida, CT.est, CT.caida/CT.est);
        vinf.caida = sprintf('%.0f mL por caida del nivel frente a %.0f mL estimados en %.1f h (relacion %.2f)', CT.caida, CT.est, CT.horas, CT.caida/CT.est);
    end
    % ruido de una lectura: residuo de una recta en tramos sin riego de al menos 30 min
    TS = tramos_sin_riego(R, PUL, 600, 1800);
    sigma_y = TS.sigma;
    fprintf('Ruido de una lectura del indice: %.2f puntos (%.0f cuentas), en %d tramos sin riego\n', ...
            sigma_y, sigma_y*ADC_RANGO/100, numel(TS.ini));
end

%% 3. Calibracion del sensor por dos puntos (P1)
% Con agua agregada la lectura deja de bajar y vuelve a subir (no monotona), asi
% que el firmware usa un indice relativo entre dos lecturas de referencia:
%   y = 100*(ADC_SECO - a)/(ADC_SECO - ADC_HUMEDO)
% Incertidumbre (GUM, k = 2) del indice en la consigna: ruido de una lectura y
% las de los dos puntos de referencia.
if correr.calibracion
    fprintf('\n=== CALIBRACION (P1) ===\n');
    idx = @(a) 100*(ADC_SECO - a)/ADC_RANGO;
    fprintf('Maceta de 1300 mL:'); fprintf(' %.1f', idx(cal1300.adc)); fprintf('  (seco, retenida, +65, +130, +195, +260 mL)\n');
    fprintf('Maceta de 500 mL: '); fprintf(' %.1f', idx(cal500.adc)); fprintf('  (0, 52, 104, 156, 208 mL)\n');
    fprintf('Indice de la humedad retenida (capacidad de contenedor de la calibracion): %.1f puntos\n', idx(1680.5));
    fprintf('Resolucion: %.3f puntos por cuenta (%.1f cuentas por punto)\n', 100/ADC_RANGO, ADC_RANGO/100);
    fprintf('Ky de la calibracion: %.3f puntos/mL (65 mL sobre la humedad retenida, maceta de 1300 mL);\n', Ky);
    fprintf('  en la de 500 mL: %.2f puntos/mL, %.2f al escalar a 1300 mL\n', ...
            (idx(cal500.adc(2)) - idx(cal500.adc(1)))/52, (idx(cal500.adc(2)) - idx(cal500.adc(1)))/52*500/Vm);
    if isnan(sigma_y)
        sig_a = sigma_adc_manual;  fuente = 'valor de la seccion 0';
    else
        sig_a = sigma_y*ADC_RANGO/100;  fuente = 'medido en el registro';
    end
    u_s = abs(cal1300.adc(1) - cal500.adc(1))/2/sqrt(3);      % los dos secos, distribucion rectangular
    u_h = std(cal500.adc(2:end));                             % zona humeda de la maceta de 500 mL
    y0 = consigna;
    c_r = 100*sig_a/ADC_RANGO;  c_s = (100 - y0)*u_s/ADC_RANGO;  c_h = y0*u_h/ADC_RANGO;
    U = 2*sqrt(c_r^2 + c_s^2 + c_h^2);
    fprintf('Incertidumbre en la consigna (y = %g): ruido %.2f (%s, %.0f cuentas), punto seco %.2f, punto humedo %.2f puntos\n', ...
            y0, c_r, fuente, sig_a, c_s, c_h);
    fprintf('U = %.2f puntos (k = 2). Los puntos de referencia desplazan la escala; la repetibilidad del lazo solo depende del ruido.\n', U);
    vinf.sigma = sprintf('sigma = %.2f puntos (%.0f cuentas)', c_r, sig_a);
    vinf.U = U;
    ver = verif(ver, 'E1', 'Incertidumbre del indice en la consigna (k = 2)', sprintf('U = %.2f puntos', U), ...
                'se reporta (indice de dos puntos)', -1);
end

%% 4. Identificacion con los pulsos del registro
% Pulsos del PID sin otro pulso 20 min antes ni 30 min despues. Se alinea la
% humedad en la apertura, se le resta la tendencia de secado de los 20 min
% previos, se divide por el volumen y se promedia. Modelos (respuesta a 1 mL):
%   M1: Ky*1(t - L)            M2: Ky*(1 - exp(-(t - L)/T1))*1(t - L)
% Validacion: el modelo de la primera mitad de los pulsos se evalua con la
% respuesta promedio de la segunda, y Ky se compara con el de la calibracion.
if correr.ident
    if isempty(R), error('La parte 4 necesita el registro (parte 2)'); end
    opc = optimset('MaxFunEvals', 5000, 'MaxIter', 5000, 'TolX', 1e-6, 'TolFun', 1e-10, 'Display', 'off');
    sel = aislados(PUL, 1200, 1800, 'pulso_PID');
    tg = (-1200:5:1800)';
    [Y, V, sel] = respuestas(R, PUL, sel, tg);
    fprintf('\n=== IDENTIFICACION CON LOS PULSOS ===\n');
    if numel(sel) < 4
        fprintf('Solo %d pulsos aislados con datos completos: hacen falta al menos 4 para promediar\n', numel(sel));
    else
        mitad = ceil(numel(sel)/2);
        F = cell(1, 3);  nom = {'todos', '1.a mitad', '2.a mitad'};
        grupos = {1:numel(sel), 1:mitad, mitad+1:numel(sel)};
        for g = 1:3
            yg = mean(Y(:, grupos{g}), 2);
            F{g} = ajustar_pulso(tg, yg, opc);
            F{g}.n = numel(grupos{g});  F{g}.y = yg;
        end
        % validacion: M2 de la 1.a mitad con la respuesta de la 2.a
        y2 = F{3}.y;  m = tg >= -600;
        yv = modelo_pulso(tg, F{2}.p2);
        e = y2(m) - yv(m);
        fit_val = 100*(1 - norm(e)/norm(y2(m) - mean(y2(m))));
        fprintf('%-10s %3s %4s %9s %7s %7s %8s %6s %7s\n', 'pulsos', 'n', 'M', 'Ky', 'L[s]', 'T1[s]', 'RMSE', 'R2', 'FIT%');
        for g = 1:3
            fprintf('%-10s %3d %4s %9.4f %7.0f %7s %8.4f %6.3f %7.1f\n', nom{g}, F{g}.n, 'M1', F{g}.p1(1), F{g}.p1(2), '---', F{g}.m1(1), F{g}.m1(2), F{g}.m1(3));
            fprintf('%-10s %3s %4s %9.4f %7.0f %7.0f %8.4f %6.3f %7.1f\n', '', '', 'M2', F{g}.p2(1), F{g}.p2(2), F{g}.p2(3), F{g}.m2(1), F{g}.m2(2), F{g}.m2(3));
        end
        fprintf('Validacion (M2 de la 1.a mitad sobre la 2.a): FIT = %.1f %%\n', fit_val);
        if F{1}.m2(1) < 0.8*F{1}.m1(1), mod_sel = 2; p = F{1}.p2; else, mod_sel = 1; p = [F{1}.p1 0]; end
        Ky_id = p(1);
        fprintf('Modelo escogido: M%d; Ky = %.3f puntos/mL (calibracion: %.3f, diferencia %+.0f %%)\n', ...
                mod_sel, Ky_id, Ky, 100*(Ky_id/Ky - 1));
        fprintf('Ky entre mitades: %.3f y %.3f (%.0f %% de diferencia)\n', F{2}.p2(1), F{3}.p2(1), 100*abs(F{2}.p2(1) - F{3}.p2(1))/Ky_id);
        fprintf('L + 4*T1 = %.0f s (el modelo discreto supone < Ts = %g s: %s)\n', p(2) + 4*p(3), Ts, ifelse(p(2) + 4*p(3) < Ts, 'si', 'NO'));
        if isfield(PUL, 'V_real') && any(~isnan(PUL.V_real(sel)))
            rv = nansum_(PUL.V_real(sel))/nansum_(PUL.V_est(sel).*~isnan(PUL.V_real(sel)));
            fprintf('Con el volumen real (caida del tanque) en vez del estimado: Ky = %.3f puntos/mL\n', Ky_id/rv);
        end
        vinf.ident = F;  vinf.fit_val = fit_val;  vinf.mod_sel = mod_sel;
        if usar_Ky_identificado && F{1}.m2(2) > 0.5
            Ky = Ky_id;  L = p(2);  T1 = p(3);
            fprintf('Se usa Ky = %.3f, L = %.0f s y T1 = %.0f s en las partes 5 a 7\n', Ky, L, T1);
        end
        if guardar_fig
            figure('Color', 'w', 'Position', [100 100 800 560]);
            subplot(3,1,[1 2]);
            se = std(Y, 0, 2)/sqrt(size(Y, 2));
            h1 = plot(tg/60, F{1}.y, 'k.'); hold on;
            h2 = plot(tg/60, F{1}.y + 2*se, 'Color', [0.7 0.7 0.7]);
            plot(tg/60, F{1}.y - 2*se, 'Color', [0.7 0.7 0.7]);
            h3 = plot(tg/60, modelo_pulso(tg, [F{1}.p1 0]), 'b');
            h4 = plot(tg/60, modelo_pulso(tg, F{1}.p2), 'r--');
            grid on; ylabel('Humedad por mL [puntos/mL]');
            legend([h1 h2 h3 h4], {sprintf('Promedio de %d pulsos', numel(sel)), '+-2 error estandar', 'M1', 'M2'}, 'Location', 'southeast');
            subplot(3,1,3);
            plot(tg/60, F{1}.y - modelo_pulso(tg, [F{1}.p1 0]), 'b.', tg/60, F{1}.y - modelo_pulso(tg, F{1}.p2), 'r.');
            grid on; xlabel('Tiempo desde la apertura [min]'); ylabel('Residuo');
            print(gcf, figs('fig-ident.png'), '-dpng', '-r300');
        end
    end
end

%% 5. Evapotranspiracion y secado
% ET de cada ventana de 24 h desde el inicio del registro: agua de los pulsos
% (volumen real si se pudo medir, si no el estimado) menos el cambio de agua
% almacenada, (y_fin - y_ini)/Ky, con la humedad filtrada. Tasa de secado en
% los tramos sin riego (de dia: 6 a 18 h).
if correr.secado
    if isempty(R), error('La parte 5 necesita el registro (parte 2)'); end
    fprintf('\n=== EVAPOTRANSPIRACION Y SECADO ===\n');
    ma = media_movil(R, t_filtro);
    Vp = PUL.V_real;  Vp(isnan(Vp)) = PUL.V_est(isnan(Vp));
    nv = floor(R.t(end) - R.t(1));
    ETd = nan(nv, 4);   % centro, riego, dy, ET
    fprintf('%8s %12s %10s %8s %8s\n', 'ventana', 'inicio', 'riego[mL]', 'dy', 'ET[mL]');
    for j = 1:nv
        ta = R.t(1) + j - 1;  tb = ta + 1;
        ii = find(R.t >= ta & R.t < tb);
        if isempty(ii) || sum(R.dt(ii)) < 0.95*86400
            fprintf('%8d %12s   (menos del 95 %% de la ventana con datos)\n', j, datestr(ta, 'dd/mm HH:MM'));
            continue;
        end
        riego = sum(Vp(PUL.t_ini >= ta & PUL.t_ini < tb));
        dy = ma(ii(end)) - ma(ii(1));
        ETd(j, :) = [ta + 0.5, riego, dy, riego - dy/Ky];
        fprintf('%8d %12s %10.1f %8.2f %8.1f\n', j, datestr(ta, 'dd/mm HH:MM'), riego, dy, ETd(j, 4));
    end
    ETd = ETd(~isnan(ETd(:,1)), :);
    if ~isempty(ETd)
        ET_med = mean(ETd(:,4));
        if size(ETd, 1) >= 2, u_ET = std(ETd(:,4))/sqrt(size(ETd, 1)); else, u_ET = NaN; end
        fprintf('ET = %.1f +- %.1f mL/dia (media y error estandar de %d ventanas; Ky = %.3f)\n', ET_med, u_ET, size(ETd, 1), Ky);
        if ET_med >= 0.9*MAX_AGUA_DIA
            fprintf('  -> la ET se acerca al tope de %g mL/dia del firmware: revisar eventos RIEGO_BLOQUEADO (parte 8)\n', MAX_AGUA_DIA);
        end
    end
    % tasas de secado de dia y de noche en los tramos sin riego
    TS = tramos_sin_riego(R, PUL, 600, 1800);
    if ~isempty(TS.ini)
        dd = TS.hora >= 6 & TS.hora < 18;
        fprintf('Tasa de secado: %.3f puntos/h de dia (%d tramos), %.3f de noche (%d tramos); en mL/h: %.2f y %.2f\n', ...
                mean(TS.tasa(dd)), sum(dd), mean(TS.tasa(~dd)), sum(~dd), mean(TS.tasa(dd))/Ky, mean(TS.tasa(~dd))/Ky);
        vinf.secado = [mean(TS.tasa(dd)) mean(TS.tasa(~dd))];
        % tramo sin riego mas largo para la figura
        [~, jm] = max(TS.fin - TS.ini);
        k = TS.ini(jm):TS.fin(jm);
        hh = (R.t(k) - R.t(k(1)))*24;
        pf = polyfit(hh, R.y(k), 1);
        fprintf('Tramo sin riego mas largo: %s, %.1f h, pendiente %.3f puntos/h\n', datestr(R.t(k(1)), 'dd/mm HH:MM'), hh(end), -pf(1));
        if guardar_fig
            figure('Color', 'w', 'Position', [100 100 800 560]);
            plot(hh, R.y(k), 'Color', [0.6 0.6 0.6]); hold on;
            plot(hh, ma(k), 'b', hh, polyval(pf, hh), 'r--');
            dia = mod(R.t(k), 1)*24 >= 6 & mod(R.t(k), 1)*24 < 18;
            for s = [true false]
                m = dia == s;
                if sum(m) > 60
                    q = polyfit(hh(m), R.y(k(m)), 1);
                    plot(hh(m), polyval(q, hh(m)), 'k-', 'LineWidth', 1.5);
                end
            end
            grid on; xlabel(sprintf('Tiempo desde %s [h]', datestr(R.t(k(1)), 'dd/mm HH:MM'))); ylabel('Indice de humedad [puntos]');
            legend('Medida', 'Media movil 5 min', sprintf('Recta: %.2f puntos/h', -pf(1)), 'Rectas de dia y de noche', 'Location', 'northeast');
            print(gcf, figs('fig-secado.png'), '-dpng', '-r300');
        end
    end
    % pesadas (opcional)
    if ~isempty(arch.pesadas) && exist(fullfile(carpeta, arch.pesadas), 'file')
        P = leer_csv(fullfile(carpeta, arch.pesadas));
        [tp, o] = sort(P.fecha_hora);  mp = P.masa_g(o);
        b = polyfit(tp - tp(1), mp, 1);  r = mp - polyval(b, tp - tp(1));
        u = sqrt(sum(r.^2)/(numel(mp) - 2)/sum((tp - mean(tp)).^2));
        fprintf('Pesadas: ET = %.1f +- %.1f mL/dia (%d pesadas)\n', -b(1), u, numel(mp));
    end
end

%% 6. Analisis y diseno del controlador
% Planta discreta (agua de un pulso vista completa en la muestra siguiente si
% L + 4*T1 < Ts): H(z) = Ky/(z - 1), con la entrada en mL por ventana.
% PID del firmware (integral por Euler hacia atras, Kd = 0):
%   C(z) = Kp + Ki*Ts*z/(z - 1),  L(z) = Ky*((Kp + Ki*Ts)*z - Kp)/(z - 1)^2
% Equivalente continuo para Routh y el LGR: planta Ky/s (caudal V/Ts),
% C(s) = (Kp + Ki/s)/Ts y el retardo de muestreo exp(-s*Ts/2) con Pade:
%   (Ts/4)s^3 + (1 - Ky*Kp/4)s^2 + (Ky/Ts)(Kp - Ki*Ts/4)s + Ky*Ki/Ts = 0
% Se analizan los valores del codigo, los de la prueba y los de diseno.
if correr.diseno
    fprintf('\n=== ANALISIS Y DISENO DEL CONTROLADOR (Ky = %.3f puntos/mL, Ts = %g s) ===\n', Ky, Ts);
    if L + 4*T1 >= Ts
        fprintf('  OJO: L + 4*T1 = %.0f s >= Ts: el modelo Ky/(z-1) subestima el retardo\n', L + 4*T1);
    end
    q_et = ET_nominal/86400;  if ~isnan(ET_med), q_et = ET_med/86400; end
    fprintf('Lazo abierto: polo en z = 1 (integrador); sin riego la ET (%.0f mL/dia) baja el indice %.1f puntos/dia,\n', ...
            86400*q_et, 86400*q_et*Ky);
    fprintf('  y saca la humedad de la banda de +-%g puntos en %.1f h: hace falta realimentacion con accion integral\n', ...
            espec.banda, espec.banda/(3600*q_et*Ky));

    % Routh con Pade y Jury, para el Ki del codigo y el de la prueba
    for Kix = unique([Ki_codigo Ki_prueba])
        [kmin, kmax] = routh_kp(Ky, Kix, Ts);
        fprintf('Ki = %g: Routh (Pade) estable para %.4f < Kp < %.2f; Jury (discreto exacto) para 0 < Kp < %.2f\n', ...
                Kix, kmin, kmax, (2 - Ky*Kix*Ts/2)/Ky);
    end
    col_r = routh_columna(Ky, Kp_prueba, Ki_prueba, Ts);
    fprintf('Primera columna de Routh con las ganancias de la prueba: %s -> %s\n', mat2str(col_r', 4), ...
            ifelse(all(col_r > 0), 'estable', 'INESTABLE'));

    % diseno: se conserva el Ki del codigo; si no hay Kp que cumpla, se reduce
    D_p = barrido_kp(Ky, Ki_prueba, Ts, espec);
    fprintf('Con el Ki de la prueba (%g): MF >= %g desde Kp = %.2f; MG >= %g dB con Ky x%g hasta Kp = %.2f; Mp minimo %.1f %%\n', ...
            Ki_prueba, espec.MF_min, D_p.kp_mf, espec.MG_min, espec.robustez_K, D_p.kp_rob, D_p.mp_min);
    Kid = Ki_codigo;
    for it = 1:6
        D_d = barrido_kp(Ky, Kid, Ts, espec);
        if ~isnan(D_d.kp_min), break; end
        Kid = Kid/2;
    end
    if isnan(D_d.kp_min)
        warning('Ningun Kp cumple E5 a E7 con este modelo'); Kpd = Kp_codigo;
    else
        Kpd = ceil(D_d.kp_min*10 - 1e-9)/10;
        if Kpd > D_d.kp_max, Kpd = D_d.kp_min; end
        fprintf('Con Ki = %g: Mp <= %g %% desde Kp = %.2f; ts <= %g h desde %.2f; robustez hasta %.2f -> se adopta Kp = %.2f\n', ...
                Kid, espec.Mp_max, D_d.kp_mp, espec.ts_max_h, D_d.kp_ts, D_d.kp_rob, Kpd);
    end
    G3 = struct('nom', {'Iniciales', 'Prueba', 'Diseno'}, 'Kp', {Kp_codigo, Kp_prueba, Kpd}, ...
                'Ki', {Ki_codigo, Ki_prueba, Kid});
    fprintf('\n%-28s %16s %16s %16s\n', '', 'Iniciales', 'Prueba', 'Diseno');
    for g = 1:3
        G3(g).m = metricas_lazo(Ky, G3(g).Kp, G3(g).Ki, Ts);
        G3(g).m05 = metricas_lazo(Ky/2, G3(g).Kp, G3(g).Ki, Ts);
        G3(g).m3 = metricas_lazo(Ky*espec.robustez_K, G3(g).Kp, G3(g).Ki, Ts);
    end
    imprimir_fila('Kp [mL/punto]', arrayfun(@(g) sprintf('%.3g', g.Kp), G3, 'UniformOutput', false));
    imprimir_fila('Ki [mL/(punto s)]', arrayfun(@(g) sprintf('%.3g', g.Ki), G3, 'UniformOutput', false));
    imprimir_fila('Ti = Kp/Ki', arrayfun(@(g) texto_tiempo(g.Kp/g.Ki), G3, 'UniformOutput', false));
    imprimir_fila('Polos en z', arrayfun(@(g) texto_polos(g.m.polos), G3, 'UniformOutput', false));
    imprimir_fila('zeta dominante', arrayfun(@(g) ifelse(isnan(g.m.zeta), 'reales', sprintf('%.2f', g.m.zeta)), G3, 'UniformOutput', false));
    imprimir_fila('Mp [%] (<= 5)', arrayfun(@(g) sprintf('%.1f', g.m.Mp), G3, 'UniformOutput', false));
    imprimir_fila('ts 2 % [h] (<= 6)', arrayfun(@(g) sprintf('%.1f', g.m.ts_h), G3, 'UniformOutput', false));
    imprimir_fila('wc [rad/s]', arrayfun(@(g) sprintf('%.2g', g.m.wc), G3, 'UniformOutput', false));
    imprimir_fila('MF [grados] (>= 45)', arrayfun(@(g) sprintf('%.1f', g.m.MF), G3, 'UniformOutput', false));
    imprimir_fila('MG [dB] (>= 6)', arrayfun(@(g) sprintf('%.1f', g.m.MG), G3, 'UniformOutput', false));
    imprimir_fila('Mp con Ky/2; x3 [%]', arrayfun(@(g) sprintf('%.1f; %.1f', g.m05.Mp, g.m3.Mp), G3, 'UniformOutput', false));
    imprimir_fila('MG con Ky/2; x3 [dB]', arrayfun(@(g) sprintf('%.1f; %.1f', g.m05.MG, g.m3.MG), G3, 'UniformOutput', false));
    imprimir_fila('wc*Ts', arrayfun(@(g) sprintf('%.3f', g.m.wc*Ts), G3, 'UniformOutput', false));
    % aproximacion sin Pade de los polos dominantes
    for g = 1:3
        fprintf('%s: wn = sqrt(Ky*Ki/Ts) = %.3g rad/s, zeta = (Kp/2)*sqrt(Ky/(Ki*Ts)) = %.2f\n', G3(g).nom, ...
                sqrt(Ky*G3(g).Ki/Ts), G3(g).Kp/2*sqrt(Ky/(G3(g).Ki*Ts)));
    end
    % error en estado estacionario
    beta = 2/86400^2;                          % ET que crece 2 mL/dia cada dia [mL/s^2]
    fprintf('Tipo 2: e_ss = 0 ante escalon y rampa de consigna y ante ET constante.\n');
    for g = 1:3
        fprintf('  %s: Ka = Ky*Ki/Ts = %.2g 1/s^2; ET en rampa de 2 mL/dia por dia -> e_ss = Ts*beta/Ki = %.4f puntos\n', ...
                G3(g).nom, Ky*G3(g).Ki/Ts, Ts*beta/G3(g).Ki);
    end
    gp = G3(2).m;
    ver = verif(ver, 'E5', 'ts del lazo lineal con las ganancias de la prueba (2 %)', sprintf('%.1f h', gp.ts_h), ...
                sprintf('<= %g h', espec.ts_max_h), gp.ts_h <= espec.ts_max_h);
    ver = verif(ver, 'E6', 'Mp del lazo lineal con las ganancias de la prueba', sprintf('%.1f %%', gp.Mp), ...
                sprintf('<= %g %%', espec.Mp_max), gp.Mp <= espec.Mp_max);
    ver = verif(ver, 'E7', 'Margenes con las ganancias de la prueba', sprintf('MG %.1f dB, MF %.1f grados', gp.MG, gp.MF), ...
                sprintf('>= %g dB y >= %g grados', espec.MG_min, espec.MF_min), gp.MG >= espec.MG_min && gp.MF >= espec.MF_min);
    gd = G3(3).m;
    ver = verif(ver, 'E7', 'Margenes con las ganancias de diseno', sprintf('MG %.1f dB, MF %.1f grados', gd.MG, gd.MF), ...
                sprintf('>= %g dB y >= %g grados', espec.MG_min, espec.MF_min), gd.MG >= espec.MG_min && gd.MF >= espec.MF_min);
    vinf.G3 = G3;

    if guardar_fig
        col = {[0.85 0.37 0.01], [0.11 0.62 0.47], [0.12 0.31 0.61]};
        figure('Color', 'w', 'Position', [50 50 1200 720]);
        % (a) LGR respecto a Kp con Ki fijo (Pade), en rad/h
        subplot(2,3,[1 4]); hold on;
        kps = [linspace(0, 3, 1500) linspace(3, 20, 400)];
        Kis = unique([Ki_codigo Ki_prueba Kid]);
        for Kix = Kis
            rr = zeros(3, numel(kps));
            for j = 1:numel(kps), rr(:, j) = raices_pade(Ky, kps(j), Kix, Ts); end
            plot(real(rr(:))*3600, imag(rr(:))*3600, '.', 'Color', [0.65 0.65 0.65], 'MarkerSize', 3);
            r0 = raices_pade(Ky, 0, Kix, Ts)*3600;
            plot(real(r0), imag(r0), 'kx');
        end
        for g = 1:3
            r = raices_pade(Ky, G3(g).Kp, G3(g).Ki, Ts)*3600;
            plot(real(r), imag(r), 's', 'Color', col{g}, 'MarkerFaceColor', col{g});
        end
        rr_d = [raices_pade(Ky, G3(2).Kp, G3(2).Ki, Ts); raices_pade(Ky, G3(3).Kp, G3(3).Ki, Ts)]*3600;
        rr_d = rr_d(abs(rr_d) < 10);
        if isempty(rr_d), wmax = 1; else, wmax = 1.3*max(abs(rr_d)); end
        zo = -log(espec.Mp_max/100)/sqrt(pi^2 + log(espec.Mp_max/100)^2);
        plot([0 -wmax*zo], [0 wmax*sqrt(1 - zo^2)], 'k:', [0 -wmax*zo], [0 -wmax*sqrt(1 - zo^2)], 'k:');
        xlim([-wmax 0.15*wmax]); ylim([-wmax wmax]); grid on;
        xlabel('Re(s) [rad/h]'); ylabel('Im(s) [rad/h]'); title('LGR respecto a Kp (Pade)');
        % (b) escalon del lazo discreto
        subplot(2,3,2); hold on;
        for g = 1:3
            y = G3(g).m.y;  k = 0:numel(y) - 1;
            stairs(k*Ts/3600, y, 'Color', col{g});
        end
        plot([0 48], [1 1]*(1 + espec.Mp_max/100), 'k--');
        xlim([0 48]); ylim([0 1.6]); grid on; xlabel('Tiempo [h]'); ylabel('Respuesta normalizada'); title('Escalon de consigna');
        % (c) Bode y (d) Nyquist
        for g = 1:3
            I = G3(g).m;
            subplot(2,3,3); semilogx(I.w, 20*log10(abs(I.Lw)), 'Color', col{g}); hold on;
            subplot(2,3,6); semilogx(I.w, I.fase, 'Color', col{g}); hold on;
            subplot(2,3,5); plot(real(I.Lw), imag(I.Lw), 'Color', col{g}); hold on;
            plot(real(I.Lw), -imag(I.Lw), '--', 'Color', col{g});
        end
        subplot(2,3,3); grid on; ylabel('|L| [dB]'); title('Bode'); plot(xlim, [0 0], 'k:');
        legend('Iniciales', 'Prueba', 'Diseno', 'Location', 'southwest');
        subplot(2,3,6); grid on; ylabel('Fase [grados]'); xlabel('Frecuencia [rad/s]'); plot(xlim, [-180 -180], 'k:');
        subplot(2,3,5); grid on; ang = linspace(0, 2*pi, 200);
        plot(cos(ang), sin(ang), 'k:', -1, 0, 'k+'); xlim([-2.5 0.6]); ylim([-1.6 1.6]);
        xlabel('Re'); ylabel('Im'); title('Nyquist');
        print(gcf, figs('fig-diseno-controlador.png'), '-dpng', '-r200');
    end
end

%% 7. Simulacion de 72 h con la logica del firmware
% Reproduce calcularPID() e iniciarDosisML() del .ino cada 10 min (banda muerta,
% integral condicional con reinicio, acumulacion, pulso minimo y maximo, tope
% diario, reserva y tabla de caudal) sobre la planta: integrador Ky, infiltracion
% de primer orden de 2 min, sensor de 1 min, ET con ciclo diario de +-50 %
% (maxima al mediodia; la simulacion empieza a medianoche) y ruido en cada
% lectura (cada 5 s). Todo-nada de referencia: con y <= r - 2 abre
% MAX_PULSO_S en cada ventana hasta que y >= r + 2.
if correr.simulacion
    if isempty(G3)
        G3 = struct('nom', {'Iniciales', 'Prueba', 'Diseno'}, 'Kp', {Kp_codigo, Kp_prueba, 1.0}, 'Ki', {Ki_codigo, Ki_prueba, 1e-5});
    end
    if isnan(ruido_sim), ruido_sim = sigma_y; end
    if isnan(ruido_sim), ruido_sim = 0.8; end
    base = struct('Ky', Ky, 'et_amp', 0.5, 'ruido', ruido_sim, 'y0', consigna - 5, 'sp', [0 consigna], ...
                  'T_h', 72, 'V0', 500, 'tau_inf', 120, 'tau_sen', 60, 'fw', fw, 'h0', 0);
    est = {'onoff', 'pid', 'pid', 'pid'};
    dbs = [HIST_TODO_NADA BANDA_MUERTA_ORIGINAL BANDA_MUERTA BANDA_MUERTA];  % iniciales con la version original
    nom = {'Todo-nada', 'Iniciales', 'Prueba', 'Diseno'};
    gk = [NaN NaN; G3(1).Kp G3(1).Ki; G3(2).Kp G3(2).Ki; G3(3).Kp G3(3).Ki];
    fprintf('\n=== SIMULACION DE 72 h (Ky = %.3f, ruido %.2f puntos, %d repeticiones) ===\n', Ky, ruido_sim, rep_sim);
    S = zeros(4, 8);   % dentro, e3, desv, rms, max, pulsos/dia, duracion, agua
    traza = cell(1, 4);
    for c = 1:4
        acc = zeros(rep_sim, 8);
        for k = 1:rep_sim
            p = base;  p.est = est{c};  p.Kp = gk(c,1);  p.Ki = gk(c,2);  p.ET = ET_sim;  p.tope = MAX_AGUA_DIA;  p.fw.db = dbs(c);
            rng(k);  Z = simular_fw(p);
            acc(k, :) = [Z.dentro Z.e3 Z.desv Z.rms Z.max Z.pdia Z.dur Z.agua];
            if k == 1, traza{c} = Z; end
        end
        S(c, :) = mean(acc, 1);
    end
    fila = {'Dentro de +-5 puntos [%]', 'Con |e| <= 3 puntos [%]', 'Desviacion media y - r', 'Error RMS [puntos]', ...
            'Maximo de y - r [puntos]', 'Pulsos por dia', 'Duracion media [s]', 'Agua [mL/dia]'};
    fprintf('Demanda de %g mL/dia, tope de %g mL/dia (firmware):\n', ET_sim, MAX_AGUA_DIA);
    fprintf('%-28s %10s %10s %10s %10s\n', '', nom{:});
    for f = 1:8, fprintf('%-28s %10.2f %10.2f %10.2f %10.2f\n', fila{f}, S(:, f)); end
    % demanda nominal de 50 mL/dia con el tope del firmware y con 150 mL
    for tope = [MAX_AGUA_DIA espec.agua_max]
        d50 = zeros(1, 4);
        for c = 1:4
            p = base;  p.est = est{c};  p.Kp = gk(c,1);  p.Ki = gk(c,2);  p.ET = ET_nominal;  p.tope = tope;  p.fw.db = dbs(c);
            rng(1);  Z = simular_fw(p);  d50(c) = Z.dentro;
        end
        fprintf('Demanda de %g mL/dia, tope de %g mL/dia: dentro de +-5 = %s %%\n', ET_nominal, tope, mat2str(round(d50*10)/10));
    end
    % escalon de consigna de 5 puntos (tope de 150 mL para ver solo el controlador)
    fprintf('Escalon %g -> %g (tope %g mL, %d repeticiones):\n', consigna - 5, consigna, espec.agua_max, rep_sim);
    E = zeros(3, 3);
    for c = 2:4
        acc = zeros(rep_sim, 3);
        for k = 1:rep_sim
            p = base;  p.est = 'pid';  p.Kp = gk(c,1);  p.Ki = gk(c,2);  p.ET = ET_sim;  p.tope = espec.agua_max;  p.fw.db = dbs(c);
            p.sp = [0 consigna - 5; 36 consigna];  p.T_h = 60;
            rng(k);  Z = simular_fw(p);
            [mp_, ts_] = escalon_sim(Z, 36, consigna, espec.ts_banda);
            acc(k, :) = [ts_ mp_ 100*mp_/5];
        end
        E(c-1, :) = mean(acc, 1);
        fprintf('  %-10s ts(+-%g) = %.2f h, sobrepaso %.2f puntos (%.0f %% del escalon)\n', nom{c}, espec.ts_banda, E(c-1, :));
    end
    vinf.sim = S;  vinf.sim_esc = E;
    pm = Ky*fQ(500)*MIN_PULSO_S;               % un pulso minimo con 500 mL en el tanque [puntos]
    ver = verif(ver, 'E6', 'Sobrepaso del escalon simulado, ganancias de la prueba', sprintf('%.2f puntos', E(2,2)), ...
                sprintf('<= %.1f puntos (un pulso minimo)', max(0.25, pm)), E(2,2) <= max(0.25, pm));
    if guardar_fig
        figure('Color', 'w', 'Position', [100 100 800 560]); hold on;
        colr = {[0.85 0.37 0.01], [0.5 0.5 0.5], [0.11 0.62 0.47], [0.12 0.31 0.61]};
        for c = [1 3 4]
            Z = traza{c};  n = floor(numel(Z.y)/12)*12;
            plot(mean(reshape(Z.t(1:n), 12, []), 1), mean(reshape(Z.y(1:n), 12, []), 1), 'Color', colr{c});
        end
        plot([0 72], [1 1]*consigna, 'k', [0 72], [1 1]*(consigna - 5), 'k--', [0 72], [1 1]*(consigna + 5), 'k--');
        grid on; xlim([0 72]); ylim([consigna - 8, consigna + 14]); xlabel('Tiempo [h]'); ylabel('Indice de humedad [puntos]');
        legend('Todo-nada', 'PID, prueba', 'PID, diseno', 'Consigna', 'Banda +-5', 'Location', 'north', 'Orientation', 'horizontal');
        print(gcf, figs('fig-simulacion-72h.png'), '-dpng', '-r200');
    end
end

%% 8. Desempeno en la operacion continua (P3, P2/P4, P5, P6)
if correr.desempeno
    if isempty(R), error('La parte 8 necesita el registro (parte 2)'); end
    ma = media_movil(R, t_filtro);
    M = metricas_reg(R, ma, espec);
    Cn = continuidad(R, espec.hueco_max);
    dias = (R.t(end) - R.t(1));
    fprintf('\n=== OPERACION CONTINUA (P3) ===\n');
    fprintf('Duracion %.1f h; tramo continuo mas largo %.1f h (sin huecos de mas de %g min ni reinicios); mayor hueco %.1f min (%s)\n', ...
            24*dias, Cn.horas, espec.hueco_max, Cn.hueco_max, datestr(Cn.t_hueco, 'dd/mm HH:MM'));
    fprintf('Dentro de +-%g puntos: %.1f %% de todo el registro (E3 pide >= %g %%)\n', espec.banda, M.dentro_total, espec.dentro_min);
    fprintf('  desde la primera entrada a la banda (a las %.1f h; arranco %.1f puntos %s): %.1f %%\n', ...
            M.t_entrada, abs(M.e_ini), ifelse(M.e_ini < 0, 'por debajo', 'por encima'), M.dentro);
    fprintf('|e| <= %g puntos: %.1f %%; desviacion media y - r = %.2f, RMS %.2f, maximo de y - r %.2f puntos\n', ...
            espec.e_lim, M.e3, M.desv, M.rms, M.max);
    Vp = PUL.V_real;  Vp(isnan(Vp)) = PUL.V_est(isnan(Vp));
    np = numel(PUL.t_ini);
    fprintf('Pulsos: %.1f por dia, duracion media %.2f s (maxima %.2f s), %.1f mL estimados en promedio\n', ...
            np/dias, mean(PUL.dur), max([PUL.dur; 0]), mean(PUL.V_est));
    fprintf('Agua: %.1f mL/dia segun los pulsos (estimado del ESP32: %.1f mL/dia)\n', sum(Vp)/dias, sum(PUL.V_est)/dias);
    vinf.P3 = M;  vinf.P3.pdia = np/dias;  vinf.P3.dur = mean(PUL.dur);  vinf.P3.agua = sum(Vp)/dias;  vinf.P3.horas = 24*dias;
    vinf.P3.agua_est = sum(PUL.V_est)/dias;  vinf.Cn = Cn;

    % P6: temporizacion
    mismo = diff(R.seg) == 0;
    dms = diff(R.ms)/1000;  dms = dms(mismo);
    largos = dms > 2*T_TELEMETRIA;           % huecos del registro (se cuentan aparte)
    fprintf('\nP6: telemetria cada %.3f +- %.3f s (maximo %.2f s sin contar %d huecos de mas de 2 periodos; mayor hueco %.0f s)\n', ...
            mean(dms(~largos)), std(dms(~largos)), max(dms(~largos)), sum(largos), max(dms));
    dms = dms(~largos);
    kp = find(strcmp(PUL.origen, 'pulso_PID'));
    Tpid = [];
    for j = 2:numel(kp)
        a = kp(j-1);  b = kp(j);
        if PUL.seg(a) ~= PUL.seg(b), continue; end
        d = (PUL.ms_ini(b) - PUL.ms_ini(a))/1000;
        n = round(d/Ts);
        if n >= 1, Tpid(end+1) = d/n; end %#ok<SAGROW>
    end
    if ~isempty(Tpid)
        fprintf('Periodo del PID (intervalos entre pulsos / numero de ventanas): %.1f +- %.1f s (nominal %g s)\n', mean(Tpid), std(Tpid), Ts);
    end
    if isempty(Tpid), tp_ = [NaN NaN]; else, tp_ = [mean(Tpid) std(Tpid)]; end
    vinf.P6 = [mean(dms) std(dms) max(dms) tp_];

    % P5: protecciones vistas en el registro
    fprintf('\nP5 (registro): pulso mas largo %.2f s y %.1f mL estimados', max([PUL.dur; 0]), max([PUL.V_est; 0]));
    if any(~isnan(PUL.V_real)), fprintf('; mayor volumen real %.1f mL', max(PUL.V_real)); end
    fprintf('\n');
    tipos = {'RIEGO_BLOQUEADO', 'AUTO_OFF', 'AUTO_BLOQUEADO', 'DOSIS_OMITIDA', 'SERVO_ERROR', 'COMANDO_RECHAZADO'};
    for j = 1:numel(tipos)
        m = strcmp(EV.tipo, tipos{j});
        if any(m)
            [u, ~, iu] = unique(EV.detalle(m));
            for q = 1:numel(u), fprintf('  %s (%s): %d\n', tipos{j}, u{q}, sum(iu == q)); end
        end
    end
    con_bajo = 0;
    for j = 1:np
        i = find(R.t <= PUL.t_ini(j), 1, 'last');
        if ~isempty(i) && R.tanque_bajo(i) == 1, con_bajo = con_bajo + 1; end
    end
    fprintf('Pulsos que empezaron con el tanque en la reserva: %d (deben ser 0)\n', con_bajo);
    fprintf('Tiempo con el tanque en la reserva: %.1f min; con el sensor de humedad en falla: %.1f min; con el ultrasonido en falla: %.1f min\n', ...
            sum(R.dt(R.tanque_bajo == 1))/60, sum(R.dt(R.fallo_h == 1))/60, sum(R.dt(R.fallo_us == 1))/60);
    % agua por periodo de 24 h del firmware (desde cada arranque)
    agua_dia = agua_por_dia_fw(R, PUL);
    fprintf('Agua estimada por periodo de 24 h del firmware: maximo %.1f mL (tope %g mL)\n', max([agua_dia 0]), MAX_AGUA_DIA);
    ver = verif(ver, 'E8', 'Apertura automatica mas larga (registro)', sprintf('%.2f s, %.1f mL estimados', max([PUL.dur; 0]), max([PUL.V_est; 0])), ...
                sprintf('<= %g s y <= %g mL', MAX_PULSO_S, MAX_DOSIS_ML), max([PUL.dur; 0]) <= MAX_PULSO_S + 0.05 && max([PUL.V_est; 0]) <= MAX_DOSIS_ML + 0.05);
    if any(~isnan(PUL.V_real))
        ver = verif(ver, 'E8', 'Mayor volumen real por apertura (caida del tanque)', sprintf('%.1f mL', max(PUL.V_real)), ...
                    sprintf('<= %g mL', espec.V_max), max(PUL.V_real) <= espec.V_max);
    end
    ver = verif(ver, 'E8', 'Pulsos con el tanque en la reserva', sprintf('%d', con_bajo), '0', con_bajo == 0);
    ver = verif(ver, 'E8', 'Agua por periodo de 24 h del firmware', sprintf('%.1f mL', max([agua_dia 0])), ...
                sprintf('<= %g mL', MAX_AGUA_DIA), max([agua_dia 0]) <= MAX_AGUA_DIA + 0.5);

    % P2 y P4: cambios de consigna
    st = escalones_reg(R, ma, espec.ts_banda);
    for j = 1:numel(st)
        fprintf('Escalon de consigna %g -> %g (%s): ts(+-%g) = %.2f h, sobrepaso %.2f puntos (%.0f %% del escalon)\n', ...
                st(j).sp0, st(j).sp1, datestr(st(j).t, 'dd/mm HH:MM'), espec.ts_banda, st(j).ts, st(j).mp, 100*st(j).mp/abs(st(j).sp1 - st(j).sp0));
    end
    vinf.P4 = st;
    hay_sp = any(strcmp(EV.tipo, 'SETPOINT'));
    ver = verif(ver, 'E2', 'Consigna cambiada sin reprogramar (comando sp)', ifelse(hay_sp, 'si (evento SETPOINT)', 'no hay cambio en el registro'), ...
                'evento SETPOINT y el lazo la sigue', ifelse(hay_sp, ~isempty(st), NaN));
    ver = verif(ver, 'E3', 'Dentro de +-5 puntos (todo el tiempo de prueba)', sprintf('%.1f %% en %.1f h', M.dentro_total, 24*dias), ...
                sprintf('>= %g %%', espec.dentro_min), M.dentro_total >= espec.dentro_min);
    ver = verif(ver, 'E4', 'Desviacion media en regimen permanente (prototipo)', sprintf('%.2f puntos (|e| <= 3: %.1f %%)', M.desv, M.e3), ...
                sprintf('|e| <= %g puntos', espec.e_lim), abs(M.desv) <= espec.e_lim);
    if ~isempty(st)
        sube = find([st.sp1] > [st.sp0], 1);
        if isempty(sube), sube = 1; end
        pm = Ky*fQ(500)*MIN_PULSO_S;
        ver = verif(ver, 'E5', 'ts del escalon de consigna (P4, +-3 puntos, filtrada)', sprintf('%.2f h', st(sube).ts), ...
                    sprintf('<= %g h', espec.ts_max_h), st(sube).ts <= espec.ts_max_h);
        lim6 = max(0.05*abs(st(sube).sp1 - st(sube).sp0), pm);
        ver = verif(ver, 'E6', 'Sobrepaso del escalon de consigna (P4)', sprintf('%.2f puntos', st(sube).mp), ...
                    sprintf('<= %.2f puntos', lim6), st(sube).mp <= lim6);
    end
    ver = verif(ver, 'E9', 'Registro continuo (tramo mas largo)', sprintf('%.1f h; mayor hueco %.1f min', Cn.horas, Cn.hueco_max), ...
                sprintf('>= %g h', espec.horas_min), Cn.horas >= espec.horas_min);
    ver = verif(ver, 'E10', 'Periodo de la telemetria', sprintf('%.3f +- %.3f s', mean(dms), std(dms)), ...
                sprintf('%g s +- %g %%', T_TELEMETRIA, 100*espec.tol_periodo), abs(mean(dms) - T_TELEMETRIA) <= espec.tol_periodo*T_TELEMETRIA);
    if ~isempty(Tpid)
        ver = verif(ver, 'E10', 'Periodo del PID', sprintf('%.1f +- %.1f s', mean(Tpid), std(Tpid)), ...
                    sprintf('%g s +- %g %%', Ts, 100*espec.tol_periodo), abs(mean(Tpid) - Ts) <= espec.tol_periodo*Ts);
    end
    % energia: el servo se mueve 85 grados en cada orden
    ns = sum(strcmp(EV.tipo, 'SERVO_ORDEN'));
    t_mov = ns*85/60*t_servo_60;
    T = sum(R.dt);
    E_dia = V_alim*(I_base*T + I_servo_rep*(T - t_mov) + I_servo_mov*t_mov)/3600*86400/T;
    fprintf('Energia estimada: %.1f Wh/dia (%.0f movimientos del servo por dia; corrientes de la seccion 0)\n', E_dia, ns/dias);
    vinf.energia = E_dia;
    ver = verif(ver, 'E11', 'Consumo de agua', sprintf('%.1f mL/dia', sum(Vp)/dias), sprintf('<= %g mL/dia', espec.agua_max), ...
                sum(Vp)/dias <= espec.agua_max);
    ver = verif(ver, 'E11', 'Energia (estimada con las corrientes de la seccion 0)', sprintf('%.1f Wh/dia', E_dia), ...
                sprintf('<= %g Wh/dia', espec.energia_max), E_dia <= espec.energia_max);
    % corrida con todo-nada (si existe)
    if ~isempty(arch.onoff)
        [Ro, ~, ~] = leer_registro(carpeta, arch.onoff);
        Mo = metricas_reg(Ro, media_movil(Ro, t_filtro), espec);
        fprintf('\nTodo-nada (%s): dentro %.1f %%, |e| <= 3 %.1f %%, desviacion %.2f, RMS %.2f, maximo %.2f\n', ...
                arch.onoff{1}, Mo.dentro_total, Mo.e3, Mo.desv, Mo.rms, Mo.max);
        vinf.onoff = Mo;
    end
    if guardar_fig
        figure('Color', 'w', 'Position', [100 100 800 760]);
        hh = (R.t - R.t(1))*24;
        ip = 1:max(1, floor(numel(hh)/20000)):numel(hh);
        subplot(4,1,[1 2]);
        plot(hh(ip), R.y(ip), 'Color', [0.7 0.7 0.7]); hold on;
        plot(hh(ip), ma(ip), 'b', hh(ip), R.sp(ip), 'k', hh(ip), R.sp(ip) + espec.banda, 'k--', hh(ip), R.sp(ip) - espec.banda, 'k--');
        grid on; ylabel('Indice [puntos]'); xlim([0 hh(end)]);
        ylim([min(R.sp) - 9, max(R.sp) + 14]);
        legend('Medida', 'Media movil 5 min', 'Consigna', 'Banda +-5', 'Location', 'north', 'Orientation', 'horizontal');
        subplot(4,1,3);
        stem((PUL.t_ini - R.t(1))*24, Vp, 'b', 'Marker', 'none'); grid on; ylabel('Pulso [mL]');
        xlim([0 hh(end)]);
        subplot(4,1,4);
        plot(hh(ip), R.Vt(ip), 'k'); grid on; ylabel('Tanque [mL]'); xlabel('Tiempo [h]'); xlim([0 hh(end)]);
        print(gcf, figs('fig-registro-pid.png'), '-dpng', '-r300');
    end
end

%% 9. Senales y tendencias
if correr.senales
    if isempty(R), error('La parte 9 necesita el registro (parte 2)'); end
    fprintf('\n=== SENALES Y TENDENCIAS ===\n');
    dts = median(R.dt(R.dt > 0));
    x = rellenar(R.y);
    ma = media_movil(R, t_filtro);
    af = exp(-dts/t_filtro);
    pb = filter(1 - af, [1 -af], x, af*x(1));
    fprintf('Filtros: media movil de %.0f s (%d muestras) y primer orden con Tf = %g s (alfa = %.4f, corte %.2f ciclos/h)\n', ...
            t_filtro, round(t_filtro/dts), t_filtro, af, 3600/(2*pi*t_filtro));
    TS = tramos_sin_riego(R, PUL, 600, 1800);
    r1 = residuos_tramos(R.t, x, TS, 1800);
    r2 = residuos_tramos(R.t, ma, TS, 1800);
    r3 = residuos_tramos(R.t, pb, TS, 1800);
    if ~isempty(r1)
        fprintf('Ruido (residuo de rectas de 30 min en %d tramos sin riego): %.3f crudo, %.3f media movil, %.3f primer orden [puntos]\n', ...
                numel(TS.ini), std(r1), std(r2), std(r3));
        vinf.ruido = [std(r1) std(r2) std(r3)];
    end
    % espectros: agua en bloques de 3 h y humedad en promedios de 1 min
    dias = R.t(end) - R.t(1);
    Vp = PUL.V_real;  Vp(isnan(Vp)) = PUL.V_est(isnan(Vp));
    hb = 3;  nb = ceil(dias*24/hb);
    ib = min(floor((PUL.t_ini - R.t(1))*24/hb) + 1, nb);
    agua_b = accumarray(ib(ib >= 1), Vp(ib >= 1), [nb 1]);
    [fa, Pa] = espectro(agua_b, hb/24);
    tg = (R.t(1):60/86400:R.t(end))';
    [tu, iu] = unique(R.t);
    yu = x(iu);
    [fh, Ph] = espectro(interp1(tu, yu, tg), 60/86400);
    [pca, pwa] = fraccion_diaria(fa, Pa);
    [pch, pwh] = fraccion_diaria(fh, Ph);
    fprintf('Resolucion %.2f ciclos/dia. Varianza entre 0.75 y 1.25 ciclos/dia: agua %.1f %% (ruido blanco %.1f %%), humedad %.1f %% (%.1f %%)\n', ...
            1/dias, pca, pwa, pch, pwh);
    vinf.espectro = [pca pwa pch pwh];
    % perfil horario del riego
    hd = floor(mod(PUL.t_ini, 1)*24);
    agua_h = accumarray(hd + 1, Vp, [24 1])/dias;
    p618 = 100*sum(agua_h(7:18))/max(sum(agua_h), eps);
    fprintf('Riego entre las 6 y las 18 h: %.0f %% del agua\n', p618);
    vinf.p618 = p618;
    % tendencia del consumo por ventanas de 24 h
    if exist('ETd', 'var') && size(ETd, 1) >= 3
        pg = polyfit(ETd(:,1) - ETd(1,1), ETd(:,4), 1);
        fprintf('Tendencia del consumo: %+.1f mL/dia por dia (%d ventanas)\n', pg(1), size(ETd, 1));
        vinf.tendencia = pg(1);
    end
    if guardar_fig
        figure('Color', 'w', 'Position', [100 100 800 560]);
        subplot(2,1,1); plot(fa, Pa/max(Pa), 'b'); hold on; plot([1 1], [0 1], 'k:');
        xlim([0 4]); grid on; ylabel('Agua (bloques de 3 h)');
        subplot(2,1,2); plot(fh, Ph/max(Ph), 'b'); hold on; plot([1 1], [0 1], 'k:');
        xlim([0 4]); grid on; xlabel('Frecuencia [ciclos/dia]'); ylabel('Humedad');
        print(gcf, figs('fig-espectros.png'), '-dpng', '-r300');
        figure('Color', 'w', 'Position', [100 100 800 560]);
        bar(0:23, agua_h, 'b'); grid on; xlim([-0.5 23.5]);
        xlabel('Hora del dia'); ylabel('Agua de riego [mL/dia]');
        print(gcf, figs('fig-perfil-diario.png'), '-dpng', '-r300');
    end
end

%% 10. Cambio de la planta con el crecimiento
if correr.crecimiento
    fprintf('\n=== CRECIMIENTO ===\n');
    opc = optimset('MaxFunEvals', 5000, 'MaxIter', 5000, 'TolX', 1e-6, 'TolFun', 1e-10, 'Display', 'off');
    for s = 1:size(sesiones, 1)
        lista = sesiones{s, 2};  if isempty(lista), lista = arch.registro; end
        [Rs, EVs, Gs] = leer_registro(carpeta, lista);
        if ~isempty(sesiones{s, 3})
            [Rs, EVs, Gs] = recortar(Rs, EVs, Gs, fecha_texto(sesiones{s, 3}{1}), fecha_texto(sesiones{s, 3}{2}));
        end
        Ps = pulsos(Rs, EVs, fQ);
        sel = aislados(Ps, 1200, 1800, 'pulso_PID');
        tg = (-1200:5:1800)';
        [Ys, ~, sel] = respuestas(Rs, Ps, sel, tg);
        Kys = NaN;
        if numel(sel) >= 4
            Fs = ajustar_pulso(tg, mean(Ys, 2), opc);
            Kys = Fs.p2(1);
        end
        Vs = Ps.V_real;  Vs(isnan(Vs)) = Ps.V_est(isnan(Vs));
        ds = Rs.t(end) - Rs.t(1);
        mas = media_movil(Rs, t_filtro);
        ETs = (sum(Vs) - (mas(end) - mas(1))/ifelse(isnan(Kys), Ky, Kys))/ds;
        fprintf('%s (%s a %s): ET %.1f mL/dia, Ky %.3f puntos/mL (%d pulsos aislados)\n', sesiones{s, 1}, ...
                datestr(Rs.t(1), 'dd/mm HH:MM'), datestr(Rs.t(end), 'dd/mm HH:MM'), ETs, Kys, numel(sel));
    end
    for j = 1:size(planta, 1)
        fprintf('Planta el %s: %g cm, %g hojas\n', planta{j, :});
    end
end

%% 11. Verificacion de las especificaciones y valores para el informe
imprimir_verificacion(ver, fullfile(carpeta, 'verificacion'));
fprintf('\n=== VALORES PARA EL INFORME (reemplazan los \\pend) ===\n');
if isfield(vinf, 'valvula'), fprintf('Sec. V-C (valvula): %s\n', vinf.valvula); end
if isfield(vinf, 'V_real'), fprintf('Sec. V-C (volumen real de los pulsos): %s\n', vinf.V_real); end
if isfield(vinf, 'caida'), fprintf('Sec. V-C y VI-C (agua por caida del tanque): %s\n', vinf.caida); end
if isfield(vinf, 'sigma'), fprintf('Sec. V-A y Tabla VIII (E1): %s; U = %.2f puntos (k = 2)\n', vinf.sigma, vinf.U); end
if isfield(vinf, 'ident')
    F = vinf.ident;
    fprintf('Sec. III-B y Tabla II: %d pulsos; 1.a mitad (%d): M1 Ky %.3f L %.0f s, M2 Ky %.3f L %.0f s T1 %.0f s; 2.a mitad (%d): M2 Ky %.3f; FIT de validacion %.1f %%\n', ...
            F{1}.n, F{2}.n, F{2}.p1(1), F{2}.p1(2), F{2}.p2(1), F{2}.p2(2), F{2}.p2(3), F{3}.n, F{3}.p2(1), vinf.fit_val);
end
if ~isnan(ET_med), fprintf('Sec. III-C: ET = %.1f +- %.1f mL/dia', ET_med, u_ET); end
if isfield(vinf, 'secado'), fprintf('; secado %.3f puntos/h de dia y %.3f de noche', vinf.secado); end
fprintf('\n');
if isfield(vinf, 'P3')
    P3 = vinf.P3;
    fprintf('Sec. VI-C y Tabla VII: %.1f h; dentro %.1f %% (desde la entrada %.1f %%); |e|<=3 %.1f %%; desviacion %.2f; RMS %.2f; maximo %.2f;\n', ...
            P3.horas, P3.dentro_total, P3.dentro, P3.e3, P3.desv, P3.rms, P3.max);
    fprintf('  %.1f pulsos/dia, %.2f s en promedio, %.1f mL/dia (estimado del ESP32 %.1f)\n', P3.pdia, P3.dur, P3.agua, P3.agua_est);
end
if isfield(vinf, 'P6'), fprintf('Sec. VI-A (P6): telemetria %.3f +- %.3f s (maximo %.2f s); PID %.1f +- %.1f s\n', vinf.P6); end
if isfield(vinf, 'P4') && ~isempty(vinf.P4)
    fprintf('Sec. VI-B (P4): %g -> %g, ts(+-3) = %.2f h, sobrepaso %.2f puntos\n', vinf.P4(1).sp0, vinf.P4(1).sp1, vinf.P4(1).ts, vinf.P4(1).mp);
end
if isfield(vinf, 'energia'), fprintf('Sec. VI-C: energia estimada %.1f Wh/dia (medir las corrientes)\n', vinf.energia); end
if isfield(vinf, 'ruido'), fprintf('Sec. VII-A: ruido %.3f crudo, %.3f media movil, %.3f primer orden\n', vinf.ruido); end
if isfield(vinf, 'espectro'), fprintf('Sec. VII-B: agua %.1f %% (blanco %.1f %%), humedad %.1f %% (blanco %.1f %%)\n', vinf.espectro); end
if isfield(vinf, 'p618'), fprintf('Sec. VII-C: %.0f %% del agua entre las 6 y las 18 h', vinf.p618); end
if isfield(vinf, 'tendencia'), fprintf('; tendencia %+.1f mL/dia por dia', vinf.tendencia); end
fprintf('\n');
if guardar_fig
    fprintf('Figuras en %s: copiar fig-ident, fig-secado, fig-registro-pid, fig-espectros y fig-perfil-diario a figuras/ del informe\n', carpeta_fig);
end

%% ======================= Funciones locales =======================

function [R, EV, GAN] = leer_registro(carpeta, lista)
% Lee uno o varios TXT de registro_invernadero_MATLAB_CORREGIDO.m (29 columnas
% separadas por ;). Devuelve:
%   R   filas DATA (una por telemetria, cada 5 s), con el tiempo del PC (datenum)
%   EV  eventos del ESP32 (tipo, valor, detalle y millis)
%   GAN ganancias reportadas por el comando "estado" (#Kp Ki Kd: ...)
F = {};  E = cell(0, 5);  G = cell(0, 2);
for a = 1:numel(lista)
    archivo = fullfile(carpeta, lista{a});
    if ~exist(archivo, 'file'), error('No se encontro %s', archivo); end
    txt = fileread(archivo);
    lin = regexp(txt, '\r?\n', 'split')';
    lin = lin(~cellfun('isempty', lin));
    tipo = regexprep(lin, '^[^;]*;([^;]*);.*$', '$1');   % segunda columna
    % filas DATA: fecha y los 25 campos del ESP32 (columnas 3 a 27)
    d = lin(strcmp(tipo, 'DATA'));
    tk = regexp(d, '^([^;]*);DATA;((?:[^;]*;){24}[^;]*)', 'tokens', 'once');
    tk = tk(~cellfun('isempty', tk));
    if ~isempty(tk)
        fe = cellfun(@(c) c{1}, tk, 'UniformOutput', false);
        ca = cellfun(@(c) c{2}, tk, 'UniformOutput', false);
        F{end+1} = [fecha_a_num(fe) campos_data(ca)]; %#ok<AGROW>
    end
    % eventos: millis en la columna 3 y "TIPO | VALOR | DETALLE" en la 28
    e = lin(strcmp(tipo, 'EVENTO'));
    tk = regexp(e, '^([^;]*);EVENTO;([^;]*);(?:[^;]*;){24}([^;]*);', 'tokens', 'once');
    tk = tk(~cellfun('isempty', tk));
    for j = 1:numel(tk)
        p = strtrim(strsplit(tk{j}{3}, '|'));
        if numel(p) < 2, p{2} = ''; end
        if numel(p) < 3, p{3} = ''; end
        E(end+1, :) = {fecha_a_num(tk{j}(1)), str2double(tk{j}{2}), p{1}, p{2}, strjoin(p(3:end), ' | ')}; %#ok<AGROW>
    end
    % mensajes del comando estado con las ganancias
    m = lin(strcmp(tipo, 'MENSAJE'));
    tk = regexp(m, '^([^;]*);.*#Kp Ki Kd:\s*([-+.0-9eE]+)\|\s*([-+.0-9eE]+)\|\s*([-+.0-9eE]+)', 'tokens', 'once');
    tk = tk(~cellfun('isempty', tk));
    for j = 1:numel(tk)
        G(end+1, :) = {fecha_a_num(tk{j}(1)), reshape(str2double(tk{j}(2:4)), 1, 3)}; %#ok<AGROW>
    end
end
if isempty(F), error('Los archivos no tienen filas DATA'); end
D = vertcat(F{:});
D = D(~isnan(D(:,1)), :);
[~, o] = sort(D(:,1));  D = D(o, :);
nom = {'t', 'ms', 'auto', 'adc', 'desv', 'y', 'sp', 'e', 'P', 'I', 'D', 'u', 'servo', 'abierto', ...
       'us_crudo', 'us_corr', 'h', 'Vt', 'Q', 'ult_pulso', 'ult_dosis', 'agua_tot', 'pulso', ...
       'fallo_h', 'fallo_us', 'tanque_bajo'};
R = struct();
for j = 1:numel(nom), R.(nom{j}) = D(:, j); end
R.y(R.fallo_h == 1) = NaN;             % el firmware repite el ultimo valor valido en la telemetria
R.Vt(R.fallo_us == 1) = NaN;
R.seg = cumsum([1; diff(R.ms) < 0]);   % millis se devuelve: el ESP32 se reinicio
dt = diff(R.t)*86400;
R.dt = [min(dt, 15); median(dt)];      % tiempo que representa cada fila (los huecos no cuentan)
EV = struct('t', zeros(0,1), 'ms', zeros(0,1), 'seg', zeros(0,1));
EV.tipo = {};  EV.valor = {};  EV.detalle = {};
if ~isempty(E)
    [~, o] = sort(cell2mat(E(:,1)));  E = E(o, :);
    EV.t = cell2mat(E(:,1));  EV.ms = cell2mat(E(:,2));
    EV.tipo = E(:,3);  EV.valor = E(:,4);  EV.detalle = E(:,5);
    k = indice_previo(R.t, EV.t);
    EV.seg = ones(size(EV.t));
    for j = 1:numel(k)
        if k(j) > 0
            EV.seg(j) = R.seg(k(j)) + (EV.ms(j) < R.ms(k(j)) - 1000);
        end
    end
end
GAN = struct('t', zeros(0,1), 'K', zeros(0,3));
if ~isempty(G)
    GAN.t = cell2mat(G(:,1));  GAN.K = vertcat(G{:,2});
end
end

function V = campos_data(ca)
% Convierte los 25 campos de texto de cada fila DATA en numeros
% (AUTO = 1, MANUAL = 0, ABIERTO_ORDENADO = 1, CERRADO_ORDENADO = 0, NA = NaN)
ca = strrep(ca, 'CERRADO_ORDENADO', '0');  ca = strrep(ca, 'ABIERTO_ORDENADO', '1');
ca = strrep(ca, 'MANUAL', '0');  ca = strrep(ca, 'AUTO', '1');  ca = strrep(ca, 'NA', 'NaN');
ca = strrep(ca, ';;', ';NaN;');  ca = strrep(ca, ';;', ';NaN;');
ca = regexprep(ca, ';$', ';NaN');
s = strjoin(ca(:)', char(10));
s(s == ';') = ' ';
v = sscanf(s, '%f');
n = numel(ca);
if numel(v) == 25*n
    V = reshape(v, 25, n)';
else                                   % alguna fila con texto raro: campo por campo
    V = nan(n, 25);
    for j = 1:n
        p = str2double(strsplit(ca{j}, ';'));
        if numel(p) == 25, V(j, :) = p; end
    end
end
end

function t = fecha_a_num(col)
% "2026-12-21 13:00:06.035" (o con T, o sin milisegundos) a datenum
if ischar(col), col = cellstr(col); end
t = nan(numel(col), 1);
c = char(col);
if size(c, 2) < 19, return; end
ok = c(:,5) == '-' & c(:,8) == '-' & c(:,14) == ':' & c(:,17) == ':';
v = double(c(ok, 1:19)) - 48;
t(ok) = datenum(v(:,1)*1000 + v(:,2)*100 + v(:,3)*10 + v(:,4), v(:,6)*10 + v(:,7), ...
                v(:,9)*10 + v(:,10), v(:,12)*10 + v(:,13), v(:,15)*10 + v(:,16), v(:,18)*10 + v(:,19));
if size(c, 2) >= 23
    mm = ok & c(:,20) == '.';
    w = double(c(mm, 21:23)) - 48;
    t(mm) = t(mm) + (w*[100; 10; 1])/86400e3;
end
end

function t = fecha_texto(s)
% 'yyyy-mm-dd HH:MM' o 'yyyy-mm-dd' a datenum
if numel(s) >= 16, t = datenum(s(1:16), 'yyyy-mm-dd HH:MM'); else, t = datenum(s, 'yyyy-mm-dd'); end
end

function k = indice_previo(t, tq)
% Indice de la ultima fila de t (ordenado) con t <= tq; 0 si no hay
n = numel(t);
[~, o] = sort([t(:); tq(:)]);
esref = o <= n;
c = cumsum(esref);
k = zeros(numel(tq), 1);
k(o(~esref) - n) = c(~esref);
end

function [R, EV, GAN] = recortar(R, EV, GAN, t1, t2)
% Deja solo lo que esta entre t1 y t2
R = filtrar(R, R.t >= t1 & R.t <= t2);
if isempty(R.t), error('No hay datos entre %s y %s', datestr(t1), datestr(t2)); end
EV = filtrar(EV, EV.t >= t1 & EV.t <= t2);
GAN = filtrar(GAN, GAN.t >= t1 & GAN.t <= t2);
end

function S = filtrar(S, m)
f = fieldnames(S);
n = numel(m);
for j = 1:numel(f)
    if size(S.(f{j}), 1) == n, S.(f{j}) = S.(f{j})(m, :); end
end
end

function PUL = pulsos(R, EV, fQ)
% Aperturas de la valvula a partir de los eventos SERVO_ORDEN (0 = abrir, 85 =
% cerrar) y PULSO_FIN (duracion y dosis estimada por el ESP32). Volumen real:
% caida del nivel del tanque (mediana de 2 min antes de abrir menos mediana de
% 20 s a 2 min 20 s despues de cerrar); NaN si se relleno el tanque.
PUL = struct('t_ini', zeros(0,1), 't_fin', zeros(0,1), 'ms_ini', zeros(0,1), 'seg', zeros(0,1), ...
             'dur', zeros(0,1), 'V_est', zeros(0,1), 'V_real', zeros(0,1));
PUL.origen = cell(0, 1);
if isempty(EV.t), return; end
so = strcmp(EV.tipo, 'SERVO_ORDEN');
ab = find(so & strcmp(EV.valor, '0'));
ce = find(so & strcmp(EV.valor, '85'));
pf = find(strcmp(EV.tipo, 'PULSO_FIN'));
for a = ab'
    c = ce(find(ce > a, 1));
    if isempty(c) || EV.seg(c) ~= EV.seg(a), continue; end
    dur = (EV.ms(c) - EV.ms(a))/1000;
    f = pf(find(pf > c, 1));
    Ve = NaN;
    if ~isempty(f) && (EV.t(f) - EV.t(c))*86400 < 2
        q = regexp(EV.detalle{f}, 't=([-.0-9]+)s.*mL=([-.0-9]+)', 'tokens', 'once');
        if ~isempty(q)
            dur = str2double(q{1});
            if str2double(q{2}) >= 0, Ve = str2double(q{2}); end
        end
    end
    m0 = R.seg == EV.seg(a) & R.t >= EV.t(a) - 120/86400 & R.t < EV.t(a);
    m1 = R.seg == EV.seg(a) & R.t >= EV.t(c) + 20/86400 & R.t <= EV.t(c) + 140/86400;
    v0 = median(R.Vt(m0 & R.Vt > 20));     % se ignoran las lecturas falsas de 0 mL
    v1 = median(R.Vt(m1 & R.Vt > 20));
    if isnan(Ve) && ~isnan(v0), Ve = fQ(v0)*dur; end
    Vr = v0 - v1;
    if isempty(Vr) || isnan(Vr) || Vr < -20, Vr = NaN; end
    PUL.t_ini(end+1, 1) = EV.t(a);  PUL.t_fin(end+1, 1) = EV.t(c);  PUL.ms_ini(end+1, 1) = EV.ms(a);
    PUL.seg(end+1, 1) = EV.seg(a);  PUL.dur(end+1, 1) = dur;  PUL.V_est(end+1, 1) = Ve;
    PUL.V_real(end+1, 1) = Vr;  PUL.origen{end+1, 1} = EV.detalle{a};
end
end

function CT = caida_tanque(R, PUL)
% Agua que salio del tanque por la caida del nivel: medianas de bloques de 30 min
% (sin las lecturas <= 20 mL), tramos separados por rellenos (subidas de mas de
% 80 mL entre bloques); se compara con el agua estimada de los pulsos del tramo.
v = R.Vt;  v(v <= 20) = NaN;
b = floor((R.t - R.t(1))*48);
ub = unique(b);
med = nan(numel(ub), 1);  tm = med;
for k = 1:numel(ub)
    x = v(b == ub(k));  x = x(~isnan(x));
    if numel(x) >= 10, med(k) = median(x); tm(k) = mean(R.t(b == ub(k))); end
end
ok = ~isnan(med);  med = med(ok);  tm = tm(ok);
CT = struct('caida', 0, 'est', 0, 'horas', 0, 'n', 0);
if numel(med) < 2, return; end
corte = [0; find(diff(med) > 80); numel(med)];
for j = 1:numel(corte) - 1
    k1 = corte(j) + 1;  k2 = corte(j + 1);
    if k2 <= k1, continue; end
    CT.caida = CT.caida + med(k1) - med(k2);
    m = PUL.t_ini >= tm(k1) & PUL.t_ini < tm(k2);
    CT.est = CT.est + sum(PUL.V_est(m));
    CT.horas = CT.horas + (tm(k2) - tm(k1))*24;
    CT.n = CT.n + 1;
end
end

function k = mode_filas(K)
% Fila que mas se repite
[u, ~, j] = unique(K, 'rows');
k = u(mode(j), :);
end

function TS = tramos_sin_riego(R, PUL, t_post, t_min)
% Tramos sin riego: empiezan t_post s despues de cerrar la valvula, terminan en
% la siguiente apertura, un reinicio o un hueco de mas de 1 min, y duran al
% menos t_min s. Para cada uno: tasa de secado (recta), hora del dia y el
% ruido de una lectura (residuo de rectas en bloques de 30 min).
libre = ~isnan(R.y) & R.fallo_h == 0;
for j = 1:numel(PUL.t_ini)
    libre(R.t >= PUL.t_ini(j) - 5/86400 & R.t <= PUL.t_fin(j) + t_post/86400) = false;
end
corte = [true; diff(R.t)*86400 > 60 | diff(R.seg) ~= 0];
ini = find(libre & ([true; ~libre(1:end-1)] | corte));
fin = find(libre & ([~libre(2:end); true] | [corte(2:end); true]));
dur = (R.t(fin) - R.t(ini))*86400;
ini = ini(dur >= t_min);  fin = fin(dur >= t_min);
TS.ini = ini;  TS.fin = fin;
TS.tasa = zeros(size(ini));  TS.hora = zeros(size(ini));
for j = 1:numel(ini)
    k = ini(j):fin(j);
    p = polyfit((R.t(k) - R.t(k(1)))*24, R.y(k), 1);
    TS.tasa(j) = -p(1);
    TS.hora(j) = mod((R.t(ini(j)) + R.t(fin(j)))/2, 1)*24;
end
r = residuos_tramos(R.t, R.y, TS, 1800);
if isempty(r), TS.sigma = NaN; else, TS.sigma = sqrt(sum(r.^2)/max(numel(r) - 2*ceil(numel(r)/360), 1)); end
end

function r = residuos_tramos(t, x, TS, bloque)
% Residuos de rectas ajustadas en bloques de "bloque" segundos dentro de los tramos
r = [];
for j = 1:numel(TS.ini)
    k = (TS.ini(j):TS.fin(j))';
    b = floor((t(k) - t(k(1)))*86400/bloque);
    for q = unique(b)'
        kk = k(b == q);
        if numel(kk) < 30, continue; end
        tt = (t(kk) - t(kk(1)))*24;
        r = [r; x(kk) - polyval(polyfit(tt, x(kk), 1), tt)]; %#ok<AGROW>
    end
end
end

function sel = aislados(PUL, antes, despues, origen)
% Pulsos de un origen sin otra apertura "antes" s antes ni "despues" s despues
sel = [];
for j = 1:numel(PUL.t_ini)
    if ~strcmp(PUL.origen{j}, origen), continue; end
    o = [1:j-1, j+1:numel(PUL.t_ini)];
    d = (PUL.t_ini(o) - PUL.t_ini(j))*86400;
    if any(d >= -antes & d <= despues), continue; end
    sel(end+1) = j; %#ok<AGROW>
end
end

function [Y, V, sel] = respuestas(R, PUL, sel, tg)
% Humedad alrededor de cada pulso (tg en s desde la apertura), menos la recta
% de secado de antes de abrir, dividida por el volumen estimado del pulso.
% Se descartan los pulsos sin datos en toda la ventana.
Y = [];  V = [];  ok = false(size(sel));
for q = 1:numel(sel)
    j = sel(q);  t0 = PUL.t_ini(j);
    if isnan(PUL.V_est(j)) || PUL.V_est(j) <= 0, continue; end
    m = R.seg == PUL.seg(j) & ~isnan(R.y) & R.t >= t0 + (tg(1) - 30)/86400 & R.t <= t0 + (tg(end) + 30)/86400;
    tt = (R.t(m) - t0)*86400;
    if numel(tt) < 0.8*(tg(end) - tg(1))/5 || tt(1) > tg(1) + 15 || tt(end) < tg(end) - 15, continue; end
    [tt, iu] = unique(tt);
    yy = R.y(m);  yy = yy(iu);
    yi = interp1(tt, yy, tg, 'linear', 'extrap');
    pre = tg < 0;
    b = polyfit(tg(pre), yi(pre), 1);
    Y(:, end+1) = (yi - polyval(b, tg))/PUL.V_est(j); %#ok<AGROW>
    V(end+1) = PUL.V_est(j); %#ok<AGROW>
    ok(q) = true;
end
sel = sel(ok);
end

function F = ajustar_pulso(tg, y, opc)
% Ajusta M1 (escalon con retardo) y M2 (primer orden con retardo) a la
% respuesta promedio por mL. Ky sale por minimos cuadrados para cada L y T1.
m = tg >= -600;  t = tg(m);  y = y(m);
sst = sum((y - mean(y)).^2);
best = [Inf 0 0];
for Lq = 0:1:900
    [sse, ~] = sse_pulso(t, y, Lq, 0);
    if sse < best(1), best = [sse Lq 0]; end
end
[~, K1] = sse_pulso(t, y, best(2), 0);
F.p1 = [K1 best(2)];
best = [Inf 0 0];
for Lq = 0:10:600
    for T1q = 0:10:900
        sse = sse_pulso(t, y, Lq, T1q);
        if sse < best(1), best = [sse Lq T1q]; end
    end
end
x = fminsearch(@(x) sse_pulso(t, y, abs(x(1)), abs(x(2))), best(2:3) + [1 1], opc);
x = abs(x);
[s2, K2] = sse_pulso(t, y, x(1), x(2));
if s2 > best(1), x = best(2:3); [~, K2] = sse_pulso(t, y, x(1), x(2)); end
F.p2 = [K2 x];
for k = 1:2
    if k == 1, ym = modelo_pulso(t, [F.p1 0]); else, ym = modelo_pulso(t, F.p2); end
    e = y - ym;
    met = [sqrt(mean(e.^2)), 1 - sum(e.^2)/sst, 100*(1 - norm(e)/sqrt(sst))];
    if k == 1, F.m1 = met; else, F.m2 = met; end
end
end

function [sse, K] = sse_pulso(t, y, L, T1)
g = modelo_pulso(t, [1 L T1]);
gg = g'*g;
if gg == 0, K = 0; else, K = (g'*y)/gg; end
sse = sum((y - K*g).^2);
end

function y = modelo_pulso(t, p)
% Respuesta a 1 mL: Ky*1(t-L) si T1 = 0, Ky*(1 - exp(-(t-L)/T1))*1(t-L) si no
if numel(p) < 3, p(3) = 0; end
y = zeros(size(t));
k = t >= p(2);
if p(3) <= 0, y(k) = p(1); else, y(k) = p(1)*(1 - exp(-(t(k) - p(2))/p(3))); end
end

function ma = media_movil(R, ventana)
% Media movil centrada de la humedad, ventana en segundos
x = rellenar(R.y);
dts = median(diff(R.t))*86400;
n = max(1, round(ventana/dts));
k = ones(n, 1);
ma = conv(x, k, 'same')./conv(ones(size(x)), k, 'same');
end

function s = nansum_(x)
s = sum(x(~isnan(x)));
end

function x = rellenar(x)
% Rellena los NaN por interpolacion lineal
i = find(~isnan(x));
if numel(i) < 2, return; end
x = interp1(i, x(i), (1:numel(x))', 'linear', 'extrap');
end

function [f, P] = espectro(x, dt)
% Periodograma con ventana de Hann, sin tendencia lineal. dt en dias.
x = rellenar(x(:));
n = numel(x);
k = (0:n-1)';
x = x - polyval(polyfit(k, x, 1), k);
w = 0.5 - 0.5*cos(2*pi*k/(n - 1));
X = fft(x.*w);
P = abs(X(1:floor(n/2) + 1)).^2*dt/sum(w.^2);
f = (0:floor(n/2))'/(n*dt);
end

function [pc, pw] = fraccion_diaria(f, P)
% Porcentaje de la varianza entre 0.75 y 1.25 ciclos/dia, y el que daria un
% ruido blanco con la misma resolucion
m = f > 0;
bd = f >= 0.75 & f <= 1.25;
pc = 100*sum(P(bd))/sum(P(m));
pw = 100*sum(bd)/sum(m);
end

% ---------- Analisis del lazo ----------

function [kmin, kmax] = routh_kp(Ky, Ki, Ts)
% Intervalo de Kp con la primera columna de Routh positiva (planta Ky/s,
% PI y Pade del retardo Ts/2): a2 > 0, a1 > 0 y a2*a1 > a3*a0, que da
% (Ky/4)Kp^2 - (1 + Ky*c/4)Kp + 2c < 0 con c = Ki*Ts/4
c = Ki*Ts/4;
r = sort(real(roots([Ky/4, -(1 + Ky*c/4), 2*c])));
kmin = max(r(1), c);  kmax = min(r(2), 4/Ky);
end

function c = routh_columna(Ky, Kp, Ki, Ts)
a = [Ts/4, 1 - Ky*Kp/4, (Ky/Ts)*(Kp - Ki*Ts/4), Ky*Ki/Ts];
c = [a(1); a(2); (a(2)*a(3) - a(1)*a(4))/a(2); a(4)];
end

function r = raices_pade(Ky, Kp, Ki, Ts)
r = roots([Ts/4, 1 - Ky*Kp/4, (Ky/Ts)*(Kp - Ki*Ts/4), Ky*Ki/Ts]);
end

function m = metricas_lazo(Ky, Kp, Ki, Ts, ligero)
% Lazo discreto L(z) = Ky*((Kp + Ki*Ts)z - Kp)/(z - 1)^2: polos, zeta, Mp,
% ts (2 %), wc, MF y MG. MG se mide en z = -1, donde la fase vale -180 grados.
if nargin < 5, ligero = false; end
b1 = Ky*(Kp + Ki*Ts);  b0 = -Ky*Kp;
den = [1, b1 - 2, 1 + b0];
m.polos = roots(den);
m.estable = all(abs(m.polos) < 1);
zc = m.polos(abs(imag(m.polos)) > 1e-12);
if isempty(zc), m.zeta = NaN; else, s = log(zc(1))/Ts; m.zeta = -real(s)/abs(s); end
if ~m.estable
    m.Mp = Inf; m.ts_h = Inf; m.MF = -Inf; m.MG = -Inf; m.wc = NaN; return;
end
N = ifelse(ligero, 1500, 3000);
y = filter([0 b1 b0], den, ones(N, 1));
m.Mp = max(0, 100*(max(y) - 1));
o = find(abs(y - 1) > 0.02, 1, 'last');
if isempty(o), m.ts_h = 0; else, m.ts_h = o*Ts/3600; end
w = logspace(-7, log10(pi/Ts*0.99999), ifelse(ligero, 3000, 20000))';
z = exp(1i*w*Ts);
Lw = (b1*z + b0)./(z - 1).^2;
mag = abs(Lw);
fase = unwrap(angle(Lw))*180/pi;
i = find(diff(sign(mag - 1)) ~= 0, 1, 'last');
if isempty(i), m.MF = NaN; m.wc = NaN; else, m.MF = 180 + fase(i); m.wc = w(i); end
m.MG = -20*log10(abs(-b1 + b0)/4);
if ~ligero, m.y = y(1:600); m.w = w; m.Lw = Lw; m.fase = fase; end
end

function D = barrido_kp(Ky, Ki, Ts, espec)
% Recorre Kp y devuelve desde donde se cumple cada especificacion
kps = 0.01:0.01:5;
n = numel(kps);
Mp = zeros(1, n); ts = Mp; MF = Mp; MG = Mp; MGr = Mp;
for j = 1:n
    a = metricas_lazo(Ky, kps(j), Ki, Ts, true);
    b = metricas_lazo(Ky*espec.robustez_K, kps(j), Ki, Ts, true);
    Mp(j) = a.Mp; ts(j) = a.ts_h; MF(j) = a.MF; MG(j) = a.MG; MGr(j) = b.MG;
end
c_mp = Mp <= espec.Mp_max;  c_ts = ts <= espec.ts_max_h;  c_mf = MF >= espec.MF_min;
c_rob = MGr >= espec.MG_min & MG >= espec.MG_min;
D.kp_mp = primero(kps, c_mp);  D.kp_ts = primero(kps, c_ts);  D.kp_mf = primero(kps, c_mf);
D.kp_rob = NaN;  if any(c_rob), D.kp_rob = kps(find(c_rob, 1, 'last')); end
D.mp_min = min(Mp);
todo = c_mp & c_ts & c_mf & c_rob;
D.kp_min = primero(kps, todo);
D.kp_max = NaN;  if any(todo), D.kp_max = kps(find(todo, 1, 'last')); end
end

function k = primero(kps, c)
k = NaN;  if any(c), k = kps(find(c, 1)); end
end

function imprimir_fila(nombre, celdas)
fprintf('%-28s %16s %16s %16s\n', nombre, celdas{:});
end

function s = texto_tiempo(x)
if x >= 3600, s = sprintf('%.1f h', x/3600); else, s = sprintf('%.0f min', x/60); end
end

function s = texto_polos(p)
if abs(imag(p(1))) > 1e-12
    s = sprintf('%.3f +- j%.3f', real(p(1)), abs(imag(p(1))));
else
    s = sprintf('%.3f; %.3f', max(real(p)), min(real(p)));
end
end

% ---------- Simulacion con la logica del firmware ----------

function Z = simular_fw(p)
% Planta (estados: indice real x, agua infiltrandose w [mL], lectura del
% sensor s): dw/dt = -w/tau_inf, dx/dt = Ky*w/tau_inf - Ky*q_ET(t),
% ds/dt = (x - s)/tau_sen. Se discretiza cada 5 s (telemetria) y se avanza por
% ventanas de 10 min; al inicio de cada ventana (salvo la primera) corre el
% PID del firmware con la ultima lectura y el pulso entra como un impulso en w.
dt = 5;  nv = round(p.fw.Ts/dt);
Ac = [0 p.Ky/p.tau_inf 0; 0 -1/p.tau_inf 0; 1/p.tau_sen 0 -1/p.tau_sen];
Bc = [-p.Ky; 0; 0];
M = expm([Ac Bc; zeros(1, 4)]*dt);
A = M(1:3, 1:3);  B = M(1:3, 4);
Ap = zeros(nv + 1, 3);  Fs = zeros(nv + 1, 1);
Ak = eye(3);  Fk = zeros(3, 1);
for i = 0:nv
    Ap(i+1, :) = Ak(3, :);  Fs(i+1) = Fk(3);
    if i == nv, Aw = Ak; Fw = Fk; end      % A^nv y su respuesta forzada (ventana completa)
    Fk = A*Fk + B;  Ak = A*Ak;
end
nW = round(p.T_h*3600/p.fw.Ts);
y = zeros(nW*nv, 1);  sp = y;
X = [p.y0; 0; p.y0];
V = p.V0;  dia = 0;  I = 0;  pend = 0;  regando = false;
if strcmp(p.est, 'pid'), dlim = p.fw.dosis_max; else, dlim = Inf; end   % el todo-nada solo limita a 4 s
pul = zeros(0, 3);    % tiempo [h], duracion [s], volumen [mL]
fQ = @(v) interp1(p.fw.V_aforo, p.fw.Q_aforo, min(max(v, p.fw.V_aforo(1)), p.fw.V_aforo(end)));
yk = p.y0;
for k = 1:nW
    t0 = (k - 1)*p.fw.Ts;
    r = p.sp(find(p.sp(:,1)*3600 <= t0, 1, 'last'), 2);
    if mod(k - 1, 86400/p.fw.Ts) == 0, dia = 0; end
    if k > 1
        Q = fQ(V);  disp_ = max(0, V - p.fw.reserva);  dosis = 0;
        if strcmp(p.est, 'pid')
            e = r - yk;
            if abs(e) <= p.fw.db, e = 0; end
            P = p.Kp*e;
            iC = min(max(I + p.Ki*e*p.fw.Ts, 0), p.fw.dosis_max);
            uu = P + iC;
            if ~((uu > p.fw.dosis_max && e > 0) || (uu < 0 && e < 0)), I = iC; end
            if e < 0, I = 0; pend = 0; end
            u = min(max(P + I, 0), p.fw.dosis_max);
            if e > 0
                pend = min(p.fw.dosis_max, pend + u);
                d = min([pend, p.fw.dosis_max, disp_]);
                if pend > 0 && d >= Q*p.fw.pulso_min
                    dosis = d;
                end
            end
        else
            if yk <= r - p.fw.db, regando = true; elseif yk >= r + p.fw.db, regando = false; end
            if regando, dosis = Q*p.fw.pulso_max; end
        end
        if dosis > 0 && V > p.fw.reserva
            rest = max(0, p.tope - dia);
            dmax = min([dlim, disp_, Q*p.fw.pulso_max, rest]);
            d = min(max(dosis, 0), dmax);
            sg = d/Q;
            if rest > 0 && sg >= p.fw.pulso_min
                sg = min(sg, p.fw.pulso_max);
                v = Q*sg;
                X(2) = X(2) + v;  V = V - v;  dia = dia + v;
                pul(end+1, :) = [t0/3600, sg, v]; %#ok<AGROW>
                if strcmp(p.est, 'pid'), pend = max(0, pend - v); end
            end
        end
    end
    h = p.h0 + (t0 + p.fw.Ts/2)/3600;
    q = p.ET/86400*(1 + p.et_amp*sin(2*pi*(h - 6)/24));
    s = Ap(1:nv, :)*X + Fs(1:nv)*q;
    idx = (k - 1)*nv + (1:nv);
    y(idx) = s + p.ruido*randn(nv, 1);
    sp(idx) = r;
    yk = y(idx(end));
    X = Aw*X + Fw*q;
end
Z.t = ((0:numel(y) - 1)'*dt)/3600;  Z.y = y;  Z.sp = sp;  Z.pul = pul;
ent = find(abs(mm5(y) - sp) <= 5, 1);
if isempty(ent), ent = 1; end
e = y(ent:end) - sp(ent:end);
Z.dentro = 100*mean(abs(e) <= 5);  Z.e3 = 100*mean(abs(e) <= 3);
Z.desv = mean(e);  Z.rms = sqrt(mean(e.^2));  Z.max = max(e);
dias = p.T_h/24;
Z.pdia = size(pul, 1)/dias;
if isempty(pul), Z.dur = NaN; else, Z.dur = mean(pul(:,2)); end
Z.agua = sum(pul(:,3))/dias;
end

function [mp, ts] = escalon_sim(Z, t_esc, sp1, banda)
% Sobrepaso [puntos] y tiempo de establecimiento [h] (banda de +-banda puntos
% sobre la media movil de 5 min) del escalon de consigna en t_esc [h]
k = find(Z.t >= t_esc & Z.t <= t_esc + 24);
ma = mm5(Z.y);
x = ma(k);
mp = max(0, max(x - sp1));
o = find(abs(x - sp1) > banda, 1, 'last');
if isempty(o), ts = 0; elseif o == numel(k), ts = NaN; else, ts = Z.t(k(o + 1)) - t_esc; end
end

function m = mm5(y)
% Media movil centrada de 60 muestras (5 min con datos cada 5 s)
k = ones(60, 1);
m = conv(y, k, 'same')./conv(ones(size(y)), k, 'same');
end

% ---------- Desempeno en el registro ----------

function M = metricas_reg(R, ma, espec)
% Error respecto a la consigna en las filas en automatico con lectura valida.
% La entrada a la banda se toma con la media movil (ma) para que el ruido no la adelante.
m = R.auto == 1 & ~isnan(R.y) & ~isnan(R.sp);
y = R.y(m);  r = R.sp(m);  t = R.t(m);  ma = ma(m);
e = y - r;
M.dentro_total = 100*mean(abs(e) <= espec.banda);
M.e_ini = ma(1) - r(1);
ent = find(abs(ma - r) <= espec.banda, 1);
if isempty(ent), ent = 1; end
M.t_entrada = (t(ent) - t(1))*24;
e = e(ent:end);
M.dentro = 100*mean(abs(e) <= espec.banda);
M.e3 = 100*mean(abs(e) <= espec.e_lim);
M.desv = mean(e);  M.rms = sqrt(mean(e.^2));  M.max = max(e);
end

function Cn = continuidad(R, hueco_max_min)
% Huecos del registro y tramo continuo mas largo (sin huecos de mas de
% hueco_max_min minutos ni reinicios del ESP32)
dt = diff(R.t)*1440;
if isempty(dt), dt = 0; end
[Cn.hueco_max, ih] = max(dt);
Cn.t_hueco = R.t(ih);
corte = find(dt > hueco_max_min | diff(R.seg) ~= 0);
ini = [1; corte + 1];
fin = [corte; numel(R.t)];
dur = (R.t(fin) - R.t(ini))*24;
[Cn.horas, j] = max(dur);
Cn.inicio = R.t(ini(j));
Cn.n_cortes = numel(corte);
end

function a = agua_por_dia_fw(R, PUL)
% Agua estimada en cada periodo de 24 h del firmware (contados desde cada arranque)
if isempty(PUL.t_ini), a = []; return; end
per = floor(PUL.ms_ini/86400e3);
[~, ~, g] = unique([PUL.seg per], 'rows');
a = accumarray(g, PUL.V_est)';
end

function st = escalones_reg(R, ma, banda)
% Cambios de consigna dentro de un mismo arranque: tiempo de establecimiento
% (+-banda sobre la media movil) y sobrepaso, hasta el siguiente cambio o 24 h
st = struct('t', {}, 'sp0', {}, 'sp1', {}, 'ts', {}, 'mp', {});
c = find(diff(R.sp) ~= 0 & ~isnan(diff(R.sp)) & diff(R.seg) == 0) + 1;
for q = 1:numel(c)
    k0 = c(q);
    if q < numel(c), kf = c(q + 1) - 1; else, kf = numel(R.t); end
    kf = min(kf, find(R.t <= R.t(k0) + 1, 1, 'last'));
    if (R.t(kf) - R.t(k0))*24 < 2, continue; end
    k = k0:kf;
    sp0 = R.sp(k0 - 1);  sp1 = R.sp(k0);
    x = ma(k);
    if sp1 > sp0, mp = max(0, max(x - sp1)); else, mp = max(0, max(sp1 - x)); end
    o = find(abs(x - sp1) > banda, 1, 'last');
    if isempty(o), ts = 0; elseif o == numel(k), ts = NaN; else, ts = (R.t(k(o + 1)) - R.t(k0))*24; end
    st(end+1) = struct('t', R.t(k0), 'sp0', sp0, 'sp1', sp1, 'ts', ts, 'mp', mp); %#ok<AGROW>
end
end

% ---------- Archivos y tabla de verificacion ----------

function D = leer_csv(archivo)
% Lee un CSV con encabezado; cada columna queda como un campo.
% fecha_hora se convierte a datenum. Se ignoran las lineas que empiezan con #.
if ~exist(archivo, 'file'), error('No se pudo abrir %s', archivo); end
txt = fileread(archivo);
lin = regexp(txt, '\r?\n', 'split');
lin = lin(~cellfun(@(s) isempty(strtrim(s)), lin));
if isempty(lin), error('%s esta vacio', archivo); end
enc = regexprep(strtrim(lin{1}), '^[^A-Za-z_]+', '');   % BOM de Excel
if any(enc == ';'), sep = ';'; else, sep = ','; end   % Excel en espanol guarda con ;
nombres = strtrim(strsplit(enc, sep));
nc = numel(nombres);
dat = lin(2:end);
bueno = cellfun(@(s) sum(s == sep) == nc - 1 && s(find(~isspace(s), 1)) ~= '#', dat);
dat = dat(bueno);
if isempty(dat), error('%s no tiene filas validas', archivo); end
C = cell(numel(dat), nc);
for j = 1:numel(dat), C(j, :) = strsplit(dat{j}, sep); end
D = struct();
for j = 1:nc
    nom = regexprep(nombres{j}, '[^A-Za-z0-9_]', '_');
    col = strtrim(C(:, j));
    if strcmp(nom, 'fecha_hora')
        D.fecha_hora = fecha_a_num(col);
    else
        if sep == ';', col = strrep(col, ',', '.'); end    % coma decimal
        D.(nom) = str2double(col);
    end
end
D.n = size(C, 1);
end

function ver = verif(ver, id, desc, valor, criterio, cumple)
% Agrega (o reemplaza) una fila de la tabla de verificacion.
% cumple: true, false, NaN (sin datos) o -1 (solo se reporta)
if isempty(cumple), cumple = NaN; end
fila = struct('id', id, 'desc', desc, 'valor', valor, 'criterio', criterio, 'cumple', double(cumple));
if isempty(ver), ver = fila; return; end
k = find(strcmp({ver.id}, id) & strcmp({ver.desc}, desc), 1);
if isempty(k), ver(end+1) = fila; else, ver(k) = fila; end
end

function imprimir_verificacion(ver, base)
% Imprime la tabla de verificacion (ordenada por especificacion) y la guarda en base.csv
fprintf('\n=== VERIFICACION DE LAS ESPECIFICACIONES ===\n');
if isempty(ver), fprintf('No hay resultados: correr las partes con datos\n'); return; end
orden = zeros(1, numel(ver));
for k = 1:numel(ver), orden(k) = sscanf(ver(k).id(2:end), '%d'); end
[~, o] = sort(orden + (1:numel(ver))*1e-3);
ver = ver(o);
fprintf('%-4s %-56s %-34s %-30s %s\n', 'ID', 'Verificacion', 'Resultado', 'Criterio', 'Estado');
fid = fopen([base '.csv'], 'w');
fprintf(fid, 'id;verificacion;resultado;criterio;estado\n');
for k = 1:numel(ver)
    if ver(k).cumple == -1, est = 'INFORMATIVO';
    elseif isnan(ver(k).cumple), est = 'SIN DATOS';
    elseif ver(k).cumple, est = 'CUMPLE';
    else, est = 'NO CUMPLE'; end
    fprintf('%-4s %-56s %-34s %-30s %s\n', ver(k).id, ver(k).desc, ver(k).valor, ver(k).criterio, est);
    fprintf(fid, '%s;%s;%s;%s;%s\n', ver(k).id, ver(k).desc, ver(k).valor, ver(k).criterio, est);
end
fclose(fid);
fprintf('Tabla guardada en %s.csv\n', base);
end

function out = ifelse(c, a, b)
% Operador condicional para los mensajes
if c, out = a; else, out = b; end
end
