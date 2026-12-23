function registro_invernadero_MATLAB_CORREGIDO()
% Registro continuo del ESP32 en TXT delimitado por punto y coma.
% Guarda automaticamente en Escritorio\MiniInvernadero\registro_invernadero.txt
% Usa COM8 (cambie COM_PORT si el Administrador de dispositivos muestra otro).
% Requiere MATLAB R2019b o posterior (serialport).
%
% IMPORTANTE:
% - Cierre el Monitor Serial de Arduino IDE antes de ejecutar.
% - Este programa NO envia comandos al conectar ni al cerrar.
% - Para enviar un comando manual, escribalo en la caja y pulse Enviar.
% - Cada linea recibida se agrega al TXT inmediatamente.

    COM_PORT = "COM8";
    BAUD_RATE = 115200;

    % Ubicacion del Escritorio (incluye Escritorio redirigido a OneDrive).
    perfil = string(getenv("USERPROFILE"));
    if strlength(perfil) == 0
        perfil = string(pwd);
    end
    escritorio = fullfile(perfil, "Desktop");
    if ~isfolder(escritorio)
        oneDrive = string(getenv("OneDrive"));
        candidato = fullfile(oneDrive, "Desktop");
        if strlength(oneDrive) > 0 && isfolder(candidato)
            escritorio = candidato;
        else
            escritorio = pwd;
        end
    end

    carpetaDatos = fullfile(escritorio, "MiniInvernadero");
    if ~isfolder(carpetaDatos)
        [ok, msg] = mkdir(carpetaDatos);
        if ~ok
            error("No se pudo crear la carpeta %s: %s", carpetaDatos, msg);
        end
    end
    rutaTXT = fullfile(carpetaDatos, "registro_invernadero.txt");

    encabezado =  ...
        "fecha_hora_PC;tipo_registro;millis_ESP32;modo;ADC_medio_cuentas;ADC_desv_cuentas;" + ...
        "indice_humedad_relativo_0a100;consigna_indice;error_indice;P_mL;I_mL;D_mL;PID_salida_mL;" + ...
        "servo_angulo_ordenado_deg;servo_estado_ordenado;ultrasonido_crudo_cm;ultrasonido_corregido_cm;" + ...
        "altura_agua_cm;volumen_tanque_estimado_mL;caudal_estimado_mL_s;ultimo_pulso_s;" + ...
        "ultima_dosis_estimada_mL;agua_total_estimada_mL;pulso_activo;fallo_humedad;" + ...
        "fallo_ultrasonido;tanque_bajo;detalle_evento;linea_serial_original" ;

    % Crear el archivo antes de abrir COM. Si COM falla, el TXT igualmente existe.
    necesitaEncabezado = ~isfile(rutaTXT);
    if isfile(rutaTXT)
        info = dir(rutaTXT);
        necesitaEncabezado = isempty(info) || info.bytes == 0;
    end
    f = fopen(rutaTXT, "a");
    if f < 0
        error("No pude crear el TXT: %s", rutaTXT);
    end
    if necesitaEncabezado
        fprintf(f, "%s\n", char(encabezado));
    end
    fclose(f);

    fprintf("\n====================================================\n");
    fprintf("ARCHIVO DE DATOS:\n%s\n", rutaTXT);
    fprintf("El TXT ya existe. Se agregara una fila por cada linea serial.\n");
    fprintf("Puerto configurado: %s a %d baudios.\n", COM_PORT, BAUD_RATE);
    fprintf("====================================================\n\n");

    % Conectar al ESP32; no mandar ningun comando automatico.
    disponibles = serialportlist("available");
    fprintf("Puertos serie detectados:\n");
    disp(disponibles(:));
    try
        esp = serialport(COM_PORT, BAUD_RATE, "Timeout", 1);
        configureTerminator(esp, "LF");
    catch ME
        fprintf(2, "No se pudo abrir %s: %s\n", COM_PORT, ME.message);
        fprintf(2, "El TXT y el encabezado ya estan creados en:\n%s\n", rutaTXT);
        rethrow(ME);
    end

    % CSV para la prueba de 72 h: una fila cada 60 s.
    % humedad_suelo_pct es el INDICE RELATIVO (aun sin calibrar a % V/V).
    rutaCSV = fullfile(carpetaDatos, "registro_72h.csv");
    if ~isfile(rutaCSV)
        fc = fopen(rutaCSV, "a");
        fprintf(fc, "fecha_hora,humedad_suelo_pct,consigna_pct,bomba_on\n");
        fclose(fc);
    end
    huboRiego = false;   % true si la valvula abrio en el minuto
    tCSV = -inf;
    reloj = tic;

    detener = false;
    filas = 0;
    figura = figure("Name", "Mini invernadero - Registro ESP32", ...
        "NumberTitle", "off", "MenuBar", "none", "ToolBar", "none", ...
        "Position", [180 180 850 360], "CloseRequestFcn", @cerrarVentana);

    uicontrol(figura, "Style", "text", "String", "ARCHIVO TXT (se actualiza continuamente):", ...
        "HorizontalAlignment", "left", "Position", [20 320 810 20]);
    uicontrol(figura, "Style", "text", "String", char(rutaTXT), ...
        "HorizontalAlignment", "left", "ForegroundColor", [0 0.25 0.65], ...
        "Position", [20 294 810 22]);

    uicontrol(figura, "Style", "text", ...
        "String", "Comandos: 85=cerrar | 0=abrir y mantener | abre1=prueba 1s | h=ADC | d=tanque | estado | a=PID | x=detener PID", ...
        "HorizontalAlignment", "left", "Position", [20 252 810 25]);
    caja = uicontrol(figura, "Style", "edit", "String", "", ...
        "HorizontalAlignment", "left", "BackgroundColor", "white", ...
        "Position", [20 213 620 30], "FontSize", 10);
    uicontrol(figura, "Style", "pushbutton", "String", "Enviar comando", ...
        "Position", [660 213 150 30], "Callback", @enviarComando);

    estado = uicontrol(figura, "Style", "text", ...
        "String", "Conectado. Esperando datos del ESP32; no se envia ningun movimiento automaticamente.", ...
        "HorizontalAlignment", "left", "Position", [20 160 810 25]);
    contador = uicontrol(figura, "Style", "text", ...
        "String", "Filas guardadas: 0", "HorizontalAlignment", "left", ...
        "Position", [20 127 810 24]);
    uicontrol(figura, "Style", "text", ...
        "String", "DATA = mediciones periodicas. EVENT = movimientos del servo, alarmas y comandos.", ...
        "HorizontalAlignment", "left", "Position", [20 82 810 24]);
    uicontrol(figura, "Style", "text", ...
        "String", "Cierre esta ventana para detener el registro. No se ordena mover el servo al salir.", ...
        "HorizontalAlignment", "left", "Position", [20 48 810 24]);

    fprintf("Conectado a %s. Registro en curso. Cierre la ventana para detener.\n", COM_PORT);

    try
        while ~detener && isgraphics(figura)
            while esp.NumBytesAvailable > 0
                linea = readline(esp);
                linea = strtrim(string(linea));
                guardarLinea(linea);
                filas = filas + 1;
                if isgraphics(contador)
                    set(contador, "String", sprintf("Filas guardadas: %d", filas));
                end
            end
            drawnow limitrate;
            pause(0.01);
        end
    catch ME
        if ~detener
            fprintf(2, "Error durante el registro: %s\n", ME.message);
            fprintf(2, "Los datos recibidos hasta ahora siguen en: %s\n", rutaTXT);
        end
    end

    % Liberar COM; no enviar comando al servo al salir.
    clear esp;
    if isgraphics(figura)
        set(figura, "CloseRequestFcn", "closereq");
        delete(figura);
    end
    fprintf("Registro detenido. TXT guardado en:\n%s\n", rutaTXT);

    function guardarLinea(linea)
        marca = string(datetime("now", "Format", "yyyy-MM-dd HH:mm:ss.SSS"));
        columnas = strings(1, 29);
        columnas(:) = "";
        columnas(1) = marca;
        columnas(29) = replace(linea, ";", "|");

        partes = split(linea, ";");
        if startsWith(linea, "EVT;") && contains(linea, ";SERVO_ORDEN;0;")
            huboRiego = true;
        end
        if startsWith(linea, "DATA;") && numel(partes) >= 26
            if partes(14) == "ABIERTO_ORDENADO", huboRiego = true; end
            if toc(reloj) - tCSV >= 60
                fc = fopen(rutaCSV, "a");
                if fc >= 0
                    fprintf(fc, "%s,%s,%s,%d\n", char(marca), char(partes(6)), ...
                        char(partes(7)), double(huboRiego));
                    fclose(fc);
                    tCSV = toc(reloj);
                    huboRiego = false;
                end
            end
        end

        if startsWith(linea, "DATA;")
            columnas(2) = "DATA";
            % DATA tiene 26 campos contando la palabra DATA.
            n = min(numel(partes), 26);
            for k = 2:n
                columnas(k + 1) = partes(k);
            end
        elseif startsWith(linea, "EVT;")
            columnas(2) = "EVENTO";
            if numel(partes) >= 2
                columnas(3) = partes(2); % millis ESP32
            end
            if numel(partes) >= 3
                columnas(28) = strjoin(partes(3:end), " | ");
            end
        else
            columnas(2) = "MENSAJE";
            columnas(28) = replace(linea, ";", "|");
        end

        % Evitar que textos formen columnas extra.
        columnas = replace(columnas, ";", " ");
        fila = strjoin(columnas, ";");
        ff = fopen(rutaTXT, "a");
        if ff < 0
            if isgraphics(estado), set(estado, "String", "ERROR: no se pudo escribir el TXT."); end
            return;
        end
        fprintf(ff, "%s\n", char(fila));
        fclose(ff); % flush por fila para que se actualice inmediatamente

        if isgraphics(estado)
            set(estado, "String", char("Ultimo dato guardado: " + marca));
        end
    end

    function enviarComando(~, ~)
        comando = strtrim(string(get(caja, "String")));
        if strlength(comando) == 0, return; end
        try
            writeline(esp, comando);
            fprintf("Comando enviado manualmente: %s\n", comando);
            set(estado, "String", char("Comando enviado: " + comando));
            set(caja, "String", "");
        catch ME
            set(estado, "String", char("No se pudo enviar: " + string(ME.message)));
        end
    end

    function cerrarVentana(~, ~)
        detener = true;
        if isgraphics(figura)
            set(figura, "CloseRequestFcn", "closereq");
            delete(figura);
        end
    end
end
