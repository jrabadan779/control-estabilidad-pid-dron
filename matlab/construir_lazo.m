%% construir_lazo.m - Construye el lazo de control de roll en Simulink POR CODIGO,
% lo simula y saca respuesta al escalon + metricas. Solo hay que ejecutarlo.
%
% Lazo de actitud de un eje (roll) de un quadcopter pequeno (~350g), linealizado
% en torno al vuelo estacionario. Sirve para disenar el PID de estabilizacion.
% Nota: sin hardware; todo simulacion. Los comentarios son decisiones de diseno.

clear; clc; close all;

%% ---------------- Parametros fisicos de la planta ----------------
I     = 0.0075;         % momento de inercia en roll [kg*m^2] (frame ~350g)
tau_m = 0.02;           % cte de tiempo motor+ESC [s] (~50Hz de ancho de banda)

num = 1;
den = [tau_m*I, I, 0];  % tau_m*I*s^3 + I*s^2 + 0*s  => planta = 1/(I s^2 (tau_m s+1))

%% ---------------- Ganancias PID (punto de partida, sin sintonizar) ----------------
% Kd pequena a proposito: subirla amplifica el ruido del giroscopo en un dron
% real, por eso ademas va con filtro derivativo (N). El tuning fino viene despues.
Kp = 0.5;  Ki = 0.1;  Kd = 0.1;  N = 100;

%% ================= CONSTRUCCION DEL MODELO EN SIMULINK =================
modelName = 'quad_roll_pid';
if bdIsLoaded(modelName); close_system(modelName, 0); end
new_system(modelName);
open_system(modelName);

% --- Bloques ---  Position = [left top right bottom]
add_block('simulink/Sources/Step',           [modelName '/Ref'], ...
          'Time','0', 'Position',[30 100 60 130]);
add_block('simulink/Math Operations/Sum',     [modelName '/Error'], ...
          'Inputs','+-', 'Position',[120 98 150 132]);
add_block('simulink/Continuous/PID Controller',[modelName '/PID'], ...
          'Position',[200 92 270 138]);
add_block('simulink/Continuous/Transfer Fcn', [modelName '/Planta'], ...
          'Numerator','[1]', 'Denominator',mat2str(den), ...
          'Position',[330 92 440 138]);
add_block('simulink/Sinks/Scope',             [modelName '/Scope'], ...
          'Position',[500 92 540 138]);
add_block('simulink/Sinks/To Workspace',      [modelName '/salida'], ...
          'VariableName','simout', 'SaveFormat','Timeseries', ...
          'Position',[500 170 560 200]);

% --- Ganancias del PID ---
set_param([modelName '/PID'], 'P',num2str(Kp), 'I',num2str(Ki), ...
          'D',num2str(Kd), 'N',num2str(N));

% --- Cableado (incluye la realimentacion al puerto '-' del Sum) ---
add_line(modelName,'Ref/1','Error/1','autorouting','on');
add_line(modelName,'Error/1','PID/1','autorouting','on');
add_line(modelName,'PID/1','Planta/1','autorouting','on');
add_line(modelName,'Planta/1','Scope/1','autorouting','on');
add_line(modelName,'Planta/1','salida/1','autorouting','on');
add_line(modelName,'Planta/1','Error/2','autorouting','on');   % feedback

% --- Solver (fase de diseno: paso variable) ---
set_param(modelName,'Solver','ode45','StopTime','2');

% Guardar el .slx (para la captura del diagrama en el README)
save_system(modelName);

%% ================= SIMULACION =================
out = sim(modelName);
y = out.simout.Data;  t = out.simout.Time;

%% ================= RESULTADOS =================
figure('Color','w');
plot(t, y, 'LineWidth', 1.6); grid on; hold on;
yline(1,'--k'); 
xlabel('Tiempo (s)'); ylabel('Angulo roll (normalizado)');
title('Respuesta al escalon - PID sin sintonizar (punto de partida)');

info = stepinfo(y, t, 1);
fprintf('\n--- Metricas (SIN sintonizar) ---\n');
fprintf('Overshoot     : %.1f %%\n', info.Overshoot);
fprintf('Settling time : %.3f s\n', info.SettlingTime);
fprintf('Rise time     : %.3f s\n', info.RiseTime);

%% ================= COMPROBACION ROBUSTA (Control System Toolbox) =================
% Si el montaje de Simulink diera problemas por version, esta parte da los mismos
% numeros sin depender de Simulink. Descomenta para usarla de forma independiente.
%
% s = tf('s');
% G = 1/(tau_m*s+1) * 1/(I*s^2);
% C = Kp + Ki/s + Kd*N/(1+N/s);
% T = feedback(C*G, 1);
% figure; step(T,2); grid on; title('Comprobacion via tf/feedback');
% disp(stepinfo(T));
