%% verificar2.m - Verificacion independiente con Control System Toolbox
% Reconstruye el lazo con tf/feedback (D sobre la medida, igual que control_dron.m)
% y comprueba que las metricas coinciden con la simulacion por pasos.
clear; clc;
I = 0.0075; tau_m = 0.02;
Kp = 0.75; Kd = 0.105; ref = 0.3;
s = tf('s');
G = 1/(tau_m*s + 1) * 1/(I*s^2);          % actuador * doble integrador
T = feedback(Kp*G, 1 + (Kd/Kp)*s);        % D sobre la medida (sin cero extra)
info = stepinfo(T);
fprintf('--- Verificacion (D sobre medida) ---\n');
fprintf('Overshoot     : %.1f %%\n', info.Overshoot);
fprintf('Settling time : %.3f s\n', info.SettlingTime);
fprintf('Rise time     : %.3f s\n', info.RiseTime);
figure; step(T*ref, 2); grid on;
title('Verificacion independiente (Control System Toolbox)');
xlabel('Tiempo (s)'); ylabel('Roll (rad)');
