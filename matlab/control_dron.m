%% control_dron.m - Control de estabilidad (actitud roll) de un quadcopter
% Compara un PD mal sintonizado (subamortiguado, oscila) con uno bien
% sintonizado, sobre el modelo de un eje de roll. Mide overshoot, settling y
% esfuerzo de control, e incluye el rechazo de una rafaga de viento.
%
% Todo en simulacion (sin hardware). Modelo linealizado en torno al hover,
% angulos pequenos, un eje (roll = pitch por simetria). Los comentarios son
% decisiones de diseno, no experiencia de banco.

clear; clc; close all;

%% ---------------- Planta ----------------
I     = 0.0075;    % inercia roll [kg m^2] (frame ~350g)
tau_m = 0.02;      % cte motor+ESC [s] (~50Hz de ancho de banda del actuador)
tau_max = 0.6;     % saturacion de par [N m]: los motores NO dan par infinito

dt = 2e-4; Tend = 4.0; t = (0:dt:Tend-dt)'; ref = 0.3;   % escalon 0.3 rad (~17 deg)

%% ---------------- Ganancias ----------------
% Doble integrador (1/(I s^2)) -> se estabiliza con PD. Aqui NO metemos integral:
% el sistema es tipo-2, ya tiene error nulo al escalon, y anadir I lo vuelve
% tipo-3 y muy propenso a oscilar. La clave del tuning es la Kd (amortiguacion).
Kp   = 0.75;
Kd_A = 0.030;   % ANTES: Kd baja -> poco amortiguado -> oscila (mal)
Kd_D = 0.105;   % DESPUES: Kd correcta -> amortiguado (bien)
% OJO en hardware real: subir Kd amplifica el ruido del giroscopo, por eso el
% termino derivativo iria con filtro paso-bajo. Aqui la D actua sobre la medida
% de velocidad angular (buena practica: evita el "derivative kick" del setpoint).

%% ---------------- Simulaciones ----------------
[Ya, Ua] = sim_pd(Kp, Kd_A, ref, I, tau_m, tau_max, dt, t, []);
[Yd, Ud] = sim_pd(Kp, Kd_D, ref, I, tau_m, tau_max, dt, t, []);

% Rafaga de viento: pulso de par perturbador de 0.30 N*m entre 2.0 y 2.15 s
wind = @(tt) 0.30*(tt>=2.0 & tt<2.15);
[Yaw,~] = sim_pd(Kp, Kd_A, ref, I, tau_m, tau_max, dt, t, wind);
[Ydw,~] = sim_pd(Kp, Kd_D, ref, I, tau_m, tau_max, dt, t, wind);

%% ---------------- Metricas ----------------
[osa, tsa, ra] = metrics(Ya, ref, t);
[osd, tsd, rd] = metrics(Yd, ref, t);
Ea = sum(Ua.^2)*dt;  Ed = sum(Ud.^2)*dt;

fprintf('=== METRICAS ===\n');
fprintf('ANTES  : OS=%.1f%%  ts=%.3fs  rise=%.3fs  E_act=%.4f\n', osa, tsa, ra, Ea);
fprintf('DESPUES: OS=%.1f%%  ts=%.3fs  rise=%.3fs  E_act=%.4f\n', osd, tsd, rd, Ed);
fprintf('Reduccion overshoot: %.1f%%\n', (osa-osd)/osa*100);
fprintf('Reduccion settling : %.1f%% (ts<0.8s: %d)\n', (tsa-tsd)/tsa*100, tsd<0.8);
fprintf('Reduccion esfuerzo de actuacion: %.1f%%\n', (Ea-Ed)/Ea*100);

%% ---------------- Figuras ----------------
figure('Color','w');
plot(t, rad2deg(Ya),'r','LineWidth',1.4); hold on;
plot(t, rad2deg(Yd),'b','LineWidth',1.7);
yline(rad2deg(ref),'--k'); xline(0.8,'--g','ts<0.8s');
xlim([0 2.5]); grid on; xlabel('Tiempo (s)'); ylabel('Roll (grados)');
legend(sprintf('Antes  OS=%.0f%%',osa), sprintf('Despues  OS=%.0f%%',osd));
title('Respuesta al escalon: antes vs despues de sintonizar');

figure('Color','w');
plot(t, Ua,'r','LineWidth',1.0); hold on; plot(t, Ud,'b','LineWidth',1.3);
xlim([0 2]); grid on; xlabel('Tiempo (s)'); ylabel('Par motor (N m)');
legend('Antes','Despues'); title('Esfuerzo de control (la oscilacion gasta energia)');

figure('Color','w');
plot(t, rad2deg(Yaw),'r','LineWidth',1.1); hold on; plot(t, rad2deg(Ydw),'b','LineWidth',1.4);
yline(rad2deg(ref),'--k'); xlim([1.7 3]); grid on;
xlabel('Tiempo (s)'); ylabel('Roll (grados)');
legend('Antes','Despues'); title('Rechazo de rafaga de viento (pulso 0.30 N m)');

%% ================= funciones locales =================
function [Y,U] = sim_pd(Kp, Kd, ref, I, tau_m, tau_max, dt, t, wind)
    n = numel(t); phi=0; p=0; tau_act=0;
    Y=zeros(n,1); U=zeros(n,1);
    for k=1:n
        e = ref - phi;
        u = max(min(Kp*e - Kd*p, tau_max), -tau_max);   % PD + saturacion
        td = 0; if ~isempty(wind), td = wind(t(k)); end
        tau_act = tau_act + (u - tau_act)/tau_m*dt;      % dinamica actuador
        p   = p + (tau_act + td)/I*dt;                   % 2a ley (rotacion)
        phi = phi + p*dt;
        Y(k)=phi; U(k)=u;
    end
end

function [os,ts,rise] = metrics(Y, ref, t)
    os = max(0,(max(Y)-ref)/ref*100);
    idx = find(abs(Y-ref) > 0.02*ref, 1, 'last');
    ts = t(idx);
    i10 = find(Y>=0.1*ref,1); i90 = find(Y>=0.9*ref,1);
    rise = t(i90)-t(i10);
end
