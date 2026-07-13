# Control de estabilidad PID para quadcopter (roll) — MATLAB/Simulink

Diseño y sintonización de un controlador de actitud (eje de roll) para un
quadcopter, modelado en MATLAB/Simulink. Se compara un controlador mal
sintonizado (subamortiguado, oscila) con uno bien sintonizado, y se mide la
mejora en overshoot, tiempo de establecimiento y esfuerzo de control, además
del rechazo a ráfagas de viento.

Todo en simulación (sin hardware). Modelo linealizado en torno al vuelo
estacionario, ángulos pequeños, un eje (roll = pitch por simetría).

## Métricas (medidas en simulación)

| Métrica                          | Antes  | Después | Mejora   |
|----------------------------------|--------|---------|----------|
| Overshoot                        | 71.6%  | 5.2%    | -92.7%   |
| Settling time (banda 2%)         | 3.78 s | 0.524 s | -86%     |
| Esfuerzo de control (∫u²dt)      | 0.0135 | 0.0027  | -80%     |
| Desviación ante ráfaga (0.3 N·m) | 29.2°  | 16.6°   | mejor    |

El objetivo de settling <0.8 s se cumple (0.524 s).

## Modelo de la planta

En un eje de roll, la diferencia de empuje entre motores genera un par τ que,
por la 2ª ley de Newton para rotación, produce aceleración angular:

```
τ = I·φ̈   →   G(s) = φ(s)/τ(s) = 1/(I·s²)
```

Es un **doble integrador**: dos polos en el origen, planta inestable. Por eso
necesita control. Se añade la dinámica del actuador (motor+ESC) como primer
orden 1/(τ_m·s+1), que introduce el retardo de fase que limita cuánto se puede
subir la ganancia. Parámetros: I=0.0075 kg·m², τ_m=0.02 s.

## Por qué PD y no PID

El doble integrador es un sistema tipo-2: ya tiene error nulo al escalón sin
necesidad de integral. Añadir el término integral lo vuelve tipo-3 y muy
propenso a oscilar (lo comprobé: con integral el lazo se desestabilizaba con
facilidad). La estabilización se consigue con la acción derivativa, que aporta
el amortiguamiento. La clave de la sintonización es la Kd.

## De dónde sale cada mejora

- **Overshoot y settling:** el "antes" tiene Kd baja (poco amortiguado), oscila y tarda en asentarse. El "después" tiene la Kd correcta: se amortigua y clava el objetivo.
- **Esfuerzo de control / energía:** la oscilación del "antes" hace que los motores reviertan par una y otra vez alrededor del objetivo, gastando energía de actuación sin trabajo útil. El "después", al no oscilar, usa un 80% menos de esfuerzo (∫u²dt).

## Nota honesta sobre la métrica de energía

El esfuerzo de control (∫u²dt) es un proxy de la energía disipada en la
actuación (pérdidas I²R en los motores), y su reducción refleja la energía que
se ahorra al eliminar la oscilación. **No** equivale directamente a un % de
autonomía de batería: la autonomía real está dominada por el empuje de
sustentación y depende de eficiencia de ESCs, curva de la LiPo, aerodinámica y
peso, que este modelo de control no incluye. Por eso reporto la reducción de
esfuerzo de control medida (-80%), no un porcentaje de batería.

## Sobre el ruido del giroscopo (por qué D con filtro en hardware)

El término derivativo actúa sobre la medida de velocidad angular. En un dron
real, el giroscopo tiene ruido, y una Kd alta lo amplifica y hace temblar los
motores (chatter). Por eso en implementación real la D va con un filtro
paso-bajo. En esta simulación la planta es limpia; el filtro se documenta como
la decisión de diseño que se aplicaría sobre el sensor real.

## Archivos

```
matlab/
  control_dron.m    # simulacion antes/despues + rafaga + metricas + figuras
  construir_lazo.m  # construye el lazo en Simulink por codigo (diagrama de bloques)
media/
  p3_step.png       # respuesta al escalon
  p3_effort.png     # esfuerzo de control
  p3_wind.png       # rechazo de rafaga
```

## Ejecutar

```matlab
control_dron       % genera metricas por consola + las 3 figuras
construir_lazo     % construye y simula el modelo Simulink (para la captura del diagrama)
```
