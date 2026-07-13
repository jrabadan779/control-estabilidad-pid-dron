# Control de estabilidad PID para quadcopter (eje de roll)

Diseño y sintonización de un controlador de actitud para un quadcopter, modelado
en MATLAB/Simulink. Trabajo sobre el eje de roll (que por simetría vale también
para pitch) y comparo un controlador mal sintonizado, que oscila, con uno bien
sintonizado. Mido la mejora en sobreimpulso, tiempo de establecimiento y esfuerzo
de control, y pruebo el rechazo a una ráfaga de viento.

Todo es simulación, no tengo el dron físico. El modelo está linealizado en torno
al vuelo estacionario (ángulos pequeños), que es lo válido para estabilización.

## Resultados

| Métrica | Antes (mal sintonizado) | Después | Mejora |
|---|---|---|---|
| Sobreimpulso | 71.6% | 5.2% | -92.7% |
| Tiempo de establecimiento (banda 2%) | 3.78 s | 0.524 s | -86% |
| Esfuerzo de control (∫u²dt) | 0.0135 | 0.0027 | -80% |
| Desviación ante ráfaga (0.3 N·m) | 29.2° | 16.6° | mejor rechazo |

El objetivo de establecerse en menos de 0.8 s se cumple con margen (0.524 s).

![Respuesta al escalon](media/p3_step.png)

## El modelo

En el eje de roll, la diferencia de empuje entre los motores de un lado y otro
genera un par τ. Ese par produce rotación según la segunda ley de Newton:

```
τ = I·φ̈   →   G(s) = φ(s)/τ(s) = 1/(I·s²)
```

Es un doble integrador: dos polos en el origen, planta inestable. Ahí está la
razón de que un dron necesite control para no volcar. Le añado la dinámica del
motor+ESC como un primer orden 1/(τ_m·s+1), que mete el retardo de fase que en la
práctica limita cuánto puedo subir las ganancias antes de que el lazo se vuelva
inestable. Uso I=0.0075 kg·m² y τ_m=0.02 s, valores típicos de un frame pequeño
de unos 350 g.

![Diagrama de bloques en Simulink](media/diagrama_simulink.png)

## Por qué PD y no PID

Esto me costó un rato entenderlo bien. El doble integrador es un sistema tipo-2,
así que ya tiene error nulo al escalón sin necesidad de término integral. Cuando
probé a meter la I, el lazo se me iba a inestable con facilidad (la integral lo
convierte en tipo-3, que es mucho más propenso a oscilar). Lo que estabiliza de
verdad esta planta es la acción derivativa, que aporta el amortiguamiento. Así
que la clave de toda la sintonización acaba siendo la Kd.

## De dónde sale cada mejora

El "antes" y el "después" usan la misma Kp (o sea, la misma velocidad de
respuesta), solo cambia la Kd:

- Con Kd baja el sistema está poco amortiguado: se pasa de largo, oscila y tarda en asentarse. Ese es el "antes".
- Con la Kd correcta se amortigua, clava el objetivo y no oscila. Ese es el "después".

La reducción de esfuerzo de control sale de ahí: cuando el "antes" oscila, los
motores están constantemente revirtiendo el par alrededor del objetivo, gastando
energía de actuación sin hacer trabajo útil. Al eliminar la oscilación, ese gasto
cae un 80%.

![Esfuerzo de control](media/p3_effort.png)

## Sobre la métrica de energía (nota honesta)

El esfuerzo de control (∫u²dt) es un proxy de la energía que se disipa en la
actuación, y su reducción refleja lo que se ahorra al quitar la oscilación. No lo
traduzco a un porcentaje de autonomía de batería, porque no sería honesto: la
autonomía real la domina el empuje de sustentación y depende de la eficiencia de
los ESCs, la curva de descarga de la LiPo, la aerodinámica y el peso, nada de lo
cual está en este modelo de control. Así que reporto lo que sí puedo medir: -80%
de esfuerzo de control.

## Rechazo de ráfaga

Para simular una ráfaga meto un pulso de par perturbador de 0.30 N·m durante
150 ms y miro cuánto se desvía el dron y cuánto tarda en recuperar. El controlador
sintonizado se desvía la mitad y vuelve al sitio sin oscilar, mientras que el mal
sintonizado pega un bandazo grande y se pone a oscilar.

![Rechazo de rafaga](media/p3_wind.png)

## Sobre el término derivativo

La D actúa sobre la medida de velocidad angular, no sobre el error. Es una
decisión a propósito: hacerlo sobre el error metería un cero en la función de
transferencia que dispara el sobreimpulso (lo comprobé, pasa del 5% al 31%), y
además provoca el "derivative kick" cuando cambia la referencia. En un dron real
hay otro motivo para tratar la D con cuidado: el giroscopo tiene ruido y una Kd
alta lo amplifica, haciendo temblar los motores, así que en hardware la D iría
además con un filtro paso-bajo.

## Validación por doble método

No me fié de una sola simulación. El resultado está comprobado por dos vías
independientes que dan lo mismo:

1. `control_dron.m`: integración por pasos (Euler, dt=2e-4) con saturación de actuadores incluida.
2. `verificar2.m`: reconstrucción del lazo con Control System Toolbox (tf/feedback) y stepinfo.

Ambos dan sobreimpulso ~5.2% y establecimiento 0.524 s. Que coincidan un
integrador propio y las funciones nativas de MATLAB es lo que me da confianza en
los números.

## Archivos

```
matlab/
  control_dron.m     simulacion antes/despues + rafaga + metricas + figuras
  construir_lazo.m   construye el modelo Simulink por codigo (el diagrama de bloques)
  verificar2.m       verificacion independiente con Control System Toolbox
media/
  p3_step.png        respuesta al escalon
  p3_effort.png      esfuerzo de control
  p3_wind.png        rechazo de rafaga
  diagrama_simulink.png
```

## Ejecutar

```matlab
control_dron     % metricas por consola + las 3 figuras
verificar2       % comprobacion independiente
construir_lazo   % genera el modelo Simulink
```
