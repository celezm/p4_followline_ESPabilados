# Práctica 4: Follow Line
Repositorio para la práctica 4 de la asignatura "Sistemas Empotrados y de Tiempo Real".

## Componentes: Grupo 8 - ESPabilados
- Mario Casero Sández ([MarioC05](https://github.com/MarioC05))
- Claudia Élez Mencía ([celezm](https://github.com/celezm))

El blog de la práctica se encuentra en [docs](./docs) y publicado como blog en [https://celezm.github.io/p4_followline_ESPabilados/](https://celezm.github.io/p4_followline_ESPabilados/)


## Estructura del código

```bash
├── README.md
├── line_follower.py                         # prueba para el simulador en Mujoco
├── docs/                                    # web/blog del proyecto
└── src
    ├── arduino_uno
    │   ├── siguelineas_comportamiento_seguro/   # versión segura
    │   ├── siguelineas_comportamiento_rapido/   # versión rápida
    │   └── pruebas_previas/                     # anteriores y tests de hardware
    └── esp32
        └── comms_esp32
            ├── comms_esp32.ino
            └── example_data.h                   # plantilla tipo data.h
```

## Desarrollo de la práctica

Se ha desarrollado un código para cada placa, por un lado: el Arduino se encarga del código del siguelineas y la ESP32 se encarga de la comunicación MQTT. 

#### Tareas de FreeRTOS

En el Arduino UNO hemos utilizado FreeRTOS para gestionar las diferentes tareas en tiempo real. El tick de FreeRTOS en el UNO dura 16 ms, por lo que todos los periodos son múltiplos de él, y la librería solo admite 4 prioridades (0 a 3). Hemos asignado las prioridades dependiendo de la urgencia de las tareas y del riesgo que corremos si alguna se retrasa: las tareas del siguelineas y el ultrasonidos (que evitan que el coche descarrile o choque) tienen más prioridad que las de comunicación y ping, (que solo se encargan de actualizar al servidor del estado del robot).

| Tarea | Periodo | Prioridad | Pila | Qué hace |
|---|---|---|---|---|
| `TaskLine` | 16 ms | 3 | 160 | Lectura de los IR, control PD, motores, búsqueda de línea y LED |
| `TaskUltrasonic` | 32 ms | 2 | 128 | Lectura del ultrasonidos, frenada y fin de vuelta |
| `TaskComms` | Aperiódica | 1 | 192 | Comunicación serie con la ESP32 |
| `TaskPing` | 4000 ms | 0 | 100 | Mensaje `PING` |

Algunas decisiones de diseño:
- `TaskLine` y `TaskUltrasonic` usan `xTaskDelayUntil`, para que el periodo sea exacto y no se acumule delay.
- `TaskComms` es aperiódica: se activa cuando llega un mensaje por el puerto serie o hay algo en la cola.
- Ninguna tarea escribe directamente por el puerto serie. Cuando tienen algo que contar, meten un código de mensaje en una cola de 8 elementos, y `TaskComms` es la única que lo lee y lo imprime. Así, la lentitud del puerto serie (9600 baudios) no retrasa a las tareas críticas.
- Con un tick de 16 ms no se puede mandar el ping en el milisegundo exacto con `vTaskDelay`. `TaskPing` duerme hasta unos 20 ms antes y espera activamente el último tramo. Al tener la prioridad más baja, el resto de tareas la interrumpen cuando lo necesitan.
- La medida del ultrasonidos bloquea mientras espera el eco (`pulseIn`), por lo que limitamos la espera a 6 ms y suspendemos el planificador durante la medida.

#### Control

Para el desarrollo del siguelineas, se ha implementado un controlador PD sobre el error entre los infrarrojos derecho e izquierdo (`error = derecho - izquierdo`).

Comenzamos con un valor fijo, pero nos dió problemas en las curvas, por lo que decidimos hacer un PD "variable", que aumentase la KP en función del valor del sensor central. Al principio lo hacíamos de 0.06 a 0.1, y tras las pruebas en el circuito los valores finales son otros. Si el sensor central no detecta la línea (que significa que el robot se ha desviado y está en alguna curva), aumentamos la KP (y en la versión rápida además reducimos la velocidad base) para que el giro sea más pronunciado:

```cpp
if (middle < LINE_THRESHOLD) {
    KP = 0.24;
    base = BASE_CURVE;
} else {
    KP = 0.12;
    base = BASE_STRAIGHT;
}

correction = KP * error + KI * integral + KD * derivative;
leftSpeed  = constrain(base + correction, 0, 255);
rightSpeed = constrain(base - correction, 0, 255);
```

Por otro lado, decidimos mantener nulo el componente integral (está implementado, pero no lo usamos porque no hay un error persistente del que preocuparnos), dejando los siguientes valores:

| Parámetro | Versión segura | Versión rápida |
|---|---|---|
| Velocidad base | 140 | 220 en recta / 130 en curva |
| KP | 0.12 en recta / 0.30 en curva | 0.12 en recta / 0.24 en curva |
| KD | 0.35 | 0.4 |
| KI | 0.0 | 0.0 |
| Velocidad al acercarse al obstáculo | 60 | 60 |


#### Búsqueda de línea

Si los 3 sensores infrarrojos obtienen mediciones inferiores al umbral (`LINE_THRESHOLD`, 500) durante 5 ciclos seguidos (80 ms), damos la línea por perdida y enviamos `LINE_LOST` e `INIT_LINE_SEARCH`. Esperamos varios ciclos para no confundir un fallo puntual de los sensores con una pérdida real. La búsqueda tiene dos fases:

1. **Fase 1** (primeros 2 s): el coche gira sobre sí mismo en la dirección del último error detectado.
2. **Fase 2** (pasados 2 s): el coche empieza a describir una trayectoria circular con un radio cada vez más amplio. Para ello, la velocidad de las dos ruedas crece con el tiempo que lleva sin ver la línea.

Al encontrar la línea de nuevo se envían `LINE_FOUND` y `STOP_LINE_SEARCH`.

#### Parada ante el obstáculo

El ultrasonidos mide la distancia delante del robot cada 32 ms, gracias a `TaskUltrasonic`. Para evitar que una lectura errónea provoque una parada falsa, usamos la mediana de las 3 últimas medidas. Con esa distancia aplicamos tres umbrales:

| Distancia | Efecto |
|---|---|
| Menos de 20 cm | El coche reduce la velocidad base (aproximación), para no tener que frenar de golpe |
| 10 cm o menos | El coche se detiene por completo y termina la vuelta |
| Más de 15 cm | Se libera la parada |

Entre 10 y 15 cm se mantiene el estado anterior (histéresis), para que el ruido del sensor no haga que el coche pare y arranque continuamente. Tras detenerse, el coche espera 5 ciclos (unos 160 ms) antes de mandar `OBSTACLE_DETECTED`, `END_LAP` y `VISIBLE_LINE`, para que la distancia enviada sea la del coche ya parado. El porcentaje de línea visible es el número de lecturas en las que algún sensor detectó la línea entre las lecturas totales.

### ESP32

Para la comunicación MQTT, se ha desarrollado un código para la ESP32, en el cual, se lee del puerto serie y en función del
mensaje leido, se genera el mensaje para MQTT en el formato correcto.

La ESP32 se conecta a la red eduroam y al servidor MQTT para publicar los mensajes en el topic `/SETR/2026/8/`, añadiendo nuestro nombre del equipo e id. Mientras está funcionando, mantiene la conexión abierta con un ping MQTT cada 30 s y vuelve a conectarse si pierde la WiFi o el servidor. Para la conexión con eduroam, las credenciales están en un fichero `data.h` que no se sube al repositorio (`example_data.h` es una plantilla para no publicar nuestros datos).

### Comunicación serie Arduino - ESP32

Para comunicar ambas placas, hemos desarrollado un protocolo serial, que consiste en mandar un mensaje tipo .json, pero más sencillo y corto que el que se publica en MQTT, dependiendo del tipo de acción, para que la ESP32 "decida" qué publicar y rellenar los campos pendientes (tiempo / id / nombre de grupo). Se usa una velocidad de 9600 baudios y cada mensaje va en una línea terminada en salto de línea, que es lo que permite al receptor saber dónde acaba.

#### Formato de los mensajes

Estos son los posibles campos que pudiera tener un mensaje, varían en función de la situación, el
único campo que no es opcional es el de acción, los demás pueden no estar.

```cpp
{
    "a": "ACTION_STR", // START_LAP, END_LAP, PING, LINE_LOST, INIT_LINE_SEARCH, LINE_FOUND, STOP_LINE_SEARCH, OBSTACLE_DETECTED, VISIBLE_LINE
    "t": time,
    "d": obstacle_cms,
    "v": visible_line
}
```

| Campo | Significado |
|---|---|
| `a` | Acción (tipo de mensaje) |
| `t` | Tiempo en ms desde el inicio de la vuelta (`PING`, `END_LAP`) |
| `d` | Distancia al obstáculo en cm (`OBSTACLE_DETECTED`) |
| `v` | Porcentaje de línea visible multiplicado por 100 (`VISIBLE_LINE`) |

#### Arranque: "handshake" READY / ACK

El coche no puede empezar la vuelta hasta que la ESP32 confirme que tiene WiFi y conexión con el servidor MQTT. Para ello, la ESP32 manda `{"a":"READY"}` cada 500 ms mientras esté conectada y no haya recibido la confirmación del Arduino. El Arduino responde `{"a":"ACK"}` y envia `START_LAP` una sola vez y empieza la vuelta. Si la ESP32 pierde la conexión, vuelve a mandar `READY`. El Arduino responde `ACK`, pero no reinicia la vuelta.

#### Mensajes ESP32 → Arduino

| Acción | Cuándo |
|---|---|
| `READY` | Cada 500 ms mientras haya WiFi y MQTT y no se haya recibido `ACK` |

#### Mensajes Arduino → ESP32

| Acción | Campos | Generado por | En MQTT |
|---|---|---|---|
| `ACK` | - | `TaskComms` | No se publica |
| `START_LAP` | - | `TaskComms` | Sin campos extra |
| `PING` | `t` | `TaskPing` | `time` |
| `LINE_LOST` | - | `TaskLine` | Sin campos extra |
| `INIT_LINE_SEARCH` | - | `TaskLine` | Sin campos extra |
| `LINE_FOUND` | - | `TaskLine` | Sin campos extra |
| `STOP_LINE_SEARCH` | - | `TaskLine` | Sin campos extra |
| `OBSTACLE_DETECTED` | `d` | `TaskUltrasonic` | `distance` |
| `END_LAP` | `t` | `TaskUltrasonic` | `time` |
| `VISIBLE_LINE` | `v` | `TaskUltrasonic` | `value` (`v` / 100, con 2 decimales) |

#### Procesado de los mensajes

En el Arduino, `TaskComms` va guardando los caracteres que llegan hasta encontrar el salto de línea. Si la línea contiene `READY`, responde `ACK` y arranca la vuelta. Para enviar, las demás tareas meten un código en la cola y `TaskComms` lo convierte en el JSON correspondiente y lo imprime.

En la ESP32, se lee el puerto serie hasta el salto de línea, se interpreta como json, se ignora el `ACK` y se construye el mensaje final que se publica en MQTT con `team_name`, `id` y `action`, renombrando los campos opcionales (`t` a `time`, `d` a `distance` y `v` a `value`). Lo que no es un JSON válido (por ejemplo, los textos de depuración del Arduino al arrancar) se descarta.

### Simulador

Antes de probar en el circuito real, hemos hecho pruebas del algoritmo en el simulador de [MuJoCo del Smart Robot Car](https://github.com/rocapal/smart-robot-car-mujoco/), para lo que se modificó el fichero [`line_follower.py`](line_follower.py). Las tareas de FreeRTOS se reproducen como métodos que se ejecutan cada cierto número de pasos de simulación (el simulador llama a `compute()` cada 2 ms), respetando el orden de prioridades: línea cada 16 ms, ultrasonidos cada 64 ms y ping cada 4 s. Los mensajes que en el coche real van por el puerto serie se imprimen por consola.

## Resultados

Estos son los resultados de una ejecución de cada versión en el circuito del laboratorio. Los logs MQTT completos y los vídeos están en el [blog](https://celezm.github.io/p4_followline_ESPabilados/).

| | Versión segura | Versión rápida |
|---|---|---|
| Tiempo de vuelta | 11,50 s | 9,70 s |
| Distancia de parada | 6 cm | 5 cm |
| Línea visible | 93,97 % | 89,68 % |
| Pérdidas recuperadas | 1 | 4 |

La versión rápida reduce el tiempo de vuelta en 1,8 s (un 15,7 %) respecto a la segura, pero pierde la línea cuatro veces en lugar de una.

