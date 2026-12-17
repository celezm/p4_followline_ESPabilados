# Práctica 4: Follow Line
Repositorio para la práctica 4 de la asignatura "Sistemas Empotrados y de Tiempo Real".

## Componentes: Grupo 8 - ESPabilados
- Mario Casero Sández
- Claudia Élez Mencía

## Estructura del código:
```bash
├── README.md
└── src
    ├── arduino_uno
    │   ├── freertos_arduino_p1
    │   │   └── freertos_arduino_p1.ino
    └── esp32
        └── comms_esp32
            ├── comms_esp32.ino
            └── data.h # Ejemplo

```

## Desarrollo de la práctica

Se ha desarrollado un código para cada placa, por un lado: el Arduino se encarga del código del siguelineas y el ESP32 que se encarga de la comunicación MQTT.

### Arduino UNO:

Para el desarrollo del siguelineas, se ha implementado un controlador PID.

Comenzamos con un valor fijo, pero nos dió problemas en las curvas, por lo que decidimos hacer un PID "variable", que aumentase de 0.06 a 0.1 en función del valor del sensor central. 

```cpp

    if (middle < LINE_THRESHOLD) {
        KP = 0.1;
    } else {
        KP = 0.06;
    }

```


Por otro lado, decidimos mantener nulo el componente integral, dejando los siguientes valores:

```cpp
KP = 0.06 / 0.1
KD = 0.12
KI = 0.0
```

### ESP32:

Para la comunicación MQTT, se ha desarrollado un código para la ESP32, en el cual, se lee del puerto serie y en función del
mensaje leido, se genera el mensaje para MQTT en el formato correcto.

### Comunicación serie Arduino - ESP32: 

Para comunicar ambas placas, hemos desarrollado un protocolo serial, que consiste en mandar un mensaje tipo json, pero más sencillo y corto, dependiendo del tipo de acción, para que la ESP32 "decida" qué publicar y rellenar los campos pendientes (tiempo / id / nombre de grupo).


Estos son los posibles campos que pudiera tener un mensaje, varían en función de la situación, el
único campo que no es opcional es el de acción, los demás pueden no estar.

```cpp
{
    "a": "ACTION_STR", // Puede ser LAP_START/END, PING, LINE_LOST/FOUND, OBSTACLE_DETECTED, VISIBLE_LINE   
    "t": time,
    "d": obstacle_cms,
    "v": visible_line
}

```
