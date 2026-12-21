"""Siguelíneas PD para el simulador, portado del firmware Arduino + FreeRTOS.

Las tareas de FreeRTOS se reproducen como métodos que se ejecutan cada cierto
número de pasos de simulación:
  - TaskLine        cada 16 ms  (control PD y detección de línea perdida)
  - TaskUltrasonic  cada 64 ms  (mediana de 3, frenada y fin de vuelta)
  - TaskPing        cada 4 s
Los mensajes que iban por el puerto serie al ESP se imprimen por consola.

run_sim.py llama a compute() una vez por paso de simulación (2 ms).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from sensors.line_sensors import LineSensorReading
from sensors.ultrasonic_sensor import UltrasonicReading

# --- Mismas constantes que en el .ino ---
BASE_SPEED = 160
SLOW_SPEED = 60
SEARCH_SPEED = 100
SEARCH_INNER = 0

KP_CENTERED = 0.14  # el sensor central ve la línea
KP_OFF_CENTER = 0.28  # el sensor central la ha perdido
KI = 0.0
KD = 0.14
INTEGRAL_MAX = 3000

LINE_THRESHOLD = 500
LOST_COUNT = 5

OBSTACLE_CM = 10
SLOW_DOWN_CM = 20
CLEAR_CM = 15
NO_ECHO = 999
ECHO_TIMEOUT_US = 6000  # timeout de pulseIn()

PERIOD_LINE_MS = 16
PERIOD_ULTRASONIC_MS = 64
PERIOD_PING_MS = 4000


def constrain(value, low, high):
    return max(low, min(value, high))


@dataclass
class SimpleLineFollower:
    """Mantiene el nombre de la clase original para no tener que tocar run_sim.py."""

    # Velocidad de rueda (rad/s) equivalente a PWM 255. Ajusta este valor para
    # que la velocidad simulada se parezca a la de tu coche real.
    max_wheel_rad_s: float = 20.0
    sim_step_ms: int = 2  # timestep de la escena de MuJoCo

    # Estado global
    time_ms: int = 0
    lap_running: bool = True  # en el coche real arranca al recibir READY
    approach_end: bool = False
    emergency_stop: bool = False
    total_readings: int = 0
    line_readings: int = 0

    # Estado de TaskLine
    line_lost: bool = False
    miss_count: int = 0
    last_error: int = 0
    prev_error: int = 0
    integral: int = 0
    was_seen: bool = False

    # Estado de TaskUltrasonic
    obstacle: bool = False
    readings: List[int] = field(default_factory=lambda: [NO_ECHO] * 3)
    index: int = 0

    # Última orden a los motores, en PWM (0..255)
    pwm: Tuple[int, int] = (0, 0)

    def compute(
        self,
        reading: LineSensorReading,
        ultrasonic: Optional[UltrasonicReading] = None,
    ) -> Tuple[float, float]:
        """Devuelve (vel_izq, vel_der) en rad/s."""
        if self.time_ms == 0:
            self._send("START_LAP")

        # Mismo orden que las prioridades de FreeRTOS: Line > Ultrasonic > Ping
        if self.time_ms % PERIOD_LINE_MS == 0:
            self._task_line(reading)
        if self.time_ms % PERIOD_ULTRASONIC_MS == 0:
            self._task_ultrasonic(ultrasonic)
        if self.lap_running and self.time_ms % PERIOD_PING_MS == 0:
            self._send("PING", t=self.time_ms)

        self.time_ms += self.sim_step_ms

        scale = self.max_wheel_rad_s / 255.0
        return self.pwm[0] * scale, self.pwm[1] * scale

    def _task_line(self, reading: LineSensorReading) -> None:
        left = reading.adc["L"]
        middle = reading.adc["M"]
        right = reading.adc["R"]

        seen = max(left, middle, right) > LINE_THRESHOLD

        if self.lap_running and not self.emergency_stop:
            if seen:
                error = right - left

                if not self.was_seen:
                    self.prev_error = error

                self.integral = constrain(self.integral + error, -INTEGRAL_MAX, INTEGRAL_MAX)
                derivative = error - self.prev_error
                self.prev_error = error
                self.last_error = error

                kp = KP_OFF_CENTER if middle < LINE_THRESHOLD else KP_CENTERED
                # int() trunca hacia cero, igual que la conversión en C++
                correction = int(kp * error + KI * self.integral + KD * derivative)

                base = SLOW_SPEED if self.approach_end else BASE_SPEED
                self.pwm = (
                    constrain(base + correction, 0, 255),
                    constrain(base - correction, 0, 255),
                )
            else:
                self.integral = 0
                if self.last_error > 0:
                    self.pwm = (SEARCH_SPEED, SEARCH_INNER)
                else:
                    self.pwm = (SEARCH_INNER, SEARCH_SPEED)
            self.was_seen = seen
        else:
            self.pwm = (0, 0)

        if not self.lap_running:
            return

        self.total_readings += 1
        if seen:
            self.line_readings += 1
            self.miss_count = 0
            if self.line_lost:
                self.line_lost = False
                self._send("LINE_FOUND")
                self._send("STOP_LINE_SEARCH")
        else:
            self.miss_count += 1
            if not self.line_lost and self.miss_count >= LOST_COUNT:
                self.line_lost = True
                self._send("LINE_LOST")
                self._send("INIT_LINE_SEARCH")

    def _task_ultrasonic(self, ultrasonic: Optional[UltrasonicReading]) -> None:
        self.readings[self.index] = self._distance_cm(ultrasonic)
        self.index = (self.index + 1) % 3
        distance = sorted(self.readings)[1]  # median3()

        if distance <= OBSTACLE_CM:
            self.emergency_stop = True
            self.approach_end = False
            self.pwm = (0, 0)
        elif distance < SLOW_DOWN_CM:
            self.approach_end = True
        elif distance > CLEAR_CM:
            self.emergency_stop = False
            self.approach_end = False

        if not self.obstacle and distance <= OBSTACLE_CM:
            self.obstacle = True

            if self.lap_running:
                lap_time = self.time_ms
                self.lap_running = False
                visible = (
                    self.line_readings * 10000 // self.total_readings
                    if self.total_readings
                    else 0
                )
                self._send("OBSTACLE_DETECTED", d=distance)
                self._send("END_LAP", t=lap_time)
                self._send("VISIBLE_LINE", v=visible)
        elif self.obstacle and distance > CLEAR_CM:
            self.obstacle = False

    @staticmethod
    def _distance_cm(ultrasonic: Optional[UltrasonicReading]) -> int:
        """Equivalente a readDistanceCm(): centímetros enteros o NO_ECHO."""
        if (
            ultrasonic is None
            or not ultrasonic.valid
            or ultrasonic.echo_us > ECHO_TIMEOUT_US
        ):
            return NO_ECHO
        return int(ultrasonic.echo_us * 0.0343 / 2.0)

    @staticmethod
    def _send(action: str, **values: int) -> None:
        extra = "".join(f',"{key}":{value}' for key, value in values.items())
        print(f'\n{{"a":"{action}"{extra}}}', flush=True)

