#include <Arduino_FreeRTOS.h>
#include <queue.h>
#include <FastLED.h>

#define TRIG_PIN 13
#define ECHO_PIN 12

#define PIN_ITR20001_LEFT   A2
#define PIN_ITR20001_MIDDLE A1
#define PIN_ITR20001_RIGHT  A0

#define PIN_Motor_STBY 3
#define PIN_Motor_AIN_1 7
#define PIN_Motor_PWMA 5
#define PIN_Motor_BIN_1 8
#define PIN_Motor_PWMB 6

#define BASE_SPEED 140
#define SEARCH_SPEED 80
#define SEARCH_INNER 0
// #define KP 0.06
#define KI 0.0
#define KD 0.35
#define INTEGRAL_MAX 3000

#define PIN_RBGLED 4
#define NUM_LEDS 1

#define LINE_THRESHOLD 500
#define LOST_COUNT 5

#define OBSTACLE_CM 10
#define SLOW_DOWN_CM 20
#define CLEAR_CM 15
#define NO_ECHO 999

#define PERIOD_LINE 16
#define PERIOD_ULTRASONIC 32
#define PERIOD_PING 4000

#define MSG_PING 0
#define MSG_OBSTACLE 1
#define MSG_END_LAP 2
#define MSG_VISIBLE_LINE 3
#define MSG_LINE_LOST 4
#define MSG_INIT_LINE_SEARCH 5
#define MSG_LINE_FOUND 6
#define MSG_STOP_LINE_SEARCH 7

QueueHandle_t msgQueue;
CRGB leds[NUM_LEDS];

volatile bool espReady = false;
volatile bool lapRunning = false;
volatile bool aproachEnd = false;
volatile bool emergencyStop = false;
volatile bool stopPending = false;
volatile unsigned long lapStart = 0;
volatile unsigned long totalReadings = 0;
volatile unsigned long lineReadings = 0;

volatile int loopsWithoutStop = 0;
volatile int obstacleDistance = 0;
volatile unsigned long lapTime = 0;
volatile unsigned long visibleLine = 0;

char line[32];
int len = 0;

volatile float KP = 0.06;

void sendMsg(byte type)
{
  xQueueSend(msgQueue, &type, 0);
}

void printMsg(byte type)
{
  switch (type) {
    case MSG_PING:
      if (!lapRunning) {
        return;
      }
      Serial.print(F("{\"a\":\"PING\",\"t\":"));
      Serial.print(millis() - lapStart);
      Serial.println(F("}"));
      break;
    case MSG_OBSTACLE:
      Serial.print(F("{\"a\":\"OBSTACLE_DETECTED\",\"d\":"));
      Serial.print(obstacleDistance);
      Serial.println(F("}"));
      break;
    case MSG_END_LAP:
      Serial.print(F("{\"a\":\"END_LAP\",\"t\":"));
      Serial.print(millis() - lapStart);
      Serial.println(F("}"));
      break;
    case MSG_VISIBLE_LINE:
      Serial.print(F("{\"a\":\"VISIBLE_LINE\",\"v\":"));
      Serial.print(visibleLine);
      Serial.println(F("}"));
      break;
    case MSG_LINE_LOST:
      Serial.println(F("{\"a\":\"LINE_LOST\"}"));
      break;
    case MSG_INIT_LINE_SEARCH:
      Serial.println(F("{\"a\":\"INIT_LINE_SEARCH\"}"));
      break;
    case MSG_LINE_FOUND:
      Serial.println(F("{\"a\":\"LINE_FOUND\"}"));
      break;
    case MSG_STOP_LINE_SEARCH:
      Serial.println(F("{\"a\":\"STOP_LINE_SEARCH\"}"));
      break;
  }
}

int readDistanceCm()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  vTaskSuspendAll();
  long duration = pulseIn(ECHO_PIN, HIGH, 6000);
  xTaskResumeAll();
  if (duration == 0) {
    return NO_ECHO;
  }
  return duration / 58.3; // es equivalente a: duration * 0.0343 / 2.0, se ha cambiado por "optimizar"
}

void setMotor(int pinDir, int pinPwm, int speed)
{
  if (speed >= 0) {
    digitalWrite(pinDir, HIGH);
  } else {
    digitalWrite(pinDir, LOW);
    speed = -speed;
  }
  if (speed > 255) {
    speed = 255;
  }
  analogWrite(pinPwm, speed);
}

void setMotors(int left, int right)
{
  setMotor(PIN_Motor_BIN_1, PIN_Motor_PWMB, left);
  setMotor(PIN_Motor_AIN_1, PIN_Motor_PWMA, right);
}

int median3(int a, int b, int c)
{
  if ((a <= b && b <= c) || (c <= b && b <= a)) {
    return b;
  }
  if ((b <= a && a <= c) || (c <= a && a <= b)) {
    return a;
  }
  return c;
}

static void TaskLine(void* pvParameters)
{
  TickType_t xLastWakeTime = xTaskGetTickCount();
  bool lineLost = false;
  int missCount = 0;
  int ledState = -1;
  int lastError = 0;
  int prevError = 0;
  long integral = 0;
  bool wasSeen = false;
  long lastSeen = 0;

  while (1)
  {
    int left = analogRead(PIN_ITR20001_LEFT);
    int middle = analogRead(PIN_ITR20001_MIDDLE);
    int right = analogRead(PIN_ITR20001_RIGHT);

    bool seen = left > LINE_THRESHOLD || middle > LINE_THRESHOLD || right > LINE_THRESHOLD;

    if (seen != ledState) {
      ledState = seen;
      if (seen) {
        leds[0] = CRGB::Green;
      } else {
        leds[0] = CRGB::Red;
      }
      FastLED.show();
    }

    if (lapRunning && !emergencyStop) {
      if (seen) {
        long error = (long)(right - left); // * 1000 / (left + middle + right);
        // Serial.print("Error: ");
        // Serial.println(error);

        if (!wasSeen) {
          prevError = error;
        }

        integral += error;
        integral = constrain(integral, -INTEGRAL_MAX, INTEGRAL_MAX);
        int derivative = error - prevError;
        prevError = error;
        lastError = error;

        if (middle < LINE_THRESHOLD) {
          KP = 0.30;
        } else {
          KP = 0.12;
        }

        int correction = KP * error + KI * integral + KD * derivative;
        int leftSpeed = constrain(BASE_SPEED + correction, 0, 255);
        int rightSpeed = constrain(BASE_SPEED - correction, 0, 255);

        setMotors(leftSpeed, rightSpeed);

        if (aproachEnd) {
          int correction = KP * error + KI * integral + KD * derivative;
          int leftSpeed = constrain(60 + correction, 0, 255);
          int rightSpeed = constrain(60 - correction, 0, 255);
          setMotors(leftSpeed, rightSpeed);
        }

      } else {
        double timeLost = (millis() - lastSeen) * 0.05;
        if (timeLost > 100) {
          if (lastError > 0) {
            integral = 0;
            setMotors(SEARCH_SPEED+timeLost, -SEARCH_SPEED+timeLost);
          } else {
            integral = 0;
            setMotors(-SEARCH_SPEED+timeLost, SEARCH_SPEED+timeLost);
          }
        } else {
          if (lastError > 0) {
            integral = 0;
            setMotors(SEARCH_SPEED, -SEARCH_SPEED);
          } else {
            integral = 0;
            setMotors(-SEARCH_SPEED, SEARCH_SPEED);
          }
        }
      }
      wasSeen = seen;
    } else {
      setMotors(0, 0);
    }

    if (lapRunning) {
      totalReadings++;
      if (seen) {
        lineReadings++;
      }

      if (seen) {
        missCount = 0;
        if (lineLost) {
          lineLost = false;
          lastSeen = 0;
          sendMsg(MSG_LINE_FOUND);
          sendMsg(MSG_STOP_LINE_SEARCH);
        }
      } else {
        missCount++;
        if (!lineLost && missCount >= LOST_COUNT) {
          lineLost = true;
          lastSeen = millis();
          sendMsg(MSG_LINE_LOST);
          sendMsg(MSG_INIT_LINE_SEARCH);
        }
      }
    }

    xTaskDelayUntil(&xLastWakeTime, (PERIOD_LINE / portTICK_PERIOD_MS));
  }
}

static void TaskUltrasonic(void* pvParameters)
{
  TickType_t xLastWakeTime = xTaskGetTickCount();
  bool obstacle = false;
  int readings[3] = {NO_ECHO, NO_ECHO, NO_ECHO};
  int index = 0;
  int distance;

  while (1)
  {
    readings[index] = readDistanceCm();
    index = (index + 1) % 3;
    distance = median3(readings[0], readings[1], readings[2]);

    if (distance <= OBSTACLE_CM) {
      emergencyStop = true;
      aproachEnd = false;
      setMotors(0, 0);
    } else if (distance < SLOW_DOWN_CM) {
      aproachEnd = true;
    } else if (distance > CLEAR_CM) {
      emergencyStop = false;
      aproachEnd = false;
    }

    if (!obstacle && distance <= OBSTACLE_CM) {
      obstacle = true;

      if (lapRunning) {
        lapTime = millis() - lapStart;
        lapRunning = false;
        stopPending = true;
        loopsWithoutStop = 0;

        obstacleDistance = distance;
        if (totalReadings > 0) {
          visibleLine = lineReadings * 10000UL / totalReadings;
        }
      }
    } else if (obstacle && distance > CLEAR_CM) {
      obstacle = false;
    } 
    
    if (obstacle && stopPending) {
      if (loopsWithoutStop < 5) {
        loopsWithoutStop += 1;
      } else {
        obstacleDistance = distance;
        stopPending = false;
        sendMsg(MSG_OBSTACLE);
        sendMsg(MSG_END_LAP);
        sendMsg(MSG_VISIBLE_LINE);
      }
    }

    xTaskDelayUntil(&xLastWakeTime, (PERIOD_ULTRASONIC / portTICK_PERIOD_MS));
  }
}

static void TaskPing(void* pvParameters)
{
  while (!lapRunning) {
    vTaskDelay(1);
  }

  unsigned long nextPing = lapStart;

  while (lapRunning)
  {
    long remaining = (long)(nextPing - millis());

    if (remaining > 20) {
      vTaskDelay(1);
    } else {
      while ((long)(millis() - nextPing) < 0) {
      }
      sendMsg(MSG_PING);
      nextPing += PERIOD_PING;
    }
  }

  vTaskDelete(NULL);
}

static void TaskComms(void* pvParameters)
{
  byte type;

  while (1)
  {
    while (Serial.available()) {
      char c = Serial.read();

      if (c == '\n') {
        line[len] = '\0';
        if (strstr(line, "READY") != NULL) {
          Serial.println(F("{\"a\":\"ACK\"}"));

          if (!espReady) {
            espReady = true;
            lapStart = millis();
            Serial.println(F("{\"a\":\"START_LAP\"}"));
            lapRunning = true;
          }
        }
        len = 0;
      } else if (c != '\r' && len < 31) {
        line[len] = c;
        len++;
      }
    }

    if (xQueueReceive(msgQueue, &type, 1) == pdTRUE) {
      printMsg(type);
    }
  }
}

void setup()
{
  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(PIN_Motor_STBY, OUTPUT);
  pinMode(PIN_Motor_AIN_1, OUTPUT);
  pinMode(PIN_Motor_PWMA, OUTPUT);
  pinMode(PIN_Motor_BIN_1, OUTPUT);
  pinMode(PIN_Motor_PWMB, OUTPUT);
  digitalWrite(PIN_Motor_STBY, HIGH);
  setMotors(0, 0);

  FastLED.addLeds<NEOPIXEL, PIN_RBGLED>(leds, NUM_LEDS);
  FastLED.setBrightness(30);

  Serial.println(F("Init"));

  msgQueue = xQueueCreate(8, sizeof(byte));

  BaseType_t result;

  result = xTaskCreate(TaskLine, "Line", 160, NULL, 3, NULL);
  Serial.println(result == pdPASS ? F("Line OK") : F("Line ERROR"));

  result = xTaskCreate(TaskUltrasonic, "Ultrasonic", 128, NULL, 2, NULL);
  Serial.println(result == pdPASS ? F("Ultrasonic OK") : F("Ultrasonic ERROR"));

  result = xTaskCreate(TaskComms, "Comms", 192, NULL, 1, NULL);
  Serial.println(result == pdPASS ? F("Comms OK") : F("Comms ERROR"));

  result = xTaskCreate(TaskPing, "Ping", 100, NULL, 0, NULL);
  Serial.println(result == pdPASS ? F("Ping OK") : F("Ping ERROR"));

}

void loop()
{
}
