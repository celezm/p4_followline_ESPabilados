#define TRIG_PIN 13
#define ECHO_PIN 12

#define OBSTACLE_CM 10
#define NO_ECHO 999
#define PERIOD 64

int readings[3] = {NO_ECHO, NO_ECHO, NO_ECHO};
int idx = 0;

float readDistanceCm()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 6000);
  if (duration == 0) {
    return NO_ECHO;
  }
  return duration * 0.0343 / 2.0;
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

void setup()
{
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  Serial.println("=== TEST ULTRASONIDO ===");
}

void loop()
{
  float raw = readDistanceCm();

  readings[idx] = raw;
  idx = (idx + 1) % 3;
  int median = median3(readings[0], readings[1], readings[2]);

  Serial.print("Medida: ");
  if (raw == NO_ECHO) {
    Serial.print("sin eco");
  } else {
    Serial.print(raw);
    Serial.print(" cm");
  }

  Serial.print("   |   Mediana: ");
  if (median == NO_ECHO) {
    Serial.print("sin eco");
  } else {
    Serial.print(median);
    Serial.print(" cm");
  }

  if (median <= OBSTACLE_CM) {
    Serial.print("   <-- OBSTACULO");
  }
  Serial.println();

  delay(PERIOD);
}