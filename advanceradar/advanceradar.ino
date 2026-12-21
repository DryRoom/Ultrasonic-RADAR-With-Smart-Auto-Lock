#include <Servo.h>

const int trigPin = 10;
const int echoPin = 11;
const int servoPin = 12;
const int Buzz = 13;
const int led1 = 3;
const int led2 = 5;
const int led3 = 6;

const int MAX_RANGE_CM = 30;
const int STEP_MS = 25;

const bool AUTO_LOCK = true;
const unsigned long STILL_TIMEOUT_MS = 1000;

const int TRACK_HALF = 12;
const int TRACK_STEP = 2;
const int SETTLE_MS = 15;
const int GATE_CM = 20;
const int MAX_MISSED = 8;

Servo myServo;

int sweepD[61];
int lastD[61];
int ignoreBin[61];
int sweepsDone = 0;

void setup() {
  Serial.begin(9600);
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(Buzz, OUTPUT);
  pinMode(led1, OUTPUT);
  pinMode(led2, OUTPUT);
  pinMode(led3, OUTPUT);
  for (int i = 0; i < 61; i++) {
    sweepD[i] = 0;
    lastD[i] = 0;
    ignoreBin[i] = 0;
  }
  myServo.attach(servoPin);
}

void loop() {
  for (int angle = 15; angle <= 165; angle++) sweepStep(angle);
  endOfSweep();
  for (int angle = 164; angle >= 16; angle--) sweepStep(angle);
  endOfSweep();
}

void endOfSweep() {
  sweepsDone++;
  for (int i = 0; i < 61; i++)
    if (ignoreBin[i] > 0) ignoreBin[i]--;
}

void sweepStep(int angle) {
  unsigned long start = millis();
  myServo.write(angle);

  if (angle % 3 == 0) {
    int d = readCm();
    int idx = angle / 3;

    if (d < 8) d = 0;

    bool objectDetected = false;

    if (sweepsDone < 1) {
      lastD[idx] = (d > 0) ? d : MAX_RANGE_CM;
    } else if (AUTO_LOCK && d > 0 && ignoreBin[idx] == 0) {
      int baseline = lastD[idx];
      if (baseline <= 0) baseline = MAX_RANGE_CM;

      if ((baseline - d) >= 4 && d >= 10 && d <= 50) {
        objectDetected = true;
      } else if (d > 0) {
        lastD[idx] = d;
      }
    }

    sweepD[idx] = d;
    show(angle, d);

    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'L') tryLock();
    }

    if (objectDetected) {
      float lockedAngle = track(angle, d, false);
      quietZone(lockedAngle);
    }
  }

  while (millis() - start < STEP_MS) {}
}

void quietZone(float angle) {
  int idx = (int)round(angle) / 3;
  for (int i = idx - 6; i <= idx + 6; i++)
    if (i >= 0 && i < 61) ignoreBin[i] = 2;
}

void tryLock() {
  int bestIdx = -1;
  int bestDist = 9999;

  for (int i = 5; i < 54; i++) {
    int a = sweepD[i], b = sweepD[i + 1];
    if (a > 0 && b > 0 && abs(a - b) <= 10) {
      int dist = (a + b) / 2;
      if (dist < bestDist) {
        bestDist = dist;
        bestIdx = i;
      }
    }
  }

  if (bestIdx < 0) {
    Serial.print("N.");
    return;
  }

  float a = track((bestIdx + 0.5) * 3.0, bestDist, true);
  quietZone(a);
}

float track(float lockA, float lockD, bool manual) {
  digitalWrite(Buzz, HIGH);
  delay(150);
  digitalWrite(Buzz, LOW);

  int misses = 0, dir = 1;

  float lastRecordedDist = lockD;
  float lastRecordedAngle = lockA;
  unsigned long lastMovementTime = millis();
  unsigned long lastCalcTime = millis();

  float smoothA = lockA;
  float smoothD = lockD;

  float prevX = lockD * cos(radians(lockA));
  float prevY = lockD * sin(radians(lockA));
  float velR = 0, velT = 0, speed = 0;

  while (true) {
    if (Serial.available()) {
      if (Serial.read() == 'U') break;
    }

    int half = TRACK_HALF + 6 * misses;
    half = min(half, 30);
    int gate = GATE_CM + 5 * misses;
    gate = min(gate, 40);

    int lo = constrain((int)round(lockA) - half, 15, 165);
    int hi = constrain((int)round(lockA) + half, 15, 165);
    int steps = (hi - lo) / TRACK_STEP;

    float sumA = 0, sumD = 0;
    int hits = 0;

    for (int i = 0; i <= steps; i++) {
      int a = (dir > 0) ? lo + i * TRACK_STEP : hi - i * TRACK_STEP;
      myServo.write(a);
      delay(SETTLE_MS);

      int d = readCm();
      show(a, d);

      if (d > 0 && abs(d - (int)lockD) <= gate) {
        sumA += a;
        sumD += d;
        hits++;
      }
    }
    dir = -dir;

    if (hits == 0) {
      if (++misses >= MAX_MISSED) break;
      continue;
    }
    misses = 0;

    float rawAngle = sumA / hits;
    float rawDist = sumD / hits;

    smoothA = (smoothA * 0.6) + (rawAngle * 0.4);
    smoothD = (smoothD * 0.6) + (rawDist * 0.4);

    if (abs(smoothD - lastRecordedDist) >= 2.0 || abs(smoothA - lastRecordedAngle) >= 3.0) {
      lastMovementTime = millis();
      lastRecordedDist = smoothD;
      lastRecordedAngle = smoothA;
    }

    lockA = smoothA;
    lockD = smoothD;

    unsigned long now = millis();
    float dt = (now - lastCalcTime) / 1000.0;

    if (dt >= 0.20) {
      float th = radians(lockA);
      float currX = lockD * cos(th);
      float currY = lockD * sin(th);

      float dx = currX - prevX;
      float dy = currY - prevY;

      float distMoved = sqrt(dx * dx + dy * dy);

      if (distMoved < 2.0) {
        velR = 0;
        velT = 0;
        speed = 0;
      } else {
        velR = (dx * cos(th) + dy * sin(th)) / dt;
        velT = (-dx * sin(th) + dy * cos(th)) / dt;
        speed = sqrt(velR * velR + velT * velT);
      }

      prevX = currX;
      prevY = currY;
      lastCalcTime = now;
    }

    if (!manual && (millis() - lastMovementTime >= STILL_TIMEOUT_MS)) {
      break;
    }

    Serial.print("T,");
    Serial.print((int)round(lockA));
    Serial.print(",");
    Serial.print((int)round(lockD));
    Serial.print(",");
    Serial.print((int)round(velR));
    Serial.print(",");
    Serial.print((int)round(velT));
    Serial.print(",");
    Serial.print((int)round(speed));
    Serial.print(".");
  }

  Serial.print("U.");
  return lockA;
}

void show(int angle, int distance) {
  int brightness = 0;
  if (distance > 0 && distance <= MAX_RANGE_CM) {
    brightness = map(distance, 1, MAX_RANGE_CM, 255, 80);
  }

  analogWrite(led1, brightness);
  analogWrite(led2, brightness);
  analogWrite(led3, brightness);

  Serial.print(angle);
  Serial.print(",");
  Serial.print(distance);
  Serial.print(".");
}

int readCm() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 6000);
  if (duration == 0) return 0;

  int d = duration * 0.0343 / 2;
  if (d < 2 || d > MAX_RANGE_CM) return 0;
  return d;
}