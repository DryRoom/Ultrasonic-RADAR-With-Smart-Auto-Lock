import processing.serial.*;
int BAUD_RATE    = 9600;
int MAX_DISTANCE = 30;

float[] SCALE_RANGE = {0, 0.25, 0.50, 0.75, 1.00};
float[] SCALE_FRAC  = {0, 0.15, 0.55, 0.80, 1.00};

Serial myPort;
String portStatus = "";
int packets = 0;

int currentAngle = 90;
int currentDistance = 0;
boolean objectInRange = false;

boolean locked = false;
float lockAngle = 0, lockDist = 0;
float velR = 0, velT = 0, speedTotal = 0;

float lastDetectedSpeed = 0; 
int lastSpeedTime = 0;       

int lastTrackMs = 0;
int noTargetUntil = 0;

ArrayList<float[]> blips = new ArrayList<float[]>();   

float centerX, centerY, maxRadius;

void setup() {
  size(1000, 650);
  smooth();
  frameRate(60);

  centerX = width / 2.0;
  centerY = height - 90;
  maxRadius = min(width * 0.46, centerY - 60);

  textFont(createFont("Monospaced", 16));

  println("Connecting directly to: COM11");
  try {
    myPort = new Serial(this, "COM11", BAUD_RATE);
    myPort.bufferUntil('.');
  } catch (Exception e) {
    portStatus = "PORT COM11 BUSY OR NOT FOUND";
  }
}

void draw() {
  if (locked && millis() - lastTrackMs > 1500) locked = false;

  fadeToBlack();

  pushMatrix();
  translate(centerX, centerY);
  drawRangeRings();
  drawAngleLines();
  drawBlips();
  drawSweepLine();
  drawLockOn();
  popMatrix();

  drawHUD();
  drawTrackPanel();
  drawSpeedBox(); 
}

void keyPressed()   { if (key == ' ') toggleLock(); }
void mousePressed() { toggleLock(); }

void toggleLock() {
  if (myPort == null) return;
  if (locked) { myPort.write('U'); locked = false; }
  else        { myPort.write('L'); }
}

void dispose() {
  if (myPort != null) myPort.stop();
  super.dispose();
}

float distToRadius(float d) {
  float t = constrain(d / MAX_DISTANCE, 0, 1);
  for (int i = 1; i < SCALE_RANGE.length; i++) {
    if (t <= SCALE_RANGE[i]) {
      float frac = map(t, SCALE_RANGE[i - 1], SCALE_RANGE[i], SCALE_FRAC[i - 1], SCALE_FRAC[i]);
      return maxRadius * frac;
    }
  }
  return maxRadius;
}

void fadeToBlack() {
  noStroke();
  fill(0, 20);
  rect(0, 0, width, height);
}

void drawRangeRings() {
  noFill();
  strokeWeight(1);
  stroke(0, 255, 70, 130);
  for (int i = 1; i < SCALE_RANGE.length; i++) {
    float r = maxRadius * SCALE_FRAC[i];
    arc(0, 0, r * 2, r * 2, PI, TWO_PI);
  }

  noStroke();
  textAlign(CENTER, CENTER);
  textSize(11);
  fill(0, 255, 70, 180);
  for (int i = 1; i < SCALE_RANGE.length; i++) {
    float r = maxRadius * SCALE_FRAC[i];
    text(round(MAX_DISTANCE * SCALE_RANGE[i]) + "cm", -r + 24, 14);
  }
}

void drawAngleLines() {
  stroke(0, 255, 70, 130);
  strokeWeight(1);
  for (int a = 0; a <= 180; a += 30) {
    float x = maxRadius * cos(radians(a));
    float y = -maxRadius * sin(radians(a));
    line(0, 0, x, y);
  }
  line(-maxRadius, 0, maxRadius, 0);

  fill(0, 255, 70, 180);
  noStroke();
  textAlign(CENTER, CENTER);
  textSize(11);
  for (int a = 0; a <= 180; a += 30) {
    float lx = (maxRadius + 22) * cos(radians(a));
    float ly = -(maxRadius + 22) * sin(radians(a));
    text(a + "°", lx, ly);
  }
}

void drawBlips() {
  noStroke();
  for (int i = blips.size() - 1; i >= 0; i--) {
    float[] b = blips.get(i);
    float alpha = map(b[2], 0, 60, 255, 0);
    if (alpha <= 0) { blips.remove(i); continue; }

    float r = distToRadius(b[1]);
    fill(255, 40, 40, alpha);
    ellipse(r * cos(radians(b[0])), -r * sin(radians(b[0])), 8, 8);
    b[2] += 1;
  }
}

void drawSweepLine() {
  float x = maxRadius * cos(radians(currentAngle));
  float y = -maxRadius * sin(radians(currentAngle));

  stroke(0, 255, 70);
  strokeWeight(2);
  line(0, 0, x, y);

  noStroke();
  fill(0, 255, 70);
  ellipse(0, 0, 8, 8);
}

void drawLockOn() {
  if (!locked) return;

  float th = radians(lockAngle);
  float r = distToRadius(lockDist);
  float x = r * cos(th);
  float y = -r * sin(th);

  stroke(255, 170, 0, 180);
  strokeWeight(1);
  line(0, 0, x, y);

  noFill();
  stroke(255, 60, 60);
  strokeWeight(2);
  float s = 16 + 3 * sin(frameCount * 0.2);
  ellipse(x, y, s * 2, s * 2);
  line(x - s - 6, y, x - s + 4, y);
  line(x + s - 4, y, x + s + 6, y);
  line(x, y - s - 6, x, y - s + 4);
  line(x, y + s - 4, x, y + s + 6);

  float vx = velR * cos(th) - velT * sin(th);
  float vy = -velR * sin(th) - velT * cos(th);
  float len = sqrt(vx * vx + vy * vy);
  if (len > 4) {
    float k = min(len * 1.5, 80) / len;
    float ex = x + vx * k;
    float ey = y + vy * k;
    stroke(255, 220, 0);
    strokeWeight(3);
    line(x, y, ex, ey);
    float ang = atan2(ey - y, ex - x);
    line(ex, ey, ex - 10 * cos(ang - 0.5), ey - 10 * sin(ang - 0.5));
    line(ex, ey, ex - 10 * cos(ang + 0.5), ey - 10 * sin(ang + 0.5));
  }
}

void drawHUD() {
  noStroke();
  fill(0, 0, 0, 170);
  rect(0, 0, width, 48);

  fill(0, 255, 70);
  textAlign(LEFT, CENTER);
  textSize(16);
  text("ULTRASONIC RADAR (AUTO-LOCK)", 20, 24);

  textAlign(RIGHT, CENTER);
  String status = objectInRange ? "OBJECT AT " + currentDistance + " cm" : "-- clear --";
  text("Angle: " + currentAngle + "°     " + status, width - 20, 24);

  fill(255, 255, 0);
  textAlign(LEFT, CENTER);
  text("Packets: " + packets, 20, 70);

  fill(0, 255, 70, 170);
  textSize(13);
  text("Auto-locks on approaching objects | SPACE = toggle lock", 20, 92);

  if (portStatus.length() > 0) {
    fill(255, 60, 60);
    textSize(16);
    textAlign(CENTER, CENTER);
    text(portStatus, width / 2, 70);
  }
}

void drawTrackPanel() {
  float pw = 230, ph = 112;
  float px = width - pw - 15, py = 56;

  fill(0);
  strokeWeight(1);
  stroke(locked ? color(255, 60, 60) : color(0, 255, 70, 150));
  rect(px, py, pw, ph);

  textAlign(LEFT, CENTER);
  textSize(12);
  noStroke();

  if (!locked) {
    if (millis() < noTargetUntil) {
      fill(255, 60, 60);
      text("NO TARGET FOUND", px + 10, py + 16);
      fill(0, 255, 70, 150);
      text("Nothing in front of the", px + 10, py + 40);
      text("sensor. Try again.", px + 10, py + 56);
    } else {
      fill(0, 255, 70);
      text("AUTO-LOCK READY", px + 10, py + 16);
      fill(0, 255, 70, 150);
      text("Move an object closer", px + 10, py + 40);
      text("to trigger tracking.", px + 10, py + 56);
    }
    return;
  }

  fill(255, 60, 60);
  text("TARGET LOCKED", px + 10, py + 14);

  fill(0, 255, 70);
  text("Range   : " + round(lockDist) + " cm", px + 10, py + 34);
  text("Bearing : " + round(lockAngle) + "°", px + 10, py + 50);

  String radialTxt = (velR < 0) ? "APPROACH" : (velR > 0 ? "RECEDE" : "");
  text("Radial  : " + round(abs(velR)) + " cm/s " + radialTxt, px + 10, py + 66);

  String sideTxt = (velT > 0) ? "LEFT" : (velT < 0 ? "RIGHT" : "");
  text("Sideways: " + round(abs(velT)) + " cm/s " + sideTxt, px + 10, py + 82);

  fill(255, 220, 0);
  if (speedTotal < 1) text("STILL", px + 10, py + 99);
  else text("SPEED   : " + round(speedTotal) + " cm/s", px + 10, py + 99);
}

void drawSpeedBox() {
  float pw = 230, ph = 48;
  float px = width - pw - 15, py = 178;

  fill(0);
  strokeWeight(2);
  stroke(255, 220, 0);
  rect(px, py, pw, ph);

  textAlign(CENTER, CENTER);
  textSize(16);
  fill(255, 255, 0);

  if (lastDetectedSpeed > 0 && (millis() - lastSpeedTime < 5000)) {
    text("SPEED = " + round(lastDetectedSpeed) + " cm/s", px + pw / 2.0, py + ph / 2.0);
  } else {
    text("SPEED = 0 cm/s", px + pw / 2.0, py + ph / 2.0);
  }
}

void serialEvent(Serial port) {
  try {
    String raw = port.readStringUntil('.');
    if (raw == null) return;
    raw = raw.substring(0, raw.length() - 1).trim();

    if (raw.equals("U")) { locked = false; return; }
    if (raw.equals("N")) { noTargetUntil = millis() + 2000; return; }

    String[] parts = split(raw, ',');

    if (parts.length == 6 && parts[0].equals("T")) {
      lockAngle   = int(trim(parts[1]));
      lockDist    = int(trim(parts[2]));
      velR        = int(trim(parts[3]));
      velT        = int(trim(parts[4]));
      speedTotal  = int(trim(parts[5]));

      if (speedTotal > 0) {
        lastDetectedSpeed = speedTotal;
        lastSpeedTime = millis();
      }

      locked = true;
      lastTrackMs = millis();
      return;
    }

    if (parts.length != 2) return;

    currentAngle = constrain(int(trim(parts[0])), 0, 180);
    currentDistance = int(trim(parts[1]));
    packets++;

    objectInRange = currentDistance > 0 && currentDistance <= MAX_DISTANCE;
    if (objectInRange) {
      blips.add(new float[]{currentAngle, currentDistance, 0});
      if (blips.size() > 400) blips.remove(0);
    }
  } catch (Exception e) {
  }
}
