/*
  ESP32 + ADXL335 Tilt/Gesture Detector
  Gestures: LEFT, RIGHT, FRONT, BACK, STOP

  Wiring (as provided):
  X -> GPIO32, Y -> GPIO35, Z -> GPIO34, VCC->3V3, GND->GND
*/

const int xPin = 32;  // X-axis
const int yPin = 35;  // Y-axis
const int zPin = 34;  // Z-axis

// ---- Sensor characteristics (tune if needed) ----
const float VREF       = 3.3;    // ESP32 ADC reference (approx)
const int   ADC_MAX    = 4095;   // 12-bit
const float SENS_V_PER_G = 0.300; // ADXL335 sensitivity at 3.3V ~0.3 V/g

// ---- Detection thresholds (tune these) ----
const float ENTER_G   = 0.35;  // enter gesture when |axis| >= this
const float EXIT_G    = 0.20;  // leave gesture when |axis| <= this (hysteresis)
const float STOP_DEAD = 0.15;  // both |x| and |y| < this => STOP

// ---- Filtering & debounce ----
const float ALPHA = 0.2f;      // EMA smoothing (0..1), higher = snappier
const int   STABLE_COUNT_REQ = 4; // consecutive samples to confirm a new gesture
const int   SAMPLE_DELAY_MS  = 20; // ~50 Hz

// ---- Calibration ----
const int CALIB_SAMPLES = 200;
float zeroX = 1.65f, zeroY = 1.65f, zeroZ = 1.65f; // volts at 0g (will be measured)

// ---- State ----
enum Gesture { G_STOP, G_LEFT, G_RIGHT, G_FRONT, G_BACK };
Gesture currentGesture = G_STOP;
Gesture pendingGesture = G_STOP;
int stableCount = 0;

// Filtered g-values
float xg_f = 0, yg_f = 0, zg_f = 1;

float toVoltage(int raw) {
  return (raw * VREF) / ADC_MAX;
}

Gesture classifyGesture(float xg, float yg) {
  // Dead zone -> STOP
  if (fabs(xg) < STOP_DEAD && fabs(yg) < STOP_DEAD) {
    return G_STOP;
  }

  // Pick dominant axis for direction
  if (fabs(xg) >= fabs(yg)) {
    if (xg >= ENTER_G) return G_RIGHT;
    if (xg <= -ENTER_G) return G_LEFT;
  } else {
    if (yg >= ENTER_G) return G_FRONT;
    if (yg <= -ENTER_G) return G_BACK;
  }

  // If neither reached enter threshold, consider hysteresis to remain
  // in the current gesture unless both drop under EXIT_G (handled in state logic)
  return currentGesture;
}

void printGesture(Gesture g) {
  switch (g) {
    case G_STOP:  Serial.println("Gesture: STOP"); break;
    case G_LEFT:  Serial.println("Gesture: LEFT"); break;
    case G_RIGHT: Serial.println("Gesture: RIGHT"); break;
    case G_FRONT: Serial.println("Gesture: FRONT"); break;
    case G_BACK:  Serial.println("Gesture: BACK"); break;
  }
}

bool belowExitHysteresis(float xg, float yg, Gesture g) {
  // Determine if we should exit the current gesture due to low magnitude
  switch (g) {
    case G_LEFT:  return fabs(xg) <= EXIT_G;
    case G_RIGHT: return fabs(xg) <= EXIT_G;
    case G_FRONT: return fabs(yg) <= EXIT_G;
    case G_BACK:  return fabs(yg) <= EXIT_G;
    case G_STOP:  return (fabs(xg) < STOP_DEAD && fabs(yg) < STOP_DEAD);
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  // Improve ESP32 ADC linearity range for 0..3.3V
  analogSetAttenuation(ADC_11db);
  analogSetPinAttenuation(xPin, ADC_11db);
  analogSetPinAttenuation(yPin, ADC_11db);
  analogSetPinAttenuation(zPin, ADC_11db);

  // Optional: use 12-bit (default), shown for clarity
  analogReadResolution(12);

  // --- Calibration: measure mid-voltages while board is level & still ---
  Serial.println("Calibrating... Keep the board flat and still.");
  double sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sx += toVoltage(analogRead(xPin));
    sy += toVoltage(analogRead(yPin));
    sz += toVoltage(analogRead(zPin));
    delay(5);
  }
  zeroX = sx / CALIB_SAMPLES;
  zeroY = sy / CALIB_SAMPLES;
  zeroZ = sz / CALIB_SAMPLES;

  Serial.print("Calibration (zero volts): X="); Serial.print(zeroX, 3);
  Serial.print(" Y="); Serial.print(zeroY, 3);
  Serial.print(" Z="); Serial.println(zeroZ, 3);

  // Initialize filters with first read
  float xv = toVoltage(analogRead(xPin));
  float yv = toVoltage(analogRead(yPin));
  float zv = toVoltage(analogRead(zPin));

  xg_f = (xv - zeroX) / SENS_V_PER_G;
  yg_f = (yv - zeroY) / SENS_V_PER_G;
  zg_f = (zv - zeroZ) / SENS_V_PER_G;

  printGesture(currentGesture);
}

void loop() {
  // Read raw & convert to g
  float xVolt = toVoltage(analogRead(xPin));
  float yVolt = toVoltage(analogRead(yPin));
  float zVolt = toVoltage(analogRead(zPin));

  float xg = (xVolt - zeroX) / SENS_V_PER_G;
  float yg = (yVolt - zeroY) / SENS_V_PER_G;
  float zg = (zVolt - zeroZ) / SENS_V_PER_G;

  // EMA smoothing
  xg_f = ALPHA * xg + (1.0f - ALPHA) * xg_f;
  yg_f = ALPHA * yg + (1.0f - ALPHA) * yg_f;
  zg_f = ALPHA * zg + (1.0f - ALPHA) * zg_f;

  // Decide candidate gesture
  Gesture gCand = classifyGesture(xg_f, yg_f);

  // Hysteresis: if we're currently in a gesture and signal dropped below exit threshold,
  // allow transitions back to STOP (or to another gesture if clearly stronger).
  if (currentGesture != G_STOP && belowExitHysteresis(xg_f, yg_f, currentGesture)) {
    gCand = G_STOP;
  }

  // Debounce: require a few consecutive samples before switching
  if (gCand == pendingGesture) {
    stableCount++;
  } else {
    pendingGesture = gCand;
    stableCount = 1;
  }

  if (pendingGesture != currentGesture && stableCount >= STABLE_COUNT_REQ) {
    currentGesture = pendingGesture;
    printGesture(currentGesture);
  }

  // Optional telemetry (comment out if noisy)
  // Serial.print("xg="); Serial.print(xg_f, 2);
  // Serial.print(" yg="); Serial.print(yg_f, 2);
  // Serial.print(" zg="); Serial.println(zg_f, 2);

  delay(SAMPLE_DELAY_MS);
}
