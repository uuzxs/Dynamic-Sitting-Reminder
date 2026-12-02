#include <Wire.h>
#include "LSM6DS3.h"
#include <math.h>

// Eingebaute IMU auf dem XIAO MG24 Sense (I2C-Adresse 0x6A)
LSM6DS3 myIMU(I2C_MODE, 0x6A);

// Einstellungen für den Schnelltest
const float TILT_THRESHOLD_DEG = 15.0;      // Winkeländerung für Haltungswechsel
const unsigned long RESET_HOLD_MS = 3000;   // 3 Sekunden halten zum Zurücksetzen
const unsigned long REMINDER_MS = 15000;    // 15 Sekunden Test-Timer (statt 25 Min.)

float refX = 0, refY = 0, refZ = 1;
unsigned long staticStartTime = 0;
unsigned long moveStartTime = 0;
bool isMoving = false;

void doubleBlinkLED() {
  // XIAO LED_BUILTIN ist oft "active LOW" (LOW = an, HIGH = aus)
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); // LED aus

  delay(2000); // Kurz warten für Serial Monitor
  Serial.println("ShiftCue IMU Test startet...");

  if (myIMU.begin() != 0) {
    Serial.println("FEHLER: IMU nicht gefunden! (Evtl. Adresse 0x6B testen)");
    while (1) { doubleBlinkLED(); delay(1000); }
  }

  // Start-Referenzhaltung speichern
  refX = myIMU.readFloatAccelX();
  refY = myIMU.readFloatAccelY();
  refZ = myIMU.readFloatAccelZ();
  staticStartTime = millis();
  doubleBlinkLED(); // Signal: Bereit!
}

void loop() {
  float ax = myIMU.readFloatAccelX();
  float ay = myIMU.readFloatAccelY();
  float az = myIMU.readFloatAccelZ();

  // Betrag des Schwerkraftvektors |g|
  float mag = sqrt(ax * ax + ay * ay + az * az);
  float refMag = sqrt(refX * refX + refY * refY + refZ * refZ);

  // Relativer Neigungswinkel zur Referenzhaltung (Skalarprodukt)
  float dot = ax * refX + ay * refY + az * refZ;
  float cosAngle = constrain(dot / (mag * refMag + 1e-6), -1.0, 1.0);
  float tiltDeg = acos(cosAngle) * 180.0 / PI;

  // Ausgabe für den Serial Plotter (sauberes Format)
  Serial.print("TiltDeg:");
  Serial.print(tiltDeg, 1);
  Serial.print(",MagG:");
  Serial.println(mag, 2);

  // Timer- & Haltungswechsel-Logik
  if (tiltDeg > TILT_THRESHOLD_DEG) {
    if (!isMoving) {
      isMoving = true;
      moveStartTime = millis();
    } else if (millis() - moveStartTime >= RESET_HOLD_MS) {
      // Echte Haltungsänderung erkannt -> Timer reset + neue Referenz
      refX = ax; refY = ay; refZ = az;
      staticStartTime = millis();
      isMoving = false;
    }
  } else {
    isMoving = false;
  }

  // Wenn 15 Sekunden still gehalten -> Doppel-Blink (simuliert Vibration)
  if (millis() - staticStartTime >= REMINDER_MS) {
    doubleBlinkLED();
    staticStartTime = millis(); // Timer neu starten
  }

  delay(100); // 10 Hz Abtastrate
}