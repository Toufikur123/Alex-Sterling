/*
  Arduino Uno Multi-Sensor Starter
  Modules: HC-SR04 ultrasonic sensor, SG90 servo, IR receiver,
           16x2 I2C LCD, buzzer, status LED.

  Libraries (Arduino IDE > Library Manager):
    - IRremote by Armin Joachimsmeyer (4.x)
    - LiquidCrystal I2C (a common compatible library)
    - Servo (included with Arduino IDE)

  Wiring:
    HC-SR04 TRIG -> D7, ECHO -> D8, VCC -> 5V, GND -> GND
    Servo signal -> D9, servo power -> suitable 5V supply, GND common
    IR receiver OUT -> D2, VCC -> 5V, GND -> GND
    I2C LCD SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND
    Buzzer + -> D6, - -> GND
    LED + (through 220 ohm resistor) -> D13, - -> GND

  Notes:
    - LCD address is commonly 0x27 or 0x3F. Change LCD_ADDR if needed.
    - IR remote key codes differ. Open Serial Monitor at 9600 baud,
      press remote buttons, and copy the printed command values below.
    - This is a sensor/actuator demo. It does NOT lock or shut down a laptop.
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <IRremote.hpp>

const byte TRIG_PIN = 7;
const byte ECHO_PIN = 8;
const byte SERVO_PIN = 9;
const byte IR_PIN = 2;
const byte BUZZER_PIN = 6;
const byte LED_PIN = 13;

const byte LCD_ADDR = 0x27;
LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
Servo scanServo;

// Replace these example values with codes printed by your remote.
// IRremote 4.x prints command and address in Serial Monitor.
const uint8_t IR_CMD_TOGGLE_ALARM = 0x45;
const uint8_t IR_CMD_SERVO_LEFT   = 0x44;
const uint8_t IR_CMD_SERVO_RIGHT  = 0x40;
const uint8_t IR_CMD_SERVO_CENTER = 0x43;

bool alarmEnabled = true;
bool manualServo = false;
int servoAngle = 90;
unsigned long lastDisplayUpdate = 0;
unsigned long lastScanUpdate = 0;
unsigned long lastBeep = 0;
float distanceCm = -1.0;

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // 30 ms timeout is approximately 5 m maximum range.
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);
  if (duration == 0) return -1.0;
  return duration * 0.0343f / 2.0f;
}

void showStatus() {
  lcd.setCursor(0, 0);
  lcd.print("Distance:       ");
  lcd.setCursor(10, 0);
  if (distanceCm < 0) {
    lcd.print("-- cm");
  } else {
    lcd.print((int)distanceCm);
    lcd.print(" cm ");
  }

  lcd.setCursor(0, 1);
  lcd.print(alarmEnabled ? "Alarm:ON " : "Alarm:OFF");
  lcd.print(manualServo ? " MAN " : " AUTO");
  lcd.print("   ");
}

void setServo(int angle) {
  servoAngle = constrain(angle, 0, 180);
  scanServo.write(servoAngle);
}

void handleIR() {
  if (!IrReceiver.decode()) return;

  uint8_t command = IrReceiver.decodedIRData.command;
  Serial.print("IR command: 0x");
  Serial.println(command, HEX);

  // Ignore repeat frames for actions.
  if (!(IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT)) {
    if (command == IR_CMD_TOGGLE_ALARM) {
      alarmEnabled = !alarmEnabled;
      Serial.println(alarmEnabled ? "Alarm enabled" : "Alarm disabled");
    } else if (command == IR_CMD_SERVO_LEFT) {
      manualServo = true;
      setServo(servoAngle - 15);
    } else if (command == IR_CMD_SERVO_RIGHT) {
      manualServo = true;
      setServo(servoAngle + 15);
    } else if (command == IR_CMD_SERVO_CENTER) {
      manualServo = true;
      setServo(90);
    }
  }

  IrReceiver.resume();
}

void updateAutomaticScan() {
  if (manualServo) return;
  if (millis() - lastScanUpdate < 35) return;
  lastScanUpdate = millis();

  static int direction = 1;
  servoAngle += direction * 2;
  if (servoAngle >= 170) {
    servoAngle = 170;
    direction = -1;
  } else if (servoAngle <= 10) {
    servoAngle = 10;
    direction = 1;
  }
  scanServo.write(servoAngle);
}

void handleAlarm() {
  bool objectNear = distanceCm > 0 && distanceCm < 25;
  digitalWrite(LED_PIN, alarmEnabled && objectNear ? HIGH : LOW);

  if (alarmEnabled && objectNear) {
    if (millis() - lastBeep >= 250) {
      lastBeep = millis();
      tone(BUZZER_PIN, 1800, 100);
      Serial.println("ALERT: object detected nearby");
    }
  } else {
    noTone(BUZZER_PIN);
  }
}

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  Serial.begin(9600);
  scanServo.attach(SERVO_PIN);
  setServo(90);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Uno MultiSensor");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");
  IrReceiver.begin(IR_PIN, ENABLE_LED_FEEDBACK);

  delay(1000);
  lcd.clear();
  Serial.println("System ready. Press remote buttons and note IR command codes.");
}

void loop() {
  handleIR();
  updateAutomaticScan();

  // Read distance several times per second.
  static unsigned long lastDistanceRead = 0;
  if (millis() - lastDistanceRead >= 100) {
    lastDistanceRead = millis();
    distanceCm = readDistanceCm();
  }

  handleAlarm();

  if (millis() - lastDisplayUpdate >= 250) {
    lastDisplayUpdate = millis();
    showStatus();
  }
}
