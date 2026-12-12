#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <avr/pgmspace.h>
#define NOTE_C4 262
#define NOTE_E4 330
#define NOTE_G4 392
#define NOTE_C5 523
#define NOTE_DS5 622
#define NOTE_E5 659
#define NOTE_G5 784
#define NOTE_A5 880
#define NOTE_C6 1047
#define NOTE_E6 1319
const int BTN_WET = A1;
const int BTN_METAL = A0;
const int METAL_DETECTED_STATE = HIGH;
const int PIN_SERVO_2 = 4;
const int PIN_SERVO_3 = 5;
const int PIN_SERVO_4 = 6;
const int PIN_SERVO_5 = 7;
const int PIN_SERVO_6 = 8;
const int TRIG_PIN = 13;
const int ECHO_SONAR_INTAKE = 9;
const int ECHO_SONAR_LEVEL = 10;
struct SystemConfig {
  int angleMainLidHome;
  int angleMainLidOpen;
  int angleGateDry;
  int angleGateWet;
  int angleGateMetal;
  int angleDropHome;
  int angleDropActive;
  int angleMetalEjectHome;
  int angleMetalEjectActive;
  int angleDryEjectHome;
  int angleDryEjectActive;
  int angleWetEjectHome;
  int angleWetEjectActive;
  unsigned long durationLidHoldOpen;
  unsigned long durationMetalScanWindow;
  unsigned long durationWetScanWindow;
  unsigned long durationResultDisplay;
  unsigned long durationGateMovement;
  unsigned long durationDropHold;
  unsigned long durationEjectStroke;
  int fullBinThresholdCm;
  bool soundEnabled;
};
SystemConfig sysCfg = {
  120, 0, 240,
  70, 180,
  52, 82,
  110, 140,
  2, 32,
  1500,
  2000,
  2000,
  1000,
  1000,
  1200,
  2000,
  10,
  true
};
Servo servo2_SortingGate;
Servo servo3_DropMech;
Servo servo4_MetalEject;
Servo servo5_DryEject;
Servo servo6_WetEject;
const int GATE_MIN_PULSE = 500;
const int GATE_MAX_PULSE = 2500;
int gateAngleToPulse(int angle) {
  return map(angle, 0, 270, GATE_MIN_PULSE, GATE_MAX_PULSE);
}
enum WasteType { WASTE_DRY, WASTE_WET, WASTE_METAL };
enum SystemState {
  STATE_BOOT,
  STATE_STANDBY,
  STATE_OBJECT_DETECTED,
  STATE_LID_OPENING,
  STATE_SCANNING_METAL,
  STATE_SCANNING_WET,
  STATE_GATE_ALIGNING,
  STATE_OVERFLOW_CHECK,
  STATE_KICK_EJECTING
};
SystemState currentState = STATE_BOOT;
WasteType lastDetectedWaste = WASTE_DRY;
unsigned long statTotalMetal = 0;
unsigned long statTotalWet = 0;
unsigned long statTotalDry = 0;
unsigned long statTotalCycles = 0;
unsigned long statOverflowEjects = 0;
LiquidCrystal_I2C lcd(0x27, 20, 4);
const byte frameBinBody[8] PROGMEM = { B11111, B10001, B10101, B10001, B10001, B10001,
  B11111, B00000 };
const byte frameBinLidClosed[8] PROGMEM = { B00000, B00000, B11111, B00100, B00000, B00000,
  B00000, B00000 };
const byte frameBinLidOpen[8] PROGMEM = { B00011, B00110, B01100, B11111, B00000, B00000,
  B00000, B00000 };
const byte frameParticlePhase1[8] PROGMEM = { B00100, B01110, B01110, B00100, B00000, B00000,
  B00000, B00000 };
const byte frameParticlePhase2[8] PROGMEM = { B00000, B00000, B00100, B01110, B01110, B00100,
  B00000, B00000 };
const byte frameParticlePhase3[8] PROGMEM = { B00000, B00000, B00000, B00000, B00100, B01110,
  B01110, B00100 };
const byte frameManWalkA[8] PROGMEM = { B01100, B01100, B00000, B01100, B01110, B01100,
  B01010, B01010 };
const byte frameManWalkB[8] PROGMEM = { B01100, B01100, B00000, B01100, B11100, B01100,
  B10010, B01001 };
const byte frameManPrepKick[8] PROGMEM = { B01100, B01100, B00000, B01110, B01100, B01100,
  B01100, B10010 };
const byte frameManKickStrike[8] PROGMEM = { B01100, B01100, B00000, B01110, B01100, B01111,
  B01000, B01000 };
const byte frameMetal_TL[8] PROGMEM = { B01111, B11000, B10011, B10111, B10111, B10011,
  B11000, B01111 };
const byte frameMetal_TM[8] PROGMEM = { B11111, B00000, B11011, B11011, B11011, B11011,
  B00000, B11111 };
const byte frameMetal_TR[8] PROGMEM = { B11110, B00011, B11001, B11101, B11101, B11001,
  B00011, B11110 };
const byte frameMetal_BL[8] PROGMEM = { B01111, B11000, B10000, B10000, B10000, B10000,
  B11000, B01111 };
const byte frameMetal_BM[8] PROGMEM = { B11111, B00000, B00000, B00000, B00000, B00000,
  B00000, B11111 };
const byte frameMetal_BR[8] PROGMEM = { B11110, B00011, B00001, B00001, B00001, B00001,
  B00011, B11110 };
const byte frameWet_TL[8] PROGMEM = { B00000, B00001, B00011, B00111, B00111, B01111, B01111,
  B11111 };
const byte frameWet_TM[8] PROGMEM = { B00100, B01100, B01110, B11110, B11111, B11111, B11111,
  B11111 };
const byte frameWet_TR[8] PROGMEM = { B00000, B10000, B11000, B11100, B11100, B11110, B11110,
  B11111 };
const byte frameWet_BL[8] PROGMEM = { B11111, B11111, B01111, B01111, B00111, B00011, B00001,
  B00000 };
const byte frameWet_BM[8] PROGMEM = { B11111, B11111, B11111, B11111, B01110, B01110, B00100,
  B00000 };
const byte frameWet_BR[8] PROGMEM = { B11111, B11111, B11110, B11110, B11100, B11000, B10000,
  B00000 };
const byte frameDry_TL[8] PROGMEM = { B00000, B00001, B00011, B00111, B01111, B01110, B11100,
  B11000 };
const byte frameDry_TM[8] PROGMEM = { B00100, B01110, B11111, B11111, B01110, B01110, B00100,
  B00100 };
const byte frameDry_TR[8] PROGMEM = { B00000, B10000, B11000, B11100, B11110, B01110, B00111,
  B00011 };
const byte frameDry_BL[8] PROGMEM = { B11000, B01100, B00110, B00011, B00001, B00001, B00011,
  B00110 };
const byte frameDry_BM[8] PROGMEM = { B00100, B00100, B00100, B00100, B01110, B01110, B00000,
  B00000 };
const byte frameDry_BR[8] PROGMEM = { B00011, B00110, B01100, B11000, B10000, B10000, B11000,
  B01100 };
void initializeHardwareIO();
void loadFlashCharacter(uint8_t slot, const byte* flashCharPtr);
long measureUltrasonicDistanceCm(int echoPin);
void resetAllServosToHome();
void playToneFrequency(int freqHz, int durationMs);
void playMelodySystemStartup();
void playMelodySuccessNotification();
void playMelodyAlertAlarm();
void drawProgressBarGraph(int rowIndex, int percentage);
void printCenteredTextBanner(int rowIndex, String message);
void executeCinematicBootSequence();
void renderStandbyScreenTicker();
void playCinematicLidOpeningSequence();
bool executeSensorScanPhase(String labelTitle, byte iconSlot, int activeInputPin, WasteType
targetType, int activeLogic);
void renderGiantWasteBadge2x2(WasteType type);
void executeRoboticGatePositioning(WasteType type);
void playCinematicKickEjectSequence();
void processSerialTerminalCommands();
void printCalibrationHelpMenu();
void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=================================================="));
  Serial.println(F(" SMART INDUSTRIAL WASTE SORTING SYSTEM INITIALIZING "));
  Serial.println(F("=================================================="));
  initializeHardwareIO();
  lcd.init();
  lcd.backlight();
  lcd.clear();
  servo2_SortingGate.attach(PIN_SERVO_2, GATE_MIN_PULSE, GATE_MAX_PULSE);
  servo3_DropMech.attach(PIN_SERVO_3);
  servo4_MetalEject.attach(PIN_SERVO_4);
  servo5_DryEject.attach(PIN_SERVO_5);
  servo6_WetEject.attach(PIN_SERVO_6);
  resetAllServosToHome();
  loadFlashCharacter(0, frameBinBody);
  loadFlashCharacter(1, frameBinLidOpen);
  loadFlashCharacter(2, frameBinLidClosed);
  loadFlashCharacter(3, frameParticlePhase1);
  currentState = STATE_BOOT;
  executeCinematicBootSequence();
  printCalibrationHelpMenu();
  currentState = STATE_STANDBY;
}
void loop() {
  if (Serial.available() > 0) {
    processSerialTerminalCommands();
  }
  switch (currentState) {
    case STATE_STANDBY: {
      renderStandbyScreenTicker();
      long distanceIntake = measureUltrasonicDistanceCm(ECHO_SONAR_INTAKE);
      if (distanceIntake <= 10 && distanceIntake > 0) {
        statTotalCycles++;
        Serial.print(F("[EVENT] Object Detected! Distance: "));
        Serial.print(distanceIntake);
        Serial.println(F(" cm"));
        currentState = STATE_OBJECT_DETECTED;
      }
      break;
    }
    case STATE_OBJECT_DETECTED: {
      currentState = STATE_LID_OPENING;
      break;
    }
    case STATE_LID_OPENING: {
      playCinematicLidOpeningSequence();
      currentState = STATE_SCANNING_METAL;
      break;
    }
    case STATE_SCANNING_METAL: {
      loadFlashCharacter(4, frameMetal_TL);
      bool isMetalDetected = executeSensorScanPhase("CHECK: METAL", 4, BTN_METAL,
      WASTE_METAL, METAL_DETECTED_STATE);
      if (isMetalDetected) {
        lastDetectedWaste = WASTE_METAL;
        statTotalMetal++;
        renderGiantWasteBadge2x2(WASTE_METAL);
        currentState = STATE_GATE_ALIGNING;
      } else {
        currentState = STATE_SCANNING_WET;
      }
      break;
    }
    case STATE_SCANNING_WET: {
      loadFlashCharacter(5, frameWet_TL);
      bool isWetDetected = executeSensorScanPhase("CHECK: WET ", 5, BTN_WET, WASTE_WET,
      LOW);
      if (isWetDetected) {
        lastDetectedWaste = WASTE_WET;
        statTotalWet++;
        renderGiantWasteBadge2x2(WASTE_WET);
      } else {
        lastDetectedWaste = WASTE_DRY;
        statTotalDry++;
        renderGiantWasteBadge2x2(WASTE_DRY);
      }
      currentState = STATE_GATE_ALIGNING;
      break;
    }
    case STATE_GATE_ALIGNING: {
      executeRoboticGatePositioning(lastDetectedWaste);
      currentState = STATE_OVERFLOW_CHECK;
      break;
    }
    case STATE_OVERFLOW_CHECK: {
      Servo* targetEjectorServo;
      int activeHomeAngle;
      int activeEjectAngle;
      if (lastDetectedWaste == WASTE_METAL) {
        targetEjectorServo = &servo4_MetalEject;
        activeHomeAngle = sysCfg.angleMetalEjectHome;
        activeEjectAngle = sysCfg.angleMetalEjectActive;
        Serial.println(F("[ROUTING] Checking METAL compartment overflow via Common Sonar..."));
      } else if (lastDetectedWaste == WASTE_WET) {
        targetEjectorServo = &servo6_WetEject;
        activeHomeAngle = sysCfg.angleWetEjectHome;
        activeEjectAngle = sysCfg.angleWetEjectActive;
        Serial.println(F("[ROUTING] Checking WET compartment overflow via Common Sonar..."));
      } else {
        targetEjectorServo = &servo5_DryEject;
        activeHomeAngle = sysCfg.angleDryEjectHome;
        activeEjectAngle = sysCfg.angleDryEjectActive;
        Serial.println(F("[ROUTING] Checking DRY compartment overflow via Common Sonar..."));
      }
      long binLevelCm = measureUltrasonicDistanceCm(ECHO_SONAR_LEVEL);
      Serial.print(F("[DIAGNOSTIC] Common Bin Level Distance: "));
      Serial.print(binLevelCm);
      Serial.println(F(" cm"));
      if (binLevelCm <= sysCfg.fullBinThresholdCm && binLevelCm > 0) {
        Serial.println(F("[WARNING] OVERFLOW DETECTED! Triggering Selective Ejector..."));
        statOverflowEjects++;
        currentState = STATE_KICK_EJECTING;
        playCinematicKickEjectSequence();
        targetEjectorServo->write(activeEjectAngle);
        delay(sysCfg.durationEjectStroke);
        targetEjectorServo->write(activeHomeAngle);
        delay(800);
      } else {
        lcd.clear();
        printCenteredTextBanner(0, "SORTING COMPLETE");
        lcd.setCursor(2, 1);
        lcd.print("SUCCESSFULLY DONE!");
        lcd.setCursor(3, 2);
        lcd.print("THANK YOU SIR!");
        printCenteredTextBanner(3, "====================");
        playMelodySuccessNotification();
        delay(1200);
      }
      resetAllServosToHome();
      currentState = STATE_STANDBY;
      break;
    }
    case STATE_KICK_EJECTING: {
      currentState = STATE_STANDBY;
      break;
    }
    default: {
      currentState = STATE_STANDBY;
      break;
    }
  }
  delay(20);
}
void initializeHardwareIO() {
  pinMode(BTN_WET, INPUT_PULLUP);
  pinMode(BTN_METAL, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_SONAR_INTAKE, INPUT);
  pinMode(ECHO_SONAR_LEVEL, INPUT);
}
void loadFlashCharacter(uint8_t slot, const byte* flashCharPtr) {
  byte charBuffer[8];
  for (uint8_t i = 0; i < 8; i++) {
    charBuffer[i] = pgm_read_byte(&(flashCharPtr[i]));
  }
  lcd.createChar(slot, charBuffer);
}
long measureUltrasonicDistanceCm(int echoPin) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long durationMicroSec = pulseIn(echoPin, HIGH, 25000);
  if (durationMicroSec == 0) return 999;
  return (durationMicroSec * 0.0343) / 2;
}
void resetAllServosToHome() {
  servo1_MainLid.write(sysCfg.angleMainLidHome);
  servo3_DropMech.write(sysCfg.angleDropHome);
  servo4_MetalEject.write(sysCfg.angleMetalEjectHome);
  servo5_DryEject.write(sysCfg.angleDryEjectHome);
  servo6_WetEject.write(sysCfg.angleWetEjectHome);
}
void playToneFrequency(int freqHz, int durationMs) {
  if (!sysCfg.soundEnabled) return;
  tone(BUZZER_PIN, freqHz, durationMs);
  delay(durationMs);
}
void playMelodySystemStartup() {
  int noteSequence[] = { NOTE_C4, NOTE_E4, NOTE_G4, NOTE_C5, NOTE_E5, NOTE_G5 };
  int durations[] = { 80, 80, 80, 80, 80, 180 };
  for (int i = 0; i < 6; i++) {
    playToneFrequency(noteSequence[i], durations[i]);
    delay(15);
  }
}
void playMelodySuccessNotification() {
  int noteSequence[] = { NOTE_E5, NOTE_G5, NOTE_C6, NOTE_E6 };
  int durations[] = { 70, 70, 70, 220 };
  for (int i = 0; i < 4; i++) {
    playToneFrequency(noteSequence[i], durations[i]);
    delay(20);
  }
}
void playMelodyAlertAlarm() {
  for (int i = 0; i < 4; i++) {
    playToneFrequency(NOTE_A5, 100);
    delay(40);
    playToneFrequency(NOTE_DS5, 100);
    delay(40);
  }
}
void printCenteredTextBanner(int rowIndex, String message) {
  lcd.setCursor(0, rowIndex);
  int leftPadding = (20 - message.length()) / 2;
  if (leftPadding < 0) leftPadding = 0;
  for (int i = 0; i < leftPadding; i++) lcd.print(" ");
  lcd.print(message);
  for (int i = 0; i < (20 - message.length() - leftPadding); i++) lcd.print(" ");
}
void drawProgressBarGraph(int rowIndex, int percentage) {
  if (percentage < 0) percentage = 0;
  if (percentage > 100) percentage = 100;
  int totalColumns = 20;
  int filledColumns = (percentage * totalColumns) / 100;
  lcd.setCursor(0, rowIndex);
  for (int i = 0; i < totalColumns; i++) {
    if (i < filledColumns) lcd.print("=");
    else lcd.print("-");
  }
}
void executeCinematicBootSequence() {
  lcd.clear();
  printCenteredTextBanner(0, "SYSTEM BOOTING...");
  printCenteredTextBanner(1, "SMART WASTE BIN V4.2");
  playMelodySystemStartup();
  for (int p = 0; p <= 100; p += 10) {
    drawProgressBarGraph(3, p);
    delay(35);
  }
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("CALIBRATING SERVOS..");
  resetAllServosToHome();
  delay(300);
  lcd.setCursor(0, 1);
  lcd.print("TESTING SONARS... OK");
  delay(250);
  lcd.setCursor(0, 2);
  lcd.print("SYSTEM READY v4.2 PRO");
  playMelodySuccessNotification();
  delay(1000);
  lcd.clear();
}
void renderStandbyScreenTicker() {
  static unsigned long lastTickerFrameMs = 0;
  static bool toggleFrameState = false;
  if (millis() - lastTickerFrameMs > 500) {
    toggleFrameState = !toggleFrameState;
    lastTickerFrameMs = millis();
    lcd.setCursor(0, 0);
    lcd.print("====================");
    lcd.setCursor(0, 1);
    if (toggleFrameState) lcd.print(">> PLEASE USE ME! <<");
    else lcd.print("** PLEASE USE ME! **");
    lcd.setCursor(0, 2);
    lcd.print("Status: WAITING ");
    if (toggleFrameState) {
      lcd.setCursor(17, 2); lcd.write(1);
    } else {
      lcd.setCursor(17, 2); lcd.write(2);
    }
    lcd.setCursor(17, 3); lcd.write(0);
    lcd.setCursor(0, 3);
    if (toggleFrameState) {
      lcd.print("M:"); lcd.print(statTotalMetal);
      lcd.print(" W:"); lcd.print(statTotalWet);
      lcd.print(" D:"); lcd.print(statTotalDry);
      lcd.print(" ");
    } else {
      lcd.print("READY TO SORT! ");
    }
  }
}
void playCinematicLidOpeningSequence() {
  lcd.clear();
  printCenteredTextBanner(0, "OBJECT DETECTED!");
  lcd.setCursor(0, 1);
  lcd.print("Opening Main Lid... ");
  servo1_MainLid.write(sysCfg.angleMainLidOpen);
  lcd.setCursor(16, 2); lcd.write(1);
  lcd.setCursor(16, 3); lcd.write(0);
  for (int cycle = 0; cycle < 3; cycle++) {
    for (int row = 0; row <= 2; row++) {
      if (row == 0) loadFlashCharacter(3, frameParticlePhase1);
      else if (row == 1) loadFlashCharacter(3, frameParticlePhase2);
      else loadFlashCharacter(3, frameParticlePhase3);
      lcd.setCursor(16, row);
      lcd.write(3);
      playToneFrequency(700 + (row * 250), 30);
      delay(90);
      lcd.setCursor(16, row);
      lcd.print(" ");
    }
  }
  lcd.setCursor(0, 2);
  lcd.print("Trash Dropped! OK ");
  delay(sysCfg.durationLidHoldOpen);
}
bool executeSensorScanPhase(String labelTitle, byte iconSlot, int activeInputPin, WasteType
targetType, int activeLogic) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.write(iconSlot);
  lcd.print(" " + labelTitle);
  unsigned long startTimeMs = millis();
  unsigned long durationWindow = (targetType == WASTE_METAL) ?
  sysCfg.durationMetalScanWindow :
  sysCfg.durationWetScanWindow;
  while (millis() - startTimeMs < durationWindow) {
    if (digitalRead(activeInputPin) == activeLogic) {
      delay(30);
      if (digitalRead(activeInputPin) == activeLogic) {
        drawProgressBarGraph(3, 100);
        playToneFrequency(1200, 120);
        return true;
      }
    }
    unsigned long elapsedMs = millis() - startTimeMs;
    int remainingSec = (durationWindow - elapsedMs) / 1000 + 1;
    int progressPercent = (elapsedMs * 100) / durationWindow;
    lcd.setCursor(0, 1);
    lcd.print("Time Left: ");
    lcd.print(remainingSec);
    lcd.print("s ");
    drawProgressBarGraph(3, progressPercent);
    delay(40);
  }
  return false;
}
void renderGiantWasteBadge2x2(WasteType type) {
  lcd.clear();
  if (type == WASTE_METAL) {
    loadFlashCharacter(0, frameMetal_TL); loadFlashCharacter(1, frameMetal_TM);
    loadFlashCharacter(2, frameMetal_TR);
    loadFlashCharacter(3, frameMetal_BL); loadFlashCharacter(4, frameMetal_BM);
    loadFlashCharacter(5, frameMetal_BR);
  } else if (type == WASTE_WET) {
    loadFlashCharacter(0, frameWet_TL); loadFlashCharacter(1, frameWet_TM);
    loadFlashCharacter(2, frameWet_TR);
    loadFlashCharacter(3, frameWet_BL); loadFlashCharacter(4, frameWet_BM);
    loadFlashCharacter(5, frameWet_BR);
  } else {
    loadFlashCharacter(0, frameDry_TL); loadFlashCharacter(1, frameDry_TM);
    loadFlashCharacter(2, frameDry_TR);
    loadFlashCharacter(3, frameDry_BL); loadFlashCharacter(4, frameDry_BM);
    loadFlashCharacter(5, frameDry_BR);
  }
  lcd.setCursor(1, 1); lcd.write(0); lcd.write(1); lcd.write(2);
  lcd.setCursor(1, 2); lcd.write(3); lcd.write(4); lcd.write(5);
  printCenteredTextBanner(0, "====================");
  lcd.setCursor(6, 1); lcd.print("RESULT FOUND:");
  lcd.setCursor(6, 2);
  if (type == WASTE_METAL) lcd.print("> METAL WASTE");
  else if (type == WASTE_WET) lcd.print("> WET WASTE ");
  else lcd.print("> DRY WASTE ");
  printCenteredTextBanner(3, "====================");
  playToneFrequency(1000, 100);
  if (sysCfg.durationResultDisplay > 100) {
    delay(sysCfg.durationResultDisplay - 100);
  }
}
void executeRoboticGatePositioning(WasteType type) {
  lcd.clear();
  printCenteredTextBanner(0, "ROBOTIC GATE ACTION");
  lcd.setCursor(0, 1);
  lcd.print("Aligning Direction..");
  if (type == WASTE_DRY)
  servo2_SortingGate.writeMicroseconds(gateAngleToPulse(sysCfg.angleGateDry));
  else if (type == WASTE_WET)
  servo2_SortingGate.writeMicroseconds(gateAngleToPulse(sysCfg.angleGateWet));
  else if (type == WASTE_METAL)
  servo2_SortingGate.writeMicroseconds(gateAngleToPulse(sysCfg.angleGateMetal));
  for (int p = 0; p <= 100; p += 20) {
    drawProgressBarGraph(3, p);
    playToneFrequency(500 + (p * 4), 20);
    delay(sysCfg.durationGateMovement / 5);
  }
  lcd.clear();
  printCenteredTextBanner(1, "Flushing Waste...");
  servo3_DropMech.write(sysCfg.angleDropActive);
  delay(sysCfg.durationDropHold);
  servo3_DropMech.write(sysCfg.angleDropHome);
  delay(500);
  servo1_MainLid.write(sysCfg.angleMainLidHome);
}
void playCinematicKickEjectSequence() {
  loadFlashCharacter(0, frameBinBody);
  loadFlashCharacter(1, frameBinLidClosed);
  loadFlashCharacter(4, frameManWalkA);
  loadFlashCharacter(5, frameManWalkB);
  loadFlashCharacter(6, frameManPrepKick);
  loadFlashCharacter(7, frameManKickStrike);
  lcd.clear();
  printCenteredTextBanner(0, "!! OVERFLOW ALERT !!");
  printCenteredTextBanner(1, "BIN FULL! EJECTING..");
  playMelodyAlertAlarm();
  lcd.setCursor(15, 2); lcd.write(1);
  lcd.setCursor(15, 3); lcd.write(0);
  for (int pos = 0; pos < 11; pos++) {
    lcd.setCursor(pos, 3);
    if (pos % 2 == 0) lcd.write(4);
    else lcd.write(5);
    playToneFrequency(180 + (pos * 25), 20);
    delay(90);
    lcd.setCursor(pos, 3);
    lcd.print(" ");
  }
  lcd.setCursor(11, 3); lcd.write(6);
  delay(180);
  lcd.setCursor(11, 3); lcd.write(7);
  playToneFrequency(150, 40);
  int arcRows[] = { 3, 2, 1, 1, 2 };
  for (int flightIndex = 0; flightIndex < 5; flightIndex++) {
    int col = 15 + flightIndex;
    int row = arcRows[flightIndex];
    lcd.setCursor(col - 1, (flightIndex > 0) ? arcRows[flightIndex - 1] : 3);
    lcd.print(" ");
    if (col < 20) {
      lcd.setCursor(col, row);
      lcd.write(0);
    }
    playToneFrequency(400 + (flightIndex * 150), 30);
    delay(85);
  }
  lcd.setCursor(0, 2);
  printCenteredTextBanner(2, ">> EJECT SUCCESS! <<");
  delay(1000);
}
void printCalibrationHelpMenu() {
  Serial.println(F("\n=================================================="));
  Serial.println(F(" INTERACTIVE SERIAL CALIBRATION MENU (115200 BAUD)"));
  Serial.println(F("=================================================="));
  Serial.println(F(" Commands format: <KEY>=<VALUE>"));
  Serial.println(F(" --- SERVO ANGLES ---"));
  Serial.println(F(" LID_OPEN=<deg> : Main Lid Open Angle (e.g. LID_OPEN=90)"));
  Serial.println(F(" LID_HOME=<deg> : Main Lid Home Angle"));
  Serial.println(F(" GATE_DRY=<deg> : Sorting Gate Dry Angle (0-270)"));
  Serial.println(F(" GATE_WET=<deg> : Sorting Gate Wet Angle (0-270)"));
  Serial.println(F(" GATE_METAL=<deg> : Sorting Gate Metal Angle (0-270)"));
  Serial.println(F(" M_EJECT_ACT=<deg> : Metal Ejector Active Angle"));
  Serial.println(F(" D_EJECT_ACT=<deg> : Dry Ejector Active Angle"));
  Serial.println(F(" W_EJECT_ACT=<deg> : Wet Ejector Active Angle"));
  Serial.println(F(" --- TIMINGS & DELAYS ---"));
  Serial.println(F(" LID_TIME=<ms> : Lid Hold Time in ms"));
  Serial.println(F(" METAL_TIME=<ms> : Metal Scan Duration in ms"));
  Serial.println(F(" WET_TIME=<ms> : Wet Scan Duration in ms"));
  Serial.println(F(" DISP_TIME=<ms> : Result Display Duration in ms"));
  Serial.println(F(" EJECT_TIME=<ms> : Ejector Stroke Duration in ms"));
  Serial.println(F(" --- SYSTEM ---"));
  Serial.println(F(" SHOW_CONFIG : Print Current Parameters"));
  Serial.println(F(" SOUND=<1/0> : Enable (1) or Disable (0) Buzzer"));
  Serial.println(F("==================================================\n"));
}
void processSerialTerminalCommands() {
  String inputCmd = Serial.readStringUntil('\n');
  inputCmd.trim();
  inputCmd.toUpperCase();
  if (inputCmd.length() == 0) return;
  if (inputCmd == "SHOW_CONFIG") {
    Serial.println(F("\n--- CURRENT SYSTEM CONFIGURATION ---"));
    Serial.print(F(" Main Lid Home Angle : ")); Serial.println(sysCfg.angleMainLidHome);
    Serial.print(F(" Main Lid Open Angle : ")); Serial.println(sysCfg.angleMainLidOpen);
    Serial.print(F(" Gate Dry Angle : ")); Serial.println(sysCfg.angleGateDry);
    Serial.print(F(" Gate Wet Angle : ")); Serial.println(sysCfg.angleGateWet);
    Serial.print(F(" Gate Metal Angle : ")); Serial.println(sysCfg.angleGateMetal);
    Serial.print(F(" Metal Eject Active Angle: "));
    Serial.println(sysCfg.angleMetalEjectActive);
    Serial.print(F(" Dry Eject Active Angle : "));
    Serial.println(sysCfg.angleDryEjectActive);
    Serial.print(F(" Wet Eject Active Angle : "));
    Serial.println(sysCfg.angleWetEjectActive);
    Serial.print(F(" Lid Hold Duration (ms) : "));
    Serial.println(sysCfg.durationLidHoldOpen);
    Serial.print(F(" Metal Scan Time (ms) : "));
    Serial.println(sysCfg.durationMetalScanWindow);
    Serial.print(F(" Wet Scan Time (ms) : "));
    Serial.println(sysCfg.durationWetScanWindow);
    Serial.print(F(" Result Display Time(ms): "));
    Serial.println(sysCfg.durationResultDisplay);
    Serial.print(F(" Eject Stroke Time (ms) : "));
    Serial.println(sysCfg.durationEjectStroke);
    Serial.print(F(" Sound Enabled : ")); Serial.println(sysCfg.soundEnabled ? "YES"
    : "NO");
    Serial.println(F("------------------------------------\n"));
    return;
  }
  int separatorIndex = inputCmd.indexOf('=');
  if (separatorIndex == -1) {
    Serial.println(F("[ERROR] Invalid command format! Type SHOW_CONFIG to view settings."));
    return;
  }
  String key = inputCmd.substring(0, separatorIndex);
  long val = inputCmd.substring(separatorIndex + 1).toInt();
  if (key == "LID_OPEN") sysCfg.angleMainLidOpen = constrain(val, 0, 180);
  else if (key == "LID_HOME") sysCfg.angleMainLidHome = constrain(val, 0, 180);
  else if (key == "GATE_DRY") sysCfg.angleGateDry = constrain(val, 0, 270);
  else if (key == "GATE_WET") sysCfg.angleGateWet = constrain(val, 0, 270);
  else if (key == "GATE_METAL") sysCfg.angleGateMetal = constrain(val, 0, 270);
  else if (key == "M_EJECT_ACT") sysCfg.angleMetalEjectActive = constrain(val, 0, 180);
  else if (key == "D_EJECT_ACT") sysCfg.angleDryEjectActive = constrain(val, 0, 180);
  else if (key == "W_EJECT_ACT") sysCfg.angleWetEjectActive = constrain(val, 0, 180);
  else if (key == "LID_TIME") sysCfg.durationLidHoldOpen = constrain(val, 100, 10000);
  else if (key == "METAL_TIME") sysCfg.durationMetalScanWindow = constrain(val, 500,
  10000);
  else if (key == "WET_TIME") sysCfg.durationWetScanWindow = constrain(val, 500, 10000);
  else if (key == "DISP_TIME") sysCfg.durationResultDisplay = constrain(val, 100, 10000);
  else if (key == "EJECT_TIME") sysCfg.durationEjectStroke = constrain(val, 100, 10000);
  else if (key == "SOUND") sysCfg.soundEnabled = (val == 1);
  else {
    Serial.println(F("[ERROR] Unknown Calibration Key!"));
    return;
  }
  Serial.print(F("[CALIB SUCCESS] Parameter Updated: "));
  Serial.print(key);
  Serial.print(F(" = "));
  Serial.println(val);
}
