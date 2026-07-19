/*
  Two-DOF arm shaker for Arduino UNO + Hiwonder/LewanSoul servo controller.

  Wiring:
    UNO D11 (TX) -> servo controller RX
    UNO D10 (RX) <- servo controller TX (optional)
    UNO GND      -> servo controller GND
    Servo power  -> external power supply matched to the servos

  PC upper-computer serial:
    USB Serial @ 115200 baud, newline-terminated text commands.

  Hiwonder/LewanSoul controller serial:
    SoftwareSerial @ 9600 baud, packet header 0x55 0x55.

  Default position range is 500-2500 for PWM digital servos through the
  Hiwonder/LewanSoul PWM servo controller. Center position is 1500.
  For bus-servo controllers, use the upper computer's device settings first.
*/

#include <SoftwareSerial.h>
#include <math.h>

const uint32_t PC_BAUD = 115200;
const uint32_t DRIVER_BAUD = 9600;

const uint8_t DRIVER_RX_PIN = 10;
const uint8_t DRIVER_TX_PIN = 11;

const uint8_t CMD_SERVO_MOVE = 3;

const uint8_t WAVE_SINE = 0;
const uint8_t WAVE_TRIANGLE = 1;
const uint8_t WAVE_SQUARE = 2;

const float SHAKER_TWO_PI = 6.28318530718f;

SoftwareSerial driverSerial(DRIVER_RX_PIN, DRIVER_TX_PIN);

struct ShakerConfig {
  uint8_t id1;
  uint8_t id2;
  int minPos;
  int maxPos;
  int center1;
  int center2;
  int amp1;
  int amp2;
  float phase1Deg;
  float phase2Deg;
  float freqHz;
  uint8_t updateHz;
  uint16_t moveMs;
  uint8_t wave;
  bool enable1;
  bool enable2;
  int8_t dir1;
  int8_t dir2;
};

ShakerConfig cfg = {
  7,       // id1/channel 7
  8,       // id2/channel 8
  500,     // minPos
  2500,    // maxPos
  1500,    // center1
  1500,    // center2
  120,     // amp1
  120,     // amp2
  0.0f,    // phase1Deg
  0.0f,    // phase2Deg
  1.0f,    // freqHz
  40,      // updateHz
  25,      // moveMs
  WAVE_SINE,
  true,    // enable1
  true,    // enable2
  1,       // dir1
  1        // dir2
};

bool running = false;
unsigned long runStartedMs = 0;
unsigned long lastStepMs = 0;
unsigned long lastStatusMs = 0;
unsigned long stoppedCycleCount = 0;

int lastP1 = 1500;
int lastP2 = 1500;

char lineBuf[180];
uint8_t lineLen = 0;

int clampInt(int value, int lo, int hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

float clampFloat(float value, float lo, float hi) {
  if (value < lo) return lo;
  if (value > hi) return hi;
  return value;
}

void writeU16LE(Stream &port, uint16_t value) {
  port.write((uint8_t)(value & 0xFF));
  port.write((uint8_t)((value >> 8) & 0xFF));
}

void sendServoMove(uint8_t count, const uint8_t ids[], const uint16_t positions[], uint16_t timeMs) {
  if (count == 0) {
    Serial.println(F("ERR no_enabled_servo"));
    return;
  }

  uint8_t length = count * 3 + 5;
  driverSerial.write((uint8_t)0x55);
  driverSerial.write((uint8_t)0x55);
  driverSerial.write(length);
  driverSerial.write(CMD_SERVO_MOVE);
  driverSerial.write(count);
  writeU16LE(driverSerial, timeMs);

  for (uint8_t i = 0; i < count; i++) {
    driverSerial.write(ids[i]);
    writeU16LE(driverSerial, positions[i]);
  }

  driverSerial.flush();
}

void movePair(int p1, int p2, uint16_t timeMs) {
  uint8_t ids[2];
  uint16_t positions[2];
  uint8_t count = 0;

  p1 = clampInt(p1, cfg.minPos, cfg.maxPos);
  p2 = clampInt(p2, cfg.minPos, cfg.maxPos);

  if (cfg.enable1) {
    ids[count] = cfg.id1;
    positions[count] = (uint16_t)p1;
    count++;
    lastP1 = p1;
  }

  if (cfg.enable2) {
    ids[count] = cfg.id2;
    positions[count] = (uint16_t)p2;
    count++;
    lastP2 = p2;
  }

  sendServoMove(count, ids, positions, timeMs);
}

float waveValue(float cycles, uint8_t wave) {
  float x = cycles - floor(cycles);
  if (x < 0.0f) x += 1.0f;

  if (wave == WAVE_TRIANGLE) {
    if (x < 0.25f) return 4.0f * x;
    if (x < 0.75f) return 2.0f - 4.0f * x;
    return -4.0f + 4.0f * x;
  }

  if (wave == WAVE_SQUARE) {
    return (x < 0.5f) ? 1.0f : -1.0f;
  }

  return sin(SHAKER_TWO_PI * cycles);
}

const char *waveName(uint8_t wave) {
  if (wave == WAVE_TRIANGLE) return "triangle";
  if (wave == WAVE_SQUARE) return "square";
  return "sine";
}

uint8_t parseWave(const char *value, uint8_t fallback) {
  if (strcmp(value, "0") == 0 || strcmp(value, "sin") == 0 || strcmp(value, "sine") == 0) return WAVE_SINE;
  if (strcmp(value, "1") == 0 || strcmp(value, "tri") == 0 || strcmp(value, "triangle") == 0) return WAVE_TRIANGLE;
  if (strcmp(value, "2") == 0 || strcmp(value, "square") == 0 || strcmp(value, "step") == 0) return WAVE_SQUARE;
  return fallback;
}

void sanitizeConfig() {
  cfg.minPos = clampInt(cfg.minPos, 0, 2500);
  cfg.maxPos = clampInt(cfg.maxPos, 1, 2500);
  if (cfg.minPos >= cfg.maxPos) {
    cfg.minPos = 0;
    cfg.maxPos = 1000;
  }

  cfg.center1 = clampInt(cfg.center1, cfg.minPos, cfg.maxPos);
  cfg.center2 = clampInt(cfg.center2, cfg.minPos, cfg.maxPos);

  int maxAmp1 = min(cfg.center1 - cfg.minPos, cfg.maxPos - cfg.center1);
  int maxAmp2 = min(cfg.center2 - cfg.minPos, cfg.maxPos - cfg.center2);
  cfg.amp1 = clampInt(abs(cfg.amp1), 0, maxAmp1);
  cfg.amp2 = clampInt(abs(cfg.amp2), 0, maxAmp2);

  cfg.freqHz = clampFloat(cfg.freqHz, 0.05f, 5.0f);
  cfg.updateHz = (uint8_t)clampInt(cfg.updateHz, 5, 50);
  cfg.moveMs = (uint16_t)clampInt(cfg.moveMs, 5, 1000);
  cfg.wave = clampInt(cfg.wave, 0, 2);
  cfg.dir1 = (cfg.dir1 < 0) ? -1 : 1;
  cfg.dir2 = (cfg.dir2 < 0) ? -1 : 1;
}

unsigned long currentCycleCount() {
  if (!running) return stoppedCycleCount;
  float elapsedSec = (millis() - runStartedMs) / 1000.0f;
  return (unsigned long)(elapsedSec * cfg.freqHz);
}

void emitStatus() {
  Serial.print(F("STATUS run="));
  Serial.print(running ? 1 : 0);
  Serial.print(F(" p1="));
  Serial.print(lastP1);
  Serial.print(F(" p2="));
  Serial.print(lastP2);
  Serial.print(F(" freq="));
  Serial.print(cfg.freqHz, 3);
  Serial.print(F(" update="));
  Serial.print(cfg.updateHz);
  Serial.print(F(" move="));
  Serial.print(cfg.moveMs);
  Serial.print(F(" cycles="));
  Serial.print(currentCycleCount());
  Serial.print(F(" min="));
  Serial.print(cfg.minPos);
  Serial.print(F(" max="));
  Serial.print(cfg.maxPos);
  Serial.print(F(" wave="));
  Serial.print(waveName(cfg.wave));
  Serial.print(F(" id1="));
  Serial.print(cfg.id1);
  Serial.print(F(" id2="));
  Serial.print(cfg.id2);
  Serial.print(F(" center1="));
  Serial.print(cfg.center1);
  Serial.print(F(" center2="));
  Serial.print(cfg.center2);
  Serial.print(F(" amp1="));
  Serial.print(cfg.amp1);
  Serial.print(F(" amp2="));
  Serial.print(cfg.amp2);
  Serial.print(F(" phase1="));
  Serial.print(cfg.phase1Deg, 1);
  Serial.print(F(" phase2="));
  Serial.print(cfg.phase2Deg, 1);
  Serial.print(F(" e1="));
  Serial.print(cfg.enable1 ? 1 : 0);
  Serial.print(F(" e2="));
  Serial.print(cfg.enable2 ? 1 : 0);
  Serial.println();
}

void emitConfigAck() {
  Serial.print(F("OK config id1="));
  Serial.print(cfg.id1);
  Serial.print(F(" id2="));
  Serial.print(cfg.id2);
  Serial.print(F(" range="));
  Serial.print(cfg.minPos);
  Serial.print('-');
  Serial.print(cfg.maxPos);
  Serial.print(F(" freq="));
  Serial.print(cfg.freqHz, 3);
  Serial.print(F(" wave="));
  Serial.println(waveName(cfg.wave));
}

void parseConfigToken(char *token) {
  char *eq = strchr(token, '=');
  if (!eq) return;

  *eq = '\0';
  const char *key = token;
  const char *value = eq + 1;

  if (strcmp(key, "id1") == 0) cfg.id1 = (uint8_t)clampInt(atoi(value), 0, 254);
  else if (strcmp(key, "id2") == 0) cfg.id2 = (uint8_t)clampInt(atoi(value), 0, 254);
  else if (strcmp(key, "min") == 0) cfg.minPos = atoi(value);
  else if (strcmp(key, "max") == 0) cfg.maxPos = atoi(value);
  else if (strcmp(key, "center1") == 0 || strcmp(key, "c1") == 0) cfg.center1 = atoi(value);
  else if (strcmp(key, "center2") == 0 || strcmp(key, "c2") == 0) cfg.center2 = atoi(value);
  else if (strcmp(key, "amp1") == 0 || strcmp(key, "a1") == 0) cfg.amp1 = atoi(value);
  else if (strcmp(key, "amp2") == 0 || strcmp(key, "a2") == 0) cfg.amp2 = atoi(value);
  else if (strcmp(key, "phase1") == 0 || strcmp(key, "ph1") == 0) cfg.phase1Deg = atof(value);
  else if (strcmp(key, "phase2") == 0 || strcmp(key, "ph2") == 0) cfg.phase2Deg = atof(value);
  else if (strcmp(key, "freq") == 0 || strcmp(key, "f") == 0) cfg.freqHz = atof(value);
  else if (strcmp(key, "update") == 0 || strcmp(key, "hz") == 0) cfg.updateHz = (uint8_t)atoi(value);
  else if (strcmp(key, "move") == 0 || strcmp(key, "time") == 0) cfg.moveMs = (uint16_t)atoi(value);
  else if (strcmp(key, "wave") == 0) cfg.wave = parseWave(value, cfg.wave);
  else if (strcmp(key, "e1") == 0 || strcmp(key, "enable1") == 0) cfg.enable1 = atoi(value) != 0;
  else if (strcmp(key, "e2") == 0 || strcmp(key, "enable2") == 0) cfg.enable2 = atoi(value) != 0;
  else if (strcmp(key, "dir1") == 0) cfg.dir1 = atoi(value) < 0 ? -1 : 1;
  else if (strcmp(key, "dir2") == 0) cfg.dir2 = atoi(value) < 0 ? -1 : 1;
  else if (strcmp(key, "inv1") == 0) cfg.dir1 = atoi(value) ? -1 : 1;
  else if (strcmp(key, "inv2") == 0) cfg.dir2 = atoi(value) ? -1 : 1;
}

void uppercase(char *text) {
  while (*text) {
    if (*text >= 'a' && *text <= 'z') *text = *text - 32;
    text++;
  }
}

void handleConfigCommand(char *savePtr) {
  char *token = strtok_r(NULL, " \t", &savePtr);
  while (token) {
    parseConfigToken(token);
    token = strtok_r(NULL, " \t", &savePtr);
  }
  sanitizeConfig();
  emitConfigAck();
}

void handleMoveCommand(char *savePtr) {
  int p1 = lastP1;
  int p2 = lastP2;
  uint16_t timeMs = cfg.moveMs;

  char *token = strtok_r(NULL, " \t", &savePtr);
  while (token) {
    char *eq = strchr(token, '=');
    if (eq) {
      *eq = '\0';
      const char *key = token;
      const char *value = eq + 1;
      if (strcmp(key, "p1") == 0) p1 = atoi(value);
      else if (strcmp(key, "p2") == 0) p2 = atoi(value);
      else if (strcmp(key, "time") == 0 || strcmp(key, "move") == 0) timeMs = (uint16_t)atoi(value);
    }
    token = strtok_r(NULL, " \t", &savePtr);
  }

  stoppedCycleCount = currentCycleCount();
  running = false;
  digitalWrite(LED_BUILTIN, LOW);
  movePair(p1, p2, clampInt(timeMs, 5, 2000));
  Serial.println(F("OK move"));
}

void handleHomeCommand(char *savePtr) {
  uint16_t timeMs = 800;
  char *token = strtok_r(NULL, " \t", &savePtr);
  while (token) {
    char *eq = strchr(token, '=');
    if (eq) {
      *eq = '\0';
      if (strcmp(token, "time") == 0 || strcmp(token, "move") == 0) {
        timeMs = (uint16_t)atoi(eq + 1);
      }
    }
    token = strtok_r(NULL, " \t", &savePtr);
  }

  stoppedCycleCount = currentCycleCount();
  running = false;
  digitalWrite(LED_BUILTIN, LOW);
  movePair(cfg.center1, cfg.center2, clampInt(timeMs, 5, 3000));
  Serial.println(F("OK home"));
}

void startRun() {
  sanitizeConfig();
  runStartedMs = millis();
  lastStepMs = 0;
  stoppedCycleCount = 0;
  running = true;
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println(F("OK start"));
}

void stopRun() {
  stoppedCycleCount = currentCycleCount();
  running = false;
  digitalWrite(LED_BUILTIN, LOW);
  Serial.println(F("OK stop"));
}

void printHelp() {
  Serial.println(F("OK commands:"));
  Serial.println(F("  CONFIG id1=0 id2=1 min=500 max=2500 center1=1500 center2=1500 amp1=200 amp2=200 freq=1 update=40 move=25 wave=sine phase1=0 phase2=180 inv1=0 inv2=0 e1=1 e2=1"));
  Serial.println(F("  START | STOP | HOME time=800 | MOVE p1=1500 p2=1500 time=500 | STATUS? | PING"));
}

void handleLine(char *line) {
  char *savePtr;
  char *cmd = strtok_r(line, " \t", &savePtr);
  if (!cmd) return;

  uppercase(cmd);

  if (strcmp(cmd, "CONFIG") == 0 || strcmp(cmd, "SET") == 0) {
    handleConfigCommand(savePtr);
  } else if (strcmp(cmd, "START") == 0) {
    startRun();
  } else if (strcmp(cmd, "STOP") == 0) {
    stopRun();
  } else if (strcmp(cmd, "HOME") == 0) {
    handleHomeCommand(savePtr);
  } else if (strcmp(cmd, "MOVE") == 0) {
    handleMoveCommand(savePtr);
  } else if (strcmp(cmd, "STATUS?") == 0 || strcmp(cmd, "STATUS") == 0) {
    emitStatus();
  } else if (strcmp(cmd, "PING") == 0) {
    Serial.println(F("OK pong arm_shaker_uno_v1"));
  } else if (strcmp(cmd, "HELP") == 0) {
    printHelp();
  } else {
    Serial.print(F("ERR unknown_command "));
    Serial.println(cmd);
  }
}

void servicePcSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      Serial.println(F("ERR line_too_long"));
    }
  }
}

void serviceOscillator() {
  if (!running) return;

  unsigned long now = millis();
  unsigned long intervalMs = 1000UL / cfg.updateHz;
  if (lastStepMs != 0 && now - lastStepMs < intervalMs) return;
  lastStepMs = now;

  float elapsedSec = (now - runStartedMs) / 1000.0f;
  float baseCycles = elapsedSec * cfg.freqHz;
  float cycles1 = baseCycles + cfg.phase1Deg / 360.0f;
  float cycles2 = baseCycles + cfg.phase2Deg / 360.0f;

  float v1 = waveValue(cycles1, cfg.wave);
  float v2 = waveValue(cycles2, cfg.wave);

  int p1 = cfg.center1 + (int)(cfg.dir1 * cfg.amp1 * v1);
  int p2 = cfg.center2 + (int)(cfg.dir2 * cfg.amp2 * v2);

  movePair(p1, p2, cfg.moveMs);
}

void serviceStatus() {
  unsigned long now = millis();
  if (now - lastStatusMs < 250) return;
  lastStatusMs = now;
  emitStatus();
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(PC_BAUD);
  driverSerial.begin(DRIVER_BAUD);

  sanitizeConfig();
  lastP1 = cfg.center1;
  lastP2 = cfg.center2;

  delay(300);
  Serial.println(F("READY arm_shaker_uno_v1 pc_baud=115200 driver_baud=9600"));
  emitStatus();
}

void loop() {
  servicePcSerial();
  serviceOscillator();
  serviceStatus();
}
