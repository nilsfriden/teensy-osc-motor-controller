/*
 * Teensy 4.1 - Stepper Motor Controller via OSC
 * Kinetic Sculpture Controller - UNIFIED VERSION
 *
 * Claude Artifact Version: v7
 *
 * Changes in v7 (review fixes):
 * - EEPROM writes are now debounced (protects flash from wear)
 * - Added /system/save for explicit persistence
 * - Removed blocking delay() in OSC handling (smoother motion)
 * - EEPROM values validated on load (self-healing from corruption)
 * - fabs() instead of abs() for float speed/accel
 * - min/max limits handled safely even if reversed
 *
 * Libraries needed:
 * - AccelStepper (install via Library Manager)
 * - OSC (built into Teensy)
 * - EEPROM (built into Teensy)
 * - NativeEthernet (built into Teensy)
 *
 * ===== OSC COMMAND REFERENCE =====
 *
 * SYSTEM:
 *   /system/status                           - Get system info
 *   /system/motorcount [Int32: 1-10/20]      - Set active motors
 *   /system/save                             - Persist settings to EEPROM
 *   /system/reset                            - Factory reset
 *
 * MOTOR CONTROL (replace [N] with motor number 1-10 or 1-20):
 *   /motor/[N]/position [Int32: steps]       - Move to position
 *   /motor/[N]/speed [Float: steps/sec]      - Set max speed
 *   /motor/[N]/accel [Float: steps/sec²]     - Set acceleration
 *   /motor/[N]/home                          - Set current as zero
 *   /motor/[N]/stop                          - Stop motor
 *   /motor/all/stop                          - EMERGENCY STOP ALL
 *
 * LIMITS:
 *   /motor/[N]/limit/min [Int32: steps]      - Min position
 *   /motor/[N]/limit/max [Int32: steps]      - Max position
 *   /motor/[N]/limit/enable [Int32: 0/1]     - Toggle limits
 *
 * STATUS:
 *   /motor/[N]/status                        - Get motor status
 *
 * NOTES:
 *   Settings changes are saved automatically a few seconds after the
 *   last change, or immediately with /system/save. This avoids wearing
 *   out the flash when sliders send rapid updates.
 *   4-wire mode: 10 motors, ~2048 steps/rotation (28BYJ-48)
 *   STEP/DIR mode: 20 motors, 3200 steps/rotation (1/16 microstepping)
 */

#include <AccelStepper.h>
#include <OSCMessage.h>
#include <OSCBundle.h>
#include <EEPROM.h>

// ===== MODE SELECTION =====
// Uncomment ONE of these lines to select motor driver type:

#define USE_4WIRE_DRIVERS      // For 28BYJ-48 + ULN2003 (10 motors max)
// #define USE_STEPDIR_DRIVERS    // For NEMA + TMC2209 (20 motors max)

// ===== MOTOR INTERFACE SETUP =====

#ifdef USE_STEPDIR_DRIVERS
  // STEP/DIR mode
  #define MOTOR_INTERFACE_TYPE 1
  #define PINS_PER_MOTOR 2
  const int MAX_MOTORS = 20;
  const float DEFAULT_MAX_SPEED = 2000.0;
  const float DEFAULT_ACCELERATION = 1000.0;

  const int motorPins[MAX_MOTORS][PINS_PER_MOTOR] = {
    {0, 1}, {2, 3}, {4, 5}, {6, 7}, {8, 9},
    {10, 11}, {12, 13}, {14, 15}, {16, 17}, {18, 19},
    {20, 21}, {22, 23}, {24, 25}, {26, 27}, {28, 29},
    {30, 31}, {32, 33}, {34, 35}, {36, 37}, {38, 39}
  };
  #define EEPROM_MAGIC 0x5A5B

#else
  // 4-wire mode
  #define MOTOR_INTERFACE_TYPE 8
  #define PINS_PER_MOTOR 4
  const int MAX_MOTORS = 10;
  const float DEFAULT_MAX_SPEED = 500.0;
  const float DEFAULT_ACCELERATION = 300.0;

  const int motorPins[MAX_MOTORS][PINS_PER_MOTOR] = {
    {2, 3, 4, 5},
    {6, 7, 8, 9},
    {10, 11, 12, 13},
    {14, 15, 16, 17},
    {18, 19, 20, 21},
    {22, 23, 24, 25},
    {26, 27, 28, 29},
    {30, 31, 32, 33},
    {34, 35, 36, 37},
    {38, 39, 40, 41}
  };
  #define EEPROM_MAGIC 0x5A5C
#endif

// Sanity bounds used when validating EEPROM-loaded values
const float MAX_REASONABLE_SPEED = 50000.0;
const float MAX_REASONABLE_ACCEL = 50000.0;

// ===== NETWORK SETUP =====

#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>

byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
IPAddress ip(192, 168, 200, 10);
unsigned int localPort = 8000;
unsigned int replyPort = 12000;

EthernetUDP Udp;

// ===== GLOBALS =====

int activeMotors = MAX_MOTORS;
AccelStepper* motors[MAX_MOTORS];

struct MotorLimits {
  bool enabled;
  long minPosition;
  long maxPosition;
};

MotorLimits limits[MAX_MOTORS];

// ===== EEPROM (debounced writes) =====

#define EEPROM_VERSION 1
const unsigned long EEPROM_WRITE_DELAY = 4000;  // ms to wait after last change

bool eepromDirty = false;
unsigned long eepromDirtySince = 0;

struct EEPROMData {
  uint16_t magic;
  uint8_t version;
  uint8_t activeMotors;
  float motorSpeeds[MAX_MOTORS];
  float motorAccels[MAX_MOTORS];
  MotorLimits motorLimits[MAX_MOTORS];
};

EEPROMData eepromData;

// ===== LED (non-blocking blink) =====

const unsigned long LED_BLINK_MS = 50;
unsigned long ledOffUntil = 0;
bool ledBlinking = false;

// ===== SETUP =====

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Ethernet.begin(mac, ip);
  Udp.begin(localPort);

  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
  }

  initMotors();
  loadFromEEPROM();

  digitalWrite(LED_BUILTIN, HIGH);
}

void loop() {
  receiveOSC();

  for (int i = 0; i < activeMotors; i++) {
    motors[i]->run();
  }

  handleEEPROM();
  handleLED();
}

// ===== INIT =====

void initMotors() {
  for (int i = 0; i < MAX_MOTORS; i++) {
    #ifdef USE_STEPDIR_DRIVERS
      motors[i] = new AccelStepper(MOTOR_INTERFACE_TYPE,
                                   motorPins[i][0],
                                   motorPins[i][1]);
    #else
      motors[i] = new AccelStepper(MOTOR_INTERFACE_TYPE,
                                   motorPins[i][0],
                                   motorPins[i][2],
                                   motorPins[i][1],
                                   motorPins[i][3]);
    #endif

    motors[i]->setMaxSpeed(DEFAULT_MAX_SPEED);
    motors[i]->setAcceleration(DEFAULT_ACCELERATION);
    motors[i]->setCurrentPosition(0);

    limits[i].enabled = false;
    limits[i].minPosition = 0;
    limits[i].maxPosition = 0;
  }
}

// ===== PERIODIC TASKS =====

// Write EEPROM only once activity has settled, protecting flash from wear.
void handleEEPROM() {
  if (eepromDirty && (millis() - eepromDirtySince >= EEPROM_WRITE_DELAY)) {
    saveToEEPROM();
    eepromDirty = false;
  }
}

void markEEPROMDirty() {
  if (!eepromDirty) {
    eepromDirty = true;
    eepromDirtySince = millis();
  }
}

// Turn the LED back on after a brief non-blocking blink.
void handleLED() {
  if (ledBlinking && millis() >= ledOffUntil) {
    digitalWrite(LED_BUILTIN, HIGH);
    ledBlinking = false;
  }
}

// ===== OSC =====

void receiveOSC() {
  OSCMessage msg;

  int packetSize = Udp.parsePacket();
  if (packetSize > 0) {
    while (packetSize--) {
      msg.fill(Udp.read());
    }
    if (!msg.hasError()) {
      routeOSC(msg);
    }
  }
}

void routeOSC(OSCMessage &msg) {
  // Non-blocking LED blink: turn off now, loop turns it back on shortly.
  digitalWrite(LED_BUILTIN, LOW);
  ledOffUntil = millis() + LED_BLINK_MS;
  ledBlinking = true;

  msg.dispatch("/system/motorcount", setMotorCount);
  msg.dispatch("/system/status", systemStatus);
  msg.dispatch("/system/save", systemSave);
  msg.dispatch("/system/reset", systemReset);

  msg.dispatch("/motor/*/position", motorPosition);
  msg.dispatch("/motor/*/speed", motorSpeed);
  msg.dispatch("/motor/*/accel", motorAccel);
  msg.dispatch("/motor/*/stop", motorStop);
  msg.dispatch("/motor/all/stop", motorStopAll);
  msg.dispatch("/motor/*/home", motorHome);

  msg.dispatch("/motor/*/limit/min", motorLimitMin);
  msg.dispatch("/motor/*/limit/max", motorLimitMax);
  msg.dispatch("/motor/*/limit/enable", motorLimitEnable);

  msg.dispatch("/motor/*/status", motorStatus);
}

// ===== SYSTEM =====

void setMotorCount(OSCMessage &msg) {
  if (msg.isInt(0)) {
    int count = msg.getInt(0);
    if (count >= 1 && count <= MAX_MOTORS) {
      activeMotors = count;
      markEEPROMDirty();
      sendOSC("/system/motorcount/ack", count);
    }
  }
}

void systemStatus(OSCMessage &msg) {
  OSCBundle bundle;
  bundle.add("/system/motorcount").add(activeMotors);
  bundle.add("/system/maxmotors").add(MAX_MOTORS);
  bundle.add("/system/mode").add("ethernet");

  #ifdef USE_STEPDIR_DRIVERS
    bundle.add("/system/driver").add("stepdir");
    bundle.add("/system/microstepping").add("1/16");
  #else
    bundle.add("/system/driver").add("4wire");
  #endif

  sendOSCBundle(bundle);
}

void systemSave(OSCMessage &msg) {
  saveToEEPROM();
  eepromDirty = false;
  sendOSC("/system/save/ack", 1);
}

void systemReset(OSCMessage &msg) {
  // Invalidate stored data so a reboot would load defaults too.
  eepromData.magic = 0x0000;
  eepromData.version = 0;
  EEPROM.put(0, eepromData);

  activeMotors = MAX_MOTORS;

  for (int i = 0; i < MAX_MOTORS; i++) {
    motors[i]->setMaxSpeed(DEFAULT_MAX_SPEED);
    motors[i]->setAcceleration(DEFAULT_ACCELERATION);
    motors[i]->setCurrentPosition(0);

    limits[i].enabled = false;
    limits[i].minPosition = 0;
    limits[i].maxPosition = 0;
  }

  saveToEEPROM();
  eepromDirty = false;
  sendOSC("/system/reset/ack", 1);
}

// ===== MOTORS =====

void motorPosition(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isInt(0)) {
    long position = msg.getInt(0);

    if (limits[motorNum].enabled) {
      long lo = limits[motorNum].minPosition;
      long hi = limits[motorNum].maxPosition;
      if (lo > hi) { long t = lo; lo = hi; hi = t; }  // tolerate reversed bounds
      position = constrain(position, lo, hi);
    }

    motors[motorNum]->moveTo(position);
  }
}

void motorSpeed(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isFloat(0)) {
    float speed = fabs(msg.getFloat(0));
    motors[motorNum]->setMaxSpeed(speed);
    markEEPROMDirty();
  }
}

void motorAccel(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isFloat(0)) {
    float accel = fabs(msg.getFloat(0));
    motors[motorNum]->setAcceleration(accel);
    markEEPROMDirty();
  }
}

void motorStop(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors) {
    motors[motorNum]->stop();
  }
}

void motorStopAll(OSCMessage &msg) {
  for (int i = 0; i < activeMotors; i++) {
    motors[i]->stop();
  }
}

void motorHome(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors) {
    motors[motorNum]->setCurrentPosition(0);
  }
}

// ===== LIMITS =====

void motorLimitMin(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isInt(0)) {
    limits[motorNum].minPosition = msg.getInt(0);
    markEEPROMDirty();
    sendOSC("/motor/limit/min/ack", motorNum + 1, limits[motorNum].minPosition);
  }
}

void motorLimitMax(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isInt(0)) {
    limits[motorNum].maxPosition = msg.getInt(0);
    markEEPROMDirty();
    sendOSC("/motor/limit/max/ack", motorNum + 1, limits[motorNum].maxPosition);
  }
}

void motorLimitEnable(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors && msg.isInt(0)) {
    limits[motorNum].enabled = (msg.getInt(0) != 0);
    markEEPROMDirty();
    sendOSC("/motor/limit/enable/ack", motorNum + 1, limits[motorNum].enabled ? 1 : 0);
  }
}

// ===== STATUS =====

void motorStatus(OSCMessage &msg) {
  char addressBuffer[64];
  msg.getAddress(addressBuffer, 0);
  int motorNum = getMotorNumber(addressBuffer);

  if (motorNum >= 0 && motorNum < activeMotors) {
    OSCBundle bundle;

    bundle.add("/motor/status/id").add(motorNum + 1);  // report as 1-based
    bundle.add("/motor/status/position").add((int)motors[motorNum]->currentPosition());
    bundle.add("/motor/status/target").add((int)motors[motorNum]->targetPosition());
    bundle.add("/motor/status/speed").add(motors[motorNum]->speed());
    bundle.add("/motor/status/ismoving").add(motors[motorNum]->distanceToGo() != 0 ? 1 : 0);
    bundle.add("/motor/status/limit/enabled").add(limits[motorNum].enabled ? 1 : 0);
    bundle.add("/motor/status/limit/min").add((int)limits[motorNum].minPosition);
    bundle.add("/motor/status/limit/max").add((int)limits[motorNum].maxPosition);

    sendOSCBundle(bundle);
  }
}

// ===== EEPROM =====

void saveToEEPROM() {
  eepromData.magic = EEPROM_MAGIC;
  eepromData.version = EEPROM_VERSION;
  eepromData.activeMotors = activeMotors;

  for (int i = 0; i < MAX_MOTORS; i++) {
    eepromData.motorSpeeds[i] = motors[i]->maxSpeed();
    eepromData.motorAccels[i] = motors[i]->acceleration();
    eepromData.motorLimits[i] = limits[i];
  }

  // EEPROM.put only rewrites bytes that actually changed.
  EEPROM.put(0, eepromData);
}

void loadFromEEPROM() {
  EEPROM.get(0, eepromData);

  if (eepromData.magic == EEPROM_MAGIC && eepromData.version == EEPROM_VERSION) {
    activeMotors = constrain(eepromData.activeMotors, 1, MAX_MOTORS);

    for (int i = 0; i < MAX_MOTORS; i++) {
      // Validate loaded values; fall back to defaults if they look corrupt.
      float speed = eepromData.motorSpeeds[i];
      float accel = eepromData.motorAccels[i];

      if (!(speed > 0 && speed <= MAX_REASONABLE_SPEED)) {
        speed = DEFAULT_MAX_SPEED;
      }
      if (!(accel > 0 && accel <= MAX_REASONABLE_ACCEL)) {
        accel = DEFAULT_ACCELERATION;
      }

      motors[i]->setMaxSpeed(speed);
      motors[i]->setAcceleration(accel);

      MotorLimits l = eepromData.motorLimits[i];
      if (l.minPosition > l.maxPosition) {  // tolerate reversed bounds
        long t = l.minPosition;
        l.minPosition = l.maxPosition;
        l.maxPosition = t;
      }
      limits[i] = l;
    }
  } else {
    // First boot or incompatible data - use defaults already set in initMotors()
    activeMotors = MAX_MOTORS;
  }
}

// ===== HELPERS =====

// Parses the motor number from an address like "/motor/3/position".
// User-facing numbering is 1-based; internally we use 0-based indices.
int getMotorNumber(const char* address) {
  const char* ptr = strchr(address + 1, '/');
  if (ptr != NULL) {
    int num = atoi(ptr + 1);
    return num - 1;  // "all" -> atoi 0 -> -1, harmlessly rejected by callers
  }
  return -1;
}

void sendOSC(const char* address, int value) {
  OSCMessage msg(address);
  msg.add(value);
  Udp.beginPacket(Udp.remoteIP(), replyPort);
  msg.send(Udp);
  Udp.endPacket();
}

void sendOSC(const char* address, int value1, long value2) {
  OSCMessage msg(address);
  msg.add(value1);
  msg.add((int)value2);
  Udp.beginPacket(Udp.remoteIP(), replyPort);
  msg.send(Udp);
  Udp.endPacket();
}

void sendOSCBundle(OSCBundle &bundle) {
  Udp.beginPacket(Udp.remoteIP(), replyPort);
  bundle.send(Udp);
  Udp.endPacket();
}
