/*
 * ============================================================================
 *  BYTRONIC ICT3 CONTROLLER - Arduino Mega 2560
 *  Non-blocking state-machine version
 * ============================================================================
 *  - No delay() and no blocking while() loops: every station is scanned on
 *    every pass of loop(), so parts are never missed while another station
 *    is busy, and STOP is checked continuously.
 *  - Edge detection on sensors (a part is counted once, not every scan).
 *  - Debounce on every input.
 *  - Timeouts on every wait -> FAULT state (outputs off) instead of hanging.
 *  - Sensor latching at the detection point (IP3 / IP8 don't need to overlap).
 *  - Configurable input/output polarity for the 24 V interface hardware.
 *  - One-way UART (Serial1, pin 18 TX) to the Raspberry Pi on good assembly.
 *    NOTE: Pi RX is 3.3 V - use a level shifter / divider on Mega TX1.
 *
 *  I/O map (unchanged from the Excel sheet):
 *    Button 1..11 -> pins 26..46       LED 1..5 -> pins 2..6
 *    B1  IP0  Metal sensor at sorter    LED1 OP0  Main conveyor
 *    B2  IP1  Part sensor at sorter     LED2 OP1  Plastic sort solenoid
 *    B3  IP2  Ring present (magazine)   LED3 OP2  Rotary magazine solenoid
 *    B4  IP3  Ring sensor (detection)   LED4 OP3  Reject solenoid
 *    B5  IP4  Passed assembly detector  LED5 OP4  Assembly conveyor
 *    B6  IP5  End-of-belt photoswitch
 *    B7  IP8  Metal peg sensor
 *    B8  IP9  OP1 retracted
 *    B9  IP10 OP3 retracted
 *    B10 IP6  START
 *    B11 IP7  STOP
 * ============================================================================
 */

// ============================== CONFIGURATION ===============================

// Input polarity. LOW = active for bench push buttons with INPUT_PULLUP, and
// for most PC817-type opto boards (transistor pulls the pin to GND when 24 V
// is present). Set HIGH if your interface outputs +5 V when the sensor is on.
#define INPUT_ACTIVE_LEVEL   LOW
#define USE_INTERNAL_PULLUPS 1

// Pins whose logic is reversed (reads ON when idle, e.g. normally-closed
// contacts or retract sensors that are made at rest). Add/remove pins here.
const uint8_t INVERTED_PINS[] = {42, 44, 46};   // 46 = STOP (normally closed)

// Output polarity. HIGH for ULN2803 / logic-level MOSFET drivers,
// LOW for active-low relay modules.
#define OUTPUT_ACTIVE_LEVEL  HIGH

// STOP contact: 0 = normally-open (bench push button)
//               1 = normally-closed (fail-safe: broken wire = STOP)
// The software stop is NOT an emergency stop - the real E-stop must cut
// 24 V to the actuators in hardware.
#define STOP_IS_NC           0

// 1 = wait for IP9 / IP10 retract sensors; 0 = assume retracted after pulse
#define USE_RETRACT_SENSORS  1

// 0 = keep the belt tracking queue through a STOP (parts stay on the belt).
// 1 = clear it (only if the operator clears the belt after every stop).
#define CLEAR_QUEUE_ON_STOP  0

// Rings physically in the magazine at power-up (software can't see them)
#define MAG_START_COUNT      0
#define MAG_CAPACITY         5

// Multiply all timeouts - set to 10 for bench testing with push buttons,
// 1 on the real station.
#define TIMEOUT_SCALE        1UL

#define DEBUG_SERIAL         1

// ------------------------------- Timing (ms) --------------------------------
// Tune these on the real rig.
const unsigned long DEBOUNCE_MS        = 20;
const unsigned long SORT_WINDOW_MS     = 80;   // IP0 counts as "metal" if seen within this of IP1
const unsigned long SORT_PULSE_MS      = 500;  // OP1 on-time
const unsigned long SORT_CHUTE_MS      = 700;  // after OP1 kick: time for ring to flow down the chute
const unsigned long RELOAD_PULSE_MS    = 500;  // OP2 on-time
const unsigned long RELOAD_LOCKOUT_MS  = 1000; // min gap between dispenses
const unsigned long REJECT_DELAY_MS    = 0;    // IP5 -> OP3 fire (sensor-to-solenoid distance / belt speed)
const unsigned long REJECT_PULSE_MS    = 500;  // OP3 on-time
const unsigned long RETRACT_TIMEOUT_MS = 2000UL * TIMEOUT_SCALE;
const unsigned long RING_TIMEOUT_MS    = 3000UL * TIMEOUT_SCALE;
const unsigned long CLEAR_TIMEOUT_MS   = 5000UL * TIMEOUT_SCALE;
const unsigned long DETECT_TIMEOUT_MS  = 5000UL * TIMEOUT_SCALE;

// ================================= LOGGING ==================================
#if DEBUG_SERIAL
  #define LOG(x)  Serial.println(x)
  #define LOGP(x) Serial.print(x)
#else
  #define LOG(x)
  #define LOGP(x)
#endif

// ================================== I/O =====================================
enum InputId {
  IN_IP0, IN_IP1, IN_IP2, IN_IP3, IN_IP4, IN_IP5,
  IN_IP8, IN_IP9, IN_IP10, IN_START, IN_STOP, NUM_INPUTS
};
const uint8_t inputPins[NUM_INPUTS] = {26, 28, 30, 32, 34, 36, 38, 40, 42, 44, 46};

enum OutputId {
  OP0_MAIN_CONV, OP1_SORT_SOL, OP2_ROTARY_SOL, OP3_REJECT_SOL, OP4_ASSY_CONV, NUM_OUTPUTS
};
const uint8_t outputPins[NUM_OUTPUTS] = {2, 3, 4, 5, 6};

struct DebouncedInput {
  bool stable;
  bool lastRaw;
  unsigned long lastChange;
  bool rose;
  bool fell;
};
DebouncedInput in[NUM_INPUTS];

bool outState[NUM_OUTPUTS];
bool pulsing[NUM_OUTPUTS];
unsigned long pulseStart[NUM_OUTPUTS];
unsigned long pulseLen[NUM_OUTPUTS];

// ============================== SYSTEM STATE ================================
enum SysState { SYS_STOPPED, SYS_RUNNING, SYS_FAULT };
SysState sys = SYS_STOPPED;

int counter1      = MAG_START_COUNT;  // plastic rings in magazine
int assemblyCount = 0;
int rejectCount   = 0;
bool notifiedFull = false;

// Belt tracking queue
const uint8_t PART_NONE = 0, PART_GOOD = 1, PART_REJECT = 2;
const int MAX_QUEUE = 20;
uint8_t partQueue[MAX_QUEUE];
int queueHead = 0, queueTail = 0, queueCount = 0;

// Station states
enum SortState   { SORT_IDLE, SORT_CLASSIFY, SORT_CHUTE_DELAY, SORT_WAIT_RETRACT, SORT_WAIT_CLEAR };
enum ReloadState { RL_IDLE, RL_WAIT_RING, RL_LOCKOUT };
enum RejState    { RJ_IDLE, RJ_DELAY, RJ_WAIT_RETRACT };

SortState   sortState   = SORT_IDLE;
ReloadState reloadState = RL_IDLE;
RejState    rejState    = RJ_IDLE;

unsigned long sortT0, reloadT0, rejT0, detT0;
unsigned long ip0LastSeen = 0;
bool ip0EverSeen = false;
bool sortMetal = false;
bool detRing = false, detPeg = false, detArmed = false;

// ============================ INPUT HANDLING ================================
bool inputInverted[NUM_INPUTS];

void initInversion() {
  for (uint8_t i = 0; i < NUM_INPUTS; i++) {
    inputInverted[i] = false;
    for (uint8_t k = 0; k < sizeof(INVERTED_PINS); k++) {
      if (inputPins[i] == INVERTED_PINS[k]) inputInverted[i] = true;
    }
  }
}

bool readRaw(uint8_t i) {
  bool on = (digitalRead(inputPins[i]) == INPUT_ACTIVE_LEVEL);
  return inputInverted[i] ? !on : on;
}

void scanInputs() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_INPUTS; i++) {
    in[i].rose = false;
    in[i].fell = false;
    bool raw = readRaw(i);
    if (raw != in[i].lastRaw) {
      in[i].lastRaw = raw;
      in[i].lastChange = now;
    } else if (raw != in[i].stable && (now - in[i].lastChange) >= DEBOUNCE_MS) {
      in[i].stable = raw;
      if (raw) in[i].rose = true;
      else     in[i].fell = true;
    }
  }
}

inline bool active(uint8_t i) { return in[i].stable; }
inline bool rose(uint8_t i)   { return in[i].rose; }

bool stopAsserted() {
  return STOP_IS_NC ? !active(IN_STOP) : active(IN_STOP);
}

// ============================ OUTPUT HANDLING ===============================
void setOutput(uint8_t o, bool on) {
  outState[o] = on;
  digitalWrite(outputPins[o], on ? OUTPUT_ACTIVE_LEVEL : !OUTPUT_ACTIVE_LEVEL);
}

void startPulse(uint8_t o, unsigned long ms) {
  setOutput(o, true);
  pulsing[o] = true;
  pulseStart[o] = millis();
  pulseLen[o] = ms;
}

void serviceOutputs() {
  unsigned long now = millis();
  for (uint8_t o = 0; o < NUM_OUTPUTS; o++) {
    if (pulsing[o] && (now - pulseStart[o]) >= pulseLen[o]) {
      pulsing[o] = false;
      setOutput(o, false);
    }
  }
}

void allOutputsOff() {
  for (uint8_t o = 0; o < NUM_OUTPUTS; o++) {
    pulsing[o] = false;
    setOutput(o, false);
  }
}

// ================================ QUEUE =====================================
void enqueuePart(uint8_t type) {
  if (queueCount < MAX_QUEUE) {
    partQueue[queueTail] = type;
    queueTail = (queueTail + 1) % MAX_QUEUE;
    queueCount++;
    LOGP(F("[QUEUE] + "));
    LOGP(type == PART_GOOD ? F("GOOD") : F("REJECT"));
    LOGP(F(" | on belt: "));
    LOG(queueCount);
  } else {
    LOG(F("[QUEUE] FULL - part not tracked, queue will desync!"));
  }
}

uint8_t dequeuePart() {
  if (queueCount == 0) return PART_NONE;
  uint8_t t = partQueue[queueHead];
  queueHead = (queueHead + 1) % MAX_QUEUE;
  queueCount--;
  return t;
}

void clearQueue() {
  queueHead = queueTail = queueCount = 0;
}

// =============================== REPORTING ==================================
void printStats() {
  LOGP(F("[STATS] good="));   LOGP(assemblyCount);
  LOGP(F(" reject="));        LOGP(rejectCount);
  LOGP(F(" mag="));           LOGP(counter1);
  LOGP(F("/"));               LOGP(MAG_CAPACITY);
  LOGP(F(" onBelt="));        LOG(queueCount);
}

void notifyPi() {
  // One-way UART to the Raspberry Pi. Change the message to match the Pi script.
  Serial1.println(F("ASSEMBLY"));
}

// ============================ SYSTEM CONTROL ================================
void resetStations() {
  sortState = SORT_IDLE;
  reloadState = RL_IDLE;
  rejState = RJ_IDLE;
  detRing = detPeg = detArmed = false;
  ip0EverSeen = false;
}

void doStart() {
  sys = SYS_RUNNING;
  resetStations();
  setOutput(OP0_MAIN_CONV, true);
  setOutput(OP4_ASSY_CONV, true);
  LOG(F("\n[SYSTEM] START -> conveyors ON (OP0, OP4)"));
  printStats();
}

void doStop() {
  sys = SYS_STOPPED;
  allOutputsOff();
  resetStations();
#if CLEAR_QUEUE_ON_STOP
  clearQueue();
  LOG(F("[QUEUE] cleared"));
#endif
  LOG(F("\n[SYSTEM] STOP -> all outputs OFF"));
  printStats();
}

void enterFault(const __FlashStringHelper* msg) {
  sys = SYS_FAULT;
  allOutputsOff();
  resetStations();
  LOGP(F("\n[FAULT] "));
  LOG(msg);
  LOG(F("[FAULT] All outputs OFF. Fix the cause, then press START."));
  printStats();
}

void handleStartStop() {
  bool stopNow = stopAsserted();
  if (stopNow && sys == SYS_RUNNING) doStop();

  if (rose(IN_START)) {
    if (stopNow)                 LOG(F("[SYSTEM] Release STOP before starting"));
    else if (sys == SYS_RUNNING) LOG(F("[SYSTEM] Already running"));
    else                         doStart();
  }
}

// ================================ STATIONS ==================================

// --- Sorter: IP1 part present, IP0 metal. Plastic -> OP1 kicks into magazine.
void sorterStation() {
  if (sys != SYS_RUNNING) return;
  unsigned long now = millis();

  // Remember when the metal sensor last saw something, so metal still counts
  // if IP0 fires slightly before or after IP1.
  if (active(IN_IP0)) { ip0LastSeen = now; ip0EverSeen = true; }

  switch (sortState) {
    case SORT_IDLE:
      if (rose(IN_IP1)) {
        sortMetal = ip0EverSeen && (now - ip0LastSeen) <= SORT_WINDOW_MS;
        sortT0 = now;
        sortState = SORT_CLASSIFY;
      }
      break;

    case SORT_CLASSIFY:
      if (active(IN_IP0)) sortMetal = true;
      if (now - sortT0 >= SORT_WINDOW_MS) {
        if (sortMetal) {
          LOG(F("[SORT] METAL -> pass"));
          sortState = SORT_WAIT_CLEAR;
        } else if (counter1 < MAG_CAPACITY) {
          LOG(F("[SORT] PLASTIC -> OP1 kick into magazine"));
          startPulse(OP1_SORT_SOL, SORT_PULSE_MS);
          sortState = SORT_CHUTE_DELAY;
        } else {
          LOG(F("[SORT] PLASTIC but magazine full -> pass (overflow)"));
          sortState = SORT_WAIT_CLEAR;
        }
        sortT0 = now;
      }
      break;

    case SORT_CHUTE_DELAY:
      // Non-blocking 700 ms wait from the kick so the ring can flow down the
      // chute. The ring is only counted into the magazine once it has landed,
      // so the reload station can't dispense it while it is still sliding.
      if (now - sortT0 >= SORT_CHUTE_MS) {
        counter1++;
        notifiedFull = false;
        LOG(F("[SORT] Ring settled in magazine"));
        printStats();
        if (counter1 >= MAG_CAPACITY && !notifiedFull) {
          LOG(F("[SORT] MAGAZINE FULL (5/5) - further plastic passes"));
          notifiedFull = true;
        }
        sortState = SORT_WAIT_RETRACT;   // sortT0 still = kick time
      }
      break;

    case SORT_WAIT_RETRACT:
      if (!pulsing[OP1_SORT_SOL] && (!USE_RETRACT_SENSORS || active(IN_IP9))) {
        LOG(F("[SORT] OP1 retracted"));
        sortT0 = now;
        sortState = SORT_WAIT_CLEAR;
      } else if (now - sortT0 > SORT_CHUTE_MS + SORT_PULSE_MS + RETRACT_TIMEOUT_MS) {
        enterFault(F("OP1 did not retract (IP9)"));
      }
      break;

    case SORT_WAIT_CLEAR:
      if (!active(IN_IP1)) {
        sortState = SORT_IDLE;
      } else if (now - sortT0 > CLEAR_TIMEOUT_MS) {
        enterFault(F("Part stuck at sorter (IP1)"));
      }
      break;
  }
}

// --- Magazine reload: if no ring at IP2 and magazine not empty, OP2 dispenses.
void reloadStation() {
  if (sys != SYS_RUNNING) return;
  unsigned long now = millis();

  switch (reloadState) {
    case RL_IDLE:
      if (counter1 > 0 && !active(IN_IP2)) {
        LOG(F("[RELOAD] No ring at IP2 -> OP2 dispense"));
        startPulse(OP2_ROTARY_SOL, RELOAD_PULSE_MS);
        counter1--;
        notifiedFull = false;
        printStats();
        reloadT0 = now;
        reloadState = RL_WAIT_RING;
      }
      break;

    case RL_WAIT_RING:
      if (!pulsing[OP2_ROTARY_SOL] && active(IN_IP2)) {
        LOG(F("[RELOAD] Ring confirmed at IP2"));
        reloadT0 = now;
        reloadState = RL_LOCKOUT;
      } else if (now - reloadT0 > RELOAD_PULSE_MS + RING_TIMEOUT_MS) {
        enterFault(F("No ring after dispense (IP2) - jam or magazine count wrong"));
      }
      break;

    case RL_LOCKOUT:
      // Ignore IP2 flicker as the ring moves off
      if (now - reloadT0 >= RELOAD_LOCKOUT_MS) reloadState = RL_IDLE;
      break;
  }
}

// --- Detection: latch IP3 (ring) and IP8 (metal peg); classify when IP4 fires.
void detectionStation() {
  if (sys != SYS_RUNNING) return;
  unsigned long now = millis();

  if (rose(IN_IP3)) { detRing = true; if (!detArmed) { detArmed = true; detT0 = now; } }
  if (rose(IN_IP8)) { detPeg  = true; if (!detArmed) { detArmed = true; detT0 = now; } }

  if (rose(IN_IP4)) {
    uint8_t cat;
    if (detRing && detPeg)      { LOG(F("[DETECT] FULL ASSEMBLY"));          cat = PART_GOOD; }
    else if (!detRing && detPeg){ LOG(F("[DETECT] METAL PEG ONLY -> reject")); cat = PART_REJECT; }
    else if (detRing && !detPeg){ LOG(F("[DETECT] RING ONLY / MISALIGNED -> reject")); cat = PART_REJECT; }
    else                        { LOG(F("[DETECT] PLASTIC ONLY -> reject"));  cat = PART_REJECT; }
    enqueuePart(cat);
    detRing = detPeg = detArmed = false;
  } else if (detArmed && (now - detT0) > DETECT_TIMEOUT_MS) {
    LOG(F("[DETECT] WARNING: part seen at IP3/IP8 never reached IP4 - discarded"));
    detRing = detPeg = detArmed = false;
  }
}

// --- End of belt: IP5 arrival -> pass good parts, kick rejects with OP3.
void rejectStation() {
  if (sys != SYS_RUNNING) return;
  unsigned long now = millis();

  if (rose(IN_IP5)) {
    uint8_t part = dequeuePart();
    if (rejState != RJ_IDLE) {
      // Previous reject still in progress - keep the queue in step and warn.
      LOG(F("[REJECT] WARNING: part arrived while OP3 busy - not handled"));
      if (part == PART_GOOD) { assemblyCount++; notifyPi(); }
      else                   { rejectCount++; }
      printStats();
    } else if (part == PART_GOOD) {
      LOG(F("[REJECT] GOOD -> pass, flag sent to Pi"));
      assemblyCount++;
      notifyPi();
      printStats();
    } else {
      if (part == PART_NONE) LOG(F("[REJECT] Unscanned part (queue empty) -> reject"));
      else                   LOG(F("[REJECT] REJECT -> kicking"));
      rejectCount++;
      rejT0 = now;
      rejState = RJ_DELAY;
    }
  }

  switch (rejState) {
    case RJ_IDLE:
      break;

    case RJ_DELAY:
      if (now - rejT0 >= REJECT_DELAY_MS) {
        startPulse(OP3_REJECT_SOL, REJECT_PULSE_MS);
        rejT0 = now;
        rejState = RJ_WAIT_RETRACT;
      }
      break;

    case RJ_WAIT_RETRACT:
      if (!pulsing[OP3_REJECT_SOL] && (!USE_RETRACT_SENSORS || active(IN_IP10))) {
        LOG(F("[REJECT] OP3 retracted"));
        printStats();
        rejState = RJ_IDLE;
      } else if (now - rejT0 > REJECT_PULSE_MS + RETRACT_TIMEOUT_MS) {
        enterFault(F("OP3 did not retract (IP10)"));
      }
      break;
  }
}

// ================================ SETUP / LOOP ==============================
void setup() {
  // Drive outputs to the OFF level before enabling them (avoids a glitch)
  for (uint8_t o = 0; o < NUM_OUTPUTS; o++) {
    digitalWrite(outputPins[o], !OUTPUT_ACTIVE_LEVEL);
    pinMode(outputPins[o], OUTPUT);
    outState[o] = false;
    pulsing[o] = false;
  }

  initInversion();
  for (uint8_t i = 0; i < NUM_INPUTS; i++) {
    pinMode(inputPins[i], USE_INTERNAL_PULLUPS ? INPUT_PULLUP : INPUT);
  }
  delay(10);  // let inputs settle (setup only)
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_INPUTS; i++) {
    bool raw = readRaw(i);
    in[i].stable = raw;
    in[i].lastRaw = raw;
    in[i].lastChange = now;
    in[i].rose = in[i].fell = false;
  }

  Serial.begin(115200);
  Serial1.begin(9600);   // to Raspberry Pi (via 5 V -> 3.3 V level shifter)

  LOG(F("========================================="));
  LOG(F("  BYTRONIC ICT3 - non-blocking controller"));
  LOG(F("  STOPPED - press START (Button 10 / IP6)"));
  LOG(F("========================================="));
}

void loop() {
  scanInputs();
  serviceOutputs();
  handleStartStop();

  if (sys == SYS_RUNNING) {
    sorterStation();
    reloadStation();
    detectionStation();
    rejectStation();
  }
}
