/*
 * SLAVE1 - ARDUINO MEGA (NODE 0x02) : Actuator + Safety Lock + RS485 Slave
 * -----------------------------------------------------------------------
 * Tugas:
 *  - Eksekusi aktuator (6 stepper + relay)
 *  - Safety interlock dasar (limit/safety lock)
 *  - Menjawab REQ (status/telem) dan menerima CMD dari MASTER via RS485Bus
 *
 * Catatan:
 *  - Kode dibuat sederhana dan non-blocking.
 *  - Tidak ada komentar di tengah file (sesuai kebiasaan kamu).
 */

#include <Arduino.h>
#include <AccelStepper.h>

#include "RS485Bus.h"
#include "RS485Codec.h"

// =========================
// NODE / SERIAL / RS485
// =========================

static const uint8_t NODE_SLAVE1_MEGA_ACT = 0x02;

static const uint32_t BAUD_RS485 = 115200;

// Pilih salah satu: Serial1/2/3 sesuai wiring kamu
#define RS485_SERIAL Serial3

static const int PIN_RS485_DE = 2;

// =========================
// PROTOKOL IDs (selaras master)
// =========================

enum TelemId : uint8_t {
  TLM_MEGA  = 0x01,
  TLM_RTD   = 0x02,
  TLM_HX    = 0x03,
  TLM_LIDAR = 0x04,
  EVT_FAULT = 0x80,
  EVT_LIMIT = 0x81,
  EVT_OVERTEMP = 0x82
};

// Pastikan ini sama dengan yang ada di RS485Codec/Bus kamu
#ifndef RS485_MSG_CMD
#define RS485_MSG_CMD   0x10
#define RS485_MSG_REQ   0x11
#define RS485_MSG_TELEM 0x12
#define RS485_MSG_RSP   0x13
#endif

#ifndef RSP_OK
#define RSP_OK 0x00
#define RSP_ERR 0x01
#endif

// Command IDs dipakai master kamu
#ifndef CMD_EMERGENCY_STOP
#define CMD_EMERGENCY_STOP  0x01
#define CMD_SET_AUTOMODE    0x02
#define CMD_SETPOINTS       0x03
#define CMD_RELAY_SET       0x04
#define CMD_MOVE_MOTOR      0x05
#define CMD_RESET_BATCH     0x06
#endif

#ifndef REQ_STATUS
#define REQ_STATUS          0x10
#define REQ_TELEM_SNAPSHOT  0x11
#endif

// =========================
// STATE MACHINE (mirror saja)
// =========================

enum SystemState : uint8_t {
  IDLE = 0,
  WEIGHING,
  OPENING_MAIN_DOOR,
  DUMPING_IN,
  DUMPING_OUT,
  CLOSING_MAIN_DOOR,
  OPENING_BURN_DOOR,
  BURNER_IN,
  IGNITING,
  PREHEAT,
  BURNING,
  BURNER_OUT,
  CLOSING_BURN_DOOR,
  FAULT
};

// =========================
// TELEMETRY STRUCT (harus match master)
// =========================

#pragma pack(push,1)
struct TelemMega {
  uint32_t ms;
  int16_t  temp_C;
  int32_t  weight_g;
  uint8_t  state;
  uint32_t batchVol_cm3;
  uint32_t totalVol_cm3;
  uint8_t  fuel_pct;
  uint16_t fuel_l_x10;
  uint32_t totalConsumed_g;
  uint32_t batchCount;
  int32_t  remaining_s;
  uint8_t  remainingIsPreheat;
  uint8_t  progress_pct;
  uint16_t faultCode;
};
#pragma pack(pop)

// =========================
// PIN MAP (sesuaikan)
// =========================

// 6 motor: DOOR, FEED(PUSH), BURNER, BURN_DOOR, ASH, MAIN_CONVEYOR
static const uint8_t MOTOR_COUNT = 6;

static const int STEP_PIN[MOTOR_COUNT] = {22, 24, 26, 28, 30, 32};
static const int DIR_PIN [MOTOR_COUNT] = {23, 25, 27, 29, 31, 33};
static const int EN_PIN               = 34;

// Limit / safety (contoh, sesuaikan wiring)
static const int PIN_SAFETY_LOCK = 35;  // 1 = aman, 0 = kebuka
static const int PIN_LIMIT_MASK0 = 36;  // bit0
static const int PIN_LIMIT_MASK1 = 37;  // bit1
static const int PIN_LIMIT_MASK2 = 38;  // bit2
static const int PIN_LIMIT_MASK3 = 39;  // bit3

// Relay output (sesuaikan)
static const uint8_t RELAY_COUNT = 12;
static const int RELAY_PIN[RELAY_COUNT] = {
  40,41,42,43,44,45,46,47,48,49,50,51
};

// =========================
// SETPOINTS (dari master)
// =========================

static volatile int16_t  spTempC = 1200;
static volatile uint32_t spBurnTimeSec = 30;
static volatile float    spMinBatchKg = 5.0f;
static volatile float    spVolSet_cm3 = 20000.0f;

// =========================
// RUNTIME DATA
// =========================

static RS485Bus bus(RS485_SERIAL, PIN_RS485_DE, true);

static SystemState stateNow = IDLE;
static bool autoMode = false;

static uint16_t faultCode = 0;

static int16_t cacheTempC = 0;
static int32_t cacheWeightG = 0;

static uint32_t batchVol_cm3 = 0;
static uint32_t totalVol_cm3 = 0;
static uint8_t  fuel_pct = 0;
static uint16_t fuel_l_x10 = 0;
static uint32_t totalConsumed_g = 0;
static uint32_t batchCount = 0;
static int32_t  remaining_s = -1;
static uint8_t  remainingIsPreheat = 0;
static uint8_t  progress_pct = 0;

static uint32_t lastCmdMs = 0;

// =========================
// STEPPER OBJECTS
// =========================

static AccelStepper stp[MOTOR_COUNT] = {
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[0], DIR_PIN[0]),
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[1], DIR_PIN[1]),
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[2], DIR_PIN[2]),
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[3], DIR_PIN[3]),
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[4], DIR_PIN[4]),
  AccelStepper(AccelStepper::DRIVER, STEP_PIN[5], DIR_PIN[5])
};

static bool anyMotorRunning = false;

static inline void enableMotors(bool en){
  digitalWrite(EN_PIN, en ? LOW : HIGH);
}

static inline void stopAllMotors(){
  for(uint8_t i=0;i<MOTOR_COUNT;i++){
    stp[i].stop();
    stp[i].setSpeed(0);
  }
  anyMotorRunning = false;
  enableMotors(false);
}

static inline uint16_t readLimitMask(){
  uint16_t m = 0;
  m |= (digitalRead(PIN_LIMIT_MASK0) ? 1 : 0) << 0;
  m |= (digitalRead(PIN_LIMIT_MASK1) ? 1 : 0) << 1;
  m |= (digitalRead(PIN_LIMIT_MASK2) ? 1 : 0) << 2;
  m |= (digitalRead(PIN_LIMIT_MASK3) ? 1 : 0) << 3;
  return m;
}

static inline bool safetyOk(){
  return (digitalRead(PIN_SAFETY_LOCK) == HIGH);
}

static inline void setRelay(uint8_t id, uint8_t v){
  if(id >= RELAY_COUNT) return;
  digitalWrite(RELAY_PIN[id], v ? HIGH : LOW);
}

// =========================
// TX HELPERS
// =========================

static void sendRsp(uint8_t dst, uint8_t status){
  uint8_t pl[1] = { status };
  bus.send(dst, RS485_MSG_RSP, pl, 1);
}

static void sendTelem(uint8_t dst){
  uint8_t pl[1 + sizeof(TelemMega)];
  pl[0] = (uint8_t)TLM_MEGA;

  TelemMega t{};
  t.ms = millis();
  t.temp_C = cacheTempC;
  t.weight_g = cacheWeightG;
  t.state = (uint8_t)stateNow;
  t.batchVol_cm3 = batchVol_cm3;
  t.totalVol_cm3 = totalVol_cm3;
  t.fuel_pct = fuel_pct;
  t.fuel_l_x10 = fuel_l_x10;
  t.totalConsumed_g = totalConsumed_g;
  t.batchCount = batchCount;
  t.remaining_s = remaining_s;
  t.remainingIsPreheat = remainingIsPreheat;
  t.progress_pct = progress_pct;
  t.faultCode = faultCode;

  memcpy(&pl[1], &t, sizeof(t));
  bus.send(dst, RS485_MSG_TELEM, pl, (uint8_t)(1 + sizeof(t)));
}

// =========================
// COMMAND HANDLERS
// =========================

static void enterFault(uint16_t code){
  faultCode = code;
  stateNow = FAULT;
  autoMode = false;
  stopAllMotors();
  for(uint8_t i=0;i<RELAY_COUNT;i++) setRelay(i, 0);
}

static void handleCmd(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1) { sendRsp(src, RSP_ERR); return; }

  const uint8_t cmd = payload[0];
  lastCmdMs = millis();

  if(cmd == CMD_EMERGENCY_STOP){
    enterFault(0xE001);
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_SET_AUTOMODE){
    if(len < 2) { sendRsp(src, RSP_ERR); return; }
    uint8_t v = payload[1];
    if(v == 0) autoMode = false;
    else if(v == 1) autoMode = true;
    else if(v == 2) { /* one-shot request marker */ }
    if(stateNow == FAULT) autoMode = false;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_SETPOINTS){
    if(len < (uint8_t)(1 + 2 + 4 + 4 + 4)) { sendRsp(src, RSP_ERR); return; }
    uint8_t i = 1;
    spTempC = (int16_t)RS485Codec::get_u16_le(&payload[i]); i += 2;
    spBurnTimeSec = RS485Codec::get_u32_le(&payload[i]); i += 4;
    spMinBatchKg = RS485Codec::get_f32_le(&payload[i]); i += 4;
    spVolSet_cm3 = RS485Codec::get_f32_le(&payload[i]); i += 4;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_RELAY_SET){
    if(len < 3) { sendRsp(src, RSP_ERR); return; }
    uint8_t rid = payload[1];
    uint8_t v   = payload[2];
    if(!safetyOk()) { sendRsp(src, RSP_ERR); return; }
    setRelay(rid, v ? 1 : 0);
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_MOVE_MOTOR){
    if(len < (uint8_t)(1 + 1 + 1 + 4 + 4)) { sendRsp(src, RSP_ERR); return; }
    if(!safetyOk()) { sendRsp(src, RSP_ERR); return; }
    if(stateNow == FAULT) { sendRsp(src, RSP_ERR); return; }

    uint8_t i = 1;
    uint8_t motorId = payload[i++];
    uint8_t dir = payload[i++];

    int32_t steps = (int32_t)RS485Codec::get_u32_le(&payload[i]); i += 4;
    uint32_t speed = RS485Codec::get_u32_le(&payload[i]); i += 4;

    if(motorId >= MOTOR_COUNT) { sendRsp(src, RSP_ERR); return; }
    if(steps <= 0) { sendRsp(src, RSP_ERR); return; }
    if(speed < 50) speed = 50;

    enableMotors(true);
    stp[motorId].setMaxSpeed((float)speed);
    stp[motorId].setAcceleration((float)(speed / 3 + 50));

    long target = stp[motorId].currentPosition();
    target += (dir ? (long)steps : -(long)steps);
    stp[motorId].moveTo(target);

    anyMotorRunning = true;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_RESET_BATCH){
    batchVol_cm3 = 0;
    batchCount = 0;
    totalConsumed_g = 0;
    remaining_s = -1;
    progress_pct = 0;
    sendRsp(src, RSP_OK);
    return;
  }

  sendRsp(src, RSP_ERR);
}

static void handleReq(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1) { sendRsp(src, RSP_ERR); return; }

  const uint8_t req = payload[0];
  lastCmdMs = millis();

  if(req == REQ_STATUS){
    sendRsp(src, RSP_OK);
    return;
  }

  if(req == REQ_TELEM_SNAPSHOT){
    sendTelem(src);
    return;
  }

  sendRsp(src, RSP_ERR);
}

// =========================
// RS485 CALLBACK
// =========================

static bool onRs485Frame(uint8_t src, uint8_t dst, uint8_t type, uint8_t seq,
                         const uint8_t* payload, uint8_t len, void* user){
  (void)dst; (void)seq; (void)user;

  if(type == RS485_MSG_CMD){
    handleCmd(src, payload, len);
    return true;
  }
  if(type == RS485_MSG_REQ){
    handleReq(src, payload, len);
    return true;
  }

  return true;
}

// =========================
// LOOP LOGIC
// =========================

static void runSteppers(){
  bool running = false;
  for(uint8_t i=0;i<MOTOR_COUNT;i++){
    stp[i].run();
    if(stp[i].distanceToGo() != 0) running = true;
  }
  anyMotorRunning = running;
  if(!running) enableMotors(false);
}

static void safetyTick(){
  if(!safetyOk()){
    enterFault(0xE100);
    return;
  }

  uint16_t lm = readLimitMask();
  if(lm != 0 && anyMotorRunning){
    enterFault(0xE200);
    return;
  }

  if(stateNow == FAULT){
    return;
  }

  if(!autoMode){
    if(!anyMotorRunning && stateNow != IDLE) stateNow = IDLE;
    return;
  }

  if(stateNow == IDLE){
    stateNow = WEIGHING;
    remaining_s = -1;
    progress_pct = 0;
    return;
  }

  if(stateNow == WEIGHING){
    stateNow = OPENING_MAIN_DOOR;
    progress_pct = 10;
    return;
  }

  if(stateNow == OPENING_MAIN_DOOR){
    progress_pct = 20;
    return;
  }

  if(stateNow == DUMPING_IN){
    progress_pct = 40;
    return;
  }

  if(stateNow == DUMPING_OUT){
    progress_pct = 55;
    return;
  }

  if(stateNow == BURNING){
    progress_pct = 80;
    return;
  }

  if(stateNow == BURNER_OUT){
    progress_pct = 90;
    return;
  }
}

// =========================
// SETUP / LOOP
// =========================

void setup(){
  pinMode(PIN_RS485_DE, OUTPUT);

  pinMode(EN_PIN, OUTPUT);
  enableMotors(false);

  pinMode(PIN_SAFETY_LOCK, INPUT_PULLUP);
  pinMode(PIN_LIMIT_MASK0, INPUT_PULLUP);
  pinMode(PIN_LIMIT_MASK1, INPUT_PULLUP);
  pinMode(PIN_LIMIT_MASK2, INPUT_PULLUP);
  pinMode(PIN_LIMIT_MASK3, INPUT_PULLUP);

  for(uint8_t i=0;i<RELAY_COUNT;i++){
    pinMode(RELAY_PIN[i], OUTPUT);
    digitalWrite(RELAY_PIN[i], LOW);
  }

  for(uint8_t i=0;i<MOTOR_COUNT;i++){
    stp[i].setMaxSpeed(2000);
    stp[i].setAcceleration(400);
    stp[i].setCurrentPosition(0);
  }

  RS485_SERIAL.begin(BAUD_RS485);
  bus.begin(BAUD_RS485);
  bus.setNodeId(NODE_SLAVE1_MEGA_ACT);
  bus.setCallback(onRs485Frame, nullptr);

  stateNow = IDLE;
  autoMode = false;
  faultCode = 0;
  lastCmdMs = millis();
}

void loop(){
  bus.poll();
  runSteppers();
  safetyTick();
}

/*
 * END OF FILE
 */
