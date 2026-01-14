/*
 * ESP1 - MASTER (ESP32) : HMI + High-level State Machine + RS485 Master
 * ---------------------------------------------------------------------
 * Arsitektur:
 *  - ESP1 MASTER  : Nextion HMI + orkestrasi state + polling slave via RS485Bus
 *  - SLAVE1 (MEGA): aktuator stepper/relay + safety lock (authoritative actuation)
 *  - SLAVE2 (ESP) : RTD MAX31865 + 3 limit switch
 *  - SLAVE3 (ESP) : HX711 + 1 limit switch
 *  - SLAVE4 (ESP) : RPLidar C1 (volume telemetry)
 *
 * Catatan:
 *  - File ini sengaja single-file dan sederhana.
 *  - RS485 memakai library RS485Bus yang kamu kirim.
 *  - Semua kerja dibuat non-blocking via FreeRTOS task + queue.
 */

#include <Arduino.h>
#include <math.h>
#include <Nextion.h>

#include "RS485Bus.h"
#include "RS485Codec.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// =========================
// PIN MAP (sesuaikan wiring)
// =========================

static const int PIN_NEX_RX   = 25;
static const int PIN_NEX_TX   = 26;

static const int PIN_RS485_RX = 16;
static const int PIN_RS485_TX = 17;
static const int PIN_RS485_DE = 4;

static const uint32_t BAUD_NEX  = 9600;
static const uint32_t BAUD_RS485= 115200;

// =========================
// NODE IDs
// =========================

static const uint8_t NODE_MASTER = 0x01;
static const uint8_t NODE_SLAVE1_MEGA_ACT = 0x02;
static const uint8_t NODE_SLAVE2_RTD_LIM  = 0x03;
static const uint8_t NODE_SLAVE3_HX_LIM   = 0x04;
static const uint8_t NODE_SLAVE4_LIDAR    = 0x05;

// =========================
// TIMING
// =========================

static const uint32_t TICK_RS485_MS   = 2;
static const uint32_t TICK_POLL_MS    = 40;
static const uint32_t TICK_UI_MS      = 60;
static const uint32_t TICK_STATE_MS   = 20;
static const uint32_t TLM_STALE_MS    = 1200;
static const uint32_t SETPOINT_PUSH_MS= 500;

// =========================
// NEXTION SERIAL DEFINE
// =========================

#define nexSerial Serial2

// =========================
// NEXTION OBJECTS (REUSE)
// =========================

NexPage page0 = NexPage(0, 0, "page0");
NexPage page1 = NexPage(1, 0, "page1");
NexPage page2 = NexPage(2, 0, "page2");
NexPage page3 = NexPage(3, 0, "page3");

NexText tStat = NexText(0, 2, "tStat");
NexText tTemp = NexText(0, 3, "tTemp");
NexText tWeight = NexText(0, 4, "tWeight");
NexText tTime = NexText(0, 5, "tTime");
NexText tFuel = NexText(0, 6, "tFuel");
NexSlider hFuel = NexSlider(0, 17, "hFuel");
NexText tBatch = NexText(0, 7, "tBatch");
NexText tTotWeight = NexText(0, 8, "tTotWeight");
NexDSButton btAuto = NexDSButton(0, 9, "btAuto");
NexButton bStop = NexButton(0, 13, "bStop");
NexProgressBar jStat = NexProgressBar(0, 16, "jStat");
NexButton b1 = NexButton(0, 15, "b1");
NexText tWeightCal = NexText(0, 18, "tWeightCal");
NexButton bsettingStop = NexButton(2, 13, "bsettingStop");
NexText tTempSetDash = NexText(0, 11, "t8");
NexText tVolume = NexText(0, 12, "t9");
NexText ttotVolume = NexText(0, 10, "tVolume");

NexDSButton btManDir = NexDSButton(1, 2, "btManDir");
NexButton bManDoor = NexButton(1, 4, "bManDoor");
NexButton bManBDoor = NexButton(1, 5, "bManBDoor");
NexButton bManBurn = NexButton(1, 6, "bManBurn");
NexButton bManPush = NexButton(1, 20, "bManFeed");
NexButton bManAsh = NexButton(1, 7, "bManAsh");
NexDSButton bManMainC = NexDSButton(1, 18, "bManCon");

NexSlider hManSpeed = NexSlider(1, 8, "hManSpeed");
NexSlider hManStep  = NexSlider(1, 9, "hManStep");
NexButton bman1 = NexButton(1, 21, "b4");
NexButton bman2 = NexButton(1, 22, "b0");
NexButton bman3 = NexButton(1, 23, "b4");
NexButton bman4 = NexButton(1, 24, "b0");

NexDSButton btManBurn = NexDSButton(1, 19, "btManBurn");
NexDSButton btManIgn  = NexDSButton(1, 3,  "btManIgn");
NexDSButton btManFeed = NexDSButton(1, 99, "btManFeed");
NexDSButton btManWeigh= NexDSButton(1, 98, "btManWeigh");

NexText tManTemp = NexText(1, 11, "tManTemp");
NexText tManWeight = NexText(1, 12, "tManWeight");
NexButton bManStop = NexButton(1, 10, "b5");
NexButton b0 = NexButton(1, 15, "b0");

NexText nTempSet = NexText(2, 21, "nTempSet");
NexText nTimeSet = NexText(2, 20, "nTimeSet");
NexText nWeightSet = NexText(2, 19, "nWeightSet");
NexText nVolSet = NexText(2, 99, "nVOlLLWeightSet");

NexButton bTempUp = NexButton(2, 8, "bTempUp");
NexButton bTempDown = NexButton(2, 9, "bTempDown");
NexButton bTimeUp = NexButton(2, 7, "bTimeUp");
NexButton bTimeDown = NexButton(2, 6, "bTimeDown");
NexButton bWeightUp = NexButton(2, 5, "bWeightUp");
NexButton bWeightDown = NexButton(2, 4, "bWeightDown");

NexDSButton bSelDoor = NexDSButton(2, 27, "bSelDoor");
NexDSButton bSelBurn = NexDSButton(2, 29, "bSelBurn");
NexDSButton bSelFeed = NexDSButton(2, 28, "bSelFeed");
NexDSButton bSelBDoor = NexDSButton(2, 30, "bSelBDoor");
NexDSButton bSelAsh = NexDSButton(2, 33, "bSelAsh");
NexDSButton bSelMainC = NexDSButton(2, 32, "bSelMai");

NexSlider hSpeed = NexSlider(2, 11, "hSpeed");
NexSlider hStep  = NexSlider(2, 10, "hStep");
NexButton bSpeedUp = NexButton(2, 38, "b1");
NexButton bSpeedDown = NexButton(2, 40, "b2");
NexButton bStepUp = NexButton(2, 37, "b4");
NexButton bStepDown = NexButton(2, 39, "b0");

NexText tSpeed = NexText(2, 22, "tSpeed");
NexText tStep  = NexText(2, 23, "tStep");
NexNumber nSpeed = NexNumber(2, 42, "nSpeed");
NexNumber nStep  = NexNumber(2, 41, "nStep");

NexButton bBlow1 = NexButton(2, 17, "bBlow1");
NexButton bBlow2 = NexButton(2, 16, "bBlow2");
NexText tBlow1 = NexText(2, 25, "tBlow1");
NexText tBlow2 = NexText(2, 26, "tBlow2");

NexButton bSave = NexButton(2, 15, "bSave");
NexButton bZero = NexButton(2, 12, "bZero");
NexButton bSet  = NexButton(2, 31, "bSet");
NexButton bWall = NexButton(2, 35, "bWall");
NexButton bSpeed = NexButton(2, 36, "bSpeed");

NexScrolltext stLog   = NexScrolltext(3, 5, "slt0");
NexScrolltext stBatch = NexScrolltext(3, 6, "slt1");

NexTouch *nex_listen_list[] = {
  &page0, &page1, &page2, &page3,
  &btAuto, &bStop, &b1,
  &bTempUp, &bTempDown, &bTimeUp, &bTimeDown, &bWeightUp, &bWeightDown,
  &bSelDoor, &bSelBurn, &bSelFeed, &bSelBDoor, &bSelMainC, &bSelAsh,
  &hSpeed, &hStep, &bSpeedUp, &bSpeedDown, &bStepUp, &bStepDown,
  &bBlow1, &bBlow2, &bsettingStop,
  &bSave, &bZero, &bWall, &bSpeed, &bSet,
  &btManDir, &bManMainC,
  &bManDoor, &bManBDoor, &bManBurn, &bManPush, &bManAsh,
  &hManSpeed, &hManStep, &bManStop,
  &btManBurn, &btManIgn, &btManFeed, &btManWeigh, &b0,
  &stLog, &stBatch,
  NULL
};

// =========================
// UI BUFFERS
// =========================

static String logBuf0;
static String logBuf1;
static const size_t LOG_MAX_CHARS = 900;
static const size_t BATCH_MAX_CHARS = 900;
static bool logPageActive = false;
static bool logDirty = false;
static bool batchDirty = false;

static inline void trimFrontToLimit(String &s, size_t maxChars) {
  if (s.length() <= maxChars) return;
  int cut = s.length() - (int)maxChars;
  int pos = s.indexOf('\r', cut);
  if (pos < 0) pos = cut;
  s.remove(0, pos + 1);
}

static inline void appendLine(String &buf, const String &line, size_t maxChars) {
  buf += line;
  buf += '\r';
  trimFrontToLimit(buf, maxChars);
}

static inline void uiFlushIfActive() {
  if (!logPageActive) return;
  if (logDirty) {
    stLog.setText(logBuf0.c_str());
    logDirty = false;
  }
  if (batchDirty) {
    stBatch.setText(logBuf1.c_str());
    batchDirty = false;
  }
}

static inline void uiAppendLogBuffered(const String &s) {
  appendLine(logBuf0, s, LOG_MAX_CHARS);
  logDirty = true;
}

static inline void uiAppendBatchBuffered(const String &s) {
  appendLine(logBuf1, s, BATCH_MAX_CHARS);
  batchDirty = true;
}

static inline void logEvent(const char *lvl, const char *tag, const String &msg) {
  char buf[180];
  snprintf(buf, sizeof(buf), "[%s][%s] %s", lvl, tag, msg.c_str());
  uiAppendLogBuffered(String(buf));
  uiFlushIfActive();
}

static inline void logBatchSummary(uint32_t batchId, float vol, float w, float fuel,
                                   float tpeak, uint32_t durS, const String &result) {
  char buf[160];
  snprintf(buf, sizeof(buf), "#%lu  V=%.1f  W=%.1f  Fuel=%.1f  Tp=%.0f  %lus  %s",
           (unsigned long)batchId, vol, w, fuel, tpeak, (unsigned long)durS, result.c_str());
  uiAppendBatchBuffered(String(buf));
  uiFlushIfActive();
}

// =========================
// MASTER MIRROR DATA
// =========================

enum SystemState {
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

static volatile float currentTempC = 0.0f;
static volatile float currentWeightKg = 0.0f;
static volatile float currentBatchVol_cm3 = 0.0f;
static volatile float currentTotalVol_cm3 = 0.0f;
static volatile float solarVolumeUsed_L = 0.0f;
static volatile float totalConsumedKg = 0.0f;
static volatile uint32_t totalBatchCount = 0;
static volatile uint8_t currentFuelPct = 0;
static volatile float currentFuelLiter = 0.0f;
static volatile long remainingTimeSec = -1;
static volatile bool remainingIsPreheat = false;
static volatile uint8_t progressPct = 0;
static volatile SystemState currentState = IDLE;
static volatile uint16_t faultCode = 0;

static volatile uint32_t lastRxMegaMs = 0;
static volatile uint32_t lastRxRtdMs  = 0;
static volatile uint32_t lastRxHxMs   = 0;
static volatile uint32_t lastRxLidarMs= 0;

static volatile float tempSetpoint = 1200.0f;
static volatile uint32_t burnerActiveTimeSec = 30;
static volatile float minBatchWeight = 5.0f;
static volatile float volSetpoint = 20000.0f;

static volatile uint8_t selectedMotorIdx = 0;
static volatile uint8_t manualMotorIdx = 0;
static volatile uint8_t manualDirOpen = 1;
static volatile uint32_t manualSpeed = 1000;
static volatile int32_t manualSteps = 1000;
static volatile bool autoEnabled = false;

struct MotorConfig { long speed; long accel; long steps; };
static MotorConfig motorConfigs[6] = {
  {1000,200,2000},{1000,200,5000},{1000,200,3000},{800,200,1000},{800,200,1000},{800,200,1000}
};

static const uint32_t MOTOR_MAX_SPD[6] = {10000,12000,15000,8000,7000,14000};
static const uint32_t MOTOR_MIN_SPD[6] = {300,300,300,300,300,300};

static inline uint8_t clampPct100(long v){ if(v<1) return 1; if(v>100) return 100; return (uint8_t)v; }
static inline uint32_t pctToSpeed(uint8_t motorId, uint8_t pct){
  pct = clampPct100(pct);
  uint32_t maxS = MOTOR_MAX_SPD[motorId];
  uint32_t minS = MOTOR_MIN_SPD[motorId];
  uint32_t span = (maxS>minS)?(maxS-minS):0;
  return minS + (span * pct)/100;
}
static inline uint8_t speedToPct(uint8_t motorId, uint32_t speed){
  uint32_t maxS = MOTOR_MAX_SPD[motorId];
  uint32_t minS = MOTOR_MIN_SPD[motorId];
  if(maxS<=minS) return 100;
  if(speed<=minS) return 1;
  if(speed>=maxS) return 100;
  uint32_t span = maxS-minS;
  uint32_t pct = ((speed-minS)*100UL)/span;
  return clampPct100((long)pct);
}
static inline uint8_t stepRealToPct(long stepsReal){ long pct = stepsReal/100L; return clampPct100(pct); }

static inline void showTempSet(){ char b[16]; sprintf(b, "%d C", (int)tempSetpoint); nTempSet.setText(b); tTempSetDash.setText(b); }
static inline void showTimeSet(){ char b[16]; uint32_t m = burnerActiveTimeSec/60; sprintf(b, "%lu min", (unsigned long)m); nTimeSet.setText(b); }
static inline void showWeightSet(){ char b[16]; dtostrf(minBatchWeight, 3, 1, b); String s=b; s += " kg"; nWeightSet.setText(s.c_str()); }
static inline void showVolSet(){ char b[20]; sprintf(b, "%lu cm3", (unsigned long)volSetpoint); nVolSet.setText(b); }

static inline const char* stateToText(SystemState s){
  switch(s){
    case IDLE: return "IDLE";
    case WEIGHING: return "WEIGHING";
    case OPENING_MAIN_DOOR: return "D.O";
    case DUMPING_IN: return "F.IN";
    case DUMPING_OUT: return "F.OUT";
    case CLOSING_MAIN_DOOR: return "DOOR CLOSE";
    case OPENING_BURN_DOOR: return "B-DOOR OPEN";
    case BURNER_IN: return "BURNER IN";
    case IGNITING: return "IGNITING";
    case PREHEAT: return "PRE-HEAT";
    case BURNING: return "BURNING";
    case BURNER_OUT: return "BURNER OUT";
    case CLOSING_BURN_DOOR: return "B-DOOR CLOSE";
    case FAULT: return "FAULT";
  }
  return "IDLE";
}

// =========================
// RS485 BUS + QUEUES
// =========================

static HardwareSerial RS485Serial(1);
static RS485Bus bus(RS485Serial, PIN_RS485_DE, true);

struct TxItem {
  uint8_t dst;
  uint8_t type;
  uint8_t seqHint;
  uint8_t len;
  uint8_t payload[RS485BUS_MAX_PAYLOAD];
};

static QueueHandle_t qTx = NULL;
static SemaphoreHandle_t mxTlm = NULL;

static inline bool qTxSend(const TxItem& it){
  if(!qTx) return false;
  return (xQueueSend(qTx, &it, 0) == pdTRUE);
}

// =========================
// TELEMETRY PAYLOAD IDS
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

#pragma pack(push,1)
struct TelemMega {
  uint32_t ms;
  int16_t temp_C;
  int32_t weight_g;
  uint8_t state;
  uint32_t batchVol_cm3;
  uint32_t totalVol_cm3;
  uint8_t fuel_pct;
  uint16_t fuel_l_x10;
  uint32_t totalConsumed_g;
  uint32_t batchCount;
  int32_t remaining_s;
  uint8_t remainingIsPreheat;
  uint8_t progress_pct;
  uint16_t faultCode;
};

struct TelemRtd {
  uint32_t ms;
  int16_t temp_C;
  uint16_t limitMask;
  uint16_t rtdFlags;
  uint16_t faultCode;
};

struct TelemHx {
  uint32_t ms;
  int32_t weight_g;
  uint16_t limitMask;
  uint16_t faultCode;
};

struct TelemLidar {
  uint32_t ms;
  uint32_t batchVol_cm3;
  uint32_t totalVol_cm3;
  uint16_t status;
  uint16_t faultCode;
};

struct EvtFaultPl {
  uint32_t ms;
  uint16_t code;
  uint16_t detail;
  uint8_t source;
};
#pragma pack(pop)

// =========================
// RS485 RX HANDLER
// =========================

static void applyMegaTelem(const TelemMega& t){
  currentTempC = (float)t.temp_C;
  currentWeightKg = (float)t.weight_g / 1000.0f;
  currentBatchVol_cm3 = (float)t.batchVol_cm3;
  currentTotalVol_cm3 = (float)t.totalVol_cm3;
  currentFuelPct = t.fuel_pct;
  currentFuelLiter = (float)t.fuel_l_x10 / 10.0f;
  solarVolumeUsed_L = currentFuelLiter;
  totalConsumedKg = (float)t.totalConsumed_g / 1000.0f;
  totalBatchCount = t.batchCount;
  remainingTimeSec = t.remaining_s;
  remainingIsPreheat = (t.remainingIsPreheat != 0);
  progressPct = t.progress_pct;
  if(t.state <= (uint8_t)FAULT) currentState = (SystemState)t.state;
  faultCode = t.faultCode;
  lastRxMegaMs = millis();
}

static void applyRtdTelem(const TelemRtd& t){
  (void)t;
  lastRxRtdMs = millis();
}

static void applyHxTelem(const TelemHx& t){
  (void)t;
  lastRxHxMs = millis();
}

static void applyLidarTelem(const TelemLidar& t){
  currentBatchVol_cm3 = (float)t.batchVol_cm3;
  currentTotalVol_cm3 = (float)t.totalVol_cm3;
  lastRxLidarMs = millis();
}

static bool onRs485Frame(uint8_t src, uint8_t dst, uint8_t type, uint8_t seq,
                         const uint8_t* payload, uint8_t len, void* user){
  (void)dst; (void)seq; (void)user;

  if(type == RS485_MSG_TELEM && len >= 1){
    uint8_t id = payload[0];
    if(id == TLM_MEGA && len >= 1 + sizeof(TelemMega)){
      TelemMega t; memcpy(&t, &payload[1], sizeof(t));
      xSemaphoreTake(mxTlm, portMAX_DELAY);
      applyMegaTelem(t);
      xSemaphoreGive(mxTlm);
      return true;
    }
    if(id == TLM_RTD && len >= 1 + sizeof(TelemRtd)){
      TelemRtd t; memcpy(&t, &payload[1], sizeof(t));
      xSemaphoreTake(mxTlm, portMAX_DELAY);
      applyRtdTelem(t);
      xSemaphoreGive(mxTlm);
      return true;
    }
    if(id == TLM_HX && len >= 1 + sizeof(TelemHx)){
      TelemHx t; memcpy(&t, &payload[1], sizeof(t));
      xSemaphoreTake(mxTlm, portMAX_DELAY);
      applyHxTelem(t);
      xSemaphoreGive(mxTlm);
      return true;
    }
    if(id == TLM_LIDAR && len >= 1 + sizeof(TelemLidar)){
      TelemLidar t; memcpy(&t, &payload[1], sizeof(t));
      xSemaphoreTake(mxTlm, portMAX_DELAY);
      applyLidarTelem(t);
      xSemaphoreGive(mxTlm);
      return true;
    }
    if((id == EVT_FAULT || id == EVT_LIMIT || id == EVT_OVERTEMP) && len >= 2){
      char b[64];
      snprintf(b, sizeof(b), "EVT id=0x%02X from 0x%02X", id, src);
      logEvent("WARN", "RS485", String(b));
      return true;
    }
  }

  if(type == RS485_MSG_RSP && len >= 1){
    uint8_t st = payload[0];
    if(st != RSP_OK){
      char b[64];
      snprintf(b, sizeof(b), "RSP ERR from 0x%02X st=0x%02X", src, st);
      logEvent("WARN", "RSP", String(b));
    }
    return true;
  }

  return true;
}

// =========================
// RS485 TX HELPERS
// =========================

static void txCmd(uint8_t dst, const uint8_t* pl, uint8_t len){
  TxItem it{};
  it.dst = dst;
  it.type = RS485_MSG_CMD;
  it.len = len;
  if(len) memcpy(it.payload, pl, len);
  qTxSend(it);
}

static void txReq(uint8_t dst, const uint8_t* pl, uint8_t len){
  TxItem it{};
  it.dst = dst;
  it.type = RS485_MSG_REQ;
  it.len = len;
  if(len) memcpy(it.payload, pl, len);
  qTxSend(it);
}

static void cmdEmergencyStopAll(){
  uint8_t pl[1] = { CMD_EMERGENCY_STOP };
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, 1);
  txCmd(NODE_SLAVE2_RTD_LIM,  pl, 1);
  txCmd(NODE_SLAVE3_HX_LIM,   pl, 1);
  txCmd(NODE_SLAVE4_LIDAR,    pl, 1);
}

static void cmdSetAuto(bool on){
  uint8_t pl[2] = { CMD_SET_AUTOMODE, (uint8_t)(on?1:0) };
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, sizeof(pl));
}

static void cmdSetpointsToMega(){
  uint8_t pl[1 + 2 + 4 + 4 + 4];
  uint8_t i = 0;
  pl[i++] = CMD_SETPOINTS;
  RS485Codec::put_u16_le(&pl[i], (uint16_t)((int16_t)tempSetpoint)); i += 2;
  RS485Codec::put_u32_le(&pl[i], (uint32_t)burnerActiveTimeSec); i += 4;
  RS485Codec::put_f32_le(&pl[i], (float)minBatchWeight); i += 4;
  RS485Codec::put_f32_le(&pl[i], (float)volSetpoint); i += 4;
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, i);
}

static void cmdRelaySet(uint8_t relayId, uint8_t onOff){
  uint8_t pl[3] = { CMD_RELAY_SET, relayId, onOff };
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, sizeof(pl));
}

static void cmdMotorMove(uint8_t motorId, uint8_t dir, int32_t steps, uint32_t speed){
  uint8_t pl[1 + 1 + 1 + 4 + 4];
  uint8_t i=0;
  pl[i++] = CMD_MOVE_MOTOR;
  pl[i++] = motorId;
  pl[i++] = dir;
  RS485Codec::put_u32_le(&pl[i], (uint32_t)steps); i += 4;
  RS485Codec::put_u32_le(&pl[i], (uint32_t)speed); i += 4;
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, i);
}

static void reqStatusAll(){
  uint8_t pl[1] = { REQ_STATUS };
  txReq(NODE_SLAVE1_MEGA_ACT, pl, 1);
  txReq(NODE_SLAVE2_RTD_LIM,  pl, 1);
  txReq(NODE_SLAVE3_HX_LIM,   pl, 1);
  txReq(NODE_SLAVE4_LIDAR,    pl, 1);
}

static void reqTelemAll(){
  uint8_t pl[1] = { REQ_TELEM_SNAPSHOT };
  txReq(NODE_SLAVE1_MEGA_ACT, pl, 1);
  txReq(NODE_SLAVE2_RTD_LIM,  pl, 1);
  txReq(NODE_SLAVE3_HX_LIM,   pl, 1);
  txReq(NODE_SLAVE4_LIDAR,    pl, 1);
}

// =========================
// NEXTION PAGE DETECT (sendme)
// =========================

static void pollNextionSendme(){
  while(nexSerial.available()){
    uint8_t b = (uint8_t)nexSerial.read();
    if(b == 0x66){
      while(!nexSerial.available()) vTaskDelay(1);
      uint8_t pid = (uint8_t)nexSerial.read();
      for(int i=0;i<3;i++){ while(!nexSerial.available()) vTaskDelay(1); (void)nexSerial.read(); }
      logPageActive = (pid == 3);
      if(logPageActive){ logDirty = true; batchDirty = true; uiFlushIfActive(); }
    }
  }
}

static void page3PushCallback(void *ptr){ (void)ptr; logPageActive = true; logDirty = true; batchDirty = true; uiFlushIfActive(); }
static void page3PopCallback(void *ptr){ (void)ptr; logPageActive = false; }

// =========================
// NEXTION CALLBACKS -> COMMANDS
// =========================

static void btAutoPopCallback(void *ptr){
  (void)ptr;
  uint32_t dual_state = 0;
  btAuto.getValue(&dual_state);
  autoEnabled = (dual_state == 1);
  cmdSetAuto(autoEnabled);
  logEvent("INFO", "AUTO", autoEnabled ? "ON" : "OFF");
}

static void bStopPopCallback(void *ptr){
  (void)ptr;
  autoEnabled = false;
  cmdEmergencyStopAll();
  logEvent("WARN", "ESTOP", "Emergency stop");
}

static void b1PopCallback(void *ptr){
  (void)ptr;
  uint8_t pl[1] = { CMD_RESET_BATCH };
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, 1);
  logEvent("INFO", "BATCH", "Reset batch");
}

static void b0PopCallback(void *ptr){
  (void)ptr;
  uint8_t pl[2] = { CMD_SET_AUTOMODE, 2 };
  txCmd(NODE_SLAVE1_MEGA_ACT, pl, 2);
  logEvent("INFO", "AUTO", "One-shot request");
}

static void btManDirPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=0; btManDir.getValue(&v);
  manualDirOpen = (uint8_t)(v?1:0);
}

static void reqManualMove(uint8_t motorID){
  manualMotorIdx = motorID;
  uint8_t dir = manualDirOpen ? 1 : 0;
  cmdMotorMove(motorID, dir, manualSteps, manualSpeed);
}

static void bManDoorPopCallback(void *ptr){ (void)ptr; reqManualMove(0); }
static void bManPushPopCallback(void *ptr){ (void)ptr; reqManualMove(1); }
static void bManBurnPopCallback(void *ptr){ (void)ptr; reqManualMove(2); }
static void bManBDoorPopCallback(void *ptr){ (void)ptr; reqManualMove(3); }
static void bManAshPopCallback(void *ptr){ (void)ptr; reqManualMove(4); }
static void bManMainCPopCallback(void *ptr){ (void)ptr; reqManualMove(5); }

static void btManIgnPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=0; btManIgn.getValue(&v);
  cmdRelaySet(0, (uint8_t)(v?1:0));
}

static void btManBurnPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=0; btManBurn.getValue(&v);
  cmdRelaySet(1, (uint8_t)(v?1:0));
}

static void btManFeedPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=0; btManFeed.getValue(&v);
  cmdRelaySet(2, (uint8_t)(v?1:0));
}

static void btManWeighPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=0; btManWeigh.getValue(&v);
  cmdRelaySet(3, (uint8_t)(v?1:0));
}

static void hManSpeedPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=1; if(!hManSpeed.getValue(&v)) return;
  manualSpeed = pctToSpeed(manualMotorIdx, clampPct100((long)v));
}

static void hManStepPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=1; if(!hManStep.getValue(&v)) return;
  manualSteps = (int32_t)clampPct100((long)v) * 100;
}

static void bman1PopCallback(void *ptr){ (void)ptr; manualSpeed = (manualSpeed>400)?(manualSpeed-200):manualSpeed; }
static void bman2PopCallback(void *ptr){ (void)ptr; manualSpeed += 200; }
static void bman3PopCallback(void *ptr){ (void)ptr; manualSteps += 100; }
static void bman4PopCallback(void *ptr){ (void)ptr; if(manualSteps>100) manualSteps -= 100; }

static void bTempUpPopCallback(void *ptr){ (void)ptr; tempSetpoint += 50.0f; showTempSet(); cmdSetpointsToMega(); }
static void bTempDownPopCallback(void *ptr){ (void)ptr; tempSetpoint -= 50.0f; if(tempSetpoint<0) tempSetpoint=0; showTempSet(); cmdSetpointsToMega(); }
static void bTimeUpPopCallback(void *ptr){ (void)ptr; burnerActiveTimeSec += 60; showTimeSet(); cmdSetpointsToMega(); }
static void bTimeDownPopCallback(void *ptr){ (void)ptr; if(burnerActiveTimeSec>=60) burnerActiveTimeSec -= 60; showTimeSet(); cmdSetpointsToMega(); }
static void bWeightUpPopCallback(void *ptr){ (void)ptr; minBatchWeight += 1.0f; showWeightSet(); cmdSetpointsToMega(); }
static void bWeightDownPopCallback(void *ptr){ (void)ptr; if(minBatchWeight>=1.0f) minBatchWeight -= 1.0f; showWeightSet(); cmdSetpointsToMega(); }

static void bSelDoorPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 0; }
static void bSelFeedPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 1; }
static void bSelBurnPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 2; }
static void bSelBDoorPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 3; }
static void bSelAshPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 4; }
static void bSelMainCPopCallback(void *ptr){ (void)ptr; selectedMotorIdx = 5; }

static void hSpeedPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=1; if(!hSpeed.getValue(&v)) return;
  uint8_t pct = clampPct100((long)v);
  motorConfigs[selectedMotorIdx].speed = (long)pctToSpeed(selectedMotorIdx, pct);
  uint8_t dir = manualDirOpen ? 1 : 0;
  cmdMotorMove(selectedMotorIdx, dir, (int32_t)motorConfigs[selectedMotorIdx].steps, (uint32_t)motorConfigs[selectedMotorIdx].speed);
}

static void hStepPopCallback(void *ptr){
  (void)ptr;
  uint32_t v=1; if(!hStep.getValue(&v)) return;
  uint8_t pct = clampPct100((long)v);
  motorConfigs[selectedMotorIdx].steps = (long)pct * 100L;
  uint8_t dir = manualDirOpen ? 1 : 0;
  cmdMotorMove(selectedMotorIdx, dir, (int32_t)motorConfigs[selectedMotorIdx].steps, (uint32_t)motorConfigs[selectedMotorIdx].speed);
}

static void bSpeedUpPopCallback(void *ptr){ (void)ptr; uint32_t v=1; hSpeed.getValue(&v); v=clampPct100((long)v+1); hSpeed.setValue(v); hSpeedPopCallback(nullptr); }
static void bSpeedDownPopCallback(void *ptr){ (void)ptr; uint32_t v=1; hSpeed.getValue(&v); v=clampPct100((long)v-1); hSpeed.setValue(v); hSpeedPopCallback(nullptr); }
static void bStepUpPopCallback(void *ptr){ (void)ptr; uint32_t v=1; hStep.getValue(&v); v=clampPct100((long)v+1); hStep.setValue(v); hStepPopCallback(nullptr); }
static void bStepDownPopCallback(void *ptr){ (void)ptr; uint32_t v=1; hStep.getValue(&v); v=clampPct100((long)v-1); hStep.setValue(v); hStepPopCallback(nullptr); }

static inline const char* levelToText(int level){
  switch(level){ case 0: return "OFF"; case 1: return "LOW"; case 2: return "MED"; case 3: return "HIGH"; }
  return "OFF";
}

static int blowLevel[3] = {0,0,0};
static void updateBlowText(int id){
  const char *txt = levelToText(blowLevel[id]);
  if(id==0) tBlow1.setText(txt);
  if(id==1) tBlow2.setText(txt);
}

static void bBlow1PopCallback(void *ptr){
  (void)ptr;
  blowLevel[0]++; if(blowLevel[0]>3) blowLevel[0]=0;
  updateBlowText(0);
  cmdRelaySet(10, (uint8_t)blowLevel[0]);
}

static void bBlow2PopCallback(void *ptr){
  (void)ptr;
  blowLevel[1]++; if(blowLevel[1]>3) blowLevel[1]=0;
  updateBlowText(1);
  cmdRelaySet(11, (uint8_t)blowLevel[1]);
}

static void bSavePopCallback(void *ptr){
  (void)ptr;
  cmdSetpointsToMega();
  logEvent("INFO", "SAVE", "Settings pushed");
}

static void bZeroPopCallback(void *ptr){ (void)ptr; uint8_t pl[1]={CMD_RESET_BATCH}; txCmd(NODE_SLAVE3_HX_LIM, pl, 1); logEvent("INFO","HX","Tare req"); }
static void bSetPopCallback(void *ptr){ (void)ptr; logEvent("INFO","HX","Cal req"); }
static void bWallPopCallback(void *ptr){ (void)ptr; logEvent("INFO","LIDAR","Cal wall req"); }
static void bSpeedPopCallback(void *ptr){ (void)ptr; logEvent("WARN","LIDAR","Cal speed req"); }

// =========================
// UI RENDER (non-blocking)
// =========================

static float lastTempSent=-999, lastVolSent=-999, lastTotalVolSent=-999;
static float lastTempManSent=-999, lastWeightSent=-999, lastWeightManSent=-999;
static float lastFuelSent=-999, lastTotalKgSent=-999;
static uint32_t lastBatchSent=0xFFFFFFFF;
static uint8_t lastFuelPctSent=255;
static SystemState lastState=IDLE;
static long lastRemainingTimeSent=-999999;
static bool lastPreheatSent=false;
static uint8_t lastProg=255;

static void renderUI(){
  char buf[24];

  float tC, wKg, bVol, totVol, fuelL, totKg;
  uint8_t fuelPct;
  uint32_t bCount;
  long rem;
  bool pre;
  uint8_t prog;
  SystemState st;

  xSemaphoreTake(mxTlm, portMAX_DELAY);
  tC = currentTempC;
  wKg = currentWeightKg;
  bVol = currentBatchVol_cm3;
  totVol = currentTotalVol_cm3;
  fuelL = currentFuelLiter;
  totKg = totalConsumedKg;
  bCount = totalBatchCount;
  fuelPct = currentFuelPct;
  rem = remainingTimeSec;
  pre = remainingIsPreheat;
  st = currentState;
  prog = progressPct;
  xSemaphoreGive(mxTlm);

  if(fabs(tC - lastTempSent) > 1){
    dtostrf(tC, 3, 0, buf);
    tTemp.setText(buf);
    lastTempSent = tC;
  }
  if(fabs(tC - lastTempManSent) > 1){
    dtostrf(tC, 3, 0, buf);
    tManTemp.setText(buf);
    lastTempManSent = tC;
  }

  if(fabs(wKg - lastWeightSent) > 0.05f){
    dtostrf(wKg, 4, 1, buf);
    tWeight.setText(buf);
    tWeightCal.setText(buf);
    lastWeightSent = wKg;
  }
  if(fabs(wKg - lastWeightManSent) > 0.05f){
    dtostrf(wKg, 4, 1, buf);
    tManWeight.setText(buf);
    lastWeightManSent = wKg;
  }

  if(fabs(bVol - lastVolSent) > 1){
    dtostrf(bVol, 4, 1, buf);
    tVolume.setText(buf);
    lastVolSent = bVol;
  }
  if(fabs(totVol - lastTotalVolSent) > 1){
    dtostrf(totVol, 4, 1, buf);
    ttotVolume.setText(buf);
    lastTotalVolSent = totVol;
  }

  if(fabs(fuelL - lastFuelSent) > 0.1f){
    dtostrf(fuelL, 4, 1, buf);
    tFuel.setText(buf);
    lastFuelSent = fuelL;
  }

  if(fabs(totKg - lastTotalKgSent) > 0.1f){
    dtostrf(totKg, 4, 1, buf);
    tTotWeight.setText(buf);
    lastTotalKgSent = totKg;
  }

  if((int)fuelPct != (int)lastFuelPctSent){
    hFuel.setValue(fuelPct);
    lastFuelPctSent = fuelPct;
  }

  if(bCount != lastBatchSent){
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)bCount);
    tBatch.setText(buf);
    lastBatchSent = bCount;
  }

  if(pre){
    if(!lastPreheatSent){
      tTime.setText("PRE-HEAT");
      lastPreheatSent = true;
    }
  } else {
    if(rem >= 0 && (rem != lastRemainingTimeSent || lastPreheatSent)){
      char tb[10];
      long mm = rem/60;
      long ss = rem%60;
      sprintf(tb, "%02ld:%02ld", mm, ss);
      tTime.setText(tb);
      lastRemainingTimeSent = rem;
      lastPreheatSent = false;
    }
  }

  if(prog != lastProg){
    jStat.setValue(prog);
    lastProg = prog;
  }

  if(st != lastState){
    tStat.setText(stateToText(st));
    lastState = st;
  }

  showTempSet();
  showTimeSet();
  showWeightSet();
  showVolSet();
}

// =========================
// MASTER STATE TICK
// =========================

static void masterStateTick(){
  uint32_t now = millis();
  uint32_t megaAge, rtdAge, hxAge;
  xSemaphoreTake(mxTlm, portMAX_DELAY);
  megaAge = now - lastRxMegaMs;
  rtdAge  = now - lastRxRtdMs;
  hxAge   = now - lastRxHxMs;
  xSemaphoreGive(mxTlm);

  if(megaAge > TLM_STALE_MS || rtdAge > TLM_STALE_MS || hxAge > TLM_STALE_MS){
    if(currentState != FAULT){
      cmdEmergencyStopAll();
      logEvent("WARN", "SAFE", "Telemetry stale -> ESTOP");
    }
  }

  static uint32_t lastPush=0;
  if(now - lastPush > SETPOINT_PUSH_MS){
    lastPush = now;
    cmdSetpointsToMega();
  }
}

// =========================
// TASKS
// =========================

static void taskRS485(void *pv){
  (void)pv;
  TickType_t last = xTaskGetTickCount();

  for(;;){
    bus.poll();

    TxItem it;
    while(qTx && xQueueReceive(qTx, &it, 0) == pdTRUE){
      if(it.type == RS485_MSG_CMD) bus.sendCmd(it.dst, it.payload, it.len);
      else if(it.type == RS485_MSG_REQ) bus.sendReq(it.dst, it.payload, it.len);
      else bus.send(it.dst, it.type, it.payload, it.len);
    }

    vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_RS485_MS));
  }
}

static void taskPoll(void *pv){
  (void)pv;
  TickType_t last = xTaskGetTickCount();
  for(;;){
    reqTelemAll();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_POLL_MS));
  }
}

static void taskUI(void *pv){
  (void)pv;
  TickType_t last = xTaskGetTickCount();
  for(;;){
    nexLoop(nex_listen_list);
    pollNextionSendme();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
  }
}

static void taskRender(void *pv){
  (void)pv;
  TickType_t last = xTaskGetTickCount();
  for(;;){
    renderUI();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_UI_MS));
  }
}

static void taskState(void *pv){
  (void)pv;
  TickType_t last = xTaskGetTickCount();
  for(;;){
    masterStateTick();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_STATE_MS));
  }
}

// =========================
// SETUP
// =========================

static void attachNextionCallbacks(){
  page3.attachPush(page3PushCallback, &page3);
  page3.attachPop(page3PopCallback, &page3);

  btAuto.attachPop(btAutoPopCallback, &btAuto);
  bStop.attachPop(bStopPopCallback, &bStop);
  bManStop.attachPop(bStopPopCallback, &bManStop);
  bsettingStop.attachPop(bStopPopCallback, &bsettingStop);
  b1.attachPop(b1PopCallback, &b1);
  b0.attachPop(b0PopCallback, &b0);

  bTempUp.attachPop(bTempUpPopCallback, &bTempUp);
  bTempDown.attachPop(bTempDownPopCallback, &bTempDown);
  bTimeUp.attachPop(bTimeUpPopCallback, &bTimeUp);
  bTimeDown.attachPop(bTimeDownPopCallback, &bTimeDown);
  bWeightUp.attachPop(bWeightUpPopCallback, &bWeightUp);
  bWeightDown.attachPop(bWeightDownPopCallback, &bWeightDown);

  bSelDoor.attachPop(bSelDoorPopCallback, &bSelDoor);
  bSelFeed.attachPop(bSelFeedPopCallback, &bSelFeed);
  bSelBurn.attachPop(bSelBurnPopCallback, &bSelBurn);
  bSelBDoor.attachPop(bSelBDoorPopCallback, &bSelBDoor);
  bSelAsh.attachPop(bSelAshPopCallback, &bSelAsh);
  bSelMainC.attachPop(bSelMainCPopCallback, &bSelMainC);

  hSpeed.attachPop(hSpeedPopCallback, &hSpeed);
  hStep.attachPop(hStepPopCallback, &hStep);
  bSpeedUp.attachPop(bSpeedUpPopCallback, &bSpeedUp);
  bSpeedDown.attachPop(bSpeedDownPopCallback, &bSpeedDown);
  bStepUp.attachPop(bStepUpPopCallback, &bStepUp);
  bStepDown.attachPop(bStepDownPopCallback, &bStepDown);

  btManDir.attachPop(btManDirPopCallback, &btManDir);
  bManDoor.attachPop(bManDoorPopCallback, &bManDoor);
  bManBDoor.attachPop(bManBDoorPopCallback, &bManBDoor);
  bManBurn.attachPop(bManBurnPopCallback, &bManBurn);
  bManPush.attachPop(bManPushPopCallback, &bManPush);
  bManAsh.attachPop(bManAshPopCallback, &bManAsh);
  bManMainC.attachPop(bManMainCPopCallback, &bManMainC);

  hManSpeed.attachPop(hManSpeedPopCallback, &hManSpeed);
  hManStep.attachPop(hManStepPopCallback, &hManStep);

  btManIgn.attachPop(btManIgnPopCallback, &btManIgn);
  btManBurn.attachPop(btManBurnPopCallback, &btManBurn);
  btManFeed.attachPop(btManFeedPopCallback, &btManFeed);
  btManWeigh.attachPop(btManWeighPopCallback, &btManWeigh);

  bman1.attachPop(bman1PopCallback, &bman1);
  bman2.attachPop(bman2PopCallback, &bman2);
  bman3.attachPop(bman3PopCallback, &bman3);
  bman4.attachPop(bman4PopCallback, &bman4);

  bBlow1.attachPop(bBlow1PopCallback, &bBlow1);
  bBlow2.attachPop(bBlow2PopCallback, &bBlow2);
  bSave.attachPop(bSavePopCallback, &bSave);
  bZero.attachPop(bZeroPopCallback, &bZero);
  bSet.attachPop(bSetPopCallback, &bSet);
  bWall.attachPop(bWallPopCallback, &bWall);
  bSpeed.attachPop(bSpeedPopCallback, &bSpeed);
}

void setup(){
  Serial.begin(115200);

  nexSerial.begin(BAUD_NEX, SERIAL_8N1, PIN_NEX_RX, PIN_NEX_TX);
  nexInit();
  attachNextionCallbacks();

  RS485Serial.begin(BAUD_RS485, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  bus.begin(BAUD_RS485);
  bus.setNodeId(NODE_MASTER);
  bus.setCallback(onRs485Frame, nullptr);

  mxTlm = xSemaphoreCreateMutex();
  qTx = xQueueCreate(32, sizeof(TxItem));

  logBuf0.reserve(LOG_MAX_CHARS + 32);
  logBuf1.reserve(BATCH_MAX_CHARS + 32);
  logDirty = true;
  batchDirty = true;

  showTempSet();
  showTimeSet();
  showWeightSet();
  showVolSet();

  lastRxMegaMs = millis();
  lastRxRtdMs  = millis();
  lastRxHxMs   = millis();
  lastRxLidarMs= millis();

  xTaskCreatePinnedToCore(taskRS485,  "RS485",  4096, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(taskPoll,   "POLL",   4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(taskUI,     "UI",     4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(taskRender, "RENDER", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskState,  "STATE",  4096, NULL, 2, NULL, 1);

  logEvent("INFO", "BOOT", "MASTER OK");
  reqTelemAll();
}

void loop(){
  vTaskDelay(pdMS_TO_TICKS(1000));
}

/*
 * END OF FILE
 */
