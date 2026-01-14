/*
 * SLAVE3 - ESP32 (NODE 0x04) : HX711 + 1 Limit Switch + RS485 Slave
 * -----------------------------------------------------------------
 * Tugas:
 *  - Membaca berat dari HX711 (gram)
 *  - Membaca 1 limit switch (bit0 pada limitMask)
 *  - Mengirim telemetry TLM_HX (0x03) saat diminta master
 *  - CMD_RESET_BATCH dipakai sebagai TARE (sesuai tombol "Zero" di master)
 *  - CMD_EMERGENCY_STOP: berhenti kirim, status fault ringan (opsional)
 *
 * Catatan:
 *  - Single-file, sederhana, non-blocking.
 *  - Wajib kompatibel dengan RS485Bus + RS485Codec seperti master.
 */

#include <Arduino.h>
#include "HX711.h"

#include "RS485Bus.h"
#include "RS485Codec.h"

// =========================
// NODE / SERIAL / RS485
// =========================

static const uint8_t NODE_MASTER        = 0x01;
static const uint8_t NODE_SLAVE3_HX_LIM = 0x04;

static const uint32_t BAUD_RS485 = 115200;

// ESP32 UART2 (umum dipakai untuk RS485)
static const int PIN_RS485_RX = 16;
static const int PIN_RS485_TX = 17;
static const int PIN_RS485_DE = 4;

static HardwareSerial RS485Serial(2);
static RS485Bus bus(RS485Serial, PIN_RS485_DE, true);

// =========================
// PROTOKOL (selaras master)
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

#ifndef RS485_MSG_CMD
#define RS485_MSG_CMD   0x10
#define RS485_MSG_REQ   0x11
#define RS485_MSG_TELEM 0x12
#define RS485_MSG_RSP   0x13
#endif

#ifndef RSP_OK
#define RSP_OK  0x00
#define RSP_ERR 0x01
#endif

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

#pragma pack(push,1)
struct TelemHx {
  uint32_t ms;
  int32_t  weight_g;
  uint16_t limitMask;
  uint16_t faultCode;
};
#pragma pack(pop)

// =========================
// HX711 + LIMIT CONFIG
// =========================

static const int PIN_HX_DOUT = 32;
static const int PIN_HX_SCK  = 33;

static const int PIN_LIMIT_0 = 25;     // 1 limit switch
static const bool LIMIT_ACTIVE_LOW = true;

static HX711 hx;

// Kalibrasi:
// - scale = faktor gram per "unit" HX711
// - kamu bisa set dari hasil kalibrasi (taruh beban known kg, hitung)
static float hxScale = 210.0f; // placeholder, WAJIB kamu kalibrasi
static long  hxOffset = 0;

static volatile int32_t lastWeightG = 0;
static volatile uint16_t lastLimitMask = 0;
static volatile uint16_t faultCode = 0;

static bool estop = false;

// =========================
// HELPERS
// =========================

static inline uint16_t readLimitMask(){
  bool raw = digitalRead(PIN_LIMIT_0);
  bool active = LIMIT_ACTIVE_LOW ? (!raw) : raw;
  return active ? 0x0001 : 0x0000;
}

static inline void sendRsp(uint8_t dst, uint8_t status){
  uint8_t pl[1] = { status };
  bus.send(dst, RS485_MSG_RSP, pl, 1);
}

static inline void sendTelemHx(uint8_t dst){
  uint8_t pl[1 + sizeof(TelemHx)];
  pl[0] = (uint8_t)TLM_HX;

  TelemHx t{};
  t.ms = millis();
  t.weight_g = lastWeightG;
  t.limitMask = lastLimitMask;
  t.faultCode = faultCode;

  memcpy(&pl[1], &t, sizeof(t));
  bus.send(dst, RS485_MSG_TELEM, pl, (uint8_t)(1 + sizeof(t)));
}

static void doTare(){
  if(!hx.is_ready()) return;
  hxOffset = hx.read_average(10);
}

static int32_t readWeightGram(){
  if(!hx.is_ready()) return lastWeightG;

  long raw = hx.read_average(5);
  long net = raw - hxOffset;

  float g = (float)net / hxScale;
  if(g > 2147483000.0f) g = 2147483000.0f;
  if(g < -2147483000.0f) g = -2147483000.0f;
  return (int32_t)lroundf(g);
}

// =========================
// RX HANDLER
// =========================

static void handleCmd(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1){ sendRsp(src, RSP_ERR); return; }
  uint8_t cmd = payload[0];

  if(cmd == CMD_EMERGENCY_STOP){
    estop = true;
    faultCode = 0xE001;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_RESET_BATCH){
    // master pakai ini untuk "tare"
    estop = false;
    faultCode = 0;
    doTare();
    sendRsp(src, RSP_OK);
    return;
  }

  sendRsp(src, RSP_ERR);
}

static void handleReq(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1){ sendRsp(src, RSP_ERR); return; }
  uint8_t req = payload[0];

  if(req == REQ_STATUS){
    sendRsp(src, estop ? RSP_ERR : RSP_OK);
    return;
  }

  if(req == REQ_TELEM_SNAPSHOT){
    sendTelemHx(src);
    return;
  }

  sendRsp(src, RSP_ERR);
}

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
// TIMING
// =========================

static const uint32_t TICK_SENSOR_MS = 20;
// Kalau kamu mau auto push ke master (opsional), set >0
static const uint32_t AUTO_PUSH_MS = 0;

static uint32_t lastSensorMs = 0;
static uint32_t lastPushMs   = 0;

// =========================
// SETUP / LOOP
// =========================

void setup(){
  pinMode(PIN_RS485_DE, OUTPUT);
  pinMode(PIN_LIMIT_0, INPUT_PULLUP);

  hx.begin(PIN_HX_DOUT, PIN_HX_SCK);
  delay(50);
  doTare();

  RS485Serial.begin(BAUD_RS485, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  bus.begin(BAUD_RS485);
  bus.setNodeId(NODE_SLAVE3_HX_LIM);
  bus.setCallback(onRs485Frame, nullptr);

  lastSensorMs = millis();
  lastPushMs = millis();
}

void loop(){
  bus.poll();

  uint32_t now = millis();

  if(now - lastSensorMs >= TICK_SENSOR_MS){
    lastSensorMs = now;
    lastLimitMask = readLimitMask();
    if(!estop){
      lastWeightG = readWeightGram();
    }
  }

  if(AUTO_PUSH_MS > 0 && now - lastPushMs >= AUTO_PUSH_MS){
    lastPushMs = now;
    if(!estop) sendTelemHx(NODE_MASTER);
  }
}

/*
 * END OF FILE
 */
