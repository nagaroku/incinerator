/*
 * SLAVE2 - ESP32 (NODE 0x03) : MAX31856 Thermocouple + 3 Limit Switch + RS485 Slave
 * ------------------------------------------------------------------------------
 * Tugas:
 *  - Baca suhu thermocouple dari MAX31856 (Type S contoh)
 *  - Baca 3 limit switch -> limitMask bit0..bit2
 *  - Kirim telemetry TLM_RTD (0x02) saat diminta master (REQ_TELEM_SNAPSHOT)
 *  - Terima CMD_EMERGENCY_STOP (stop update) dan CMD_RESET_BATCH (clear fault)
 *
 * Catatan:
 *  - Sederhana, non-blocking, single-file.
 *  - Telemetry struct harus match dengan master (TelemRtd di canvas master).
 */

#include <Arduino.h>
#include <SPI.h>
#include <MAX31856.h>

#include "RS485Bus.h"
#include "RS485Codec.h"

// =========================
// NODE / SERIAL / RS485
// =========================

static const uint8_t NODE_MASTER       = 0x01;
static const uint8_t NODE_SLAVE2_RTD_LIM = 0x03;

static const uint32_t BAUD_RS485 = 115200;

// RS485 via UART2 ESP32 (ubah sesuai wiring)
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
  TLM_RTD   = 0x02,   // (di master namanya RTD, tapi kita isi MAX31856)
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
struct TelemRtd {
  uint32_t ms;
  int16_t  temp_C;
  uint16_t limitMask;
  uint16_t rtdFlags;
  uint16_t faultCode;
};
#pragma pack(pop)

// =========================
// MAX31856 CONFIG
// =========================

// Pilih salah satu gaya inisialisasi:
// A) bit-bang (sesuai contoh Mega kamu):
//    new MAX31856(SDI, SDO, CS, SCK);
// B) SPI hardware: MAX31856(CS, &SPI) (tergantung versi library)
// Di bawah ini aku pakai gaya A karena kamu kasih referensi itu.

static const int PIN_MAX_CS  = 5;
static const int PIN_MAX_SCK = 18;
static const int PIN_MAX_SDI = 23; // MOSI
static const int PIN_MAX_SDO = 19; // MISO

static MAX31856 *tc = nullptr;

// Config register mirip referensi kamu
#define CR0_INIT (CR0_AUTOMATIC_CONVERSION + CR0_OPEN_CIRCUIT_FAULT_TYPE_K + CR0_NOISE_FILTER_50HZ)
#define CR1_INIT (CR1_AVERAGE_2_SAMPLES + CR1_THERMOCOUPLE_TYPE_S)
#define MASK_INIT (~(MASK_VOLTAGE_UNDER_OVER_FAULT + MASK_THERMOCOUPLE_OPEN_FAULT))

// =========================
// LIMIT SWITCH (3 buah)
// =========================

static const int PIN_LIMIT0 = 25;
static const int PIN_LIMIT1 = 26;
static const int PIN_LIMIT2 = 27;
static const bool LIMIT_ACTIVE_LOW = true;

static inline uint16_t readLimitMask(){
  auto isActive = [](int pin){
    bool raw = digitalRead(pin);
    return LIMIT_ACTIVE_LOW ? (!raw) : raw;
  };

  uint16_t m = 0;
  if(isActive(PIN_LIMIT0)) m |= 0x0001;
  if(isActive(PIN_LIMIT1)) m |= 0x0002;
  if(isActive(PIN_LIMIT2)) m |= 0x0004;
  return m;
}

// =========================
// STATE / DATA
// =========================

static volatile int16_t lastTempC = 0;
static volatile uint16_t lastLimitMask = 0;
static volatile uint16_t lastFlags = 0;
static volatile uint16_t faultCode = 0;

static bool estop = false;

// =========================
// HELPERS
// =========================

static inline void sendRsp(uint8_t dst, uint8_t status){
  uint8_t pl[1] = { status };
  bus.send(dst, RS485_MSG_RSP, pl, 1);
}

static inline void sendTelem(uint8_t dst){
  uint8_t pl[1 + sizeof(TelemRtd)];
  pl[0] = (uint8_t)TLM_RTD;

  TelemRtd t{};
  t.ms = millis();
  t.temp_C = lastTempC;
  t.limitMask = lastLimitMask;
  t.rtdFlags = lastFlags;
  t.faultCode = faultCode;

  memcpy(&pl[1], &t, sizeof(t));
  bus.send(dst, RS485_MSG_TELEM, pl, (uint8_t)(1 + sizeof(TelemRtd)));
}

static inline int16_t clampTempToInt16(float c){
  if(!isfinite(c)) return lastTempC;
  if(c > 32760.0f) c = 32760.0f;
  if(c < -32760.0f) c = -32760.0f;
  return (int16_t)lroundf(c);
}

static void readThermo(){
  if(!tc) return;

  // Baca suhu thermocouple
  float t = tc->readThermocouple(CELSIUS);
  if(isfinite(t) && t < 5000.0f){
    lastTempC = clampTempToInt16(t);
  }

  // Kumpulkan flag/fault agar master bisa diagnosa
  // Library MAX31856 umumnya punya readFault() atau readRegister untuk fault.
  // Kita coba cara yang paling aman: baca register fault jika tersedia.
  uint16_t flags = 0;

  // Fault register biasanya 0x0F (REGISTER_SR) / 0x0F (FAULT) tergantung lib.
  // Di lib Adafruit_MAX31856: readFault() return uint8_t.
  // Di lib MAX31856 yang kamu pakai di Mega: ada readRegister().
  // Kita handle dua-duanya secara "kompatibel".
  #if defined(REGISTER_SR)
    uint8_t sr = tc->readRegister(REGISTER_SR);
    flags |= (uint16_t)sr;
  #endif

  // Fallback: coba register 0x0F kalau define tidak ada
  // (kalau lib kamu beda, ini tetap harmless)
  uint8_t maybeFault = tc->readRegister(0x0F);
  flags |= (uint16_t)maybeFault << 8;

  lastFlags = flags;

  // Kalau fault parah, set faultCode (custom)
  // kamu bisa mapping lebih detail nanti.
  if(maybeFault != 0){
    faultCode = 0xB201;
  } else if(!estop){
    faultCode = 0;
  }
}

// =========================
// RX HANDLER
// =========================

static void handleCmd(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1){ sendRsp(src, RSP_ERR); return; }
  uint8_t cmd = payload[0];

  if(cmd == CMD_EMERGENCY_STOP){
    estop = true;
    faultCode = 0xE002;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_RESET_BATCH){
    // reset ringan: clear estop & fault (anggap sebagai ACK/clear)
    estop = false;
    faultCode = 0;
    sendRsp(src, RSP_OK);
    return;
  }

  sendRsp(src, RSP_ERR);
}

static void handleReq(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1){ sendRsp(src, RSP_ERR); return; }
  uint8_t req = payload[0];

  if(req == REQ_STATUS){
    sendRsp(src, (estop ? RSP_ERR : RSP_OK));
    return;
  }

  if(req == REQ_TELEM_SNAPSHOT){
    sendTelem(src);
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

static const uint32_t TICK_SENSOR_MS = 100;
static uint32_t lastSensorMs = 0;

// =========================
// SETUP / LOOP
// =========================

void setup(){
  pinMode(PIN_RS485_DE, OUTPUT);

  pinMode(PIN_LIMIT0, INPUT_PULLUP);
  pinMode(PIN_LIMIT1, INPUT_PULLUP);
  pinMode(PIN_LIMIT2, INPUT_PULLUP);

  // MAX31856 init (bit-bang style)
  tc = new MAX31856(PIN_MAX_SDI, PIN_MAX_SDO, PIN_MAX_CS, PIN_MAX_SCK);
  tc->writeRegister(REGISTER_CR0, CR0_INIT);
  tc->writeRegister(REGISTER_CR1, CR1_INIT);
  tc->writeRegister(REGISTER_MASK, MASK_INIT);

  RS485Serial.begin(BAUD_RS485, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  bus.begin(BAUD_RS485);
  bus.setNodeId(NODE_SLAVE2_RTD_LIM);
  bus.setCallback(onRs485Frame, nullptr);

  lastSensorMs = millis();
}

void loop(){
  bus.poll();

  uint32_t now = millis();
  if(now - lastSensorMs >= TICK_SENSOR_MS){
    lastSensorMs = now;

    lastLimitMask = readLimitMask();
    if(!estop){
      readThermo();
    }
  }
}

/*
 * END OF FILE
 */
