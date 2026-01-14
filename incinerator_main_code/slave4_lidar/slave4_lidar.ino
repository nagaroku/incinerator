/*
 * SLAVE4 - ESP32 (NODE 0x05) : RPLidar C1 Volume + RS485 Slave
 * -----------------------------------------------------------
 * Tugas:
 *  - Parse RPLidar C1 stream (5-byte express-ish frame)
 *  - Kalibrasi background otomatis (CALIBRATION_FRAMES sweep)
 *  - Hitung slice area -> volume (cm3) untuk batch & total
 *  - Jawab REQ_TELEM_SNAPSHOT dari master dengan TLM_LIDAR (0x04)
 *  - CMD_RESET_BATCH: reset vBatch (opsional: reset BG)
 *  - CMD_EMERGENCY_STOP: freeze update (estop)
 *
 * Catatan:
 *  - Sederhana, non-blocking, FreeRTOS.
 *  - Protokol RS485 kompatibel dengan master + RS485Bus/RS485Codec.
 */

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "RS485Bus.h"
#include "RS485Codec.h"

// =========================
// NODE / RS485
// =========================

static const uint8_t NODE_MASTER      = 0x01;
static const uint8_t NODE_SLAVE4_LIDAR= 0x05;

static const uint32_t BAUD_RS485 = 115200;

// RS485 UART (ubah sesuai wiring kamu)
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
#define CMD_RESET_BATCH     0x06
#endif

#ifndef REQ_STATUS
#define REQ_STATUS          0x10
#define REQ_TELEM_SNAPSHOT  0x11
#endif

#pragma pack(push,1)
struct TelemLidar {
  uint32_t ms;
  uint32_t batchVol_cm3;
  uint32_t totalVol_cm3;
  uint16_t status;
  uint16_t faultCode;
};
#pragma pack(pop)

// =========================
// LIDAR CONFIG (ref kamu)
// =========================

struct LidarPoint {
  float distanceMm;
  float angleDeg;
  uint8_t quality;
  bool startBit;
};

static const int LIDAR_RX = 12;
static const int LIDAR_TX = 13;
static const uint32_t LIDAR_BAUD = 460800;

static const int SPAN = 360;
static const float HALF_WALL_MM = 250.0f;
static const float BELT_SPEED_CMPS = 30.0f;
static const float HEIGHT_DEADBAND_MM = 10.0f;
static const int MIN_HITS_PER_SWEEP = 12;
static const float EMA_ALPHA = 0.25f;
static const float MIN_SLICE_AREA_CM2 = 2.0f;
static const float DEG2RAD_F = 0.01745329251f;

static const int CALIBRATION_FRAMES = 20;

// =========================
// BUFFERS
// =========================

static uint16_t scanA[SPAN];
static uint16_t scanB[SPAN];
static uint16_t* scanWrite = scanA;
static uint16_t* scanRead  = scanB;

static uint16_t bg[SPAN];
static uint32_t bgSum[SPAN];
static int bgFrameCount = 0;
static bool hasBg = false;

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// =========================
// VOLUME STATE
// =========================

static volatile float vBatch = 0.0f;
static volatile float vTotal = 0.0f;
static float sliceAreaEma = 0.0f;

static volatile uint32_t dbg_lastFrameMs = 0;
static volatile uint32_t dbg_lastSweepMs = 0;

static volatile uint16_t faultCode = 0;
static volatile bool estop = false;

static SemaphoreHandle_t mxVol = NULL;

// =========================
// HELPERS (LIDAR)
// =========================

static inline void clearBuf(uint16_t* buf) {
  memset(buf, 0, SPAN * sizeof(uint16_t));
}

static inline bool inBeltWindow(int deg, float distMm) {
  float th = (float)deg * DEG2RAD_F;
  float x = distMm * sinf(th);
  return (fabsf(x) <= HALF_WALL_MM);
}

static float computeSliceAreaCm2(const uint16_t* scan) {
  if (!hasBg) return 0.0f;

  float area_mm2 = 0.0f;
  int hits = 0;

  for (int deg = 0; deg < 360; deg++) {
    uint16_t b = bg[deg];
    uint16_t s = scan[deg];
    if (b == 0 || s == 0) continue;

    float bgMm = (float)b;
    float scMm = (float)s;

    if (!inBeltWindow(deg, bgMm) && !inBeltWindow(deg, scMm)) continue;

    float h = bgMm - scMm;
    if (h <= HEIGHT_DEADBAND_MM) continue;
    if (scMm < 80.0f) continue;

    area_mm2 += (h * scMm * DEG2RAD_F);
    hits++;
  }

  if (hits < MIN_HITS_PER_SWEEP) return 0.0f;
  return area_mm2 / 100.0f;
}

// =========================
// PARSER (ref kamu)
// =========================

static inline bool headerLooksValid(uint8_t b0) {
  bool b1 = (b0 >> 1) & 0x01;
  bool b0v = b0 & 0x01;
  return (b1 == (!b0v));
}

static inline bool decode5Bytes(const uint8_t buf[5], LidarPoint &out) {
  bool s  = (buf[0] & 0x01) != 0;
  bool ns = (buf[0] & 0x02) != 0;
  if (s == ns) return false;

  if ((buf[1] & 0x01) == 0) return false;

  out.quality  = buf[0] >> 2;
  out.startBit = s;

  out.angleDeg = ((buf[1] >> 1) | (buf[2] << 7)) / 64.0f;
  if (out.angleDeg < 0.0f || out.angleDeg >= 360.0f) return false;

  out.distanceMm = (float)(buf[3] | (buf[4] << 8)) / 4.0f;
  if (out.distanceMm <= 0.0f || out.distanceMm > 16000.0f) return false;

  return true;
}

// =========================
// RS485 HELPERS
// =========================

static inline void sendRsp(uint8_t dst, uint8_t status){
  uint8_t pl[1] = { status };
  bus.send(dst, RS485_MSG_RSP, pl, 1);
}

static inline void sendTelem(uint8_t dst){
  uint8_t pl[1 + sizeof(TelemLidar)];
  pl[0] = (uint8_t)TLM_LIDAR;

  TelemLidar t{};
  t.ms = millis();

  xSemaphoreTake(mxVol, portMAX_DELAY);
  float b = vBatch;
  float tot = vTotal;
  xSemaphoreGive(mxVol);

  if (b < 0) b = 0;
  if (tot < 0) tot = 0;

  t.batchVol_cm3 = (uint32_t)lroundf(b);
  t.totalVol_cm3 = (uint32_t)lroundf(tot);
  t.status = (uint16_t)((hasBg ? 0x0001 : 0x0000) | (estop ? 0x0002 : 0x0000));
  t.faultCode = faultCode;

  memcpy(&pl[1], &t, sizeof(t));
  bus.send(dst, RS485_MSG_TELEM, pl, (uint8_t)(1 + sizeof(TelemLidar)));
}

// =========================
// RX HANDLER
// =========================

static void handleCmd(uint8_t src, const uint8_t* payload, uint8_t len){
  if(len < 1){ sendRsp(src, RSP_ERR); return; }
  uint8_t cmd = payload[0];

  if(cmd == CMD_EMERGENCY_STOP){
    estop = true;
    faultCode = 0xE005;
    sendRsp(src, RSP_OK);
    return;
  }

  if(cmd == CMD_RESET_BATCH){
    xSemaphoreTake(mxVol, portMAX_DELAY);
    vBatch = 0.0f;
    xSemaphoreGive(mxVol);

    // kalau kamu ingin RESET BG juga saat batch reset, uncomment ini:
    // hasBg = false; bgFrameCount = 0; memset(bgSum,0,sizeof(bgSum)); memset(bg,0,sizeof(bg)); sliceAreaEma = 0;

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
// TASK: LIDAR (CORE 1)
// =========================

static TaskHandle_t taskLidarHandle = NULL;

static void taskLidar(void *pv){
  (void)pv;

  clearBuf(scanA);
  clearBuf(scanB);
  memset(bgSum, 0, sizeof(bgSum));
  memset(bg, 0, sizeof(bg));
  bgFrameCount = 0;
  hasBg = false;

  Serial1.setRxBufferSize(8192);
  Serial1.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX, LIDAR_TX);

  vTaskDelay(pdMS_TO_TICKS(1000));

  const uint8_t stopCmd[]  = {0xA5, 0x25};
  const uint8_t startCmd[] = {0xA5, 0x20};
  Serial1.write(stopCmd, 2);
  vTaskDelay(pdMS_TO_TICKS(100));
  while(Serial1.available()) Serial1.read();
  Serial1.write(startCmd, 2);

  uint32_t lastVolMs = millis();
  uint32_t bootMs = millis();
  float prevAngle = -1.0f;

  dbg_lastFrameMs = millis();
  dbg_lastSweepMs = millis();

  uint8_t buf[5];

  for(;;){
    if(estop){
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (Serial1.available() < 5) {
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    while (Serial1.available() >= 5) {
      uint8_t b0 = Serial1.peek();
      if (!headerLooksValid(b0)) {
        Serial1.read();
        continue;
      }

      size_t r = Serial1.readBytes(buf, 5);
      if (r != 5) break;

      LidarPoint p;
      if (!decode5Bytes(buf, p)) continue;

      dbg_lastFrameMs = millis();

      bool newSweep = false;
      if (prevAngle >= 0.0f) {
        if (prevAngle > 350.0f && p.angleDeg < 10.0f) newSweep = true;
      }
      prevAngle = p.angleDeg;

      if (newSweep) {
        dbg_lastSweepMs = millis();

        taskENTER_CRITICAL(&mux);
        uint16_t *oldRead = scanRead;
        scanRead = scanWrite;
        scanWrite = oldRead;
        taskEXIT_CRITICAL(&mux);

        clearBuf(scanWrite);

        if (!hasBg && (millis() - bootMs > 3000)) {
          if (bgFrameCount < CALIBRATION_FRAMES) {
            for(int i=0;i<SPAN;i++){
              if(scanRead[i] > 0) bgSum[i] += scanRead[i];
            }
            bgFrameCount++;
          } else {
            for(int i=0;i<SPAN;i++){
              bg[i] = (uint16_t)(bgSum[i] / CALIBRATION_FRAMES);
            }
            hasBg = true;
            sliceAreaEma = 0.0f;
          }
        }
        else if (hasBg) {
          float areaRaw = computeSliceAreaCm2(scanRead);
          sliceAreaEma = (EMA_ALPHA * areaRaw) + ((1.0f - EMA_ALPHA) * sliceAreaEma);

          uint32_t now = millis();
          uint32_t dtMs = now - lastVolMs;
          if (dtMs > 200) dtMs = 200;
          lastVolMs = now;

          if (sliceAreaEma > MIN_SLICE_AREA_CM2) {
            float dV = sliceAreaEma * BELT_SPEED_CMPS * (dtMs / 1000.0f); // cm2 * cm/s * s = cm3

            xSemaphoreTake(mxVol, portMAX_DELAY);
            vTotal += dV;
            vBatch += dV;
            xSemaphoreGive(mxVol);
          }
        }
      }

      if (p.distanceMm > 0) {
        int deg = (int)(p.angleDeg + 0.5f);
        if (deg >= 0 && deg < SPAN) {
          uint16_t mm = (uint16_t)p.distanceMm;
          if (scanWrite[deg] == 0 || mm < scanWrite[deg]) {
            scanWrite[deg] = mm;
          }
        }
      }
    }

    if(millis() - dbg_lastFrameMs > 2000){
      faultCode = 0xB501; // no frames
    } else if(!estop) {
      faultCode = 0;
    }
  }
}

// =========================
// TASK: RS485 (CORE 0)
// =========================

static void taskRs485(void *pv){
  (void)pv;
  for(;;){
    bus.poll();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// =========================
// SETUP / LOOP
// =========================

void setup(){
  mxVol = xSemaphoreCreateMutex();

  RS485Serial.begin(BAUD_RS485, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  bus.begin(BAUD_RS485);
  bus.setNodeId(NODE_SLAVE4_LIDAR);
  bus.setCallback(onRs485Frame, nullptr);

  xTaskCreatePinnedToCore(taskRs485, "RS485", 4096, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(taskLidar, "LIDAR", 16384, NULL, 5, &taskLidarHandle, 1);
}

void loop(){
  vTaskDelay(pdMS_TO_TICKS(1000));
}

/*
 * END OF FILE
 */
