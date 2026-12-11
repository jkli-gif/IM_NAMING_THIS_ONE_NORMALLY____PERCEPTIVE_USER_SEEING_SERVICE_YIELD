#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <vl53l8cx.h>
#include <Adafruit_BNO08x.h>
#include "bsms_common.h"
#include "page.h"
#include "user.h"
#ifdef ARDUINO_ARCH_ESP32
#undef DEFAULT_I2C_BUFFER_LEN
#define DEFAULT_I2C_BUFFER_LEN 1024
#endif

// ======================= DEFAULTS (metres, degrees) =======================
// Everything in this block is ALSO editable live from the web page (Save = stored in flash,
// flash values override these defaults). Chair frame: origin = turning point, x fwd, y left, z up.
enum { MX, MY, MZ, MYAW, MPITCH };
// Keep this layout in sync with MOUNT_DEFAULTS in user.h.
static const float MOUNT_DEFAULTS[4][5] = {
  { -0.45f, -0.35f, 0.30f, 197.5f, 0.f }, // S0 main: rear right
  {  0.45f, -0.35f, 0.30f, -17.5f, 0.f }, // S1 main: front right
  { -0.45f,  0.35f, 0.30f, 162.5f, 0.f }, // S2 node: rear left
  {  0.45f,  0.35f, 0.30f, 17.5f, 0.f }   // S3 node: front left
};
float MNT[4][5];
float IMU_OX = 0, IMU_OY = 0, IMU_OZ = 0;
// Sensor-to-chair mounting rotation: Rz(yaw) Ry(-pitch) Rx(roll).
// Positive yaw = sensor +x left, positive pitch = sensor +x up,
// positive roll = sensor +y up (when yaw/pitch are zero).
float IMU_YAW = 0, IMU_PITCH = 0, IMU_ROLL = 0;
float P_I2C = DEF_I2C_HZ, P_HZ = DEF_RANGING_HZ;   // ToF bus speed / ranging rate (node follows)
float COL_SIGN = -1.f;                             // -1: column 0 = left. +1 mirrors L/R
float ROW_SIGN = -1.f;                              // +1: row 0 = top.     -1 flips up/down
float ROW_LO = 2, ROW_HI = 5, MAX_MM = 2500;       // rows used for the path alarm / max range
float CHAIR_W = 0.65f, CHAIR_L = 0.9f, MARGIN = 0.05f;
float START_S = 0.30f;
float V_MIN = 0.15f, R_MIN = 0.6f;
float LOOK_T = 2.0f, LOOK_MIN = 1.5f, LOOK_MAX = 3.0f;
float LVL3 = 0.8f, LVL2 = 1.1f, LVL1 = 1.5f;       // arc distance from turning point
const float ZONE_DEG = 45.f / 8.f;

constexpr int SDA_PIN = D4, SCL_PIN = D5;          // ToF bus (Wire)
constexpr int IMU_SDA = D10, IMU_SCL = D9;         // IMU bus (Wire1)
constexpr int IMU_RST = D2;                        // BNO08x RST pin
constexpr int BUZ = D3;
constexpr int LPN_PINS[2] = {D0, D1};
constexpr uint8_t ADDR8[2] = {0x30, 0x32};
constexpr uint8_t ADDR7[2] = {0x18, 0x19};
const char *AP_SSID = "ToF-Logger";
const char *AP_PASSWORD = "tofscanner";
const char *MDNS_NAME = "wheelchair";              // http://wheelchair.local
#define DEBUG_STATUS 1
// ==========================================================================

VL53L8CX sensors[2] = { VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1) };
int16_t  frames[4][64];
volatile uint32_t lastFrameMs[4] = {0};
volatile bool rxNew[4] = {false};
volatile uint32_t rxTotal = 0, rxBad = 0;
bool nodeUp = false, imuReady = false;
bool hwDirty = false, reinitReq = false;
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

WebServer server(80);
WebSocketsServer webSocket(81);

// signed age: never wraps to ~4e9 when a timestamp was written a moment after millis() was read
static inline int32_t ageMs(uint32_t t) { return (int32_t)(millis() - t); }

// ---------- param registry (single source of truth for web UI + flash) ----------
struct Param { const char *key; float *p; float lo, hi; };
static Param params[64];
static int nParams = 0;
static char mkeys[20][8];
static constexpr uint32_t LAYOUT_VERSION = 1;
static void restoreMountDefaults() {
  memcpy(MNT, MOUNT_DEFAULTS, sizeof MNT);
  COL_SIGN = -1.f; ROW_SIGN = -1.f;
}
static void resetImuMount(); // defined with the fusion code


static void reg(const char *k, float *p, float lo, float hi) {
  if (nParams < 64) params[nParams++] = {k, p, lo, hi};
}
static void registerParams() {
  static const char *F[5] = {"x", "y", "z", "yaw", "pitch"};
  for (int s = 0; s < 4; s++)
    for (int j = 0; j < 5; j++) {
      char *k = mkeys[s * 5 + j];
      snprintf(k, 8, "m%d%s", s, F[j]);
      reg(k, &MNT[s][j], j < 3 ? -5.f : -360.f, j < 3 ? 5.f : (j == 3 ? 360.f : 90.f));
    }
  reg("i2c", &P_I2C, 50000, 1000000);  reg("hz", &P_HZ, 1, 15);
  reg("colS", &COL_SIGN, -1, 1);       reg("rowS", &ROW_SIGN, -1, 1);
  reg("imuX", &IMU_OX, -2, 2);  reg("imuY", &IMU_OY, -2, 2);  reg("imuZ", &IMU_OZ, -2, 2);
  reg("imuYaw", &IMU_YAW, -180, 180);
  reg("imuPitch", &IMU_PITCH, -180, 180); reg("imuRoll", &IMU_ROLL, -180, 180);
  reg("rowLo", &ROW_LO, 0, 7);  reg("rowHi", &ROW_HI, 0, 7);  reg("maxMm", &MAX_MM, 100, 4000);
  reg("chairW", &CHAIR_W, 0.2f, 2);  reg("chairL", &CHAIR_L, 0.2f, 3);  reg("margin", &MARGIN, 0, 1);
  reg("startS", &START_S, 0, 2);  reg("vMin", &V_MIN, 0.01f, 1);  reg("rMin", &R_MIN, 0.2f, 5);
  reg("lookT", &LOOK_T, 0.5f, 6);  reg("lookMin", &LOOK_MIN, 0.5f, 6);  reg("lookMax", &LOOK_MAX, 0.5f, 8);
  reg("lvl3", &LVL3, 0.1f, 5);  reg("lvl2", &LVL2, 0.1f, 5);  reg("lvl1", &LVL1, 0.1f, 5);
}
static void paramsLoad() {
  restoreMountDefaults();
  Preferences p;
  if (!p.begin("bsms", false)) return;
  for (int i = 0; i < nParams; i++) {
    float val = p.getFloat(params[i].key, *params[i].p);
    if (isfinite(val)) *params[i].p = constrain(val, params[i].lo, params[i].hi);
  }
  // One-time migration: replace only the 20 mount fields and two zone signs.
  // All other stored settings remain intact. Later custom layouts survive reboot.
  if (p.getUInt("layoutVer", 0) < LAYOUT_VERSION) {
    restoreMountDefaults();
    bool ok = true;
    for (int i = 0; i < nParams; i++) {
      const char *k = params[i].key;
      if ((k[0]=='m' && k[1]>='0' && k[1]<='3') || !strcmp(k,"colS") || !strcmp(k,"rowS")) {
        if (p.putFloat(k, *params[i].p) != sizeof(float)) ok = false;
      }
    }
    if (ok) ok = p.putUInt("layoutVer", LAYOUT_VERSION) == sizeof(uint32_t);
    Serial.println(ok ? "Sensor layout migrated" : "Sensor layout migration: flash write failed");
  }
  p.end();
}

static bool paramsSave() {
  Preferences p;
  if (!p.begin("bsms", false)) return false;
  bool ok = true;
  for (int i = 0; i < nParams; i++) if (p.putFloat(params[i].key, *params[i].p) != sizeof(float)) ok = false;
  if (ok) ok = p.putUInt("layoutVer", LAYOUT_VERSION) == sizeof(uint32_t);
  p.end();
  return ok;
}
static void paramsReset() { Preferences p; p.begin("bsms", false); p.clear(); p.end(); }

static bool setParam(const char *k, float val) {
  if (!isfinite(val)) return false;
  for (int i = 0; i < nParams; i++)
    if (!strcmp(params[i].key, k)) {
      float old = *params[i].p;
      *params[i].p = constrain(val, params[i].lo, params[i].hi);
      if (params[i].p == &COL_SIGN || params[i].p == &ROW_SIGN) *params[i].p = val < 0 ? -1.f : 1.f;
      if (*params[i].p != old && (params[i].p == &IMU_YAW || params[i].p == &IMU_PITCH || params[i].p == &IMU_ROLL || params[i].p == &IMU_OX || params[i].p == &IMU_OY || params[i].p == &IMU_OZ)) resetImuMount();
      if (params[i].p == &P_I2C || params[i].p == &P_HZ) hwDirty = true;
      return true;
    }
  return false;
}

static void sendCfg(uint8_t num, int saved = -1) {            // 255 = everyone
  String s; s.reserve(1100);
  s = "{\"cfg\":{";
  char b[48];
  for (int i = 0; i < nParams; i++) {
    snprintf(b, sizeof b, "%s\"%s\":%.6g", i ? "," : "", params[i].key, (double)*params[i].p);
    s += b;
  }
  s += ",\"mountOps\":1";
  if (saved >= 0) s += saved ? ",\"saved\":1" : ",\"saved\":0";
  s += "}}";
  if (num == 255) webSocket.broadcastTXT(s); else webSocket.sendTXT(num, s);
}

static void sendNodeCfg() {
  CfgPkt c; c.magic = CFG_MAGIC; c.i2cHz = g_i2cHz; c.rangingHz = g_rangingHz;
  esp_now_send(BCAST, (uint8_t *)&c, sizeof(c));
}

static void applyHw() {
  uint32_t hz = clampI2c((uint32_t)P_I2C);  P_I2C = (float)hz;
  uint8_t  r  = clampHz((int)P_HZ);         P_HZ  = (float)r;
  if (hz != g_i2cHz)     { tofSetBusSpeed(hz);        Serial.printf("I2C -> %lu Hz\n", (unsigned long)hz); }
  if (r  != g_rangingHz) { tofSetRate(sensors, 2, r); Serial.printf("ranging -> %u Hz\n", (unsigned)r); }
  sendNodeCfg();
  sendCfg(255);
}

// ---------- buzzer ----------
struct Note { uint16_t f, ms; };
const Note S_BOOT[]      = {{660,80},{880,80},{1320,140},{0,0}};
const Note S_TOF_OK[]    = {{1800,60},{0,0}};
const Note S_IMU_OK[]    = {{1200,60},{0,30},{1500,60},{0,0}};
const Note S_FAIL[]      = {{300,400},{0,0}};
const Note S_NODE_UP[]   = {{900,80},{0,20},{1200,80},{0,20},{1600,120},{0,0}};
const Note S_NODE_LOST[] = {{1600,100},{0,20},{1000,100},{0,20},{500,250},{0,0}};
const Note S_BEEP[]      = {{2600,60},{0,0}};
const Note *seqP = nullptr; uint8_t seqI = 0; uint32_t noteEnd = 0;

void play(const Note *s) { seqP = s; seqI = 0; noteEnd = 0; }
void buzzerTick() {
  if (!seqP || millis() < noteEnd) return;
  Note n = seqP[seqI];
  if (n.ms == 0) { ledcWriteTone(0, 0); seqP = nullptr; return; }
  ledcWriteTone(0, n.f); noteEnd = millis() + n.ms; seqI++;
}
void playBlocking(const Note *s) { play(s); while (seqP) { buzzerTick(); delay(1); } }
void onTofResult(int i, bool ok) { playBlocking(ok ? S_TOF_OK : S_FAIL); }

// ---------- IMU + fusion ----------
Adafruit_BNO08x bno(IMU_RST);                // hardware reset on every begin_I2C()
sh2_SensorValue_t sv;
float yaw = 0, heading = 0, chairRoll = 0, chairPitch = 0;
// Corrected chair-frame vectors; raw sensor-frame vectors retained for diagnostics.
float gx=0, gy=0, gz=0, ax=0, ay=0, az=0;
float rawG[3]={}, rawA[3]={}, rawQ[4]={1,0,0,0}; // quaternion w,x,y,z
float mountR[3][3]={{1,0,0},{0,1,0},{0,0,1}};
float alphaF[3]={}, prevG[3]={};
float v=0, posX=0, posY=0;
uint32_t stillMs=0, imuAt[3]={}; // rotation, gyro, acceleration
bool imuSeen[3]={}, fusePrimed=false, reportsOk=false;
float peakG=0, peakA=0;
static constexpr uint32_t IMU_TIMEOUT_MS=250;

static void resetImuMount() {
  const float y=IMU_YAW*DEG_TO_RAD, p=-IMU_PITCH*DEG_TO_RAD, r=IMU_ROLL*DEG_TO_RAD;
  const float cy=cosf(y),sy=sinf(y),cp=cosf(p),sp=sinf(p),cr=cosf(r),sr=sinf(r);
  const float R[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},
                       {sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},
                       {-sp,cp*sr,cp*cr}};
  memcpy(mountR,R,sizeof R);
  memset(imuSeen,0,sizeof imuSeen);
  memset(alphaF,0,sizeof alphaF); memset(prevG,0,sizeof prevG);
  gx=gy=gz=ax=ay=az=0; v=0; stillMs=0; fusePrimed=false; peakG=peakA=0;
}
static bool imuHealthy() {
  if (!imuReady || !reportsOk) return false;
  for (int i=0;i<3;i++) if (!imuSeen[i] || ageMs(imuAt[i]) > (int32_t)IMU_TIMEOUT_MS) return false;
  return true;
}
static void markImu(int i) { imuSeen[i]=true; imuAt[i]=millis(); }
static bool finite3(float x,float y,float z) { return isfinite(x)&&isfinite(y)&&isfinite(z); }
static void rotateToChair(const float in[3], float &x,float &y,float &z) {
  x=mountR[0][0]*in[0]+mountR[0][1]*in[1]+mountR[0][2]*in[2];
  y=mountR[1][0]*in[0]+mountR[1][1]*in[1]+mountR[1][2]*in[2];
  z=mountR[2][0]*in[0]+mountR[2][1]*in[1]+mountR[2][2]*in[2];
}
static bool updateOrientation(float w,float x,float y,float z) {
  const float n=sqrtf(w*w+x*x+y*y+z*z);
  if (!isfinite(n)||n<0.5f||n>1.5f) return false;
  w/=n; x/=n; y/=n; z/=n;
  rawQ[0]=w;rawQ[1]=x;rawQ[2]=y;rawQ[3]=z;
  // R_world<-sensor from the game rotation vector. R_world<-chair = Rws * Rcs^T.
  const float R[3][3]={{1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)},
                       {2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)},
                       {2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)}};
  float C[3][3]={};
  for(int i=0;i<3;i++) for(int j=0;j<3;j++) for(int k=0;k<3;k++) C[i][j]+=R[i][k]*mountR[j][k];
  yaw=atan2f(R[1][0],R[0][0]); heading=atan2f(C[1][0],C[0][0]);
  chairPitch=asinf(constrain(C[2][0],-1.f,1.f)); chairRoll=atan2f(C[2][1],C[2][2]);
  return true;
}
bool enableReports() {
  const bool a=bno.enableReport(SH2_GAME_ROTATION_VECTOR,10000);
  const bool b=bno.enableReport(SH2_GYROSCOPE_CALIBRATED,10000);
  const bool c=bno.enableReport(SH2_LINEAR_ACCELERATION,10000);
  reportsOk=a&&b&&c; return reportsOk;
}
void fuse(float dt) {
  if (!imuHealthy()) { v=0; stillMs=0; fusePrimed=false; return; }
  const float G[3]={gx,gy,gz};
  if (!fusePrimed) { memcpy(prevG,G,sizeof G); memset(alphaF,0,sizeof alphaF); fusePrimed=true; }
  for(int i=0;i<3;i++){alphaF[i]=.8f*alphaF[i]+.2f*(G[i]-prevG[i])/dt;prevG[i]=G[i];}
  // a_center = a_imu - alpha x r - omega x (omega x r), all in chair frame.
  const float rx=IMU_OX,ry=IMU_OY,rz=IMU_OZ;
  const float atx=alphaF[1]*rz-alphaF[2]*ry, aty=alphaF[2]*rx-alphaF[0]*rz;
  const float cx=gy*rz-gz*ry,cy=gz*rx-gx*rz,cz=gx*ry-gy*rx;
  const float acx=ax-atx-(gy*cz-gz*cy),acy=ay-aty-(gz*cx-gx*cz);
  v+=acx*dt; v-=v*.05f*dt;
  if (hypotf(hypotf(gx,gy),gz)<.03f && hypotf(acx,acy)<.08f) stillMs+=(uint32_t)(dt*1000);
  else stillMs=0;
  if(stillMs>1000)v=0;
  v=constrain(v,-3.f,3.f);
  posX+=v*cosf(heading)*dt;posY+=v*sinf(heading)*dt;
}
void pumpIMU() {
  if(!imuReady)return;
  if(bno.wasReset()){resetImuMount();enableReports();}
  // Retry report subscription if a reset temporarily failed; avoid busy retry.
  static uint32_t retryAt=0;
  if(!reportsOk && millis()-retryAt>=1000){retryAt=millis();enableReports();}
  while(bno.getSensorEvent(&sv)) {
    switch(sv.sensorId){
      case SH2_GAME_ROTATION_VECTOR:{auto &q=sv.un.gameRotationVector;
        if(updateOrientation(q.real,q.i,q.j,q.k))markImu(0);else imuSeen[0]=false;
      }break;
      case SH2_GYROSCOPE_CALIBRATED:{auto &g=sv.un.gyroscope;
        if(!finite3(g.x,g.y,g.z)){imuSeen[1]=false;break;}
        rawG[0]=g.x;rawG[1]=g.y;rawG[2]=g.z;rotateToChair(rawG,gx,gy,gz);markImu(1);
        peakG=fmaxf(peakG,hypotf(gx,gy));
      }break;
      case SH2_LINEAR_ACCELERATION:{auto &a=sv.un.linearAcceleration;
        if(!finite3(a.x,a.y,a.z)){imuSeen[2]=false;break;}
        rawA[0]=a.x;rawA[1]=a.y;rawA[2]=a.z;rotateToChair(rawA,ax,ay,az);markImu(2);
        peakA=fmaxf(peakA,hypotf(hypotf(ax,ay),az));
        fuse(.01f); // same nominal 100 Hz integration step as original firmware
      }break;
    }
  }
  if(!imuHealthy()){v=0;stillMs=0;fusePrimed=false;}
}

// ---------- commands from the web page ----------
static void handleCmd(char *c) {
  switch (c[0]) {
    case 'S': {                                // S,key,value
      char *sp;
      strtok_r(c, ",", &sp);
      char *k = strtok_r(nullptr, ",", &sp);
      char *val = strtok_r(nullptr, ",", &sp);
      if (k && val && setParam(k, atof(val))) sendCfg(255);
    } break;
    case 'T': { // T,a,b: atomic exchange of all 5 mount values, one config response
      if (strlen(c)==5 && c[1]==',' && c[3]==',' && c[2]>='0' && c[2]<='3' && c[4]>='0' && c[4]<='3') {
        int a=c[2]-'0',b=c[4]-'0';
        for(int j=0;j<5;j++){float tmp=MNT[a][j];MNT[a][j]=MNT[b][j];MNT[b][j]=tmp;}
        sendCfg(255);
      }
    } break;
    case 'M': restoreMountDefaults(); sendCfg(255); break;
    case 'W': {bool ok=paramsSave(); Serial.println(ok?"params saved":"params save failed");sendCfg(255,ok?1:0);} break;
    case 'X': paramsReset(); delay(100); ESP.restart(); break;
    case 'B': reinitReq = true; break;
    case 'G': sendCfg(255); break;
    case 'Z': posX = 0; posY = 0; v = 0; break;
  }
}

// ---------- path alarm (2D, uses rows ROW_LO..ROW_HI; ignores mount z/pitch) ----------
float obsX[32], obsY[32]; int obsN = 0;
float clearance = 99.f; int alarmLevel = 0;

float pathClearance() {
  float d  = (v < -V_MIN) ? -1.f : 1.f;
  float ve = max(fabsf(v), V_MIN);
  float k  = constrain(gz / ve, -1.f / R_MIN, 1.f / R_MIN);
  float L  = constrain(ve * LOOK_T, LOOK_MIN, LOOK_MAX);
  float half = CHAIR_W * 0.5f + MARGIN;
  float cs = COL_SIGN < 0 ? -1.f : 1.f;
  int rlo = (int)ROW_LO, rhi = (int)ROW_HI, maxmm = (int)MAX_MM;

  obsN = 0;
  for (int s = 0; s < 4; s++) {
    if (ageMs(lastFrameMs[s]) > 400) continue;
    for (int c = 0; c < 8; c++) {
      int dmin = 32767;
      for (int r = rlo; r <= rhi; r++) {
        int z = frames[s][r * 8 + c];
        if (z >= 0 && z < dmin) dmin = z;
      }
      if (dmin > maxmm) continue;
      float a = (MNT[s][MYAW] + cs * (c - 3.5f) * ZONE_DEG) * DEG_TO_RAD;
      float dd = dmin / 1000.f;
      obsX[obsN] = MNT[s][MX] + dd * cosf(a);
      obsY[obsN] = MNT[s][MY] + dd * sinf(a);
      obsN++;
    }
  }
  for (float s = START_S; s <= L; s += 0.05f) {
    float th = k * s, px, py;
    if (fabsf(k) < 1e-3f) { px = s; py = 0; }
    else { px = sinf(th) / k; py = (1 - cosf(th)) / k; }
    px *= d; py *= d;
    for (int i = 0; i < obsN; i++) {
      float dx = obsX[i] - px, dy = obsY[i] - py;
      if (dx*dx + dy*dy < half * half) return s;
    }
  }
  return 99.f;
}

uint32_t lastBeep = 0;
void alarmTick() {
  if (alarmLevel == 0 || seqP) return;
  uint32_t iv = alarmLevel == 3 ? 100 : alarmLevel == 2 ? 250 : 600;
  if (millis() - lastBeep >= iv) { lastBeep = millis(); play(S_BEEP); }
}

// ---------- ESP-NOW rx ----------
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  rxTotal++;
  if (len != (int)sizeof(FramePkt)) { rxBad++; return; }
  const FramePkt *p = (const FramePkt *)data;
  if (p->magic != PKT_MAGIC || p->sensorId < 2 || p->sensorId > 3) { rxBad++; return; }
  memcpy(frames[p->sensorId], p->dist, sizeof(p->dist));
  lastFrameMs[p->sensorId] = millis();
  rxNew[p->sensorId] = true;
}

// ---------- Wi-Fi / web ----------
void startWifiAndWebserver() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASSWORD, ESPNOW_CH);
  WiFi.setSleep(false);
  WiFi.onEvent([](WiFiEvent_t e, WiFiEventInfo_t info) {
    if (e == ARDUINO_EVENT_WIFI_AP_STACONNECTED)         Serial.println("AP: client joined");
    else if (e == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) Serial.println("AP: client left");
  });
  Serial.printf("SSID: %s  IP: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onRecv);
    esp_now_peer_info_t pi = {};                  // broadcast peer for node config
    memcpy(pi.peer_addr, BCAST, 6);
    pi.channel = ESPNOW_CH;
    pi.ifidx = WIFI_IF_AP;
    pi.encrypt = false;
    esp_now_add_peer(&pi);
  } else Serial.println("ESP-NOW init fail");

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("ws", "tcp", 81);
    Serial.printf("mDNS: http://%s.local\n", MDNS_NAME);
  }

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/user", HTTP_GET, []() { server.send_P(200, "text/html", USER_HTML); });
  server.onNotFound([]() { server.send(404, "text/plain", ""); });
  server.begin();
  webSocket.begin();
  webSocket.enableHeartbeat(15000, 3000, 2);
  webSocket.onEvent([](uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
    if (type == WStype_CONNECTED)         { Serial.printf("WS client %d connected\n", num); sendCfg(num); }
    else if (type == WStype_DISCONNECTED) Serial.printf("WS client %d disconnected\n", num);
    else if (type == WStype_TEXT && length > 0 && length < 96) {
      char cmd[96]; memcpy(cmd, payload, length); cmd[length] = '\0';
      handleCmd(cmd);
    }
  });
}

// binary frame: [1][sensor][64 x int16 LE]
static uint8_t binBuf[130];
static void pushFrame(uint8_t idx, const int16_t *z) {
  binBuf[0] = 1; binBuf[1] = idx;
  memcpy(binBuf + 2, z, 128);
  webSocket.broadcastBIN(binBuf, sizeof binBuf);
}

void pollAndBroadcast() {
  bool anyClient = webSocket.connectedClients() > 0;
  for (uint8_t i = 0; i < 2; i++) {                      // own sensors
    if (!g_tofOk[i]) continue;
    if (!tofRead(sensors[i], frames[i])) continue;
    lastFrameMs[i] = millis();
    if (anyClient) pushFrame(i, frames[i]);
  }
  for (uint8_t i = 2; i < 4; i++) {                      // node sensors
    if (!rxNew[i]) continue;
    rxNew[i] = false;
    if (anyClient) pushFrame(i, frames[i]);
  }
}

void broadcastState() {
  String s; s.reserve(1300);
  char b[320];
  snprintf(b, sizeof(b),
           "{\"x\":%.3f,\"y\":%.3f,\"yaw\":%.3f,\"v\":%.2f,\"w\":%.3f,\"clr\":%.2f,\"lvl\":%d,\"node\":%d,\"err\":%lu,\"obs\":[",
           posX, posY, heading, v, gz, clearance, alarmLevel, nodeUp, (unsigned long)g_tofErrs);
  s += b;
  for (int i = 0; i < obsN; i++) {
    snprintf(b, sizeof(b), "%s[%.2f,%.2f]", i ? "," : "", obsX[i], obsY[i]); s += b;
  }
  s += "]";
  const bool healthy=imuHealthy();
  snprintf(b,sizeof b,",\"imu\":%d,\"ia\":[%ld,%ld,%ld]",(int)healthy,
           imuSeen[0]?(long)ageMs(imuAt[0]):-1L,imuSeen[1]?(long)ageMs(imuAt[1]):-1L,imuSeen[2]?(long)ageMs(imuAt[2]):-1L);
  s += b;
  if(healthy){
    // Values are snapshots at 10 Hz. Peaks summarize the intervening 100 Hz reports.
    snprintf(b,sizeof b,",\"a\":[%.3f,%.3f,%.3f],\"g\":[%.4f,%.4f,%.4f],\"rpy\":[%.4f,%.4f,%.4f],\"q\":[%.5f,%.5f,%.5f,%.5f]",
      ax,ay,az,gx,gy,gz,chairRoll,chairPitch,heading,rawQ[0],rawQ[1],rawQ[2],rawQ[3]);s+=b;
    snprintf(b,sizeof b,",\"ar\":[%.3f,%.3f,%.3f],\"gr\":[%.4f,%.4f,%.4f],\"pk\":[%.4f,%.3f]",rawA[0],rawA[1],rawA[2],rawG[0],rawG[1],rawG[2],peakG,peakA);s+=b;
  }
  s += "}";
  webSocket.broadcastTXT(s);
  peakG=peakA=0;

}

void scanBus(TwoWire &w, const char *name) {
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) Serial.printf("%s: 0x%02X\n", name, a);
  }
}

void setup() {
  for (int i = 0; i < 2; i++) { pinMode(LPN_PINS[i], OUTPUT); digitalWrite(LPN_PINS[i], LOW); }
  ledcSetup(0, 2000, 10);
  ledcAttachPin(BUZ, 0);
  Serial.begin(115200);
  delay(2000);
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  registerParams();
  paramsLoad();                                // flash values override defaults after migration
  resetImuMount();
  g_i2cHz     = clampI2c((uint32_t)P_I2C);
  g_rangingHz = clampHz((int)P_HZ);
  playBlocking(S_BOOT);

  // ToF bus (Wire)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setBufferSize(1024);
  Wire.setClock(g_i2cHz);
  Wire.setTimeOut(1000);
  tofBringUp(sensors, 2, LPN_PINS, ADDR8, ADDR7, onTofResult);
  lastFrameMs[0] = lastFrameMs[1] = millis();  // so the watchdog doesn't fire right after bring-up

  // IMU bus (Wire1): 100 kHz, BNO08x stretches the clock. Library-default buffers (see platformio.ini)
  Wire1.begin(IMU_SDA, IMU_SCL, 100000);
  Wire1.setTimeOut(1000);
  delay(500);
  for (int i = 0; i < 6 && !imuReady; i++) {
    imuReady = bno.begin_I2C(0x4B, &Wire1) && enableReports();   // begin_I2C pulses RST (D2) first
    Serial.printf("IMU try %d -> %d\n", i, (int)imuReady);
    if (!imuReady) delay(500);
  }
  playBlocking(imuReady ? S_IMU_OK : S_FAIL);

  scanBus(Wire,  "ToF bus");     // expect 0x18, 0x19
  scanBus(Wire1, "IMU bus");     // expect 0x4B

  startWifiAndWebserver();
  sendNodeCfg();
  Serial.printf("Ready. i2c=%lu Hz ranging=%u Hz imu=%d\n", (unsigned long)g_i2cHz, (unsigned)g_rangingHz, (int)imuReady);
}

void loop() {
  static uint32_t tPath = 0, tState = 0, tWd = 0, tDbg = 0, tCfg = 0;
  uint32_t now = millis();

  server.handleClient();
  webSocket.loop();
  pollAndBroadcast();
  pumpIMU();

  if (hwDirty)   { hwDirty = false; applyHw(); }
  if (reinitReq) {
    reinitReq = false;
    tofReinit(sensors, 2, LPN_PINS, ADDR8, ADDR7, onTofResult);
    lastFrameMs[0] = lastFrameMs[1] = millis();
  }
  if (now - tCfg >= 2000) { tCfg = now; sendNodeCfg(); }     // node picks up late / after reboot

  if (now - tPath >= 50) {
    tPath = now;
    clearance = pathClearance();
    alarmLevel = clearance < LVL3 ? 3 : clearance < LVL2 ? 2 : clearance < LVL1 ? 1 : 0;
  }
  if (now - tState >= 100) {
    tState = now;
    if (webSocket.connectedClients() > 0) broadcastState(); else peakG=peakA=0;
  }

  // restart an own ToF that stopped delivering (signed age, no false triggers)
  if (now - tWd >= 1000) {
    tWd = now;
    for (int i = 0; i < 2; i++)
      if (g_tofOk[i] && ageMs(lastFrameMs[i]) > 2000) {
        sensors[i].stop_ranging(); delay(10); sensors[i].start_ranging();
        lastFrameMs[i] = millis();
        Serial.printf("restart ToF %d\n", i);
      }
  }

  bool up = (ageMs(lastFrameMs[2]) < 1000) || (ageMs(lastFrameMs[3]) < 1000);
  if (up != nodeUp) { nodeUp = up; play(up ? S_NODE_UP : S_NODE_LOST); }

#if DEBUG_STATUS
  if (now - tDbg >= 3000) {
    tDbg = now;
    Serial.printf("up=%lus heap=%u wifi=%d ch=%d ip=%s clients=%d ws=%d | age s0=%ld s1=%ld s2=%ld s3=%ld | rx=%lu bad=%lu | tofErr=%lu(%d) | i2c=%lu | imu=%d node=%d\n",
                  now / 1000, (unsigned)ESP.getFreeHeap(), (int)WiFi.getMode(), (int)WiFi.channel(),
                  WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum(),
                  webSocket.connectedClients(),
                  (long)ageMs(lastFrameMs[0]), (long)ageMs(lastFrameMs[1]),
                  (long)ageMs(lastFrameMs[2]), (long)ageMs(lastFrameMs[3]),
                  (unsigned long)rxTotal, (unsigned long)rxBad,
                  (unsigned long)g_tofErrs, g_tofLastErr, (unsigned long)g_i2cHz, imuReady, nodeUp);
    Serial.printf("imu: heading=%.1f deg gz=%.3f ax=%.2f ay=%.2f v=%.2f pos=%.2f,%.2f still=%lu\n",
                  heading * RAD_TO_DEG, gz, ax, ay, v, posX, posY, (unsigned long)stillMs);
  }
#endif

  buzzerTick();
  alarmTick();
}