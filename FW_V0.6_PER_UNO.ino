#include <AccelStepper.h>
#include <EEPROM.h>
#include <Servo.h>
#include <math.h>

// ===================== PINS (UNO) =====================
const uint8_t J1_STEP = 2,  J1_DIR = 3,  J1_EN = 4;
const uint8_t J2_STEP = 5,  J2_DIR = 6,  J2_EN = 7;
const uint8_t J3_STEP = 8,  J3_DIR = 9,  J3_EN = 10;

const uint8_t GRIPPER_PIN = 11;

// ===================== CONFIG EEPROM =====================
static const uint32_t CFG_MAGIC = 0x48454C53UL; // "HELS" (fresh)
static const int EEPROM_ADDR = 0;

struct ConfigData {
  uint32_t magic;

  float stepsPerDeg[3];     // steps/degree
  bool  dirInvert[3];

  float jointMinDeg[3];
  float jointMaxDeg[3];

  float maxSpeedDeg;        // deg/s
  float maxAccelDeg;        // deg/s^2

  float blendRatio;         // 0..0.8

  uint8_t motionMode;       // 0 TRAP, 1 SOFT, 2 SILK
  float smoothK;            // 0.2..3.0

  int gripperOpen;
  int gripperClose;
};

ConfigData cfg;

// ===================== STEPPERS =====================
AccelStepper st1(AccelStepper::DRIVER, J1_STEP, J1_DIR);
AccelStepper st2(AccelStepper::DRIVER, J2_STEP, J2_DIR);
AccelStepper st3(AccelStepper::DRIVER, J3_STEP, J3_DIR);
AccelStepper* joints[3] = { &st1, &st2, &st3 };

// ===================== GRIPPER =====================
Servo gripper;
int gripperPos = 90;

// ===================== STATE =====================
enum State : uint8_t { IDLE=0, MOVING=1, E_STOP=2 };
State state = IDLE;

float homeDeg[3] = {0,0,0};

// Segment execution
struct Segment {
  float targetDeg[3];
  float feedDeg;     // deg/s
  float blend;       // 0..0.8
  bool  valid;
};

static const uint8_t QN = 10;
Segment queueSeg[QN];
uint8_t qHead=0, qTail=0, qCount=0;

long segStartPos[3];
long segTargetPos[3];
long segTotalStepsMax = 1;

float segProg = 0.0f;
unsigned long lastProfileUpdateMs = 0;

// Serial RX buffer
String rxLine = "";

// ===================== UTILS =====================
float clampf(float v, float a, float b){ if(v<a) return a; if(v>b) return b; return v; }

float easeCos(float x) { // 0..1
  x = clampf(x, 0.0f, 1.0f);
  return 0.5f - 0.5f * cosf(3.1415926f * x);
}

long degToSteps(int i, float deg){
  return lroundf(deg * cfg.stepsPerDeg[i]);
}
float stepsToDeg(int i, long steps){
  return (cfg.stepsPerDeg[i] == 0) ? 0 : ((float)steps / cfg.stepsPerDeg[i]);
}

void enableDrivers(bool en){
  digitalWrite(J1_EN, en ? LOW : HIGH);
  digitalWrite(J2_EN, en ? LOW : HIGH);
  digitalWrite(J3_EN, en ? LOW : HIGH);
}

void applyDirInvert(){
  // AccelStepper DIR pin is handled by the driver pin direction.
  // We'll invert by flipping the sign at command time (deg sign), easier:
  // so here nothing. (kept for clarity)
}

float applyDirSign(int axis, float deg){
  return cfg.dirInvert[axis] ? -deg : deg;
}

bool withinLimits(int axis, float deg){
  return (deg >= cfg.jointMinDeg[axis] && deg <= cfg.jointMaxDeg[axis]);
}

void setDefaultConfig(){
  cfg.magic = CFG_MAGIC;

  cfg.stepsPerDeg[0] = 85.3333f;
  cfg.stepsPerDeg[1] = 85.3333f;
  cfg.stepsPerDeg[2] = 85.3333f;

  cfg.dirInvert[0] = false;
  cfg.dirInvert[1] = false;
  cfg.dirInvert[2] = false;

  cfg.jointMinDeg[0] = -180; cfg.jointMaxDeg[0] = 180;
  cfg.jointMinDeg[1] = -90;  cfg.jointMaxDeg[1] = 90;
  cfg.jointMinDeg[2] = -90;  cfg.jointMaxDeg[2] = 90;

  cfg.maxSpeedDeg = 20.0f;
  cfg.maxAccelDeg = 80.0f;

  cfg.blendRatio = 0.50f;

  cfg.motionMode = 1;   // SOFT
  cfg.smoothK = 1.2f;

  cfg.gripperOpen = 30;
  cfg.gripperClose = 120;
}

void saveConfig(){
  EEPROM.put(EEPROM_ADDR, cfg);
  Serial.println("OK: SAVECFG");
}

void loadConfig(){
  ConfigData tmp;
  EEPROM.get(EEPROM_ADDR, tmp);
  if(tmp.magic != CFG_MAGIC){
    setDefaultConfig();
    EEPROM.put(EEPROM_ADDR, cfg);
    Serial.println("CFG DEFAULTED");
  } else {
    cfg = tmp;
    Serial.println("CFG LOADED");
  }
}

void applyMotionBase(){
  for(int i=0;i<3;i++){
    joints[i]->setMaxSpeed(cfg.maxSpeedDeg * cfg.stepsPerDeg[i]);
    joints[i]->setAcceleration(cfg.maxAccelDeg * cfg.stepsPerDeg[i]);
  }
}

void reportConfig(){
  Serial.println("CFGBEGIN");

  for(int i=0;i<3;i++){
    Serial.print("STEPS "); Serial.print(i+1); Serial.print(" ");
    Serial.println(cfg.stepsPerDeg[i], 6);

    Serial.print("DIRINV "); Serial.print(i+1); Serial.print(" ");
    Serial.println(cfg.dirInvert[i] ? 1 : 0);

    Serial.print("JLIM "); Serial.print(i+1); Serial.print(" ");
    Serial.print(cfg.jointMinDeg[i], 3); Serial.print(" ");
    Serial.println(cfg.jointMaxDeg[i], 3);
  }

  Serial.print("MOTION ");
  Serial.print(cfg.maxSpeedDeg, 3); Serial.print(" ");
  Serial.println(cfg.maxAccelDeg, 3);

  Serial.print("BLEND ");
  Serial.println(cfg.blendRatio, 3);

  Serial.print("MOTIONMODE ");
  Serial.println(cfg.motionMode);

  Serial.print("SMOOTHK ");
  Serial.println(cfg.smoothK, 3);

  Serial.print("GRIPCFG ");
  Serial.print(cfg.gripperOpen); Serial.print(" ");
  Serial.println(cfg.gripperClose);

  Serial.println("CFGEND");
  Serial.println("OK: REPORTCFG");
}

void emergencyStop(){
  state = E_STOP;
  enableDrivers(false);
  for(int i=0;i<3;i++){
    joints[i]->stop();
  }
  qHead=qTail=qCount=0;
  Serial.println("OK: M112");
}

// ===================== QUEUE =====================
bool qPush(const Segment& s){
  if(qCount >= QN) return false;
  queueSeg[qTail] = s;
  queueSeg[qTail].valid = true;
  qTail = (qTail + 1) % QN;
  qCount++;
  return true;
}

bool qPop(Segment& out){
  if(qCount == 0) return false;
  out = queueSeg[qHead];
  queueSeg[qHead].valid = false;
  qHead = (qHead + 1) % QN;
  qCount--;
  return true;
}

// ===================== SEGMENT EXEC =====================
void startSegment(const Segment& s){
  // reset segment profiling state
  segProg = 0.0f;
  lastProfileUpdateMs = 0;

  // capture start
  for(int i=0;i<3;i++){
    segStartPos[i] = joints[i]->currentPosition();
  }

  // compute target steps (with dir invert applied)
  for(int i=0;i<3;i++){
    float deg = applyDirSign(i, s.targetDeg[i]);
    segTargetPos[i] = degToSteps(i, deg);
  }

  // distance max
  long maxd = 1;
  for(int i=0;i<3;i++){
    long d = labs(segTargetPos[i] - segStartPos[i]);
    if(d > maxd) maxd = d;
  }
  segTotalStepsMax = maxd;

  // base motion params for this segment feed
  float feed = (s.feedDeg > 0) ? s.feedDeg : cfg.maxSpeedDeg;
  feed = clampf(feed, 1.0f, cfg.maxSpeedDeg);

  // set baseline speed per-axis proportional to distance
  for(int i=0;i<3;i++){
    long di = labs(segTargetPos[i] - segStartPos[i]);
    float ratio = (float)di / (float)segTotalStepsMax;
    float vDeg = feed * ratio;
    float vSteps = vDeg * cfg.stepsPerDeg[i];
    joints[i]->setMaxSpeed(vSteps);
    joints[i]->setAcceleration(cfg.maxAccelDeg * cfg.stepsPerDeg[i]); // accel base, may be modulated
    joints[i]->moveTo(segTargetPos[i]);
  }

  state = MOVING;
  enableDrivers(true);
}

bool allReached(){
  for(int i=0;i<3;i++){
    if(joints[i]->distanceToGo() != 0) return false;
  }
  return true;
}

long maxRemainingSteps(){
  long m = 0;
  for(int i=0;i<3;i++){
    long r = labs(joints[i]->distanceToGo());
    if(r > m) m = r;
  }
  return m;
}

void updateMotionProfile(){
  if(state != MOVING) return;

  // stable progress estimate + monotonic filtering
  long rem = maxRemainingSteps();
  float newProg = 1.0f - ((float)rem / (float)segTotalStepsMax);
  newProg = clampf(newProg, 0.0f, 1.0f);

  if(newProg > segProg){
    segProg = 0.85f * segProg + 0.15f * newProg;
  }

  unsigned long nowMs = millis();
  if(nowMs - lastProfileUpdateMs < 20) return;
  lastProfileUpdateMs = nowMs;

  float e = easeCos(segProg);

  uint8_t mode = cfg.motionMode;
  float k = clampf(cfg.smoothK, 0.2f, 3.0f);

  if(mode == 1){ // SOFT: accel modulated
    float scale = 0.35f + 0.65f * e;   // 0.35..1.0
    scale = powf(scale, k);
    for(int i=0;i<3;i++){
      joints[i]->setAcceleration(cfg.maxAccelDeg * cfg.stepsPerDeg[i] * scale);
    }
  } else if(mode == 2){ // SILK: speed modulated
    float scale = 0.25f + 0.75f * e;   // 0.25..1.0
    scale = powf(scale, k);
    for(int i=0;i<3;i++){
      // keep per-axis ratio already baked into maxSpeed at startSegment:
      // so we scale current maxSpeed (avoid recomputing ratio)
      // We approximate by scaling base maxSpeedDeg*stepsPerDeg * (di/maxd)
      // easiest: compute from remaining vs total each time would be jittery.
      // We'll scale the current set max speed gently:
      float base = cfg.maxSpeedDeg * cfg.stepsPerDeg[i];
      joints[i]->setMaxSpeed(base * scale);
    }
  } else {
    // TRAP: ensure accel/speed are at baseline
    // leave as is; startSegment already set per-axis maxSpeed proportional to distance
    for(int i=0;i<3;i++){
      joints[i]->setAcceleration(cfg.maxAccelDeg * cfg.stepsPerDeg[i]);
    }
  }
}

void maybeStartNext(){
  if(state == E_STOP) return;

  if(state == MOVING){
    if(allReached()){
      state = IDLE;
      Serial.println("STATE IDLE");
    } else {
      // blending: if we have next segment and we're near the end, start it
      if(qCount > 0){
        long rem = maxRemainingSteps();
        long thresh = (long)(cfg.blendRatio * (float)segTotalStepsMax);
        if(thresh < 1) thresh = 1;

        if(rem <= thresh){
          Segment nxt;
          if(qPop(nxt)){
            // Start next from current position without forcing stop
            startSegment(nxt);
            Serial.println("EVT BLEND_START");
          }
        }
      }
    }
    return;
  }

  if(state == IDLE && qCount > 0){
    Segment s;
    if(qPop(s)){
      startSegment(s);
      Serial.println("STATE MOVING");
    }
  }
}

// ===================== COMMANDS =====================
void cmdStatus(){
  Serial.print("STATE ");
  if(state == IDLE) Serial.println("IDLE");
  else if(state == MOVING) Serial.println("MOVING");
  else Serial.println("ESTOP");
  Serial.println("OK: STATUS");
}

void cmdM114(){
  Serial.print("JPOS ");
  for(int i=0;i<3;i++){
    float deg = stepsToDeg(i, joints[i]->currentPosition());
    // reverse dirInvert to show user-facing sign:
    if(cfg.dirInvert[i]) deg = -deg;
    Serial.print(deg, 3);
    if(i<2) Serial.print(" ");
  }
  Serial.println();
  Serial.println("OK: M114");
}

void cmdHomeSet(){
  for(int i=0;i<3;i++){
    float deg = stepsToDeg(i, joints[i]->currentPosition());
    if(cfg.dirInvert[i]) deg = -deg;
    homeDeg[i] = deg;
  }
  Serial.println("OK: HOMESET");
}

void cmdHomeGo(){
  Segment s;
  s.targetDeg[0] = homeDeg[0];
  s.targetDeg[1] = homeDeg[1];
  s.targetDeg[2] = homeDeg[2];
  s.feedDeg = cfg.maxSpeedDeg;
  s.blend = cfg.blendRatio;
  s.valid = true;
  qPush(s);
  Serial.println("OK: HOME");
}

bool parseFloat3(char* a, char* b, char* c, float out[3]){
  if(!a || !b || !c) return false;
  out[0] = atof(a);
  out[1] = atof(b);
  out[2] = atof(c);
  return true;
}

float parseFeedFromRest(char* token){
  // token like "F20.0"
  if(!token) return -1;
  if(token[0] != 'F' && token[0] != 'f') return -1;
  return atof(token+1);
}

void handleCommand(String line){
  line.trim();
  if(line.length() == 0) return;

  char buf[140];
  line.toCharArray(buf, sizeof(buf));
  char* t = strtok(buf, " ");
  if(!t) return;

  // Emergency stop always accepted
  if(!strcmp(t, "M112")){
    emergencyStop();
    return;
  }

  if(state == E_STOP){
    if(!strcmp(t, "M999")){
      state = IDLE;
      enableDrivers(true);
      Serial.println("OK: M999");
    } else {
      Serial.println("ERR: ESTOP");
    }
    return;
  }

  if(!strcmp(t, "STATUS")){
    cmdStatus();
  }
  else if(!strcmp(t, "M114")){
    cmdM114();
  }
  else if(!strcmp(t, "HOMESET")){
    cmdHomeSet();
  }
  else if(!strcmp(t, "HOME")){
    cmdHomeGo();
  }
  else if(!strcmp(t, "REPORTCFG")){
    reportConfig();
  }
  else if(!strcmp(t, "SAVECFG")){
    saveConfig();
  }
  else if(!strcmp(t, "LOADCFG")){
    loadConfig();
    applyMotionBase();
    Serial.println("OK: LOADCFG");
  }
  else if(!strcmp(t, "BLEND")){
    char* v = strtok(NULL, " ");
    if(!v){ Serial.println("ERR: ARG"); return; }
    cfg.blendRatio = clampf(atof(v), 0.0f, 0.8f);
    Serial.println("OK: BLEND");
  }
  else if(!strcmp(t, "MOTION")){
    char* a = strtok(NULL, " ");
    char* b = strtok(NULL, " ");
    if(!a || !b){ Serial.println("ERR: ARG"); return; }
    cfg.maxSpeedDeg = clampf(atof(a), 1.0f, 360.0f);
    cfg.maxAccelDeg = clampf(atof(b), 1.0f, 2000.0f);
    applyMotionBase();
    Serial.println("OK: MOTION");
  }
  else if(!strcmp(t, "MOTIONMODE")){
    char* v = strtok(NULL, " ");
    if(!v){ Serial.println("ERR: ARG"); return; }
    int m = atoi(v);
    if(m<0) m=0; if(m>2) m=2;
    cfg.motionMode = (uint8_t)m;
    Serial.println("OK: MOTIONMODE");
  }
  else if(!strcmp(t, "SMOOTHK")){
    char* v = strtok(NULL, " ");
    if(!v){ Serial.println("ERR: ARG"); return; }
    cfg.smoothK = clampf(atof(v), 0.2f, 3.0f);
    Serial.println("OK: SMOOTHK");
  }
  else if(!strcmp(t, "STEPS")){
    char* ax = strtok(NULL, " ");
    char* v  = strtok(NULL, " ");
    if(!ax || !v){ Serial.println("ERR: ARG"); return; }
    int i = atoi(ax)-1;
    if(i<0 || i>2){ Serial.println("ERR: AXIS"); return; }
    float spd = atof(v);
    if(spd <= 0){ Serial.println("ERR: VAL"); return; }
    cfg.stepsPerDeg[i] = spd;
    applyMotionBase();
    Serial.println("OK: STEPS");
  }
  else if(!strcmp(t, "DIRINV")){
    char* ax = strtok(NULL, " ");
    char* v  = strtok(NULL, " ");
    if(!ax || !v){ Serial.println("ERR: ARG"); return; }
    int i = atoi(ax)-1;
    if(i<0 || i>2){ Serial.println("ERR: AXIS"); return; }
    cfg.dirInvert[i] = (atoi(v) != 0);
    Serial.println("OK: DIRINV");
  }
  else if(!strcmp(t, "JLIM")){
    char* ax = strtok(NULL, " ");
    char* mn = strtok(NULL, " ");
    char* mx = strtok(NULL, " ");
    if(!ax || !mn || !mx){ Serial.println("ERR: ARG"); return; }
    int i = atoi(ax)-1;
    if(i<0 || i>2){ Serial.println("ERR: AXIS"); return; }
    float a = atof(mn), b = atof(mx);
    if(a > b){ Serial.println("ERR: LIM"); return; }
    cfg.jointMinDeg[i] = a;
    cfg.jointMaxDeg[i] = b;
    Serial.println("OK: JLIM");
  }
  else if(!strcmp(t, "GRIP")){
    char* v = strtok(NULL, " ");
    if(!v){ Serial.println("ERR: ARG"); return; }
    if(!strcmp(v, "OPEN")){
      gripperPos = cfg.gripperOpen;
      gripper.write(gripperPos);
      Serial.println("OK: GRIP OPEN");
    } else if(!strcmp(v, "CLOSE")){
      gripperPos = cfg.gripperClose;
      gripper.write(gripperPos);
      Serial.println("OK: GRIP CLOSE");
    } else {
      Serial.println("ERR: ARG");
    }
  }
  else if(!strcmp(t, "GRIPCFG")){
    char* a = strtok(NULL, " ");
    char* b = strtok(NULL, " ");
    if(!a || !b){ Serial.println("ERR: ARG"); return; }
    cfg.gripperOpen = (int)atoi(a);
    cfg.gripperClose = (int)atoi(b);
    Serial.println("OK: GRIPCFG");
  }
  else if(!strcmp(t, "JREL")){
    char* a = strtok(NULL, " ");
    char* b = strtok(NULL, " ");
    char* c = strtok(NULL, " ");
    float d[3];
    if(!parseFloat3(a,b,c,d)){ Serial.println("ERR: ARG"); return; }

    float feed = -1;
    char* maybeF = strtok(NULL, " ");
    if(maybeF) feed = parseFeedFromRest(maybeF);

    Segment s;
    for(int i=0;i<3;i++){
      // user-facing deg -> apply dir invert at startSegment, so store user deg
      float cur = stepsToDeg(i, joints[i]->currentPosition());
      if(cfg.dirInvert[i]) cur = -cur;
      s.targetDeg[i] = cur + d[i];
      if(!withinLimits(i, s.targetDeg[i])){ Serial.println("ERR: LIM"); return; }
    }
    s.feedDeg = feed;
    s.blend = cfg.blendRatio;
    s.valid = true;

    if(!qPush(s)) { Serial.println("ERR: QFULL"); return; }
    Serial.println("OK: JREL");
  }
  else if(!strcmp(t, "JMOVE")){
    char* a = strtok(NULL, " ");
    char* b = strtok(NULL, " ");
    char* c = strtok(NULL, " ");
    float d[3];
    if(!parseFloat3(a,b,c,d)){ Serial.println("ERR: ARG"); return; }

    float feed = -1;
    char* maybeF = strtok(NULL, " ");
    if(maybeF) feed = parseFeedFromRest(maybeF);

    Segment s;
    for(int i=0;i<3;i++){
      s.targetDeg[i] = d[i];
      if(!withinLimits(i, s.targetDeg[i])){ Serial.println("ERR: LIM"); return; }
    }
    s.feedDeg = feed;
    s.blend = cfg.blendRatio;
    s.valid = true;

    if(!qPush(s)) { Serial.println("ERR: QFULL"); return; }
    Serial.println("OK: JMOVE");
  }
  else {
    Serial.println("ERR: UNKNOWN");
  }
}

void pollSerial(){
  while(Serial.available()){
    char c = (char)Serial.read();
    if(c == '\r') continue;
    if(c == '\n'){
      if(rxLine.length() > 0){
        handleCommand(rxLine);
        rxLine = "";
      }
    } else {
      rxLine += c;
      if(rxLine.length() > 130) rxLine = ""; // anti overflow
    }
  }
}

// ===================== SETUP/LOOP =====================
void setup(){
  pinMode(J1_EN, OUTPUT);
  pinMode(J2_EN, OUTPUT);
  pinMode(J3_EN, OUTPUT);

  enableDrivers(true);

  Serial.begin(115200);
  delay(50);

  setDefaultConfig();
  loadConfig();
  applyMotionBase();

  gripper.attach(GRIPPER_PIN);
  gripper.write(gripperPos);

  Serial.println("HELP3D ROBOT CONTROLLER v0.6.3 LITE (UNO) READY");
  Serial.println("STATE IDLE");
}

void loop(){
  pollSerial();

  // run steppers
  for(int i=0;i<3;i++){
    joints[i]->run();
  }

  if(state == MOVING){
    updateMotionProfile();
  }

  maybeStartNext();
}
