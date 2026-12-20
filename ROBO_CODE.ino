/*
  ROBO-CORE SBR - Self-Balancing Robot (final, all-inclusive)
  ESP32 DevKit V1 / Arduino-ESP32 core 3.x

  DESIGN
  - Balancing runs by itself in a dedicated FreeRTOS task (core 1, 200 Hz).
    It starts at power-on and does NOT depend on Wi-Fi, the app or the OLED.
  - The app (http://192.168.4.1) only drives forward/back/left/right (hold a
    button) and changes the eyes. If the app disconnects the robot just
    stands still and keeps balancing.
  - Eyes blink automatically, forever (except "sleep").
  - If the robot falls (>40 deg) the motors cut. Stand it upright and hold it
    still for ~0.7 s and it starts balancing again by itself.
  - http://192.168.4.1/tune : live PID tuning, angle readout, wheel test.

  WIRING (matches the circuit diagram)
  MPU6050 : SDA 18, SCL 19, VCC 3V3, GND
  OLED    : SDA 21, SCL 22, VCC 3V3, GND   (SSD1306 by default)
  TB6612  : STBY 13, PWMA 25, AIN1 26, AIN2 27, PWMB 33, BIN1 32, BIN2 14
            VM = battery + (7.4 V), VCC = 3V3, GND = battery -
  Motor A = LEFT (AO1/AO2), Motor B = RIGHT (BO1/BO2)
  Power   : battery -> switch -> 5 V buck (set + checked with a multimeter
            BEFORE connecting) -> ESP32 VIN.  Never feed 7.4 V into VIN.
            470-1000 uF capacitor across VM and GND at the TB6612.

  FIRST-RUN CHECKLIST (wheels OFF the ground / robot held in your hand!)
  0. Serial Monitor (115200): it should print "MPU6050 found at 0x68".
  1. Open http://192.168.4.1/tune . Use the WHEEL TEST buttons (only works
     while NOT balancing): "forward" must spin that wheel in the direction
     that would catch a forward fall. Flip MOTOR_L_DIR / MOTOR_R_DIR if not.
  2. Tilt the robot forward: "angle" must go POSITIVE. If not, set
     ANGLE_SIGN = -1. If angle is far from 0 when upright, check
     TILT_ABOUT_Y (board mounting) and use "trim" for small offsets.
  3. Hold it upright and still ~1 s -> state "balancing". Tilt forward: both
     wheels spin forward.
  4. Tune Kp / Ki / Kd on /tune. Press "Apply + Save" only while HOLDING the
     robot (a flash write can stall the balance loop).

  Not tested on hardware - expect to tune gains and polarity.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

#define USE_OLED 1          // set to 0 if no OLED is fitted
#define OLED_IS_SH1106 0    // 0 = SSD1306 (your module), 1 = SH1106

#if USE_OLED
#include <U8g2lib.h>
#endif

// ======================= CONFIG =======================

// ---- orientation / polarity ----
const float ANGLE_SIGN  = 1.0f;  // -1 if leaning forward gives a negative angle
const int   MOTOR_L_DIR = 1;     // -1 to reverse left wheel
const int   MOTOR_R_DIR = 1;     // -1 to reverse right wheel
const int   TURN_SIGN   = 1;     // -1 if the Left/Right buttons turn the wrong way

// MPU6050 mounted FLAT (chip face up, Z axis up):
//   1 = robot leans about the board's Y axis (board X points front/back)
//   0 = robot leans about the board's X axis (board Y points front/back)
// (If the board is mounted standing vertically this needs a different axis
//  mapping - tell me which axes point up/forward.)
#define TILT_ABOUT_Y 1

// ---- control ----
const int   LOOP_MS        = 5;        // 200 Hz
const float FALL_LIMIT     = 40.0f;    // deg from upright -> motors off
const float RESUME_ANGLE   = 6.0f;     // deg: must be this close to upright...
const float RESUME_RATE    = 25.0f;    // deg/s: ...and this still...
const float RESUME_HOLD_MS = 700.0f;   // ...for this long, then re-start
const float I_LIMIT        = 60.0f;    // max integral contribution (PWM units)
const int   MOTOR_DEADBAND = 30;       // min PWM that makes the N20s move (tune!)
const int   MAX_PWM        = 255;      // lower (e.g. 200) if your motors are 6 V rated
const float MOVE_LEAN_DEG  = 2.0f;     // lean used for forward/back commands
const float LEAN_SLEW      = 15.0f;    // deg/s ramp of that lean
const int   TURN_PWM       = 60;       // differential PWM for turning
const uint32_t CMD_TIMEOUT_MS = 400;   // no app command for this long -> stop

// wheel test (only runs while NOT balancing)
const int      TEST_PWM = 110;
const uint32_t TEST_MS  = 600;

// Starting gains (PWM per degree / per deg/s). MUST be tuned.
volatile float Kp      = 22.0f;
volatile float Ki      = 15.0f;
volatile float Kd      = 0.9f;
volatile float trimDeg = 0.0f;   // angle at which the robot actually balances

// ---- Wi-Fi ----
const char *AP_SSID = "ROBOT-ESP32";
const char *AP_PASS = "robot1234";

// ======================= PINS =======================
const int OLED_SDA = 21, OLED_SCL = 22;
const int MPU_SDA  = 18, MPU_SCL  = 19;
const uint8_t MPU_ADDR = 0x68;

const int STBY = 13;
const int PWMA = 25, AIN1 = 26, AIN2 = 27;   // left
const int PWMB = 33, BIN1 = 32, BIN2 = 14;   // right

// ======================= SHARED STATE =======================
enum { ST_FALLEN = 0, ST_BALANCE = 1, ST_FAULT = 2 };

volatile int      g_state   = ST_FALLEN;
volatile float    g_angle   = 0, g_rate = 0, g_out = 0;
volatile float    g_moveX   = 0, g_moveY = 0;      // -1..1 from the app
volatile uint32_t g_lastCmdMs = 0;
volatile int      g_test    = 0;                   // 0 none, 1 L fwd, 2 L back, 3 R fwd, 4 R back
volatile uint32_t g_testUntil = 0;

float gyroBias  = 0;   // deg/s, in the "gyroDeg" domain
float seedAngle = 0;

const float GYRO_LSB = 65.5f;     // +-500 deg/s
const float ACC_LSB  = 16384.0f;  // +-2 g

TwoWire MPUWire(1);
Preferences prefs;
WebServer server(80);

// ======================= OLED / EYES =======================
#if USE_OLED
#if OLED_IS_SH1106
U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
#endif
#endif

String face = "happy";
bool closedEyes = false;

unsigned long nextBlinkAt = 0, blinkEndAt = 0;
const unsigned long BLINK_DURATION     = 150;
const unsigned long MIN_BLINK_INTERVAL = 2500;
const unsigned long MAX_BLINK_INTERVAL = 5000;

void startBlink() {
  closedEyes = true;
  blinkEndAt = millis() + BLINK_DURATION;
}

void updateBlink() {
  unsigned long now = millis();

  if (face == "sleep") { closedEyes = true; return; }

  if (closedEyes) {
    if ((long)(now - blinkEndAt) >= 0) {
      closedEyes = false;
      nextBlinkAt = now + random(MIN_BLINK_INTERVAL, MAX_BLINK_INTERVAL + 1);
    }
    return;
  }

  if ((long)(now - nextBlinkAt) >= 0) startBlink();
}

#if USE_OLED
void heart(int cx, int cy) {
  display.drawDisc(cx - 7, cy - 4, 7);
  display.drawDisc(cx + 7, cy - 4, 7);
  display.drawTriangle(cx - 14, cy - 1, cx + 14, cy - 1, cx, cy + 16);
}
#endif

void drawOLED() {
#if USE_OLED
  display.clearBuffer();

  if (face == "sleep" || closedEyes) {
    display.drawLine(25, 30, 49, 30);
    display.drawLine(79, 30, 103, 30);
  } else if (face == "love") {
    heart(38, 28);
    heart(90, 28);
  } else {
    display.drawRBox(24, 18, 27, 38, 7);
    display.drawRBox(77, 18, 27, 38, 7);
    if (face == "angry") {
      display.drawLine(20, 16, 49, 25);
      display.drawLine(76, 25, 108, 16);
    } else if (face == "sad") {
      display.drawLine(20, 25, 49, 16);
      display.drawLine(76, 16, 108, 25);
    }
  }
  display.sendBuffer();
#endif
}

// ======================= MOTORS (balance task only) =======================
static void setMotor(int pwmPin, int in1, int in2, int v) {
  v = constrain(v, -MAX_PWM, MAX_PWM);
  if (v > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (v < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else            { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  ledcWrite(pwmPin, abs(v));
}

static void driveMotors(int l, int r) {
  digitalWrite(STBY, HIGH);
  setMotor(PWMA, AIN1, AIN2, l * MOTOR_L_DIR);
  setMotor(PWMB, BIN1, BIN2, r * MOTOR_R_DIR);
}

static void motorsOff() {
  setMotor(PWMA, AIN1, AIN2, 0);
  setMotor(PWMB, BIN1, BIN2, 0);
  digitalWrite(STBY, LOW);
}

// Skip the N20 dead zone: any real command starts at MOTOR_DEADBAND.
static int shapeOutput(float u) {
  if (fabsf(u) < 2.0f) return 0;
  float mag = MOTOR_DEADBAND + (fabsf(u) / 255.0f) * (255 - MOTOR_DEADBAND);
  return (int)(u > 0 ? mag : -mag);
}

// ======================= MPU6050 =======================
static bool wr(uint8_t reg, uint8_t val) {
  MPUWire.beginTransmission(MPU_ADDR);
  MPUWire.write(reg);
  MPUWire.write(val);
  return MPUWire.endTransmission() == 0;
}

static int16_t rd16() {
  uint8_t h = MPUWire.read();
  uint8_t l = MPUWire.read();
  return (int16_t)((h << 8) | l);
}

static bool readRaw(int16_t &ax, int16_t &ay, int16_t &az,
                    int16_t &gx, int16_t &gy, int16_t &gz) {
  MPUWire.beginTransmission(MPU_ADDR);
  MPUWire.write(0x3B);
  if (MPUWire.endTransmission(false) != 0) return false;
  if (MPUWire.requestFrom((int)MPU_ADDR, 14, (int)true) != 14) return false;
  ax = rd16(); ay = rd16(); az = rd16();
  rd16();                                  // temperature, ignored
  gx = rd16(); gy = rd16(); gz = rd16();
  return true;
}

static bool initMPU() {
  bool ok = wr(0x6B, 0x01);   // wake, PLL clock
  ok &= wr(0x1A, 0x03);       // low-pass ~44 Hz (cuts motor vibration)
  ok &= wr(0x1B, 0x08);       // gyro +-500 deg/s
  ok &= wr(0x1C, 0x00);       // accel +-2 g
  return ok;
}

static void checkMPU() {
  MPUWire.beginTransmission(MPU_ADDR);
  if (MPUWire.endTransmission() == 0) {
    Serial.println("MPU6050 found at 0x68");
    return;
  }
  MPUWire.beginTransmission(0x69);
  if (MPUWire.endTransmission() == 0) {
    Serial.println("MPU6050 answers at 0x69: set MPU_ADDR to 0x69 (or tie AD0 to GND)");
  } else {
    Serial.println("MPU6050 NOT found on SDA18/SCL19: check wiring and 3V3");
  }
}

// Convert raw readings into (accelerometer angle, gyro rate), same sign convention.
static void imuToAngles(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy,
                        float &accDeg, float &gyroDeg) {
#if TILT_ABOUT_Y
  accDeg  = atan2f((float)ax, (float)az) * RAD_TO_DEG;
  gyroDeg = -(float)gy / GYRO_LSB;
#else
  accDeg  = atan2f((float)ay, (float)az) * RAD_TO_DEG;
  gyroDeg = (float)gx / GYRO_LSB;
#endif
}

static void calibrateGyro() {
  double gsum = 0, asum = 0;
  int n = 0;
  int16_t ax, ay, az, gx, gy, gz;
  for (int i = 0; i < 500; i++) {
    if (readRaw(ax, ay, az, gx, gy, gz)) {
      float a, g;
      imuToAngles(ax, ay, az, gx, gy, a, g);
      gsum += g;
      asum += a;
      n++;
    }
    delay(2);
  }
  if (n > 50) {
    gyroBias  = (float)(gsum / n);
    seedAngle = ANGLE_SIGN * (float)(asum / n);
  }
}

// ======================= BALANCE TASK =======================
void balanceTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();

  float angle = seedAngle;
  float iTerm = 0, lean = 0, uprightMs = 0;
  uint8_t fails = 0;
  uint32_t lastReinit = 0;

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));

    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0 || dt > 0.05f) dt = LOOP_MS * 0.001f;

    int16_t ax, ay, az, gx, gy, gz;
    if (!readRaw(ax, ay, az, gx, gy, gz)) {
      if (++fails >= 5) {
        motorsOff();
        g_state = ST_FAULT;
        g_test = 0;
        iTerm = 0; lean = 0;
        if (millis() - lastReinit > 500) {          // try to recover the I2C bus
          lastReinit = millis();
          MPUWire.end();
          MPUWire.begin(MPU_SDA, MPU_SCL, 400000);
          MPUWire.setTimeOut(5);
          initMPU();
        }
      }
      continue;
    }
    fails = 0;
    if (g_state == ST_FAULT) { g_state = ST_FALLEN; uprightMs = 0; }

    // ---- attitude estimate (complementary filter) ----
    float accDeg, gyroDeg;
    imuToAngles(ax, ay, az, gx, gy, accDeg, gyroDeg);
    accDeg *= ANGLE_SIGN;
    float rate = ANGLE_SIGN * (gyroDeg - gyroBias);   // deg/s, + = leaning forward

    // If the accelerometer is being shaken (pushes / hard accel), trust the gyro more.
    float mag = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az) / ACC_LSB;
    float alpha = (mag > 0.8f && mag < 1.2f) ? 0.99f : 0.999f;
    angle = alpha * (angle + rate * dt) + (1.0f - alpha) * accDeg;

    float trim = trimDeg;
    float dev  = angle - trim;   // deviation from upright

    g_angle = angle;
    g_rate  = rate;

    // ---- state machine ----
    if (g_state == ST_BALANCE) {
      if (fabsf(dev) > FALL_LIMIT) {
        g_state = ST_FALLEN;
        motorsOff();
        iTerm = 0; lean = 0; uprightMs = 0;
        g_out = 0;
        continue;
      }
    } else {   // FALLEN (or just recovered from FAULT)
      g_out = 0;

      // wheel test pulse (only while not balancing)
      int t = g_test;
      if (t != 0 && (int32_t)(millis() - g_testUntil) < 0) {
        int l = 0, r = 0;
        if (t == 1) l = TEST_PWM;
        else if (t == 2) l = -TEST_PWM;
        else if (t == 3) r = TEST_PWM;
        else if (t == 4) r = -TEST_PWM;
        driveMotors(l, r);
      } else {
        g_test = 0;
        motorsOff();
      }

      if (fabsf(rate) < 3.0f) gyroBias += 0.002f * ANGLE_SIGN * rate;  // re-zero gyro while resting

      if (fabsf(dev) < RESUME_ANGLE && fabsf(rate) < RESUME_RATE) uprightMs += dt * 1000.0f;
      else uprightMs = 0;

      if (uprightMs >= RESUME_HOLD_MS) {
        iTerm = 0; lean = 0;
        g_test = 0;
        g_state = ST_BALANCE;
      }
      continue;
    }

    // ---- app commands (dead-man timeout) ----
    float cmdY = g_moveY, cmdX = g_moveX;
    if (millis() - g_lastCmdMs > CMD_TIMEOUT_MS) { cmdY = 0; cmdX = 0; }

    float leanTarget = cmdY * MOVE_LEAN_DEG;
    float step = LEAN_SLEW * dt;
    lean += constrain(leanTarget - lean, -step, step);

    // ---- PID (D term uses the gyro rate directly: no derivative noise) ----
    float err = angle - (trim + lean);
    iTerm += Ki * err * dt;
    iTerm = constrain(iTerm, -I_LIMIT, I_LIMIT);

    float u = Kp * err + iTerm + Kd * rate;
    u = constrain(u, -255.0f, 255.0f);
    g_out = u;

    int base = shapeOutput(u);
    int turn = (int)(cmdX * TURN_PWM) * TURN_SIGN;
    driveMotors(base + turn, base - turn);
  }
}

// ======================= TUNING STORAGE =======================
void loadTune() {
  prefs.begin("sbr", true);
  Kp      = prefs.getFloat("kp", Kp);
  Ki      = prefs.getFloat("ki", Ki);
  Kd      = prefs.getFloat("kd", Kd);
  trimDeg = prefs.getFloat("trim", trimDeg);
  prefs.end();
}

void saveTune() {
  prefs.begin("sbr", false);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("trim", trimDeg);
  prefs.end();
}

// ======================= WEB APP =======================
const char PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<style>
body{background:#070b13;color:#e8faff;font:16px Arial;padding:16px;margin:0;-webkit-user-select:none;user-select:none}
h1{color:#00e5ff;margin:0 0 8px}
.card{border:1px solid #00bcd4;border-radius:12px;padding:12px;margin:12px 0}
button{background:#142b42;color:#00e5ff;border:1px solid #00c8e8;border-radius:9px;padding:11px;margin:4px;font-size:16px;touch-action:none}
.pad{display:grid;grid-template-columns:repeat(3,76px);grid-template-rows:repeat(3,76px);gap:6px;justify-content:center}
.pad button{margin:0;font-size:28px}
a{color:#00e5ff}
</style></head><body>
<h1>ROBO-CORE</h1>
<div class="card"><h3>Drive (hold)</h3>
<div class="pad">
<span></span><button class="d" data-x="0" data-y="1">&#9650;</button><span></span>
<button class="d" data-x="-1" data-y="0">&#9664;</button><span></span><button class="d" data-x="1" data-y="0">&#9654;</button>
<span></span><button class="d" data-x="0" data-y="-1">&#9660;</button><span></span>
</div>
<p id="s">...</p>
</div>
<div class="card"><h3>Eyes</h3>
<button onclick="m('happy')">Happy</button>
<button onclick="m('angry')">Angry</button>
<button onclick="m('sad')">Sad</button>
<button onclick="m('sleep')">Sleep</button>
<button onclick="m('love')">Love</button>
<button onclick="m('blink')">Blink</button>
</div>
<a href="/tune">Tuning</a>
<script>
let x=0,y=0,t=null;
function send(){fetch('/api/move?x='+x+'&y='+y).catch(()=>{});}
function press(a,b){x=a;y=b;send();if(t)clearInterval(t);t=setInterval(send,100);}
function release(){if(t===null)return;clearInterval(t);t=null;x=0;y=0;send();}
document.querySelectorAll('.d').forEach(el=>{
  el.addEventListener('pointerdown',e=>{e.preventDefault();press(+el.dataset.x,+el.dataset.y);});
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>el.addEventListener(ev,release));
});
function m(v){fetch('/api/mode?v='+v);}
setInterval(()=>{fetch('/api/status').then(r=>r.json()).then(j=>{
  s.textContent='State: '+j.state+'  Angle: '+j.angle.toFixed(1)+'\u00b0';}).catch(()=>{});},1500);
</script></body></html>
)HTML";

const char TUNE_PAGE[] PROGMEM = R"HTML(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
body{background:#070b13;color:#e8faff;font:16px Arial;padding:16px}
h1{color:#00e5ff}
.card{border:1px solid #00bcd4;border-radius:12px;padding:12px;margin:12px 0}
input{width:90px;background:#0e1a2a;color:#e8faff;border:1px solid #00c8e8;border-radius:6px;padding:6px;margin:4px}
button{background:#142b42;color:#00e5ff;border:1px solid #00c8e8;border-radius:9px;padding:11px;margin:4px}
a{color:#00e5ff}pre{white-space:pre-wrap}
</style></head><body>
<h1>Tuning</h1>
<div class="card">
Kp <input id="kp" type="number" step="0.5"><br>
Ki <input id="ki" type="number" step="0.5"><br>
Kd <input id="kd" type="number" step="0.05"><br>
Trim (deg) <input id="trim" type="number" step="0.1"><br>
<button onclick="apply(0)">Apply (live)</button>
<button onclick="apply(1)">Apply + Save</button>
<p>Save only while HOLDING the robot.</p>
</div>
<div class="card"><h3>Wheel test</h3>
<p>Only works while NOT balancing (robot lying or held tilted). Keep fingers clear. "Forward" should spin the wheel the way that catches a forward fall.</p>
<button onclick="w(1)">Left fwd</button>
<button onclick="w(2)">Left back</button><br>
<button onclick="w(3)">Right fwd</button>
<button onclick="w(4)">Right back</button>
<p id="wt"></p>
</div>
<div class="card"><pre id="s">...</pre></div>
<a href="/">Back</a>
<script>
fetch('/api/tune').then(r=>r.json()).then(v=>{kp.value=v.kp;ki.value=v.ki;kd.value=v.kd;trim.value=v.trim;});
function apply(sv){fetch('/api/tune?kp='+kp.value+'&ki='+ki.value+'&kd='+kd.value+'&trim='+trim.value+(sv?'&save=1':''));}
function w(n){fetch('/api/test?w='+n).then(r=>r.text()).then(t=>{wt.textContent=t;});}
setInterval(()=>{fetch('/api/status').then(r=>r.json()).then(j=>{
  s.textContent='state: '+j.state+'\nangle: '+j.angle.toFixed(2)+'\nrate: '+j.rate.toFixed(1)+'\nout: '+j.out;}).catch(()=>{});},300);
</script></body></html>
)HTML";

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static const char *stateName() {
  switch (g_state) {
    case ST_BALANCE: return "balancing";
    case ST_FALLEN:  return "waiting (hold upright)";
    default:         return "IMU fault";
  }
}

void webSetup() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/tune", HTTP_GET, []() { server.send_P(200, "text/html", TUNE_PAGE); });

  server.on("/api/status", HTTP_GET, []() {
    char b[200];
    snprintf(b, sizeof b, "{\"state\":\"%s\",\"angle\":%.2f,\"rate\":%.1f,\"out\":%.0f}",
             stateName(), (double)g_angle, (double)g_rate, (double)g_out);
    server.send(200, "application/json", b);
  });

  server.on("/api/move", HTTP_GET, []() {
    g_moveX = clampf(server.arg("x").toFloat(), -1.0f, 1.0f);
    g_moveY = clampf(server.arg("y").toFloat(), -1.0f, 1.0f);
    g_lastCmdMs = millis();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/mode", HTTP_GET, []() {
    String v = server.arg("v");
    if (v == "blink") {
      startBlink();
    } else if (v == "happy" || v == "angry" || v == "sad" || v == "sleep" || v == "love") {
      face = v;
      closedEyes = (face == "sleep");
      nextBlinkAt = millis() + 1000;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/tune", HTTP_GET, []() {
    if (server.hasArg("kp"))   Kp      = clampf(server.arg("kp").toFloat(),   0.0f, 200.0f);
    if (server.hasArg("ki"))   Ki      = clampf(server.arg("ki").toFloat(),   0.0f, 200.0f);
    if (server.hasArg("kd"))   Kd      = clampf(server.arg("kd").toFloat(),   0.0f, 10.0f);
    if (server.hasArg("trim")) trimDeg = clampf(server.arg("trim").toFloat(), -15.0f, 15.0f);
    if (server.hasArg("save")) saveTune();
    char b[120];
    snprintf(b, sizeof b, "{\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"trim\":%.2f}",
             (double)Kp, (double)Ki, (double)Kd, (double)trimDeg);
    server.send(200, "application/json", b);
  });

  server.on("/api/test", HTTP_GET, []() {
    int w = server.arg("w").toInt();
    if (w < 1 || w > 4) {
      server.send(400, "text/plain", "bad request");
    } else if (g_state == ST_BALANCE) {
      server.send(200, "text/plain", "Not now: robot is balancing. Tilt it past 40 deg or lay it down first.");
    } else if (g_state == ST_FAULT) {
      server.send(200, "text/plain", "IMU fault: fix the MPU6050 wiring first.");
    } else {
      g_testUntil = millis() + TEST_MS;
      g_test = w;
      server.send(200, "text/plain", "Running...");
    }
  });

  server.begin();
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  for (int p : {AIN1, AIN2, BIN1, BIN2}) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  motorsOff();

  loadTune();

#if USE_OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  display.begin();
  display.setContrast(255);
#endif
  drawOLED();

  MPUWire.begin(MPU_SDA, MPU_SCL, 400000);
  MPUWire.setTimeOut(5);
  checkMPU();
  if (!initMPU()) Serial.println("MPU6050 init failed - check wiring");
  delay(100);
  calibrateGyro();   // keep the robot still for ~1 s at power-on

  nextBlinkAt = millis() + 1000;

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.println("Wi-Fi ROBOT-ESP32 / robot1234 / http://192.168.4.1");
  webSetup();

  // Balancing: own task, core 1, higher priority than loop() - independent of the app.
  xTaskCreatePinnedToCore(balanceTask, "balance", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
  server.handleClient();
  updateBlink();

  static unsigned long oledAt = 0;
  if (millis() - oledAt >= 50) {
    oledAt = millis();
    drawOLED();
  }

  static unsigned long dbgAt = 0;
  if (millis() - dbgAt >= 1000) {
    dbgAt = millis();
    Serial.printf("state=%d angle=%.1f rate=%.1f out=%.0f\n",
                  (int)g_state, (double)g_angle, (double)g_rate, (double)g_out);
  }

  delay(1);
}