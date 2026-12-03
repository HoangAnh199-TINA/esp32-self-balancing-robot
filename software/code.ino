/*
  SELF-BALANCING ROBOT with GAMEPAD-STYLE CONTROL (joystick on the web page)
  ESP32 (38-pin WROOM) + MPU6500/MPU6050 + L298N + 2 geared DC motors WITH ENCODERS

  WHAT IS NEW COMPARED TO balance_robot_pid_wifi.ino
    - A real joystick on the page (touch / mouse), plus keyboard (WASD / arrows)
      and any Bluetooth/USB gamepad your phone or laptop can see.
    - Speed control with the motor encoders: the joystick sets a TARGET SPEED, the
      robot computes by itself how much to lean to reach it, holds that speed, brakes
      when you let go, and stays on the spot instead of slowly drifting away.
    - Turning also uses the encoders, so the robot keeps going straight.
    - Faster response: lower sensor filter delay, smoother motor dead-zone handling.
    - Settings are saved under a NEW name, so old saved values are ignored and the
      new defaults are used.

  WIRING
    MPU6500 : SDA -> P16 | SCL -> P17 | VCC -> 3V3 | GND -> GND | AD0 -> GND
    L298N   : ENA -> P25 | IN1 -> P26 | IN2 -> P27
              ENB -> P33 | IN3 -> P32 | IN4 -> P13   (remove the ENA and ENB jumpers)
    ENCODERS (motor on L298N OUT1/OUT2 = "left", motor on OUT3/OUT4 = "right"):
              encoder VCC -> 3V3 (NOT 5V!)  | encoder GND -> GND
              left  encoder A -> G34 , B -> G35
              right encoder A -> SP (G36) , B -> SN (G39)
              (read the labels printed on the encoder board: VCC, GND, A/C1, B/C2)
    Common GND between battery, L298N, buck converter and ESP32.

  FIRST START (do these once, in this order)
    1. Flash the code. Join WiFi "Reg" (password 88888888), open http://192.168.4.1
    2. Lift the robot so the wheels are in the air, press "Test motors".
       Both wheels must turn the same way (fix with "Invert left/right motor").
       The test also checks the encoders and sets their direction by itself.
    3. Hold the robot upright at its balance point, perfectly still, press "Calibrate".
       Tilt it by hand: if the angle barely changes, change "Wheel axle axis" and calibrate again.
    4. Press START, hold the robot upright. When it begins to balance, let go.
       If it pushes the wrong way: set "Motor direction" to Reverse.
    5. Drive with the joystick. If forward is backward, tick "Reverse forward/back".
       If left and right are swapped, tick "Swap left/right turn".
    6. Press Save (only while stopped) to keep the settings.

  FUZZY CONTROLLER (Settings -> Controller: PID or Fuzzy)
    The balance loop can use a fuzzy PD controller instead of the PID. It has two inputs, the tilt
    error (deg) and the tilt rate from the gyro (deg/s), seven fuzzy sets for each (NB NM NS ZE PS PM PB),
    49 rules IF error is .. AND rate is .. THEN output is .., product inference and weighted-average
    defuzzification (Sugeno). The rule table FZ_RULES and the output levels FZ_OUT are in the code
    (search "FUZZY PD CONTROLLER") and can be edited. Three numbers scale it:
        error range  : error beyond this many degrees counts as fully "big"   (starts at 4)
        rate range   : the same for the tilt rate in deg/s                      (starts at 70)
        output range : output (PWM units) when the rules say "PB" / "NB"        (starts at 280)
    Near zero it behaves like a PD with Kp = 0.9 x output/error range and Kd = 0.9 x output/rate
    range (about 63 and 3.6 with the starting values), so a smaller range = stronger. Rule of thumb:
    shaking at rest -> raise the rate range a little or lower the output range; slow to catch a lean
    -> lower the error range or raise the output range. The speed loop, joystick and motor matching work as before.
    The page shows which sets are active ("Controller" line under the chart).
    Change the controller while holding the robot, or while it is stopped.

  MATCHING THE TWO MOTORS (same PWM but different speed)
    Each motor gets its own formula:
        PWM_motor = (minPwm + startOffset_motor) + (power%_motor / 100) x u
    u = what the balance controller asks for (before the dead zone is added).
    - power%      : slope. Lower the FASTER motor:
                    new power% = old power% x (speed of slower motor / speed of faster motor)
                    Example: left turns 1000 counts, right 900 -> left = 100 x 900/1000 = 90%.
    - startOffset : dead zone. The motor that starts turning LATER (needs more PWM to begin)
                    gets a positive offset, e.g. +6. Use it only if the two wheels differ
                    at very low speed, after the power% is already right.
    Easiest way: wheels in the air -> press "Auto-calibrate motors" (about 10 s). It finds the PWM
    where each motor starts to turn (sets Min PWM and the start offsets) and measures the speed of
    each motor (sets the two power%). Then press "Test motors": the "Last test" line shows R/L
    counts, it should be close to 1.00. Fine-tune power% by hand with the formula.
    Do this first: wrong start PWM = slow, late start of the motors and shaking.

  TUNING (small steps, one value at a time; the "Shake meter" under the chart helps)
    - Shake meter: below 1.5 deg = stable. Slow sway (under 3.5 Hz) while driving: lower "Speed gain" 20%.
      Fast shake (3.5 - 8 Hz): lower Kp 15% or raise Kd 20%. Buzz (over 8 Hz): lower Kd, then Kp.
    - Robot falls slowly forward/backward: raise Kp by 20%.
    - Robot walks away from its place when you let go: raise "Speed gain".
    - Robot lurches at the start or the stop: lower "Accel boost" or "Acceleration".
    - Robot starts too lazily: raise "Accel boost" (0 - 60 %).
    - Robot slowly turns to one side while driving straight: run "Auto-calibrate motors".
    - Use "Speed limit" under the joystick for gentle driving.
    - Always test near a soft surface and keep a hand ready to catch it.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_system.h>

// ================== PINS ==================
const int SDA_PIN = 16, SCL_PIN = 17;       // I2C of the MPU6500
const int ENA = 25, IN1 = 26, IN2 = 27;     // left motor
const int ENB = 33, IN3 = 32, IN4 = 13;     // right motor
const int ENC_L_A = 34, ENC_L_B = 35;       // left encoder (input-only pins)
const int ENC_R_A = 36, ENC_R_B = 39;       // right encoder (input-only pins: SP and SN)

// ================== WIFI ==================
const char* AP_SSID = "Reg";
const char* AP_PASS = "88888888";           // at least 8 characters

// ================== FIXED PARAMETERS ==================
const int      PWM_FREQ    = 10000;
const int      PWM_RES     = 8;             // duty 0..255
const uint32_t LOOP_US     = 5000;          // 200 Hz control loop
const float    ALPHA       = 0.99f;         // tilt filter while balancing: trust gyro 99%
const float    ALPHA_IDLE  = 0.90f;         // tilt filter while waiting (follows the accelerometer fast)
const float    FALL_DEG    = 35.0f;         // beyond this angle the motors stop
const float    LEAN_RATE   = 20.0f;         // open-loop mode: lean change speed (deg/s)
const float    TURN_RATE   = 600.0f;        // turn feed-forward change speed (PWM/s)
const float    TURN_ACC    = 1.5f;          // turn speed target change (m/s^2)
const float    TURN_KP     = 150.0f;        // PWM per (m/s) of wheel speed difference error
const float    TURN_KI     = 500.0f;        // PWM per (m/s x s): removes the steady pull to one side
const float    TURN_FB_MAX = 80.0f;         // limit of the turn correction (PWM)
const uint32_t MOVE_TIMEOUT_MS = 400;       // no command from the page for this long -> target speed 0
const float    I_LIMIT     = 80.0f;         // limit of the angle integral term (PWM units)
const float    DEAD_T      = 15.0f;         // smooth dead-zone compensation below this PWM
#ifndef ENC_WIN
#define ENC_WIN 6
#endif
const uint32_t ENC_WINDOW  = ENC_WIN;       // speed = counts over the last 6 loops (30 ms): less noise
const int      TEST_PWM    = 120;           // raw PWM used by "Test motors" / "Auto-calibrate motors"
uint8_t        MPU_ADDR    = 0x68;          // auto-detected: 0x68 (AD0 = GND) or 0x69 (AD0 = 3V3)

// ================== SETTINGS (editable on the web page) ==================
volatile float Kp = 20.0f, Ki = 0.0f, Kd = 0.8f;   // angle PID (PWM per degree, per deg/s)
volatile float trimDeg = 0.0f;              // balance point offset (degrees)
volatile int   minPwm = 35;                 // PWM needed to start the motors turning
volatile int   maxPwm = 200;                // use ~190 with a 4-cell (about 16 V) pack
volatile int   axleAxis = 0;                // MPU axis parallel to the wheel axle: 0=X 1=Y 2=Z
volatile int   motorDir = 1;                // 1 or -1
volatile bool  invLeft = false, invRight = false;
volatile float recoverDeg = 3.0f;           // restart balancing when lifted within this angle of upright
volatile float turnPwm = 40.0f;             // turn feed-forward (PWM difference at full stick)
volatile bool  fwdInv = false;              // swap forward/backward
volatile bool  turnInv = false;             // swap left/right turning
volatile float driveLean = 1.5f;            // open-loop mode only (no encoders): lean at full stick (degrees)
volatile bool  useEnc = false;              // use encoders for speed control (set automatically by "Test motors")
volatile float wheelDiam = 65.0f;           // wheel diameter (mm)
volatile float encCpr = 1320.0f;            // encoder counts per wheel revolution (4 x 11 x 30)
volatile bool  encInvL = false, encInvR = false;
volatile float maxSpeed = 0.35f;            // top speed at full stick (m/s)
volatile float accel = 0.8f;                // target speed change (m/s^2)
volatile float vKp = 26.0f;                 // speed gain: lean degrees per m/s of speed error
volatile float vKi = 2.0f;                  // speed integral: lean degrees per metre of position error
volatile float leanMaxDeg = 8.0f;           // largest lean the speed loop may ask for (degrees)
volatile float turnSpeed = 0.30f;           // wheel speed difference at full stick (m/s)
// motor matching: PWM_motor = (minPwm + startOffset) + power%/100 * u   (see header)
volatile float gainL = 100.0f, gainR = 95.0f;    // power % of each motor (lower the faster one)
volatile int   minOffL = 0, minOffR = 0;         // start offset (PWM) of each motor
volatile float accelFF = 10.0f;             // accel boost: extra lean while the target speed changes (% of the physical value)
// angle controller: 0 = PID, 1 = fuzzy PD (rule table FZ_RULES)
volatile int   ctlMode = 0;
volatile float fuzKe = 4.0f;                // fuzzy: error range (deg)
volatile float fuzKde = 70.0f;              // fuzzy: tilt rate range (deg/s)
volatile float fuzKu = 280.0f;              // fuzzy: output range (PWM units before the dead zone is added)
volatile float fzE = 0, fzD = 0, fzU = 0;   // last normalized error / rate / output (shown on the page)

// ================== STATE ==================
enum { ST_NOCAL = 0, ST_CALIBRATING, ST_STANDBY, ST_WAITING, ST_BALANCING, ST_TEST, ST_AXISERR };

WebServer   server(80);
Preferences prefs;

volatile int   state = ST_NOCAL;
volatile bool  armed = false;
volatile bool  calibrated = false;
volatile bool  calibRequest = false, testRequest = false;
volatile bool  calibActive = false, testActive = false;
volatile float angleDeg = 0;
volatile int   outCmd = 0;
volatile float moveFwd = 0, moveTurn = 0;   // joystick from the page (-1..1)
volatile uint32_t moveStamp = 0;            // time of the last joystick message

// encoders
volatile int32_t  encCntL = 0, encCntR = 0;
volatile uint32_t encEdgesL = 0, encEdgesR = 0;
volatile uint8_t  encPrevL = 0, encPrevR = 0;
volatile int   encState = 0;                // 0 = not tested, 1 = OK, 2 = no signal at the last test
volatile bool  encFault = false;            // encoder stopped working while balancing
volatile bool  encDisabled = false;         // pins look noisy/unconnected: interrupts switched off
volatile float vL = 0, vR = 0;              // wheel speeds (m/s, positive = wheel forward)
volatile float vTarget = 0;                 // ramped target speed (m/s) for the page
volatile bool  encActive = false;           // speed loop is really being used right now
volatile bool  testMatchReq = false, testMatch = false;   // "Auto-match motors" requested / running
volatile int32_t testDL = 0, testDR = 0;    // encoder counts of the last test (absolute values)
volatile float startL = 0, startR = 0;      // start PWM of each motor measured by "Auto-calibrate motors" (0 = not measured)
volatile float oscHz = 0, oscAmp = 0;       // shake meter: frequency (Hz) and size (deg, peak to peak) of the angle error

bool  mpuOk = false;
float acc[3], rawG[3], gyr[3], tempC = 0;
uint8_t whoAmI = 0;                         // chip id: 0x68 = MPU6050, 0x70 = MPU6500, 0x71 = MPU9250
float gBias[3] = {0, 0, 0};
float upVec[3] = {0, 0, 1}, fwdVec[3] = {0, 1, 0};
int   calAxis = 0;
float angle = 0, iTerm = 0;
bool  fallen = true;
uint32_t lastUs = 0;

// controller memory
float vTnow = 0, vInt = 0, leanOL = 0, turnNow = 0, dvTnow = 0, turnInt = 0;
float oscMin = 1e9f, oscMax = -1e9f; int oscCross = 0, oscSign = 0; uint32_t oscT0 = 0;
uint32_t stuckSince = 0;

// encoder speed history
int32_t  ringL[16], ringR[16];
uint32_t ringT[16];
uint8_t  ringI = 0;
uint32_t lastEdgesL = 0, lastEdgesR = 0;

// calibration accumulators
double   sumA[3], sumG[3];
int      calibN = 0;
uint32_t calibEnd = 0, testStart = 0;

// motor test memory
bool    testMark0 = false, testMark1 = false;
int32_t tL0 = 0, tR0 = 0;

// ================== WEB PAGE ==================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>Balance Robot</title>
<style>
:root{color-scheme:dark;--bg:#0a0a0a;--card:#151515;--tx:#f2f2f2;--mut:#a3a3a3;--ln:#2e2e2e;--y:#ffc400;--ok:#4ade80;--bad:#ff5a4d}
*{box-sizing:border-box}
body{margin:0;padding:14px;background:var(--bg);color:var(--tx);font:15px/1.4 system-ui,-apple-system,"Segoe UI",sans-serif}
.wrap{max-width:720px;margin:0 auto;display:grid;gap:12px}
.card{background:var(--card);border:1px solid var(--ln);border-radius:12px;padding:14px}
.top{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;border-left:6px solid var(--y)}
.stripe{height:8px;border-radius:4px;background:repeating-linear-gradient(-45deg,var(--y) 0 12px,var(--bg) 12px 24px)}
h1{font-size:18px;margin:0;color:var(--y);letter-spacing:.5px}
h2{font-size:15px;margin:0 0 10px;color:var(--y)}
#st{font-size:13px;color:var(--mut)}
#st.ok{color:var(--ok)}
#st.bad{color:var(--bad)}
.lbl{color:var(--mut);font-size:13px}
.hint{color:var(--mut);font-size:12px;margin-top:8px}
.two{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-bottom:10px}
.big{font-size:34px;font-weight:600;font-variant-numeric:tabular-nums;color:var(--y)}
.big.w{color:var(--tx)}
.btns{display:flex;gap:8px;flex-wrap:wrap}
button{font:inherit;padding:10px 14px;border-radius:8px;border:1px solid var(--y);background:var(--card);color:var(--y);cursor:pointer}
button:active{background:var(--y);color:#000}
#arm{flex:1 1 100%;font-size:18px;padding:14px;font-weight:700}
#arm.go{background:var(--y);border-color:var(--y);color:#000}
#arm.stop{background:rgba(255,90,77,.15);border-color:var(--bad);color:var(--bad)}
#arm:active{opacity:.7}
.leg{display:flex;gap:14px;font-size:13px;margin-bottom:6px;flex-wrap:wrap}
#ch{width:100%;height:160px;display:block}
.form{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:12px}
.sec{grid-column:1/-1;color:var(--y);font-size:13px;margin-top:4px;border-bottom:1px solid var(--ln);padding-bottom:3px}
label{display:grid;gap:4px;font-size:13px;color:var(--mut)}
input,select{font:inherit;width:100%;padding:8px;border-radius:8px;border:1px solid #3a3a3a;background:var(--bg);color:var(--tx)}
input:focus,select:focus{outline:none;border-color:var(--y)}
label.chk{display:flex;align-items:center;gap:8px;color:var(--tx)}
label.chk input{width:auto;accent-color:var(--y)}
input[type=range]{padding:0;accent-color:var(--y)}
.row{display:grid;grid-template-columns:84px 64px 36px 1fr;align-items:center;gap:8px;padding:5px 0}
.row .v{text-align:right;font-weight:600;font-variant-numeric:tabular-nums}
.row .u{color:var(--mut);font-size:12px}
.track{position:relative;height:8px;border-radius:4px;background:var(--ln)}
.track i{position:absolute;top:0;height:100%;border-radius:4px;background:var(--y)}
.track:after{content:"";position:absolute;left:50%;top:-2px;width:1px;height:12px;background:var(--mut)}
.pad{display:grid;gap:10px;justify-items:center}
.stick{position:relative;width:min(72vw,250px);aspect-ratio:1/1;border-radius:50%;border:2px solid var(--y);background:radial-gradient(circle at center,#1f1f1f 0,#101010 72%);touch-action:none;-webkit-user-select:none;user-select:none;-webkit-touch-callout:none}
.stick:before,.stick:after{content:"";position:absolute;background:var(--ln)}
.stick:before{left:50%;top:7%;bottom:7%;width:1px}
.stick:after{top:50%;left:7%;right:7%;height:1px}
.knob{position:absolute;z-index:2;left:33%;top:33%;width:34%;height:34%;border-radius:50%;background:var(--y);box-shadow:0 0 0 5px rgba(255,196,0,.22);pointer-events:none}
.stick.off{opacity:.45}
.sp{width:100%;max-width:320px;display:grid;gap:4px}
</style>
</head>
<body>
<div class="wrap">
  <div class="card top">
    <h1>Balance Robot</h1>
    <span id="st">Connecting...</span>
  </div>
  <div class="stripe"></div>

  <div class="card">
    <div class="btns">
      <button id="arm" class="go">START balancing</button>
      <button id="cal">Calibrate</button>
      <button id="tst">Test motors</button>
    </div>
    <div class="hint">Calibrate: hold the robot upright at its balance point, perfectly still, for 2 seconds. Test motors: lift the robot so the wheels are in the air (it also checks the encoders).</div>
  </div>

  <div class="card">
    <h2>Drive</h2>
    <div class="pad">
      <div class="stick off" id="stick"><div class="knob" id="knob"></div></div>
      <div class="sp">
        <label>Speed limit: <b id="splab">60%</b></label>
        <input id="splim" type="range" min="20" max="100" value="60">
      </div>
      <div class="lbl" id="padinfo">Push the stick up = forward, sideways = turn.</div>
    </div>
    <div class="hint" style="text-align:center">Works only while balancing. Also: arrow keys / WASD, or a connected gamepad (left stick = drive, right stick = turn).</div>
  </div>

  <div class="card">
    <div class="two">
      <div><div class="lbl">Tilt angle</div><div class="big" id="ang">0.0°</div></div>
      <div><div class="lbl">Speed (cm/s)</div><div class="big w" id="spd">0</div></div>
    </div>
    <div class="leg">
      <span style="color:var(--y)">● Angle (±15°)</span>
      <span>● Speed (±60 cm/s)</span>
      <span style="color:var(--mut)">┅ Target speed</span>
    </div>
    <canvas id="ch"></canvas>
    <div class="lbl" style="margin-top:6px">Motor output (PWM): <b id="out">0</b></div>
    <div class="lbl" style="margin-top:4px">Shake meter: <b id="shake">-</b></div>
    <div class="lbl" style="margin-top:4px">Controller: <b id="fz">PID</b></div>
  </div>

  <div class="card">
    <h2>Settings</h2>
    <div class="form">
      <div class="sec">Balance (PID gains, used when Controller = PID)</div>
      <label>Kp<input id="kp" type="number" step="any"></label>
      <label>Kd<input id="kd" type="number" step="any"></label>
      <label>Ki<input id="ki" type="number" step="any"></label>
      <label>Trim (degrees)<input id="trim" type="number" step="any"></label>
      <label>Min PWM<input id="minp" type="number" step="1"></label>
      <label>Max PWM<input id="maxp" type="number" step="1"></label>
      <label>Recover angle (degrees)<input id="recov" type="number" step="any"></label>
      <label>Wheel axle axis
        <select id="axle"><option value="0">X</option><option value="1">Y</option><option value="2">Z</option></select>
      </label>
      <label>Motor direction
        <select id="dir"><option value="1">Normal</option><option value="-1">Reverse</option></select>
      </label>
      <label class="chk"><input id="invl" type="checkbox"> Invert left motor</label>
      <label class="chk"><input id="invr" type="checkbox"> Invert right motor</label>

      <div class="sec">Angle controller</div>
      <label>Controller
        <select id="ctl"><option value="0">PID (Kp, Kd, Ki)</option><option value="1">Fuzzy (49 rules)</option></select>
      </label>
      <label>Fuzzy error range (deg)<input id="fke" type="number" step="any"></label>
      <label>Fuzzy rate range (deg/s)<input id="fkd" type="number" step="any"></label>
      <label>Fuzzy output range (PWM)<input id="fku" type="number" step="any"></label>

      <div class="sec">Driving</div>
      <label>Max speed (cm/s)<input id="vmax" type="number" step="any"></label>
      <label>Acceleration (cm/s²)<input id="acc" type="number" step="any"></label>
      <label>Accel boost (%)<input id="aff" type="number" step="any"></label>
      <label>Speed gain (deg per m/s)<input id="kv" type="number" step="any"></label>
      <label>Speed integral (deg per m)<input id="kvi" type="number" step="any"></label>
      <label>Max lean (degrees)<input id="lmax" type="number" step="any"></label>
      <label>Turn speed (cm/s)<input id="tspd" type="number" step="any"></label>
      <label>Turn feed-forward (PWM)<input id="turn" type="number" step="any"></label>
      <label>Lean without encoders (deg)<input id="lean" type="number" step="any"></label>
      <label class="chk"><input id="fwdi" type="checkbox"> Reverse forward/back</label>
      <label class="chk"><input id="turni" type="checkbox"> Swap left/right turn</label>

      <div class="sec">Encoders</div>
      <label class="chk"><input id="useenc" type="checkbox"> Use encoders (speed control)</label>
      <label>Wheel diameter (mm)<input id="wdia" type="number" step="any"></label>
      <label>Counts per wheel turn<input id="cpr" type="number" step="any"></label>
      <label class="chk"><input id="einvl" type="checkbox"> Invert left encoder</label>
      <label class="chk"><input id="einvr" type="checkbox"> Invert right encoder</label>

      <div class="sec">Motor matching (same PWM, different speed)</div>
      <label>Left motor power (%)<input id="gl" type="number" step="any"></label>
      <label>Right motor power (%)<input id="gr" type="number" step="any"></label>
      <label>Left start offset (PWM)<input id="mol" type="number" step="1"></label>
      <label>Right start offset (PWM)<input id="mor" type="number" step="1"></label>
    </div>
    <div class="btns">
      <button id="apply">Apply</button>
      <button id="save">Save</button>
      <span id="msg" class="lbl" style="align-self:center"></span>
    </div>
    <div class="hint">Changing the axle axis needs a new calibration. Encoder direction is set by "Test motors".</div>
  </div>

  <div class="card">
    <h2>Encoders</h2>
    <div class="two" style="margin-bottom:6px">
      <div><div class="lbl">Left: counts / speed</div><b id="cl">0</b> / <b id="sl">0</b> cm/s</div>
      <div><div class="lbl">Right: counts / speed</div><b id="cr">0</b> / <b id="sr">0</b> cm/s</div>
    </div>
    <div class="lbl">Status: <b id="encst">not tested</b></div>
    <div class="hint">Turn a wheel by hand: its count must change (about 1320 per full turn). If not, check the encoder wires.</div>
    <div class="btns" style="margin-top:10px"><button id="match">Auto-calibrate motors</button></div>
    <div class="lbl" style="margin-top:8px">Start PWM found: left <b id="stl">-</b> / right <b id="str">-</b></div>
    <div class="lbl" style="margin-top:8px">Last test (same PWM): left <b id="tl">-</b> / right <b id="tr">-</b> counts &rarr; <b id="tratio">-</b></div>
    <div class="hint"><b>Wheels in the air!</b> "Auto-calibrate motors" (about 10 s) raises the PWM slowly on each motor until its encoder moves, then runs both at the same PWM. It sets Min PWM, the two start offsets and the two power % itself. Then "Test motors" shows the result: R/L should be close to 1.00.<br>
    Formula: PWM of a motor = (min PWM + start offset) + power% &times; controller output.<br>
    By hand: new power% of the faster motor = old power% &times; (slower speed &divide; faster speed). Example: left 1000 counts, right 900 &rarr; left power = 90%.</div>
  </div>

  <div class="card">
    <h2><span id="chip">MPU</span> raw data</h2>
    <div id="rows"></div>
    <div class="lbl" style="margin-top:6px">Chip temperature: <span id="temp">--</span></div>
  </div>
</div>

<script>
var $ = function(i){ return document.getElementById(i); };
var ST = ['Not calibrated', 'Calibrating... hold still', 'Standby (motors off)',
          'Armed: lift the robot upright to start', 'Balancing', 'Testing motors',
          'Calibration error: wrong wheel axle axis'];
var ENCST = ['not tested', 'OK', 'no signal at last test'];
var F = [
  ['ax','Accel X','g',2,2], ['ay','Accel Y','g',2,2], ['az','Accel Z','g',2,2],
  ['gx','Gyro X','°/s',500,1], ['gy','Gyro Y','°/s',500,1], ['gz','Gyro Z','°/s',500,1]
];
var NUM = ['kp','ki','kd','trim','minp','maxp','recov','vmax','acc','kv','kvi','lmax','tspd','turn','lean','wdia','cpr','gl','gr','mol','mor','aff','fke','fkd','fku'];
var SEL = ['axle','dir','ctl'];
var CHK = ['invl','invr','fwdi','turni','useenc','einvl','einvr'];
var N = 150, hist = [], busy = false, armedNow = false, msgTimer = null, lastOk = 0, prevSt = -1;

var FL = ['NB','NM','NS','ZE','PS','PM','PB'];
function fzSets(x){                          // which two fuzzy sets are active, and how strongly
  x = Math.max(-1, Math.min(1, x));
  var p = (x + 1) * 3, i = Math.min(5, Math.floor(p)), f = p - i, a = [];
  if (1 - f > 0.005) a.push(FL[i] + ' ' + Math.round((1 - f) * 100) + '%');
  if (f > 0.005) a.push(FL[i + 1] + ' ' + Math.round(f * 100) + '%');
  return a.join(' + ');
}

function shakeText(d){                       // reads the shake meter of the ESP32 (angle error, last second)
  if (d.st !== 4) return {t: '-', c: ''};
  var s = d.osf.toFixed(1) + ' Hz, ' + d.osa.toFixed(1) + '° - ';
  if (d.osa < 1.5) return {t: s + 'stable', c: 'var(--ok)'};
  var tip;
  if (d.osf >= 8) tip = 'buzzing: lower Kd by 20%, then Kp by 15%';
  else if (d.osf >= 3.5) tip = 'fast shake: lower Kp by 15% or raise Kd by 20%';
  else if (d.osf >= 0.8) tip = 'slow sway: lower Speed gain by 20%';
  else tip = 'slow wander: raise Speed gain by 15% or Kp by 15%';
  return {t: s + tip, c: 'var(--bad)'};
}

F.forEach(function(f){
  var d = document.createElement('div');
  d.className = 'row';
  d.innerHTML = '<span>' + f[1] + '</span><span class="v" id="v_' + f[0] + '">0</span>' +
                '<span class="u">' + f[2] + '</span><div class="track"><i id="b_' + f[0] + '"></i></div>';
  $('rows').appendChild(d);
});

function msg(t){
  $('msg').textContent = t;
  clearTimeout(msgTimer);
  msgTimer = setTimeout(function(){ $('msg').textContent = ''; }, 4000);
}
function status(t, cls){ $('st').textContent = t; $('st').className = cls; }

/* ---------- chart ---------- */
function line(key, color, scale, w, h, dash){
  var x = $('ch').getContext('2d');
  x.strokeStyle = color; x.lineWidth = 2; x.beginPath();
  x.setLineDash(dash || []);
  for (var i = 0; i < hist.length; i++){
    var v = Math.max(-1, Math.min(1, hist[i][key] / scale));
    var px = i / (N - 1) * w, py = h / 2 - v * (h / 2 - 4);
    if (i === 0) x.moveTo(px, py); else x.lineTo(px, py);
  }
  x.stroke();
  x.setLineDash([]);
}
function draw(){
  var c = $('ch'), r = window.devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight;
  if (c.width !== Math.round(w * r)){ c.width = Math.round(w * r); c.height = Math.round(h * r); }
  var x = c.getContext('2d');
  x.setTransform(r, 0, 0, r, 0, 0);
  x.clearRect(0, 0, w, h);
  var cs = getComputedStyle(document.documentElement);
  x.strokeStyle = cs.getPropertyValue('--ln'); x.lineWidth = 1;
  [-1, -0.5, 0, 0.5, 1].forEach(function(a){
    var y = h / 2 - a * (h / 2 - 4);
    x.beginPath(); x.moveTo(0, y); x.lineTo(w, y); x.stroke();
  });
  line('t', cs.getPropertyValue('--mut'), 60, w, h, [5, 4]);
  line('s', cs.getPropertyValue('--tx'), 60, w, h);
  line('a', cs.getPropertyValue('--y'), 15, w, h);
}

/* ---------- telemetry ---------- */
function upd(d){
  F.forEach(function(f){
    var v = d[f[0]];
    $('v_' + f[0]).textContent = v.toFixed(f[4]);
    var w = Math.min(Math.abs(v) / f[3], 1) * 50, b = $('b_' + f[0]);
    b.style.width = w + '%';
    b.style.left = (v >= 0 ? 50 : 50 - w) + '%';
  });
  $('ang').textContent = d.ang.toFixed(1) + '°';
  $('spd').textContent = d.spd.toFixed(0);
  $('out').textContent = d.out;
  $('temp').textContent = d.t.toFixed(1) + ' °C';
  $('chip').textContent = d.chip;
  $('cl').textContent = d.cl;  $('cr').textContent = d.cr;
  $('sl').textContent = d.spl.toFixed(0);  $('sr').textContent = d.spr.toFixed(0);
  $('encst').textContent = ENCST[d.enc] + (d.ef ? ' - FAULT while balancing' : '');
  $('tl').textContent = d.tl > 0 ? d.tl : '-';
  $('tr').textContent = d.tr > 0 ? d.tr : '-';
  $('tratio').textContent = (d.tl > 0 && d.tr > 0) ? 'R/L = ' + (d.tr / d.tl).toFixed(2) : '-';
  $('stl').textContent = d.stl > 0 ? d.stl : '-';
  $('str').textContent = d.str > 0 ? d.str : '-';
  if (prevSt === 5 && d.st !== 5) loadCfg();          // a test just ended: show the values it has set
  prevSt = d.st;
  $('fz').textContent = (d.ctl === 1 && d.st === 4)
    ? 'Fuzzy | error: ' + fzSets(d.fe) + ' | rate: ' + fzSets(d.fd) + ' | output ' + Math.round(d.fu * 100) + '%'
    : (d.ctl === 1 ? 'Fuzzy (waiting for balancing)' : 'PID');
  var sk = shakeText(d);
  $('shake').textContent = sk.t; $('shake').style.color = sk.c;
  armedNow = !!d.armed;
  $('arm').textContent = armedNow ? 'STOP motors' : 'START balancing';
  $('arm').className = armedNow ? 'stop' : 'go';
  $('stick').className = (d.st === 4) ? 'stick' : 'stick off';
  hist.push({a: d.ang, s: d.spd, t: d.tgt});
  if (hist.length > N) hist.shift();
  draw();
}

/* ---------- drive input: stick + keyboard + gamepad ---------- */
var jx = 0, jy = 0;                 // touch / mouse stick (-1..1)
var kk = {u: 0, d: 0, l: 0, r: 0};  // keyboard
var stick = $('stick'), knob = $('knob'), dragging = false, dragId = null, padName = '';

function setStick(e){
  var r = stick.getBoundingClientRect(), R = r.width / 2, lim = R - knob.offsetWidth / 2;
  var dx = e.clientX - (r.left + R), dy = e.clientY - (r.top + R), d = Math.sqrt(dx * dx + dy * dy);
  if (d > lim){ dx *= lim / d; dy *= lim / d; }
  knob.style.transform = 'translate(' + dx + 'px,' + dy + 'px)';
  jx = dx / lim; jy = -dy / lim;
}
function endStick(){
  if (!dragging) return;
  dragging = false; jx = 0; jy = 0;
  knob.style.transform = 'translate(0px,0px)';
}
stick.addEventListener('pointerdown', function(e){
  e.preventDefault(); dragging = true; dragId = e.pointerId;
  try { stick.setPointerCapture(e.pointerId); } catch (x) {}
  setStick(e);
});
stick.addEventListener('pointermove', function(e){ if (dragging && e.pointerId === dragId) setStick(e); });
['pointerup', 'pointercancel', 'lostpointercapture'].forEach(function(ev){ stick.addEventListener(ev, endStick); });
stick.addEventListener('contextmenu', function(e){ e.preventDefault(); });

var KM = {ArrowUp: 'u', w: 'u', W: 'u', ArrowDown: 'd', s: 'd', S: 'd',
          ArrowLeft: 'l', a: 'l', A: 'l', ArrowRight: 'r', d: 'r', D: 'r'};
function typing(){ return /INPUT|SELECT/.test(document.activeElement.tagName); }
document.addEventListener('keydown', function(e){
  var k = KM[e.key]; if (!k || typing()) return;
  e.preventDefault(); kk[k] = 1;
});
document.addEventListener('keyup', function(e){ var k = KM[e.key]; if (k) kk[k] = 0; });
window.addEventListener('blur', function(){ kk = {u: 0, d: 0, l: 0, r: 0}; endStick(); });

function readPad(){
  var out = {x: 0, y: 0};
  var list = navigator.getGamepads ? navigator.getGamepads() : [];
  var name = '';
  for (var i = 0; i < list.length; i++){
    var g = list[i];
    if (!g || !g.connected) continue;
    name = g.id.slice(0, 28);
    var ay = -(g.axes[1] || 0), ax = g.axes[0] || 0, rx = g.axes[2] || 0;
    if (Math.abs(rx) > Math.abs(ax)) ax = rx;
    if (g.buttons[12] && g.buttons[12].pressed) ay = 1;
    if (g.buttons[13] && g.buttons[13].pressed) ay = -1;
    if (g.buttons[14] && g.buttons[14].pressed) ax = -1;
    if (g.buttons[15] && g.buttons[15].pressed) ax = 1;
    out.x = ax; out.y = ay;
    break;
  }
  if (name !== padName){
    padName = name;
    $('padinfo').textContent = name ? 'Gamepad: ' + name : 'Push the stick up = forward, sideways = turn.';
  }
  return out;
}

function shape(v){                  // dead zone + soft curve for fine control near the centre
  var a = Math.abs(v), s = v < 0 ? -1 : 1;
  if (a < 0.08) return 0;
  a = Math.min((a - 0.08) / 0.92, 1);
  return s * (0.5 * a + 0.5 * a * a);
}
function drive(){
  var p = readPad();
  var x = Math.max(-1, Math.min(1, jx + kk.r - kk.l + p.x));
  var y = Math.max(-1, Math.min(1, jy + kk.u - kk.d + p.y));
  var lim = $('splim').value / 100;
  return {x: shape(x) * (0.5 + 0.5 * lim), y: shape(y) * lim};
}
$('splim').oninput = function(){ $('splab').textContent = $('splim').value + '%'; };

/* ---------- main loop: send stick + read telemetry (20 times a second) ---------- */
async function tick(){
  if (busy) return;
  busy = true;
  try {
    var m = drive();
    var r = await fetch('/data?x=' + m.x.toFixed(2) + '&y=' + m.y.toFixed(2), {cache: 'no-store'});
    var d = await r.json();
    lastOk = Date.now();
    if (d.ok){
      upd(d);
      var t = ST[d.st] || '', cls = '';
      if (d.st === 4){
        if (d.eo){ t = 'Balancing - encoder speed control'; cls = 'ok'; }
        else if (d.ef){ t = 'Balancing - ENCODER FAULT: speed not controlled'; cls = 'bad'; }
        else { t = 'Balancing - no encoder speed control'; cls = 'ok'; }
      } else if (d.st === 6) cls = 'bad';
      status(t, cls);
    } else {
      status('MPU sensor not found. The code reads SDA=P' + d.sda + ' and SCL=P' + d.scl + ' - these must match your wires. Also check VCC (3V3) and GND.', 'bad');
    }
  } catch (e) {
    status('Lost connection to the ESP32 (robot stops driving)', 'bad');
  }
  busy = false;
}

/* ---------- settings ---------- */
function fill(c){
  NUM.forEach(function(k){ $(k).value = c[k]; });
  SEL.forEach(function(k){ $(k).value = c[k]; });
  CHK.forEach(function(k){ $(k).checked = !!c[k]; });
}
async function loadCfg(){
  try { fill(await (await fetch('/cfg', {cache: 'no-store'})).json()); } catch (e) {}
}
$('apply').onclick = async function(){
  var p = NUM.concat(SEL).filter(function(k){ return $(k).value !== ''; })
    .map(function(k){ return k + '=' + encodeURIComponent($(k).value); });
  CHK.forEach(function(k){ p.push(k + '=' + ($(k).checked ? 1 : 0)); });
  try { fill(await (await fetch('/set?' + p.join('&'))).json()); msg('Applied'); }
  catch (e) { msg('Could not apply'); }
};
$('save').onclick = async function(){
  try { var r = await fetch('/save'); msg(r.ok ? 'Saved' : 'Stop the motors before saving'); }
  catch (e) { msg('Could not save'); }
};
$('arm').onclick = async function(){
  try { await fetch('/arm?on=' + (armedNow ? 0 : 1)); } catch (e) {}
};
$('cal').onclick = async function(){
  try { await fetch('/calib'); msg('Calibrating...'); } catch (e) {}
};
$('tst').onclick = async function(){
  try {
    await fetch('/test'); msg('Testing: forward, stop, reverse (5 s)');
  } catch (e) {}
};

$('match').onclick = async function(){
  try {
    await fetch('/test?match=1'); msg('Auto-calibrating (about 10 s): wheels must be in the air');
  } catch (e) {}
};

window.addEventListener('resize', draw);
loadCfg();
setInterval(tick, 50);
</script>
</body>
</html>
)rawliteral";

// ================== PWM (works on ESP32 core 2.x and 3.x) ==================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  void pwmSetup(int pin, int ch) { ledcAttach(pin, PWM_FREQ, PWM_RES); }
  void pwmOut(int pin, int ch, int duty) { ledcWrite(pin, duty); }
#else
  void pwmSetup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_RES); ledcAttachPin(pin, ch); }
  void pwmOut(int pin, int ch, int duty) { ledcWrite(ch, duty); }
#endif

// ================== L298N MOTOR DRIVER ==================
void setMotor(int en, int ch, int inA, int inB, int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(inA, speed > 0 ? HIGH : LOW);
  digitalWrite(inB, speed < 0 ? HIGH : LOW);
  pwmOut(en, ch, abs(speed));
}

// positive = wheel turns forward, negative = backward (after the invert flags)
void driveMotors(int left, int right) {
  if (invLeft)  left  = -left;
  if (invRight) right = -right;
  setMotor(ENA, 0, IN1, IN2, left);
  setMotor(ENB, 1, IN3, IN4, right);
}

void stopMotors() {
  driveMotors(0, 0);
  outCmd = 0;
}

// ================== ENCODERS ==================
// 4x quadrature decoding on both edges of both channels.
static const int8_t ENC_TAB[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR isrEncL() {
  uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  encCntL += ENC_TAB[(encPrevL << 2) | s];
  encPrevL = s;
  encEdgesL++;
}

void IRAM_ATTR isrEncR() {
  uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  encCntR += ENC_TAB[(encPrevR << 2) | s];
  encPrevR = s;
  encEdgesR++;
}

void encoderInit() {
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  encPrevL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  encPrevR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrEncR, CHANGE);
}

void encoderOff() {
  detachInterrupt(digitalPinToInterrupt(ENC_L_A));
  detachInterrupt(digitalPinToInterrupt(ENC_L_B));
  detachInterrupt(digitalPinToInterrupt(ENC_R_A));
  detachInterrupt(digitalPinToInterrupt(ENC_R_B));
}

// wheel speeds (m/s, positive = wheel forward) from the counts of the last 30 ms
void updateEncoders(uint32_t nowUs) {
  // unconnected input pins can pick up noise: far too many edges -> switch the interrupts off
  uint32_t eL = encEdgesL, eR = encEdgesR;
  if (!encDisabled && (eL - lastEdgesL > 600 || eR - lastEdgesR > 600)) {
    encDisabled = true;
    encoderOff();
    useEnc = false;
    Serial.println("Encoder inputs look noisy/unconnected: encoders disabled");
  }
  lastEdgesL = eL; lastEdgesR = eR;

  ringI = (ringI + 1) & 15;
  ringL[ringI] = encCntL;
  ringR[ringI] = encCntR;
  ringT[ringI] = nowUs;
  uint8_t o = (ringI + 16 - ENC_WINDOW) & 15;
  float w = (uint32_t)(nowUs - ringT[o]) * 1e-6f;
  if (w < 0.005f || w > 0.2f) return;
  float cpr = encCpr; if (cpr < 1.0f) cpr = 1.0f;
  float k = 3.14159265f * (wheelDiam * 0.001f) / cpr / w;        // metres per second per count
  float rl = (ringL[ringI] - ringL[o]) * k * (encInvL ? -1.0f : 1.0f);
  float rr = (ringR[ringI] - ringR[o]) * k * (encInvR ? -1.0f : 1.0f);
  vL += 0.5f * (rl - vL);
  vR += 0.5f * (rr - vR);
}

// ================== MPU6500 / MPU6050 ==================
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1, (uint8_t)true) != 1) return 0xFF;
  return Wire.read();
}

const char* chipName(uint8_t id) {
  switch (id) {
    case 0x68: return "MPU6050";
    case 0x70: return "MPU6500";
    case 0x71: return "MPU9250";
    case 0x73: return "MPU9255";
    default:   return "MPU (unknown id)";
  }
}

bool i2cPing(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// prints every I2C address that answers (helps to debug wiring)
void i2cScan() {
  int n = 0;
  Serial.printf("I2C scan on SDA=P%d SCL=P%d:", SDA_PIN, SCL_PIN);
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPing(a)) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.printf("%s\n", n ? "" : " no device found");
}

bool mpuInit() {
  if (i2cPing(0x68))      MPU_ADDR = 0x68;
  else if (i2cPing(0x69)) MPU_ADDR = 0x69;
  else return false;
  writeReg(0x6B, 0x80);  // reset
  delay(100);
  writeReg(0x6B, 0x01);  // wake up, clock from gyro X
  delay(10);
  writeReg(0x1A, 0x02);  // low-pass filter ~92 Hz (less delay than 42 Hz)
  writeReg(0x1B, 0x08);  // gyro +-500 deg/s (65.5 LSB per deg/s)
  writeReg(0x1C, 0x00);  // accel +-2 g (16384 LSB per g)
  whoAmI = readReg(0x75);
  if (whoAmI != 0x68) writeReg(0x1D, 0x03);  // MPU6500/9250 only: accel low-pass filter ~44 Hz
  return true;
}

bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  for (int i = 0; i < 3; i++) {
    acc[i]  = raw[i] / 16384.0f;
    rawG[i] = raw[4 + i] / 65.5f;
    gyr[i]  = rawG[i] - gBias[i];
  }
  if (whoAmI == 0x68) tempC = raw[3] / 340.0f + 36.53f;   // MPU6050
  else                tempC = raw[3] / 333.87f + 21.0f;   // MPU6500 / MPU9250
  return true;
}

float dot3(const float* a, const float* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// ================== CONTROLLER RESET ==================
void resetControl() {
  iTerm = 0; vInt = 0; vTnow = 0; vTarget = 0; leanOL = 0;
  turnNow = 0; dvTnow = 0; turnInt = 0; stuckSince = 0;
  encActive = false;
  oscMin = 1e9f; oscMax = -1e9f; oscCross = 0; oscSign = 0; oscT0 = millis(); oscHz = 0; oscAmp = 0;
}

// shake meter: counts how often the angle error crosses zero (with 0.25 deg hysteresis) once a second
void oscUpdate(float e) {
  if (e > oscMax) oscMax = e;
  if (e < oscMin) oscMin = e;
  if (e > 0.25f && oscSign <= 0)       { if (oscSign < 0) oscCross++; oscSign = 1; }
  else if (e < -0.25f && oscSign >= 0) { if (oscSign > 0) oscCross++; oscSign = -1; }
  uint32_t t = millis() - oscT0;
  if (t >= 1000) {
    oscHz  = oscCross * 0.5f * 1000.0f / (float)t;
    oscAmp = oscMax - oscMin;
    oscMin = 1e9f; oscMax = -1e9f; oscCross = 0; oscT0 = millis();
  }
}

// ================== CALIBRATION (non-blocking, 2 s) ==================
void startCalib() {
  stopMotors();
  armed = false;
  calibrated = false;
  encFault = false;
  for (int i = 0; i < 3; i++) { sumA[i] = 0; sumG[i] = 0; }
  calibN = 0;
  calibEnd = millis() + 2000;
  calibActive = true;
  state = ST_CALIBRATING;
}

void finishCalib() {
  calibActive = false;
  if (calibN < 50) { state = ST_NOCAL; return; }

  float u[3];
  for (int i = 0; i < 3; i++) {
    gBias[i] = (float)(sumG[i] / calibN);
    u[i] = (float)(sumA[i] / calibN);
  }

  int axis = axleAxis;
  float k[3] = {0, 0, 0};
  k[axis] = 1.0f;

  // remove the part of "up" that is parallel to the wheel axle
  float uk = dot3(u, k);
  for (int i = 0; i < 3; i++) u[i] -= uk * k[i];
  float len = sqrtf(dot3(u, u));
  if (len < 0.5f) {              // gravity is along the axle axis: wrong axis chosen
    state = ST_AXISERR;
    return;
  }
  for (int i = 0; i < 3; i++) upVec[i] = u[i] / len;

  // forward = up x k
  fwdVec[0] = upVec[1] * k[2] - upVec[2] * k[1];
  fwdVec[1] = upVec[2] * k[0] - upVec[0] * k[2];
  fwdVec[2] = upVec[0] * k[1] - upVec[1] * k[0];

  calAxis = axis;
  angle = 0;
  resetControl();
  fallen = true;
  calibrated = true;
  state = ST_STANDBY;
  Serial.printf("Calibrated. up=(%.2f, %.2f, %.2f) axis=%d\n", upVec[0], upVec[1], upVec[2], axis);
}

// ================== MOTOR MATCHING ==================
float motorMin(int off) {                   // dead-zone PWM of one motor
  return constrain((float)minPwm + (float)off, 0.0f, 150.0f);
}

// raw PWM command -> the PWM this motor needs so that both motors give the same speed
int matchedPwm(int c, int off, float gain) {
  if (c == 0) return 0;
  float u = fabsf((float)c) - (float)minPwm;
  if (u < 0) u = 0;
  int p = (int)(motorMin(off) + gain * 0.01f * u + 0.5f);
  p = constrain(p, 0, 255);
  return (c < 0) ? -p : p;
}

// ================== AUTO-CALIBRATE MOTORS (wheels in the air, about 10 s) ==================
// 1) left motor alone: PWM is raised slowly until its encoder moves = start PWM of that motor
// 2) the same for the right motor
// 3) both motors at TEST_PWM: the speed of each gives its power %
// Result: minPwm, start offsets and power % of both motors, encoder directions.
int      cmPhase = 0;
uint32_t cmT0 = 0, cmStep = 0;
float    cmPwm = 0;
int32_t  cmBase = 0, cmBaseL = 0, cmBaseR = 0;
bool     cmMark = false;

void cmGo(int ph) { cmPhase = ph; cmT0 = millis(); }

void cmFinish(bool ok) {
  stopMotors();
  if (ok) {
    float dMin = fminf(startL, startR);
    int mp = (int)(dMin + 2.5f);                       // +2 margin: the wheels carry the robot's weight later
    minPwm = constrain(mp, 5, 150);
    minOffL = constrain((int)(startL + 2.5f) - (int)minPwm, -40, 40);
    minOffR = constrain((int)(startR + 2.5f) - (int)minPwm, -40, 40);
    float kL = (float)testDL / fmaxf((float)TEST_PWM - motorMin(minOffL), 20.0f);
    float kR = (float)testDR / fmaxf((float)TEST_PWM - motorMin(minOffR), 20.0f);
    float kMin = fminf(kL, kR);
    gainL = constrain(100.0f * kMin / kL, 50.0f, 100.0f);
    gainR = constrain(100.0f * kMin / kR, 50.0f, 100.0f);
    encState = 1;
    useEnc = true;
    Serial.printf("Auto-calibrate: start PWM left %.0f right %.0f -> minPwm %d, offsets %d/%d, power %.1f%% / %.1f%%\n",
                  (double)startL, (double)startR, (int)minPwm, (int)minOffL, (int)minOffR, (double)gainL, (double)gainR);
  } else {
    encState = 2;
    useEnc = false;
    Serial.println("Auto-calibrate failed: a motor or its encoder did not move");
  }
  testActive = false;
  state = calibrated ? ST_STANDBY : ST_NOCAL;
}

void runAutoCal() {
  uint32_t e = millis() - cmT0;
  switch (cmPhase) {
    case 0:                                            // short pause, motors off
      stopMotors();
      if (e > 300) { cmBase = encCntL; cmPwm = 10; cmStep = millis(); cmGo(1); }
      break;
    case 1: {                                          // left motor alone
      if (millis() - cmStep >= 50) { cmStep = millis(); cmPwm += 1; }
      driveMotors((int)cmPwm, 0);
      int32_t d = encCntL - cmBase;
      if (abs(d) >= 12) { startL = cmPwm; encInvL = (d < 0); stopMotors(); cmGo(2); }
      else if (cmPwm > 140) { cmFinish(false); }
      break; }
    case 2:                                            // let the wheel stop
      stopMotors();
      if (e > 700) { cmBase = encCntR; cmPwm = 10; cmStep = millis(); cmGo(3); }
      break;
    case 3: {                                          // right motor alone
      if (millis() - cmStep >= 50) { cmStep = millis(); cmPwm += 1; }
      driveMotors(0, (int)cmPwm);
      int32_t d = encCntR - cmBase;
      if (abs(d) >= 12) { startR = cmPwm; encInvR = (d < 0); stopMotors(); cmGo(4); }
      else if (cmPwm > 140) { cmFinish(false); }
      break; }
    case 4:
      stopMotors();
      if (e > 700) { cmMark = false; cmGo(5); }
      break;
    case 5:                                            // both motors at the same raw PWM
      driveMotors(TEST_PWM, TEST_PWM);
      if (!cmMark && e >= 500) { cmBaseL = encCntL; cmBaseR = encCntR; cmMark = true; }
      if (e >= 1700) {
        testDL = abs(encCntL - cmBaseL);
        testDR = abs(encCntR - cmBaseR);
        Serial.printf("Auto-calibrate: %ld / %ld counts at PWM %d\n", (long)testDL, (long)testDR, TEST_PWM);
        cmFinish(testDL > 100 && testDR > 100);
      }
      break;
  }
}

// ================== MOTOR + ENCODER TEST (non-blocking, 5 s) ==================
void startTest() {
  if (calibActive) return;
  armed = false;
  encFault = false;
  testMark0 = testMark1 = false;
  testMatch = testMatchReq;                 // true = "Auto-calibrate motors"
  testDL = testDR = 0;
  if (testMatch) { startL = startR = 0; cmMark = false; cmGo(0); }
  testStart = millis();
  testActive = true;
  state = ST_TEST;
}

void runTest() {
  if (testMatch) { runAutoCal(); outCmd = 0; return; }
  uint32_t e = millis() - testStart;
  int c;
  if (e < 2000)      c = TEST_PWM;     // forward
  else if (e < 3000) c = 0;       // stop
  else if (e < 5000) c = -TEST_PWM;    // backward
  else {
    testActive = false;
    stopMotors();
    state = calibrated ? ST_STANDBY : ST_NOCAL;
    return;
  }
  if (!testMark0 && e >= 400)  { tL0 = encCntL; tR0 = encCntR; testMark0 = true; }
  if (!testMark1 && e >= 1900) {
    testMark1 = true;
    int32_t dL = encCntL - tL0, dR = encCntR - tR0;
    Serial.printf("Encoder test: left %ld counts, right %ld counts\n", (long)dL, (long)dR);
    if (!encDisabled && abs(dL) > 100 && abs(dR) > 100) {
      encInvL = (dL < 0);          // forward command must give positive counts
      encInvR = (dR < 0);
      encState = 1;
      useEnc = true;
      testDL = abs(dL);
      testDR = abs(dR);
    } else {
      encState = 2;
      useEnc = false;
    }
  }
  driveMotors(matchedPwm(c, minOffL, gainL), matchedPwm(c, minOffR, gainR));   // shows the matching result
  outCmd = c;
}

// ================== SETTINGS IN FLASH ==================
void loadSettings() {
  prefs.begin("balbot2", false);
  // control gains saved by an older version of this file are ignored (the new defaults are better);
  // the hardware settings (motor directions, axis, ...) are kept
  bool gainsOk = prefs.getInt("ver", 0) >= 3;
  if (gainsOk) {
    Kp       = prefs.getFloat("kp", Kp);
    Ki       = prefs.getFloat("ki", Ki);
    Kd       = prefs.getFloat("kd", Kd);
  }
  trimDeg  = prefs.getFloat("trim", trimDeg);
  minPwm   = prefs.getInt("minp", minPwm);
  maxPwm   = prefs.getInt("maxp", maxPwm);
  axleAxis = prefs.getInt("axle", axleAxis);
  motorDir = prefs.getInt("dir", motorDir);
  invLeft  = prefs.getBool("invl", invLeft);
  invRight = prefs.getBool("invr", invRight);
  recoverDeg = prefs.getFloat("recov", recoverDeg);
  turnPwm    = prefs.getFloat("turn", turnPwm);
  driveLean  = prefs.getFloat("lean", driveLean);
  fwdInv     = prefs.getBool("fwdi", fwdInv);
  turnInv    = prefs.getBool("turni", turnInv);
  useEnc     = prefs.getBool("useenc", useEnc);
  wheelDiam  = prefs.getFloat("wdia", wheelDiam);
  encCpr     = prefs.getFloat("cpr", encCpr);
  encInvL    = prefs.getBool("einvl", encInvL);
  encInvR    = prefs.getBool("einvr", encInvR);
  maxSpeed   = prefs.getFloat("vmax", maxSpeed);
  if (gainsOk) {
    accel      = prefs.getFloat("acc", accel);
    vKp        = prefs.getFloat("kv", vKp);
    vKi        = prefs.getFloat("kvi", vKi);
  }
  leanMaxDeg = prefs.getFloat("lmax", leanMaxDeg);
  turnSpeed  = prefs.getFloat("tspd", turnSpeed);
  accelFF    = prefs.getFloat("aff", accelFF);
  ctlMode    = prefs.getInt("ctl", ctlMode);
  fuzKe      = prefs.getFloat("fke", fuzKe);
  fuzKde     = prefs.getFloat("fkd", fuzKde);
  fuzKu      = prefs.getFloat("fku", fuzKu);
  gainL      = prefs.getFloat("gl", gainL);
  gainR      = prefs.getFloat("gr", gainR);
  minOffL    = prefs.getInt("mol", minOffL);
  minOffR    = prefs.getInt("mor", minOffR);
  prefs.end();
}

void saveSettings() {
  prefs.begin("balbot2", false);
  prefs.putInt("ver", 3);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putFloat("trim", trimDeg);
  prefs.putInt("minp", minPwm);
  prefs.putInt("maxp", maxPwm);
  prefs.putInt("axle", axleAxis);
  prefs.putInt("dir", motorDir);
  prefs.putBool("invl", invLeft);
  prefs.putBool("invr", invRight);
  prefs.putFloat("recov", recoverDeg);
  prefs.putFloat("turn", turnPwm);
  prefs.putFloat("lean", driveLean);
  prefs.putBool("fwdi", fwdInv);
  prefs.putBool("turni", turnInv);
  prefs.putBool("useenc", useEnc);
  prefs.putFloat("wdia", wheelDiam);
  prefs.putFloat("cpr", encCpr);
  prefs.putBool("einvl", encInvL);
  prefs.putBool("einvr", encInvR);
  prefs.putFloat("vmax", maxSpeed);
  prefs.putFloat("acc", accel);
  prefs.putFloat("kv", vKp);
  prefs.putFloat("kvi", vKi);
  prefs.putFloat("lmax", leanMaxDeg);
  prefs.putFloat("tspd", turnSpeed);
  prefs.putFloat("aff", accelFF);
  prefs.putInt("ctl", ctlMode);
  prefs.putFloat("fke", fuzKe);
  prefs.putFloat("fkd", fuzKde);
  prefs.putFloat("fku", fuzKu);
  prefs.putFloat("gl", gainL);
  prefs.putFloat("gr", gainR);
  prefs.putInt("mol", minOffL);
  prefs.putInt("mor", minOffR);
  prefs.end();
}

// ================== WEB HANDLERS (run on core 0) ==================
float argf(const char* name, float cur, float lo, float hi) {
  if (!server.hasArg(name)) return cur;
  float v = server.arg(name).toFloat();
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return v;
}

void sendJson(const char* s) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

void handleRoot() {
  server.send(200, "text/html; charset=utf-8", INDEX_HTML);
}

// Also receives the joystick: /data?x=<turn -1..1>&y=<forward -1..1>
void handleData() {
  if (server.hasArg("x") || server.hasArg("y")) {
    moveFwd  = argf("y", 0, -1, 1);
    moveTurn = argf("x", 0, -1, 1);
    moveStamp = millis();
  }
  float fs = fwdInv ? -1.0f : 1.0f;          // show speeds in the "forward = joystick up" direction
  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"ok\":%d,\"chip\":\"%s\",\"st\":%d,\"armed\":%d,\"ang\":%.2f,\"out\":%d,"
           "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
           "\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f,\"t\":%.1f,\"sda\":%d,\"scl\":%d,"
           "\"spd\":%.1f,\"spl\":%.1f,\"spr\":%.1f,\"tgt\":%.1f,"
           "\"cl\":%ld,\"cr\":%ld,\"enc\":%d,\"eo\":%d,\"ef\":%d,\"tl\":%ld,\"tr\":%ld,\"stl\":%.0f,\"str\":%.0f,\"osf\":%.1f,\"osa\":%.1f,\"ctl\":%d,\"fe\":%.2f,\"fd\":%.2f,\"fu\":%.2f}",
           mpuOk ? 1 : 0, mpuOk ? chipName(whoAmI) : "MPU", (int)state, armed ? 1 : 0, (double)angleDeg, (int)outCmd,
           acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2], tempC, SDA_PIN, SCL_PIN,
           (double)((vL + vR) * 50.0f * fs), (double)(vL * 100.0f * fs), (double)(vR * 100.0f * fs),
           (double)(vTarget * 100.0f * fs),
           (long)encCntL, (long)encCntR, (int)encState, encActive ? 1 : 0, encFault ? 1 : 0,
           (long)testDL, (long)testDR, (double)startL, (double)startR, (double)oscHz, (double)oscAmp,
           (int)ctlMode, (double)fzE, (double)fzD, (double)fzU);
  sendJson(buf);
}

void sendCfg() {
  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,\"trim\":%.2f,"
           "\"minp\":%d,\"maxp\":%d,\"axle\":%d,\"dir\":%d,\"invl\":%d,\"invr\":%d,"
           "\"recov\":%.1f,\"turn\":%.1f,\"lean\":%.2f,\"fwdi\":%d,\"turni\":%d,"
           "\"useenc\":%d,\"wdia\":%.1f,\"cpr\":%.0f,\"einvl\":%d,\"einvr\":%d,"
           "\"vmax\":%.1f,\"acc\":%.1f,\"kv\":%.2f,\"kvi\":%.2f,\"lmax\":%.1f,\"tspd\":%.1f,"
           "\"gl\":%.1f,\"gr\":%.1f,\"mol\":%d,\"mor\":%d,\"aff\":%.0f,\"ctl\":%d,\"fke\":%.2f,\"fkd\":%.1f,\"fku\":%.0f}",
           (double)Kp, (double)Ki, (double)Kd, (double)trimDeg,
           (int)minPwm, (int)maxPwm, (int)axleAxis, (int)motorDir,
           invLeft ? 1 : 0, invRight ? 1 : 0,
           (double)recoverDeg, (double)turnPwm, (double)driveLean, fwdInv ? 1 : 0, turnInv ? 1 : 0,
           useEnc ? 1 : 0, (double)wheelDiam, (double)encCpr, encInvL ? 1 : 0, encInvR ? 1 : 0,
           (double)(maxSpeed * 100.0f), (double)(accel * 100.0f), (double)vKp, (double)vKi,
           (double)leanMaxDeg, (double)(turnSpeed * 100.0f),
           (double)gainL, (double)gainR, (int)minOffL, (int)minOffR, (double)accelFF,
           (int)ctlMode, (double)fuzKe, (double)fuzKde, (double)fuzKu);
  sendJson(buf);
}

void handleSet() {
  float nKp = argf("kp", Kp, 0, 300);
  float nKi = argf("ki", Ki, 0, 100);
  float nKd = argf("kd", Kd, 0, 50);
  if (nKi != Ki) iTerm = 0;
  Kp = nKp; Ki = nKi; Kd = nKd;
  trimDeg = argf("trim", trimDeg, -20, 20);

  int mx = (int)argf("maxp", maxPwm, 50, 255);
  int mn = (int)argf("minp", minPwm, 0, 150);
  if (mn >= mx) mn = mx - 1;
  maxPwm = mx;
  minPwm = mn;

  motorDir = (argf("dir", motorDir, -1, 1) < 0) ? -1 : 1;
  invLeft  = argf("invl", invLeft ? 1 : 0, 0, 1) > 0.5f;
  invRight = argf("invr", invRight ? 1 : 0, 0, 1) > 0.5f;
  recoverDeg = argf("recov", recoverDeg, 1, 20);
  turnPwm    = argf("turn", turnPwm, 0, 150);
  driveLean  = argf("lean", driveLean, 0, 10);
  fwdInv  = argf("fwdi", fwdInv ? 1 : 0, 0, 1) > 0.5f;
  turnInv = argf("turni", turnInv ? 1 : 0, 0, 1) > 0.5f;

  bool wasEnc = useEnc;
  useEnc = argf("useenc", useEnc ? 1 : 0, 0, 1) > 0.5f;
  if (encDisabled) useEnc = false;
  if (useEnc && !wasEnc) encFault = false;
  wheelDiam = argf("wdia", wheelDiam, 20, 200);
  encCpr    = argf("cpr", encCpr, 10, 20000);
  encInvL = argf("einvl", encInvL ? 1 : 0, 0, 1) > 0.5f;
  encInvR = argf("einvr", encInvR ? 1 : 0, 0, 1) > 0.5f;

  maxSpeed   = argf("vmax", maxSpeed * 100.0f, 5, 100) * 0.01f;
  accel      = argf("acc", accel * 100.0f, 10, 500) * 0.01f;
  vKp        = argf("kv", vKp, 0, 200);
  vKi        = argf("kvi", vKi, 0, 50);
  leanMaxDeg = argf("lmax", leanMaxDeg, 1, 15);
  turnSpeed  = argf("tspd", turnSpeed * 100.0f, 5, 100) * 0.01f;
  accelFF    = argf("aff", accelFF, 0, 150);
  ctlMode    = (int)argf("ctl", ctlMode, 0, 1);
  fuzKe      = argf("fke", fuzKe, 0.5f, 20);
  fuzKde     = argf("fkd", fuzKde, 10, 400);
  fuzKu      = argf("fku", fuzKu, 50, 400);
  gainL      = argf("gl", gainL, 50, 150);
  gainR      = argf("gr", gainR, 50, 150);
  minOffL    = (int)argf("mol", minOffL, -40, 40);
  minOffR    = (int)argf("mor", minOffR, -40, 40);

  int na = (int)argf("axle", axleAxis, 0, 2);
  if (na != axleAxis) {          // new axis -> must calibrate again
    armed = false;
    axleAxis = na;
    calibrated = false;
    state = ST_NOCAL;
  }
  sendCfg();
}

void handleSave() {
  if (state == ST_BALANCING) {   // flash writes can stall the balance loop
    server.send(409, "text/plain", "stop motors first");
    return;
  }
  saveSettings();
  server.send(200, "text/plain", "saved");
}

void handleArm() {
  bool on = server.hasArg("on") && server.arg("on") == "1";
  if (on && calibrated && !calibActive && !testActive) {
    fallen = true;               // only start once the robot is held near upright
    encFault = false;            // every START gives the encoders a fresh try
    armed = true;
  } else {
    armed = false;
  }
  server.send(200, "text/plain", "ok");
}

void handleCalib() {
  calibRequest = true;
  server.send(200, "text/plain", "ok");
}

void handleTest() {
  testMatchReq = server.hasArg("match");    // /test?match=1 -> also sets the two power % by itself
  testRequest = true;
  server.send(200, "text/plain", "ok");
}

void webTask(void*) {
  for (;;) {
    server.handleClient();
    delay(2);
  }
}

// ================== SETUP ==================
const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_SW:       return "software reset";
    case ESP_RST_PANIC:    return "CRASH (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (power too weak or unstable)";
    default:               return "other";
  }
}

void setup() {
  // 1. motors off first, before anything else
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  digitalWrite(ENA, LOW); digitalWrite(ENB, LOW);

  Serial.begin(115200);
  Serial.printf("\nBoot. Reset reason: %s\n", resetReasonText(esp_reset_reason()));

  pwmSetup(ENA, 0);
  pwmSetup(ENB, 1);
  stopMotors();

  loadSettings();
  encoderInit();

  // 2. WiFi hotspot + web server first, so the page works even if the sensor is missing
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.printf("WiFi hotspot %s: name %s, password %s\n", apOk ? "STARTED" : "FAILED", AP_SSID, AP_PASS);
  Serial.printf("Open: http://%s\n", WiFi.softAPIP().toString().c_str());

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/cfg", sendCfg);
  server.on("/set", handleSet);
  server.on("/save", handleSave);
  server.on("/arm", handleArm);
  server.on("/calib", handleCalib);
  server.on("/test", handleTest);
  server.begin();

  // web server on core 0, balance loop (loop()) stays on core 1
  xTaskCreatePinnedToCore(webTask, "web", 16384, NULL, 1, NULL, 0);

  // 3. sensor
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  mpuOk = mpuInit();
  if (mpuOk) {
    Serial.printf("%s OK at address 0x%02X (WHO_AM_I = 0x%02X)\n", chipName(whoAmI), MPU_ADDR, whoAmI);
  } else {
    Serial.printf("MPU sensor NOT FOUND (code uses SDA=P%d, SCL=P%d). Check wiring and power.\n", SDA_PIN, SCL_PIN);
    i2cScan();
  }

  lastUs = micros();
}

// move cur toward target by at most step
float approach(float cur, float target, float step) {
  if (cur < target) { cur += step; if (cur > target) cur = target; }
  else if (cur > target) { cur -= step; if (cur < target) cur = target; }
  return cur;
}

// PWM units -> wheel command. Smooth dead-zone compensation: below DEAD_T the output rises
// steeply instead of jumping, so the robot does not buzz when it stands still.
// Per motor:  PWM = (minPwm + startOffset) + power%/100 * |o|   (power% and offset match the two motors)
int wheelCmd(float o, int off, float gain) {
  float mn = motorMin(off), mx = (float)maxPwm;
  float g = gain * 0.01f;
  float mag = fabsf(o);
  if (mag < 0.3f) return 0;
  float c = (mag < DEAD_T) ? mag * (g + mn / DEAD_T) : mag * g + mn;
  if (c > mx) c = mx;
  int ci = (int)c;
  return (o < 0) ? -ci : ci;
}

// ================== FUZZY PD CONTROLLER ==================
// Inputs : e  = tilt error (deg)  -> divided by fuzKe,  limited to -1..+1
//          de = tilt rate (deg/s) -> divided by fuzKde, limited to -1..+1
// Fuzzy sets (both inputs): triangles with centres at -1, -2/3, -1/3, 0, +1/3, +2/3, +1, so two
// neighbouring sets are active at the same time and their memberships add up to 1.
//   NB negative big | NM negative medium | NS negative small | ZE zero | PS | PM | PB positive ...
// Rules  : 49 rules  IF error is A AND rate is B THEN output is C   (C = FZ_RULES[A][B])
// Output : singletons FZ_OUT. Inference = product of the two memberships, defuzzification = weighted
//          average (Sugeno), then multiplied by fuzKu. Output > 0 means "drive the wheels forward".
enum { F_NB = 0, F_NM, F_NS, F_ZE, F_PS, F_PM, F_PB };
const float FZ_OUT[7] = { -1.00f, -0.64f, -0.30f, 0.00f, 0.30f, 0.64f, 1.00f };   // value of each output set
//                                       rate:  NB    NM    NS    ZE    PS    PM    PB
const uint8_t FZ_RULES[7][7] = {
  /* error NB */                          { F_NB, F_NB, F_NB, F_NB, F_NM, F_NS, F_ZE },
  /* error NM */                          { F_NB, F_NB, F_NB, F_NM, F_NS, F_ZE, F_PS },
  /* error NS */                          { F_NB, F_NB, F_NM, F_NS, F_ZE, F_PS, F_PM },
  /* error ZE */                          { F_NB, F_NM, F_NS, F_ZE, F_PS, F_PM, F_PB },
  /* error PS */                          { F_NM, F_NS, F_ZE, F_PS, F_PM, F_PB, F_PB },
  /* error PM */                          { F_NS, F_ZE, F_PS, F_PM, F_PB, F_PB, F_PB },
  /* error PB */                          { F_ZE, F_PS, F_PM, F_PB, F_PB, F_PB, F_PB },
};

float fuzzyPD(float e, float de) {
  float en = constrain(e / fmaxf(fuzKe, 0.1f), -1.0f, 1.0f);
  float dn = constrain(de / fmaxf(fuzKde, 1.0f), -1.0f, 1.0f);
  float pe = (en + 1.0f) * 3.0f, pd = (dn + 1.0f) * 3.0f;     // position on the 0..6 scale of the sets
  int ie = (int)pe; if (ie > 5) ie = 5;                        // the two active error sets: ie and ie+1
  int id = (int)pd; if (id > 5) id = 5;
  float fe = pe - ie, fd = pd - id;                            // membership of the upper set (0..1)
  float u = 0;
  for (int a = 0; a < 2; a++)
    for (int b = 0; b < 2; b++) {
      float w = (a ? fe : 1.0f - fe) * (b ? fd : 1.0f - fd);   // firing strength of this rule
      u += w * FZ_OUT[FZ_RULES[ie + a][id + b]];               // weights add up to 1: no division needed
    }
  fzE = en; fzD = dn; fzU = u;
  return u * fuzKu;
}

// ================== BALANCE LOOP (core 1, 200 Hz) ==================
void loop() {
  uint32_t now = micros();
  uint32_t elapsed = now - lastUs;
  if (elapsed < LOOP_US) {
    if (LOOP_US - elapsed > 1500) delay(1);   // give other tasks some time while waiting
    return;
  }
  float dt = elapsed * 1e-6f;
  lastUs = now;
  if (dt > 0.05f) dt = 0.05f;

  updateEncoders(now);

  if (!mpuOk) {                  // keep trying to find the sensor
    stopMotors();
    armed = false;
    static uint32_t lastTry = 0;
    if (millis() - lastTry > 1000) { lastTry = millis(); mpuOk = mpuInit(); }
    return;
  }
  if (!readMPU()) { stopMotors(); return; }

  if (calibRequest) { calibRequest = false; startCalib(); }
  if (testRequest)  { testRequest = false;  startTest(); }

  if (calibActive) {
    for (int i = 0; i < 3; i++) { sumA[i] += acc[i]; sumG[i] += rawG[i]; }
    calibN++;
    if (millis() >= calibEnd) finishCalib();
    stopMotors();
    return;
  }
  if (testActive) { runTest(); return; }

  if (!calibrated) {             // state (NOCAL / AXISERR) was set elsewhere
    stopMotors();
    armed = false;
    return;
  }

  // ---- tilt angle: accelerometer is the reference, gyro gives the fast response ----
  float accAngle = atan2f(dot3(acc, fwdVec), dot3(acc, upVec)) * RAD_TO_DEG;
  float rate = gyr[calAxis];
  bool  active = armed && !fallen;
  float a = active ? ALPHA : ALPHA_IDLE;
  angle = a * (angle + rate * dt) + (1.0f - a) * accAngle;
  angleDeg = angle;

  if (!armed) {
    stopMotors();
    resetControl();
    fallen = true;
    state = ST_STANDBY;
    return;
  }

  // ---- fall protection, measured from the balance target (trim) ----
  float dev = angle - trimDeg;
  if (fallen) {
    if (fabsf(dev) < recoverDeg) { fallen = false; resetControl(); }
    else { stopMotors(); resetControl(); state = ST_WAITING; return; }
  } else if (fabsf(dev) > FALL_DEG) {
    fallen = true;
    stopMotors();
    resetControl();
    state = ST_WAITING;
    return;
  }
  state = ST_BALANCING;

  // ---- joystick (a missing message for 0.4 s means: stick released) ----
  float fIn = 0, tIn = 0;
  if (millis() - moveStamp < MOVE_TIMEOUT_MS) { fIn = moveFwd; tIn = moveTurn; }
  float fwdSign  = fwdInv  ? -1.0f : 1.0f;
  float turnSign = turnInv ? -1.0f : 1.0f;

  // ---- outer loop: speed -> lean angle (frame: positive = wheels forward) ----
  float vAvg  = 0.5f * (vL + vR);
  float vDiff = vL - vR;
  bool  encOn = useEnc && !encFault && !encDisabled;
  encActive = encOn;
  float leanWF;
  if (encOn) {
    float vT = fIn * maxSpeed * fwdSign;
    float vPrev = vTnow;
    vTnow = approach(vTnow, vT, accel * dt);
    float aT = (vTnow - vPrev) / dt;                      // acceleration of the target speed (m/s^2)
    vTarget = vTnow;
    float ev = vTnow - vAvg;                              // speed error
    float vIntMax = leanMaxDeg / fmaxf(vKi, 0.01f);       // anti-windup
    vInt = constrain(vInt + ev * dt, -vIntMax, vIntMax);
    float leanFF = accelFF * 0.01f * 5.84f * aT;          // lean that gives this acceleration: a/g in degrees
    leanWF = constrain(vKp * ev + vKi * vInt + leanFF, -leanMaxDeg, leanMaxDeg);
    leanOL = 0;

    // encoders that never move while the motors push hard: switch the speed loop off
    bool stuck = fabsf((float)outCmd) > 80.0f && fabsf(vL) < 0.004f && fabsf(vR) < 0.004f;
    if (stuck) {
      if (stuckSince == 0) stuckSince = millis();
      else if (millis() - stuckSince > 800) { encFault = true; Serial.println("Encoder fault: no pulses while driving"); }
    } else stuckSince = 0;
  } else {
    // no encoders: stick = small lean (speed is NOT controlled, keep gentle)
    leanOL = approach(leanOL, fIn * driveLean * fwdSign, LEAN_RATE * dt);
    leanWF = leanOL;
    vTnow = 0; vInt = 0; vTarget = 0; stuckSince = 0;
  }

  // ---- inner loop: angle controller. PID: P on the angle error, D straight from the gyro. Fuzzy: see fuzzyPD() ----
  float err = angle - (trimDeg + leanWF * (float)motorDir);
  float uAngle;
  if (ctlMode == 1) {
    uAngle = fuzzyPD(err, rate);
    iTerm = 0;
  } else {
    if (fabsf(leanWF) < 0.2f) iTerm += Ki * err * dt;
    iTerm = constrain(iTerm, -I_LIMIT, I_LIMIT);
    uAngle = Kp * err + iTerm + Kd * rate;
  }
  float out = uAngle * (float)motorDir;
  oscUpdate(err);

  // ---- turning: feed-forward + wheel speed difference correction (keeps it straight) ----
  float tT = tIn * turnSign;
  turnNow = approach(turnNow, tT * turnPwm, TURN_RATE * dt);
  float turnFB = 0;
  if (encOn) {
    dvTnow = approach(dvTnow, tT * turnSpeed, TURN_ACC * dt);
    float ed = dvTnow - vDiff;                            // wheel speed difference error
    turnInt = constrain(turnInt + TURN_KI * ed * dt, -TURN_FB_MAX, TURN_FB_MAX);
    turnFB = constrain(TURN_KP * ed + turnInt, -TURN_FB_MAX, TURN_FB_MAX);
  } else { dvTnow = 0; turnInt = 0; }
  float turnCmd = turnNow + turnFB;

  int cL = wheelCmd(out + turnCmd, minOffL, gainL);
  int cR = wheelCmd(out - turnCmd, minOffR, gainR);
  driveMotors(cL, cR);
  outCmd = (cL + cR) / 2;
}
