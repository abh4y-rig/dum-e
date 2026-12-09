// DUM-E calibration, old style: ESP32 + PCA9685, values SAVED TO FLASH
// Library needed: "Adafruit PWM Servo Driver Library"
// Serial Monitor: 115200 baud, line ending "Newline".
//
//   c 2        start calibrating channel 2
//   1800       (just type a number) move that channel to 1800 us
//   +  /  -    move up / down by one step  (+++ = three steps)
//   step 20    change the step size (default 10 us)
//   min        save the current position as MIN
//   home       save the current position as HOME
//   max        save the current position as MAX
//   save       write ALL values to flash (survives reset)
//   show       print all saved values
//
// ELBOW PAIR (both servos move together, finishing at the same time):
//   j 50       joint to 50 %
//   jhome      both servos to their saved home
//   margin 5   keep j inside 5..95 % (safety tolerance, default 5)
//   trim l 10  shift LEFT servo by +10 us  (fixes a small sync error)
//   trim r -15 shift RIGHT servo by -15 us
//   trim 0     clear both trims
//
// HOW MIN / MAX WORK FOR THE ELBOW:
//   min = this servo's position when the JOINT is at its 0 % end
//   max = this servo's position when the JOINT is at its 100 % end
//   Do this for BOTH servos with the SAME physical ends. Because the servos
//   are mirrored, one will have min > max (e.g. 1900 -> 450). That is correct.
//   off        release the current channel (goes limp)

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

Adafruit_PWMServoDriver pwm(0x40);
Preferences prefs;

// ---- SET THESE TO YOUR WIRING ----
// base 0 | elbow R 2 | elbow L 4 | shoulder 6 | wrist 8
const int ELBOW_A_CH = 4;           // elbow LEFT
const int ELBOW_B_CH = 2;           // elbow RIGHT

const int NCH = 16;
int mn[NCH], hm[NCH], mx[NCH], cur[NCH];
bool active[NCH];
int ch = -1;            // channel being calibrated (-1 = none)
int stepUs = 10;        // size of one + or - step
int marginPct = 5;      // j stays inside margin..(100-margin) %
int trimA = 0;          // left  elbow offset in us
int trimB = 0;          // right elbow offset in us

const int RAMP_STEP = 5;     // us per tick (slow = safe)
const int RAMP_DELAY = 8;    // ms per tick

void setUs(int c, int us) {
  if (us < 400) us = 400;
  if (us > 2600) us = 2600;
  pwm.writeMicroseconds(c, us);
  cur[c] = us;
  active[c] = true;
}

void rampTo(int c, int target) {
  if (target < 400) target = 400;
  if (target > 2600) target = 2600;
  if (!active[c]) { setUs(c, target); return; }   // first move jumps
  while (cur[c] != target) {
    int d = target - cur[c];
    if (d > RAMP_STEP) d = RAMP_STEP;
    if (d < -RAMP_STEP) d = -RAMP_STEP;
    setUs(c, cur[c] + d);
    delay(RAMP_DELAY);
  }
}

void getDefaults(int i, int &a, int &b, int &c) {
  a = 1000; b = 1500; c = 2000;
  if (i == 0) { a = 560;  b = 1550; c = 2460; }
  if (i == 2) { a = 1900; b = 1500; c = 450;  }
  if (i == 4) { a = 1250; b = 1600; c = 2550; }
}

void loadAll() {
  prefs.begin("arm", true);
  for (int i = 0; i < NCH; i++) {
    int a, b, c;
    getDefaults(i, a, b, c);
    mn[i] = prefs.getInt(("mn" + String(i)).c_str(), a);
    hm[i] = prefs.getInt(("hm" + String(i)).c_str(), b);
    mx[i] = prefs.getInt(("mx" + String(i)).c_str(), c);
    cur[i] = hm[i];
    active[i] = false;
  }
  trimA = prefs.getInt("trimA", 0);
  trimB = prefs.getInt("trimB", 0);
  marginPct = prefs.getInt("margin", 5);
  prefs.end();
}

void saveAll() {
  prefs.begin("arm", false);
  for (int i = 0; i < NCH; i++) {
    prefs.putInt(("mn" + String(i)).c_str(), mn[i]);
    prefs.putInt(("hm" + String(i)).c_str(), hm[i]);
    prefs.putInt(("mx" + String(i)).c_str(), mx[i]);
  }
  prefs.putInt("trimA", trimA);
  prefs.putInt("trimB", trimB);
  prefs.putInt("margin", marginPct);
  prefs.end();
  Serial.println("Saved to flash.");
}

void showAll() {
  for (int i = 0; i < NCH; i++) {
    int a, b, c;
    getDefaults(i, a, b, c);
    bool unchanged = (mn[i] == a && hm[i] == b && mx[i] == c);
    bool listed = (i == 0 || i == ELBOW_A_CH || i == ELBOW_B_CH);
    if (unchanged && !listed) continue;
    Serial.print("ch ");
    Serial.print(i);
    Serial.print("  min ");
    Serial.print(mn[i]);
    Serial.print("  home ");
    Serial.print(hm[i]);
    Serial.print("  max ");
    Serial.println(mx[i]);
  }
  Serial.print("elbow trim: left ");
  Serial.print(trimA);
  Serial.print(" us, right ");
  Serial.print(trimB);
  Serial.print(" us | margin ");
  Serial.print(marginPct);
  Serial.println(" %");
}

// Move BOTH elbow servos together; they start and finish at the same time.
void moveElbow(int pA, int pB) {
  pA += trimA;
  pB += trimB;
  if (pA < 400) pA = 400;
  if (pA > 2600) pA = 2600;
  if (pB < 400) pB = 400;
  if (pB > 2600) pB = 2600;

  if (!active[ELBOW_A_CH]) setUs(ELBOW_A_CH, pA);   // first move jumps
  if (!active[ELBOW_B_CH]) setUs(ELBOW_B_CH, pB);

  long sA = cur[ELBOW_A_CH];
  long sB = cur[ELBOW_B_CH];
  long dA = pA - sA;
  long dB = pB - sB;
  long bigger = (abs(dA) > abs(dB)) ? abs(dA) : abs(dB);
  int n = (int)(bigger / RAMP_STEP);
  if (n < 1) n = 1;

  for (int i = 1; i <= n; i++) {
    setUs(ELBOW_A_CH, (int)(sA + dA * i / n));
    setUs(ELBOW_B_CH, (int)(sB + dB * i / n));
    delay(RAMP_DELAY);
  }
  setUs(ELBOW_A_CH, pA);
  setUs(ELBOW_B_CH, pB);
  Serial.print("Elbow  left ");
  Serial.print(pA);
  Serial.print("  right ");
  Serial.println(pB);
}

void elbowJoint(float pct) {
  float lo = marginPct;
  float hi = 100 - marginPct;
  if (pct < lo) pct = lo;
  if (pct > hi) pct = hi;
  float t = pct / 100.0;
  // min = joint 0 % end, max = joint 100 % end, for BOTH servos
  int pA = mn[ELBOW_A_CH] + t * (mx[ELBOW_A_CH] - mn[ELBOW_A_CH]);
  int pB = mn[ELBOW_B_CH] + t * (mx[ELBOW_B_CH] - mn[ELBOW_B_CH]);
  Serial.print("Joint ");
  Serial.print((int)pct);
  Serial.println(" %");
  moveElbow(pA, pB);
}

void printCh() {
  Serial.print("ch ");
  Serial.print(ch);
  Serial.print(" = ");
  Serial.print(cur[ch]);
  Serial.println(" us");
}

void handle(String line) {
  line.trim();
  if (line.length() == 0) return;

  // a plain number = move current channel to that pulse width
  if (isDigit(line[0])) {
    if (ch < 0) { Serial.println("Type  c <channel>  first."); return; }
    rampTo(ch, (int)line.toInt());
    printCh();
    return;
  }

  // + or - (or several, like +++) = step the current channel
  if (line[0] == '+' || line[0] == '-') {
    if (ch < 0) { Serial.println("Type  c <channel>  first."); return; }
    for (unsigned int k = 0; k < line.length(); k++) {
      if (line[k] == '+') rampTo(ch, cur[ch] + stepUs);
      else if (line[k] == '-') rampTo(ch, cur[ch] - stepUs);
    }
    printCh();
    return;
  }

  String cmd = line, arg = "";
  int sp = line.indexOf(' ');
  if (sp > 0) { cmd = line.substring(0, sp); arg = line.substring(sp + 1); arg.trim(); }
  cmd.toLowerCase();

  if (cmd == "c") {
    int n = (int)arg.toInt();
    if (arg.length() == 0 || n < 0 || n >= NCH) { Serial.println("Use: c <0-15>"); return; }
    ch = n;
    Serial.print("Calibrating channel ");
    Serial.print(ch);
    Serial.println(". Type a number (e.g. 1500) or + / -, then min / home / max.");
  } else if (cmd == "step") {
    int n = (int)arg.toInt();
    if (n < 1) n = 1;
    stepUs = n;
    Serial.print("Step = ");
    Serial.print(stepUs);
    Serial.println(" us");
  } else if (cmd == "min" || cmd == "home" || cmd == "max") {
    if (ch < 0) { Serial.println("Type  c <channel>  first."); return; }
    if (!active[ch]) { Serial.println("Move it first (type a number or +)."); return; }
    if (cmd == "min")  mn[ch] = cur[ch];
    if (cmd == "home") hm[ch] = cur[ch];
    if (cmd == "max")  mx[ch] = cur[ch];
    Serial.print("ch ");
    Serial.print(ch);
    Serial.print(" ");
    Serial.print(cmd);
    Serial.print(" = ");
    Serial.print(cur[ch]);
    Serial.println("   (type save to keep)");
  } else if (cmd == "save") {
    saveAll();
  } else if (cmd == "show") {
    showAll();
  } else if (cmd == "jhome") {
    Serial.println("Elbow to home");
    moveElbow(hm[ELBOW_A_CH], hm[ELBOW_B_CH]);
  } else if (cmd == "j") {
    elbowJoint(arg.toFloat());
  } else if (cmd == "margin") {
    int n = (int)arg.toInt();
    if (n < 0) n = 0;
    if (n > 40) n = 40;
    marginPct = n;
    Serial.print("Margin = ");
    Serial.print(marginPct);
    Serial.println(" %  (type save to keep)");
  } else if (cmd == "trim") {
    if (arg == "0" || arg.length() == 0) {
      trimA = 0;
      trimB = 0;
    } else {
      char w = arg[0];
      String rest = arg.substring(1);
      rest.trim();
      int v = (int)rest.toInt();
      if (w == 'l' || w == 'L') trimA = v;
      else if (w == 'r' || w == 'R') trimB = v;
      else { Serial.println("Use: trim l <us> | trim r <us> | trim 0"); return; }
    }
    Serial.print("Trim: left ");
    Serial.print(trimA);
    Serial.print(" us, right ");
    Serial.print(trimB);
    Serial.println(" us. Run j or jhome to apply, save to keep.");
  } else if (cmd == "off") {
    if (ch < 0) return;
    pwm.setPWM(ch, 0, 4096);
    active[ch] = false;
    Serial.println("Released.");
  } else {
    Serial.println("Commands: c <ch> | <number> | + | - | step <n> | min | home | max | save | show | j <0-100> | jhome | margin <n> | trim l/r <us> | off");
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();                       // ESP32 default: SDA 21, SCL 22
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  loadAll();
  Serial.println("\nCalibration ready. Servos stay OFF until you move them.");
  showAll();
  Serial.println("Start with:  c <channel>");
}

void loop() {
  if (Serial.available()) handle(Serial.readStringUntil('\n'));
}