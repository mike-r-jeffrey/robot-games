/*
  ROBOTS: robot game experiment for the M5StampC3 master + 3Pi+ running MikeFirmware.

  Upload THIS sketch to the M5StampC3. MikeFirmware goes on the robot's 32U4.
  Open Serial Monitor at 115200 baud to see messages when connected by USB.

  Wi-Fi features
  --------------
  - Joins the GL.iNet Opal network (2.4 GHz SSID below).
  - Over-the-air (OTA) uploads: after the FIRST upload over USB, the robot appears
    in the Arduino IDE's Tools > Port menu as "robot<ROBOT_ID>". Every sketch you
    upload must keep this Wi-Fi/OTA code, or the robot will need USB again.
  - Logging: every 50 ms cycle the robot sends one line of data over UDP to the
    Mac running robot_logger.py, which saves it to CSV files.
  - Commands from the Mac (robot_logger.py): START, STOP, RESET, PING.

  old (robots now remember this but needed in old versions): BEFORE uploading to each robot: set ROBOT_ID below to a different number.

  LED colours
  -----------
  Yellow   waiting for the 3Pi+ to answer on I2C
  Purple   joining Wi-Fi
  White    ready: waiting for START from the Mac (or a press of the button)
  Green    running, on the target area (IR beacon on)
  Red      running, off the target area (IR beacon off)  -- OR halted after a stop/error
  Blue     run finished after the maximum run time
  Cyan     receiving a new sketch over Wi-Fi
  Orange   running the calibration sequence (CALIBRATE command)

  In every halted state the robot still listens on Wi-Fi, so you can upload new
  code or send RESET from the Mac without touching the robot.
*/

/*   CHANGE NOTE -      */
/*      fixed double left_sensor.||left_sensor. to left_sensor.&&right_sensor. ( think later: || or && better? )  */
/*      added runtime cut-off at 30 seconds  */
/*      added Wi-Fi: OTA uploads, UDP logging to robot_logger.py, START/STOP/RESET/PING commands,  */
/*      robot waits (white LED) for START or a button press before running  */
/*      added CALIBRATE command: self-driving sensor calibration sequence (see runCalibration)  */
/*      log lines now include all 5 floor sensors, odometry x and a phase label  */
/*      added UPDATE command: robots download new code from robot_logger.py (works through the firewall)  */
/*      robot remembers its ID (ROBOT_ID_DEFAULT on first USB upload); READY shows the code version  */
/*      2026-12-15b: IR signal thresholds 1200/2500 (was 1000/3000), from calibration  */
/*      2026-12-15c: per-run settings sent with START: mode speeds v00 v01 v10 v11 (the vector field),
                     decision period d, control period loop; robot echoes them in a SETTINGS event.
                     Data lines add cycle number, held decision, and measured wheel speeds.
                     After each game the robot drives back to its start position (odometry x = 0);
                     the start position is where the 3Pi+ was switched on, or set with ORIGIN.  */
/*      2026-12-15d: "LOW POWER USAGE" version of 2026-12-15c. Identical to c unless low-power
                     mode is switched on with the LOWPOWER ON command (logger: lowpower on).
                     The robot remembers the setting through resets and updates.
                     Low-power mode, only while waiting or finished (never during a game):
                       1. deeper Wi-Fi sleep (commands can take up to ~1 s to arrive)
                       2. READY announced every 15 s instead of every 2 s
                       3. LEDs at 1/5 brightness (all the time, including games)
                     The mode is shown in READY, PONG and each run's SETTINGS event.  */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <HTTPUpdate.h>    // Remote update: robot downloads new code from the Mac (UPDATE command)
#include <Preferences.h>   // Robot remembers its ID in its own memory
#include "i2c_datatypes.h" // Same packet definitions as MikeFirmware.

// --------------------------------------------------------------------------
// Running set-up: 
//    -  Tools->Board->M5Stack->M5StampC3
//    -  Tools->Upload Speed->115200
//    -  Tools->USB CDC On Boot->Disabled
//    -  Tools->Port->dev.cu.serial.xxx
//    
//    -  ** Remember to change ROBOT_ID before uploading to each robot **
//
//    -  caffeinate -d    to keep remote macbook awake
//
//    - lighting 192.168.8.221 
//    - curl "http://192.168.8.221/rpc/Switch.Set?id=0&on=false"   to turn OFF (can't turn on!)
//
//      Wi-Fi connected as robot1 at 192.168.8.207    usbserial=5A491025341
//      Wi-Fi connected as robot2 at 192.168.8.206    usbserial=5A6D0178891
//      opal address on ethernet 192.168.8.135
//
//    -  ssh mm0093@100.108.161.42   to access remote macbook
//    -  cd "Google Drive/My Drive/UoBfiles/Research/robotgame"
//    - bash build.sh                            to update the code
//    - /usr/bin/python3 robot_logger.py         to run the robots
//
//    Updating the robots over Wi-Fi
//        Edit the code, and change FIRMWARE_VERSION, e.g. to "2026-12-16a", so you can see which version each robot is running.
//        In the Arduino IDE: Sketch > Export Compiled Binary. This creates a build folder inside ROBOTS containing the compiled file.
//        In the logger, type update. It shows which file it found and how old it is, and asks you to confirm. 
//          The robots turn cyan, download and install the new code, restart, and report READY with the new version, usually within a minute.
//
//
// --------------------------------------------------------------------------

// --------------------------------------------------------------------------
// Robot identity and network settings
// --------------------------------------------------------------------------
// Robot ID: each robot REMEMBERS its ID, so one compiled file can update both
// robots over Wi-Fi. ROBOT_ID_DEFAULT is used only the first time this version
// is uploaded (by USB) to a robot that has no ID stored yet: set it correctly
// (1 or 2) for that first USB upload. After that, the robot keeps its stored ID
// whatever ROBOT_ID_DEFAULT says, including in Wi-Fi updates.
// To change a robot's stored ID: set FORCE_ROBOT_ID = true, upload BY USB to that
// one robot, then set it back to false. Never send a Wi-Fi update with it true
// (both robots would get the same ID).
const int ROBOT_ID_DEFAULT = 1;    // used only for a robot's first upload of this version
const bool FORCE_ROBOT_ID = false; // true = overwrite the stored ID (USB uploads only!)
int ROBOT_ID = ROBOT_ID_DEFAULT;   // the ID in use: read from the robot's memory at start-up

// Shown with READY in the logger, so you can see which code each robot runs.
// Change it whenever you change the code.
const char *FIRMWARE_VERSION = "2026-12-15d";

const uint16_t FIRMWARE_HTTP_PORT = 8000; // robot_logger.py serves new code on this port

const char *WIFI_SSID     = "GL-SFT1200-129";   // 2.4 GHz network (the StampC3 can't use 5 GHz)
const char *WIFI_PASSWORD = "robotgaM35";
const uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000; // Carry on without Wi-Fi after this.
const uint16_t LOG_PORT     = 4210; // Robot -> Mac data and events.
const uint16_t COMMAND_PORT = 4211; // Mac -> robot commands.

const int SDA_PIN = 8;       // Defaults for the original M5StampC3 board.
const int SCL_PIN = 9;       // Change these if your robot connection uses other pins.
const int STOP_BUTTON_PIN = 3; // StampC3 button: LOW while pressed.
const uint32_t ROBOT_STARTUP_TIMEOUT_MS = 15000;
const float HALF_PI_RAD = 1.57079632679f;

// Each get...() function fills one of these global variables. You can then
// print or use its fields, for example pose.x or wheelSpeed.counts_per_second[0].
RobotSurface_t surface;
RobotEncoders_t encoders;
RobotPose_t pose;
RobotWheelSpeed_t wheelSpeed;
RobotGotoStatus_t gotoStatus;
RobotPIDGains_t leftPIDGains;
RobotPIDGains_t rightPIDGains;

float fwd_vel = 100.0; // encoder counts per second (calibration drive and return-to-start speed)

// --------------------------------------------------------------------------
// Per-run game settings: the VECTOR FIELD of the game (cf. the pilots' thrusters)
// Sent with each START (e.g. "START v11=-150 r1.d=7"); anything not sent takes
// its default, so plain START is the original game. The robot reports what it
// used in a SETTINGS event at the start of every run (saved in the events file).
//
// Mode speeds, as wheel-speed demands in encoder counts/s, seen from THIS robot:
//   v00  I am OFF target, other robot's beacon OFF   default +100 (forward)
//   v01  I am OFF target, other robot's beacon ON    default +100 (forward)
//   v10  I am ON target,  other robot's beacon OFF   default    0 (hold)
//   v11  I am ON target,  other robot's beacon ON    default -100 (reverse)
// Positive: follow the line forward at that speed. Zero: stop.
// Negative: reverse straight at that speed.
// In terms of the switches h1, h2: robot j moves along its line at v[2*h_j + h_k].
//
// d     decision period, in control cycles: the robot re-decides whether it is on
//       target (its switch h_j, also shown by its beacon) only every d cycles,
//       holding the previous decision in between. Default 1 (every cycle).
//       The other robot's beacon is read every cycle.
// loop  control cycle period in ms (default 50).
// Prefix a setting with r1. or r2. to apply it to one robot only.
// --------------------------------------------------------------------------
const float DEFAULT_MODE_VEL[4] = {100.0f, 100.0f, 0.0f, -100.0f}; // index 2*self + other
const float MAX_MODE_VEL = 400.0f;   // safety limit on any mode speed (counts/s)
float modeVel[4];
int decisionPeriod = 1;
int loopMs = 50;
char settingsText[120];

unsigned long cycleNo = 0;    // control cycles since the start of the run
bool decidedOn = false;       // this robot's held decision h_j: "I am on target"
bool returningHome = false;   // true while driving back to the start after a game
const float RETURN_TOLERANCE_MM = 5.0f;
const unsigned long RETURN_TIMEOUT_MS = 20000;

// Low-power mode (version d). Off by default: then the code behaves exactly as
// version c. Switched with the LOWPOWER ON / LOWPOWER OFF command and stored in
// the robot's memory. See setIdlePower() and setLED().
bool lowPower = false;
const unsigned long READY_INTERVAL_MS          = 2000;  // normal
const unsigned long READY_INTERVAL_LOWPOWER_MS = 15000; // low-power mode
const uint8_t LED_DIM_DIVISOR = 5;                      // low-power LEDs at 1/5 brightness

// Maximum experiment run time
const unsigned long MAX_RUN_TIME_MS = 60000UL; // 60 seconds
unsigned long experimentStart_ms;

// Experiment state (plain ints, so the Arduino IDE's automatic prototypes stay simple)
const int STATE_SETUP   = 0;
const int STATE_WAITING = 1;
const int STATE_RUNNING = 2;
const int STATE_HALTED  = 3;
int experimentState = STATE_SETUP;
bool startRequested = false;
bool calibrateRequested = false;  // CALIBRATE command: run the calibration sequence instead of the game

// --------------------------------------------------------------------------
// Calibration settings (CALIBRATE command). Place both robots at their normal
// start positions, facing each other across the combat zone, before sending it.
// Both robots receive CALIBRATE together, so they keep in step by the clock:
//    0- 4 s  still, both beacons off        (phase "ambient")
//    4- 8 s  still, only robot 1's beacon on (phase "beacon_r1")
//    8-12 s  still, only robot 2's beacon on (phase "beacon_r2")
//   12-16 s  still, both beacons on          (phase "beacon_both")
//   then one drive slot per robot, robot 1 first: the driving robot turns its
//   beacon on, follows the line forward CAL_DRIVE_MM (into the combat zone),
//   stops, reverses straight back to where it started, and waits. The other
//   robot stays still with its beacon off ("hold").
// --------------------------------------------------------------------------
const float CAL_DRIVE_MM = 100.0f;            // forward distance in the drive test, by odometry: set so it
                                               // crosses well into the combat zone but stops short of the other robot
const unsigned long CAL_STILL_PHASE_MS = 4000; // length of each still phase
const unsigned long CAL_SLOT_MS = 24000;       // time allowed for each robot's drive slot
const unsigned long CAL_LEG_TIMEOUT_MS = 10000; // safety limit for each forward or backward leg

// Network state
WiFiUDP udp;
char robotHostname[16];
bool networkStarted = false;  // true once Wi-Fi is up and OTA/UDP are running
IPAddress loggerIP;           // The Mac, learned from the first command it sends.
bool haveLoggerIP = false;    // Until then, log lines are broadcast.

// Most recent wheel-speed demand, kept for logging.
float lastDemand[2] = {0.0f, 0.0f};


// Class to implement hysteresis so that any noise on
// the sensors can be ignored. Low and high
// thresholds need to be set with appropraite values.
class Hysteresis_c {
  public:
    Hysteresis_c () {}

    uint16_t lo_threshold;
    uint16_t hi_threshold;
    bool state;

    void updateState( uint16_t reading ) {

      if ( state == HIGH ) { // high? looking for low
        if ( reading < lo_threshold ) state = LOW;
      } else {
        if ( reading > hi_threshold ) state = HIGH;
      }
    }

    bool getState() {
      return state;
    }
};

// For deciding surface as black or white
Hysteresis_c left_sensor;
Hysteresis_c right_sensor;

// For deciding if an IR signal is received from the other robot
Hysteresis_c ir_signal;


void setup() {
  Serial.begin(115200);
  delay(1000); // Give the Serial Monitor a moment to connect.

  loadRobotId(); // Must come first: the ID is used for the hostname and all logging.
  loadLowPower(); // Low-power mode on or off, as last set with LOWPOWER

  // StampC3 user input button
  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);

  // StampC3 RGB LED
  setupLED();

  // IR signaling setup
  pinMode(6, OUTPUT);   // Both pins 6,7 need to be set to output and high
  pinMode(7, OUTPUT);   // to enable IR transmission.
  digitalWrite(6, LOW); // Start off (on white surface, no in target area)
  digitalWrite(7, HIGH); // pins 6 and 7 are logically AND'd, so leave one high

  // Pins 4, 0 1 are the IR signal sensors, which are
  // read with analogRead( ) and ACTIVE_LOW (low value means a signal is present)
  pinMode(4, INPUT);  // back-right
  pinMode(0, INPUT);  // back-left
  pinMode(1, INPUT);  // forward


  // Connect SDA to the robot's SDA, SCL to SCL, and share ground through your
  // robot interface. Wire.begin() has no slave address here: this is the master.
  Wire.setTimeOut(50); // Bound each failed I2C transaction to about 50 ms.
  if (!Wire.begin(SDA_PIN, SCL_PIN, 400000)) {
    stopAndHalt("Could not start the StampC3 I2C bus.");
  }


  waitForRobot(); // The robot may still be starting when both boards power up.
  stopRobot(); // Also stops an earlier command if only the StampC3 was reset.

  setupWiFi(); // Join the Opal network and start OTA uploads + logging.

  waitWithStop(200);

  setLED( 255, 255, 255, 100);

  playTone(880, 200); // Frequency in Hz, duration in milliseconds.

  left_sensor.lo_threshold = 1500;
  left_sensor.hi_threshold = 1800;
  left_sensor.state = HIGH;

  right_sensor.lo_threshold = 1500;
  right_sensor.hi_threshold = 1800;
  right_sensor.state = HIGH;

  // From calibration cal_20261215_122432: other robot's beacon in the combat
  // zone reads < 800; own-beacon reflection never below ~2950. Signal ON below
  // 1200, OFF above 2500 (was 1000 / 3000: own reflection kept it stuck on).
  ir_signal.lo_threshold = 1200;
  ir_signal.hi_threshold = 2500; // Max is 4095
  ir_signal.state = HIGH;


  // Was checking for sensible surface sensor reading values
  // for lo/hi hysteresis threshold values
  //  while(true) {
  //    getSurface();
  //    Serial.print( surface.reading[0] );
  //    Serial.print(",");
  //    Serial.print( surface.reading[4] );
  //    Serial.print("\n");
  //     delay(50);
  //  }

  //  // Was checking IR signaling
  //  while( true ) {
  //     Serial.print( analogRead( 0 ) );
  //     Serial.print(",");
  //     Serial.print( analogRead( 1 ) );
  //     Serial.print(",");
  //     Serial.print( analogRead( 4 ) );
  //     Serial.print("\n");
  //     delay(50);
  //  }

  waitForStart(); // White LED: wait for START from the Mac, or a button press.
  setIdlePower(false); // a game or calibration is starting: normal Wi-Fi power-saving

  if (calibrateRequested) {
    runCalibration(); // Never returns: ends in haltForever().
  }

  experimentStart_ms = millis(); // Start the clock once the run begins.
  experimentState = STATE_RUNNING;
  // Odometry origin is NOT reset here: x = 0 is the start position (where the
  // 3Pi+ was switched on, or set with ORIGIN), so every run shares one frame.
  cycleNo = 0;
  sendEvent("START");
  sendEvent(settingsText);

}




void loop() {
  runExperiment();

}



void runExperiment() {

  static unsigned long nextTick = 0;
  if (cycleNo == 0) nextTick = millis();

  // Read the floor sensors and update their hysteresis states
  getSurface();
  left_sensor.updateState( surface.reading[0] );
  right_sensor.updateState( surface.reading[4] );
  uint16_t raw[5];
  for (int i = 0; i < 5; i++) raw[i] = surface.reading[i];
  bool sensedOn = left_sensor.getState() && right_sensor.getState(); // on the black target now?

  // Decision h_j: taken only every decisionPeriod cycles, then held.
  // The beacon and LED show the held decision (green = on target).
  if (cycleNo % decisionPeriod == 0) {
    decidedOn = sensedOn;
    digitalWrite( 6, decidedOn ? HIGH : LOW );
    if (decidedOn) setLED( 0, 255, 0, 100 );
    else           setLED( 255, 0, 0, 100 );
  }

  // The other robot's beacon (h_k), read every cycle
  int ir_forward    = analogRead( 1 ); // used for the decision
  int ir_back_left  = analogRead( 0 ); // logged only
  int ir_back_right = analogRead( 4 ); // logged only
  ir_signal.updateState( ir_forward );
  bool signal = !ir_signal.getState(); // hysteresis state LOW = signal present

  // Apply the mode's speed: v[2*h_j + h_k]
  int mode = (decidedOn ? 2 : 0) + (signal ? 1 : 0);
  float v = modeVel[mode];
  char action; // for the log: F = forward (line following), H = hold, R = reverse
  if (v > 0.0f)      { lineFollowing(v);     action = 'F'; }
  else if (v < 0.0f) { setWheelSpeed(v, v);  action = 'R'; }
  else               { setWheelSpeed(0, 0);  action = 'H'; }

  // Send this cycle's data to the Mac
  getPose();        // odometry x, for logging
  getWheelSpeed();  // measured wheel speeds, for logging
  logData( raw, sensedOn, decidedOn, ir_forward, ir_back_left, ir_back_right, signal, action, "game" );
  cycleNo++;

  // Stop once the maximum run time has passed
  if ( millis() - experimentStart_ms >= MAX_RUN_TIME_MS ) {
    endExperiment();
  }

  // Fixed control period (also checks the stop button, serial 's' and Wi-Fi)
  nextTick += loopMs;
  long waitMs = (long)(nextTick - millis());
  if (waitMs > 0) {
    waitWithStop((unsigned long)waitMs);
  } else {
    serviceNetwork();
    if (waitMs < -(long)loopMs) nextTick = millis(); // fell well behind: resynchronise
  }

}

// Follow the line forward with base wheel speed 'base' (counts/s). The steering
// adds to one wheel and subtracts from the other, so the mean speed stays 'base'.
void lineFollowing(float base) {

  float turn_vel  = 0.0;


  // Get line centre
  getSurface();

  // Difference between left/right middle sensors
  int16_t diff = (int16_t)surface.reading[1] - (int16_t)surface.reading[3];
  turn_vel = (float)diff;
  turn_vel /= 1500;     // This might need tweaking
  turn_vel *= 200;      // scaling to an appropriate velocity

  setWheelSpeed( base - turn_vel, base + turn_vel );

}

void endExperiment() {
  experimentState = STATE_HALTED;
  digitalWrite(6, LOW);       // Beacon off, so it can't affect the other robot
  stopRobot();
  playTone(440, 500);         // Audible "finished" signal
  setLED(0, 0, 255, 100);     // Blue: run finished normally
  Serial.println("Maximum run time reached. Send RESET from the Mac or press Reset to run again.");
  sendEvent("END max run time reached");
  returnToStart();
  haltForever();
}

// Drive back to the start position (odometry x = 0) so that every run starts
// from the same place. Reverses straight if ahead of it, follows the line
// forward if behind it. Stops within RETURN_TOLERANCE_MM, or after a timeout.
void returnToStart() {
  returningHome = true;
  waitWithStop(300); // let the other robot clear the zone first
  getPose();
  unsigned long t0 = millis();
  while (fabs(pose.x) > RETURN_TOLERANCE_MM && millis() - t0 < RETURN_TIMEOUT_MS) {
    if (pose.x > 0.0f) setWheelSpeed(-fwd_vel, -fwd_vel);
    else               lineFollowing(fwd_vel);
    waitWithStop(30);
    getPose();
  }
  stopRobot();
  returningHome = false;
  char line[60];
  snprintf(line, sizeof(line), "HOME x=%.1f mm%s", pose.x,
           fabs(pose.x) > RETURN_TOLERANCE_MM ? " (timed out)" : "");
  sendEvent(line);
}

// Set every game setting back to its default (the original game).
void resetSettings() {
  for (int i = 0; i < 4; i++) modeVel[i] = DEFAULT_MODE_VEL[i];
  decisionPeriod = 1;
  loopMs = 50;
  updateSettingsText();
}

void updateSettingsText() {
  snprintf(settingsText, sizeof(settingsText),
           "SETTINGS v00=%.0f v01=%.0f v10=%.0f v11=%.0f d=%d loop=%d lowpower=%d",
           modeVel[0], modeVel[1], modeVel[2], modeVel[3], decisionPeriod, loopMs, (int)lowPower);
}

// Read settings like " V11=-150 R1.D=7 LOOP=40" (upper case) sent with START.
// Settings not mentioned keep their defaults.
void applySettings(String args) {
  resetSettings();
  args.trim();
  while (args.length() > 0) {
    int sp = args.indexOf(' ');
    String token = (sp < 0) ? args : args.substring(0, sp);
    args = (sp < 0) ? String("") : args.substring(sp + 1);
    args.trim();
    if (token.length() == 0) continue;

    // Optional robot prefix: R1. or R2. applies to that robot only
    if (token.length() > 3 && token.charAt(0) == 'R' && token.charAt(2) == '.') {
      if (token.charAt(1) - '0' != ROBOT_ID) continue;
      token = token.substring(3);
    }
    int eq = token.indexOf('=');
    if (eq < 1) { sendEvent(("SETTING_IGNORED " + token).c_str()); continue; }
    String key = token.substring(0, eq);
    float value = token.substring(eq + 1).toFloat();

    if (key.length() == 3 && key.charAt(0) == 'V' &&
        (key.charAt(1) == '0' || key.charAt(1) == '1') &&
        (key.charAt(2) == '0' || key.charAt(2) == '1')) {
      int idx = 2 * (key.charAt(1) - '0') + (key.charAt(2) - '0');
      modeVel[idx] = constrain(value, -MAX_MODE_VEL, MAX_MODE_VEL);
    } else if (key == "D") {
      decisionPeriod = constrain((int)value, 1, 200);
    } else if (key == "LOOP") {
      loopMs = constrain((int)value, 20, 1000);
    } else {
      sendEvent(("SETTING_IGNORED " + token).c_str());
    }
  }
  updateSettingsText();
}


// --------------------------------------------------------------------------
// Wi-Fi: connection, OTA uploads, commands and logging
// --------------------------------------------------------------------------

void setupWiFi() {
  setLED(255, 0, 255, 100); // Purple: joining Wi-Fi
  snprintf(robotHostname, sizeof(robotHostname), "robot%d", ROBOT_ID);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(robotHostname);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  //WiFi.setSleep(false); // Faster response to commands and OTA.
  WiFi.setSleep(true);                // Power-saving on: much lower average current
  WiFi.setTxPower(WIFI_POWER_2dBm); // Lower transmit power: smaller current spikes; plenty for 1 m

  Serial.print("Joining Wi-Fi ");
  Serial.print(WIFI_SSID);
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED &&
         uint32_t(millis() - started) < WIFI_CONNECT_TIMEOUT_MS) {
    Serial.print('.');
    waitWithStop(250);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServices();
  } else {
    // Not fatal: the experiment can still run, and services start
    // automatically if the Wi-Fi connects later.
    Serial.println("Wi-Fi not connected yet; continuing. No logging until it connects.");
  }
}

void startNetworkServices() {
  udp.begin(COMMAND_PORT);

  ArduinoOTA.setHostname(robotHostname);
  ArduinoOTA.onStart([]() {
    // A new sketch is arriving: make the robot safe first.
    digitalWrite(6, LOW);
    sendZeroPWM();
    setLED(0, 255, 255, 100); // Cyan: receiving new code
    Serial.println("OTA upload starting: motors stopped.");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("OTA upload complete: restarting.");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.print("OTA upload failed, error ");
    Serial.println((int)error);
    ESP.restart(); // Restart safely; the robot will wait for START again.
  });
  ArduinoOTA.begin();

  networkStarted = true;
  Serial.print("Wi-Fi connected as ");
  Serial.print(robotHostname);
  Serial.print(" at ");
  Serial.println(WiFi.localIP());
  sendEvent("ONLINE");
}

// Call often (waitWithStop does this every 10 ms).
void serviceNetwork() {
  if (!networkStarted) {
    if (WiFi.status() == WL_CONNECTED) startNetworkServices();
    return;
  }
  ArduinoOTA.handle();
  checkCommands();
}

void checkCommands() {
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    char buffer[200];
    int length = udp.read(buffer, sizeof(buffer) - 1);
    if (length < 0) length = 0;
    buffer[length] = '\0';

    // Reply to whoever sent the command from now on.
    loggerIP = udp.remoteIP();
    haveLoggerIP = true;

    String command(buffer);
    command.trim();
    command.toUpperCase();

    if (command == "START" || command.startsWith("START ")) {
      if (experimentState == STATE_WAITING) {
        applySettings(command.substring(5));   // settings after the word START, if any
        startRequested = true;
      }

    } else if (command == "ORIGIN") {
      // Call the robot's present position its start position (odometry x = 0)
      if (experimentState == STATE_WAITING || experimentState == STATE_HALTED) {
        setPose(0.0f, 0.0f, 0.0f);
        sendEvent("ORIGIN set: this is now the start position");
      }

    } else if (command == "CALIBRATE") {
      if (experimentState == STATE_WAITING) {
        calibrateRequested = true;
        startRequested = true;
      }

    } else if (command == "STOP") {
      if (experimentState == STATE_WAITING || experimentState == STATE_RUNNING || returningHome) {
        stopAndHalt("Stop command received over Wi-Fi.");
      }

    } else if (command == "RESET") {
      sendEvent("RESETTING");
      digitalWrite(6, LOW);
      sendZeroPWM();
      delay(50);
      ESP.restart();

    } else if (command == "LOWPOWER ON" || command == "LOWPOWER OFF") {
      lowPower = (command == "LOWPOWER ON");
      Preferences prefs;
      prefs.begin("robot", false);
      prefs.putBool("lowpower", lowPower);
      prefs.end();
      updateSettingsText();
      setIdlePower(experimentState != STATE_RUNNING); // apply now if waiting or finished
      sendEvent(lowPower ? "LOWPOWER on" : "LOWPOWER off");

    } else if (command == "PING") {
      const char *names[] = {"SETUP", "WAITING", "RUNNING", "HALTED"};
      char line[64];
      snprintf(line, sizeof(line), "PONG %s v%s lowpower=%s", names[experimentState],
               FIRMWARE_VERSION, lowPower ? "on" : "off");
      sendEvent(line);

    } else if (command == "UPDATE") {
      // Only when not running a game or calibration, so the robot is standing still
      if (experimentState == STATE_WAITING || experimentState == STATE_HALTED) {
        remoteUpdate();
      } else {
        sendEvent("UPDATE_REFUSED robot is running; send STOP first");
      }
    }

    packetSize = udp.parsePacket();
  }
}

// READY announcement, with the code version so the logger shows what each robot runs.
void sendReady() {
  char line[48];
  snprintf(line, sizeof(line), "READY v%s%s", FIRMWARE_VERSION, lowPower ? " lowpower" : "");
  sendEvent(line);
}

// Read this robot's ID from its own memory (see ROBOT_ID_DEFAULT near the top).
void loadRobotId() {
  Preferences prefs;
  prefs.begin("robot", false);
  int stored = prefs.getInt("id", 0);
  if (FORCE_ROBOT_ID || stored <= 0) {
    prefs.putInt("id", ROBOT_ID_DEFAULT);
    stored = ROBOT_ID_DEFAULT;
    Serial.print("Stored robot ID ");
    Serial.println(stored);
  }
  prefs.end();
  ROBOT_ID = stored;
  Serial.print("Robot ID ");
  Serial.print(ROBOT_ID);
  Serial.print(", code version ");
  Serial.println(FIRMWARE_VERSION);
}

// UPDATE command: download new code from robot_logger.py on the Mac that sent
// the command, install it and restart. The robot connects OUT to the Mac, which
// the Mac's firewall allows (the Arduino IDE's Wi-Fi upload needs the reverse).
void remoteUpdate() {
  if (!haveLoggerIP) return;
  setIdlePower(false);      // full Wi-Fi responsiveness for the download
  digitalWrite(6, LOW);     // beacon off
  sendZeroPWM();            // motors off
  setLED(0, 255, 255, 100); // Cyan: receiving new code

  char url[64];
  snprintf(url, sizeof(url), "http://%s:%u/robot.bin",
           loggerIP.toString().c_str(), FIRMWARE_HTTP_PORT);
  Serial.print("Updating from ");
  Serial.println(url);
  sendEvent("UPDATING");

  WiFiClient client;
  httpUpdate.rebootOnUpdate(true); // restarts automatically once the new code is installed
  t_httpUpdate_return result = httpUpdate.update(client, url);

  // Only reached if the update did not happen
  char line[120];
  if (result == HTTP_UPDATE_FAILED) {
    snprintf(line, sizeof(line), "UPDATE_FAILED %d %s",
             httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
  } else {
    snprintf(line, sizeof(line), "UPDATE_FAILED no new code received");
  }
  Serial.println(line);
  sendEvent(line);
  if (experimentState == STATE_WAITING) setLED(255, 255, 255, 100); // back to white: ready
  else setLED(0, 0, 255, 100);                                      // back to blue: halted
  setIdlePower(true);
}

// Low-power mode: read the stored setting (default off).
void loadLowPower() {
  Preferences prefs;
  prefs.begin("robot", true);
  lowPower = prefs.getBool("lowpower", false);
  prefs.end();
  updateSettingsText();
  Serial.print("Low-power mode ");
  Serial.println(lowPower ? "ON" : "off");
}

// Wi-Fi power saving. During games (idle = false), and always when low-power
// mode is off: the normal power saving of version c (WIFI_PS_MIN_MODEM).
// While waiting or finished in low-power mode: deeper sleep (WIFI_PS_MAX_MODEM),
// where the radio wakes less often, so commands can take up to ~1 s to arrive.
void setIdlePower(bool idle) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (lowPower && idle) WiFi.setSleep(WIFI_PS_MAX_MODEM);
  else                  WiFi.setSleep(WIFI_PS_MIN_MODEM);
}

void waitForStart() {
  experimentState = STATE_WAITING;
  startRequested = false;
  resetSettings(); // a button press starts the default game
  setIdlePower(true); // waiting: deeper Wi-Fi sleep if in low-power mode
  setLED(255, 255, 255, 100); // White: ready
  Serial.println("Ready. Send START from the Mac, or press the StampC3 button.");
  sendReady();

  uint32_t lastAnnounce = millis();
  while (!startRequested) {
    serviceNetwork();

    // A button press (and release) also starts the run.
    if (digitalRead(STOP_BUTTON_PIN) == LOW) {
      delay(30); // debounce
      while (digitalRead(STOP_BUTTON_PIN) == LOW) {
        serviceNetwork();
        delay(10);
      }
      delay(30);
      startRequested = true;
    }

    // Tell the Mac we're here every 2 s, so robot_logger.py can list ready robots.
    if (uint32_t(millis() - lastAnnounce) >
        (lowPower ? READY_INTERVAL_LOWPOWER_MS : READY_INTERVAL_MS)) {
      sendReady();
      lastAnnounce = millis();
    }
    delay(10);
  }
  playTone(1047, 150); // Start beep
}

void sendLine(const char *line) {
  if (!networkStarted || WiFi.status() != WL_CONNECTED) return;
  IPAddress target = haveLoggerIP ? loggerIP : WiFi.broadcastIP();
  udp.beginPacket(target, LOG_PORT);
  udp.write((const uint8_t *)line, strlen(line));
  udp.endPacket();
}

// Event line: E,robot_id,t_ms,text
void sendEvent(const char *text) {
  char line[128];
  unsigned long t = (experimentState == STATE_RUNNING || experimentState == STATE_HALTED)
                    ? millis() - experimentStart_ms : 0;
  snprintf(line, sizeof(line), "E,%d,%lu,%s", ROBOT_ID, t, text);
  sendLine(line);
}

// Data line (22 fields):
//   D,robot_id,t_ms,cycle,dn1,dn2,dn3,dn4,dn5,on_target,decision,ir_fwd,ir_back_left,
//   ir_back_right,signal,action,demand_left_cps,demand_right_cps,
//   measured_left_cps,measured_right_cps,x_mm,phase
// on_target is what the floor sensors say this cycle; decision is the held switch
// h_j that the robot acts on (they differ only when d > 1).
// dn1..dn5 are the raw floor-sensor readings, left to right (dn1 and dn5 decide
// on_target; dn2 and dn4 steer the line following). x_mm is the odometry distance
// from the start position (forwards positive). Call getPose() before logData().
void logData(const uint16_t raw[5], bool on_target, bool decision,
             int ir_fwd, int ir_back_left, int ir_back_right,
             bool signal, char action, const char *phase) {
  float meas_left  = wheelSpeed.interval_us ? wheelSpeed.counts_per_second[0] : 0.0f;
  float meas_right = wheelSpeed.interval_us ? wheelSpeed.counts_per_second[1] : 0.0f;
  char line[240];
  snprintf(line, sizeof(line), "D,%d,%lu,%lu,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%c,%.1f,%.1f,%.1f,%.1f,%.1f,%s",
           ROBOT_ID, millis() - experimentStart_ms, cycleNo,
           raw[0], raw[1], raw[2], raw[3], raw[4], (int)on_target, (int)decision,
           ir_fwd, ir_back_left, ir_back_right,
           (int)signal, action, lastDemand[0], lastDemand[1],
           meas_left, meas_right, pose.x, phase);
  sendLine(line);
}


// --------------------------------------------------------------------------
// Calibration sequence (CALIBRATE command). See the timetable under
// "Calibration settings" near the top. Every 50 ms it logs the same data as
// the game, labelled with the phase, so thresholds can be set from the CSV.
// --------------------------------------------------------------------------

// Read all sensors once, set this robot's beacon, log one data line, wait 50 ms.
void calSample(const char *phase, bool beaconOn, char action) {
  digitalWrite(6, beaconOn ? HIGH : LOW);

  getSurface();
  left_sensor.updateState( surface.reading[0] );
  right_sensor.updateState( surface.reading[4] );
  uint16_t raw[5];
  for (int i = 0; i < 5; i++) raw[i] = surface.reading[i];
  bool on_target = left_sensor.getState() && right_sensor.getState(); // what the game logic would decide

  int ir_forward    = analogRead( 1 );
  int ir_back_left  = analogRead( 0 );
  int ir_back_right = analogRead( 4 );
  ir_signal.updateState( ir_forward );
  bool signal = !ir_signal.getState(); // what the game logic would decide

  getPose();
  getWheelSpeed();
  logData( raw, on_target, on_target, ir_forward, ir_back_left, ir_back_right, signal, action, phase );
  cycleNo++;
  waitWithStop(50); // also checks the button, serial 's' and Wi-Fi STOP
}

// Stand still, logging, until 'until_ms' after the start of calibration.
void calStillUntil(const char *phase, bool beaconOn, unsigned long until_ms) {
  stopRobot();
  while (millis() - experimentStart_ms < until_ms) {
    calSample(phase, beaconOn, 'H');
  }
}

// This robot's drive test: beacon on, follow the line forward CAL_DRIVE_MM,
// stop, reverse straight back to the start, then hold until the slot ends.
void calDrive(unsigned long slotEnd_ms) {
  getPose();
  const float x0 = pose.x; // distances are measured from here (the origin is kept)

  // Forward leg (line following), stops at CAL_DRIVE_MM or on the safety timeout
  unsigned long legStart = millis();
  while (pose.x - x0 < CAL_DRIVE_MM &&
         millis() - legStart < CAL_LEG_TIMEOUT_MS &&
         millis() - experimentStart_ms < slotEnd_ms) {
    lineFollowing(fwd_vel);
    calSample("drive_fwd", true, 'F');
  }
  stopRobot();
  calSample("drive_pause", true, 'H');

  // Backward leg (straight), stops back at the start or on the safety timeout
  legStart = millis();
  while (pose.x - x0 > 0.0f &&
         millis() - legStart < CAL_LEG_TIMEOUT_MS &&
         millis() - experimentStart_ms < slotEnd_ms) {
    setWheelSpeed( -fwd_vel, -fwd_vel );
    calSample("drive_back", true, 'R');
  }
  stopRobot();

  calStillUntil("hold", false, slotEnd_ms);
}

void runCalibration() {
  experimentStart_ms = millis();
  experimentState = STATE_RUNNING;
  setLED(255, 80, 0, 100); // Orange: calibrating
  sendEvent("CAL_START");

  // Still phases: both robots measure the IR receivers with each beacon pattern
  unsigned long t = CAL_STILL_PHASE_MS;
  calStillUntil("ambient",     false,           t);  t += CAL_STILL_PHASE_MS;
  calStillUntil("beacon_r1",   ROBOT_ID == 1,   t);  t += CAL_STILL_PHASE_MS;
  calStillUntil("beacon_r2",   ROBOT_ID == 2,   t);  t += CAL_STILL_PHASE_MS;
  calStillUntil("beacon_both", true,            t);

  // Drive slots: robot 1 drives while robot 2 holds still, then the reverse
  for (int slot = 1; slot <= 2; slot++) {
    unsigned long slotEnd = t + slot * CAL_SLOT_MS;
    if (slot == ROBOT_ID) {
      sendEvent(slot == 1 ? "CAL_DRIVE robot1" : "CAL_DRIVE robot2");
      calDrive(slotEnd);
    } else {
      calStillUntil("hold", false, slotEnd);
    }
  }

  // Finished
  experimentState = STATE_HALTED;
  digitalWrite(6, LOW);
  stopRobot();
  playTone(440, 500);
  setLED(0, 0, 255, 100); // Blue: finished
  Serial.println("Calibration finished. Send RESET from the Mac to run again.");
  sendEvent("CAL_END");
  haltForever();
}



// --------------------------------------------------------------------------
// Demonstrations. Start reading here before looking at the I2C details below.
// --------------------------------------------------------------------------

void demoSensors() {
  Serial.println("Sensor demo: 5 seconds, with the motors stopped.");
  stopRobot();
  for (int sample = 0; sample < 50; sample++) {
    getSurface();
    getEncoders();
    getPose();
    Serial.print("Surface start us: ");
    Serial.print(surface.timestamp_us);
    Serial.print("  DN1..DN5 us:");
    for (int sensor = 0; sensor < 5; sensor++) {
      Serial.print(' ');
      Serial.print(surface.reading[sensor]);
    }
    Serial.print("  Encoders L/R: ");
    Serial.print(encoders.count[0]);
    Serial.print(' ');
    Serial.println(encoders.count[1]);
    printPose();
    waitWithStop(100);
  }
  // Surface readings are raw RC times, not calibrated reflectance percentages.
  // Encoder counts are cumulative: setPose() does not reset those counts.
}

void demoBuzzer() {
  Serial.println("Buzzer demo: two short tones.");
  playTone(880, 200); // Frequency in Hz, duration in milliseconds.
  waitWithStop(300);
  playTone(660, 200);
  waitWithStop(300);
  playTone(0, 0);    // Frequency zero stops the buzzer.
}

void demoMotorPWM() {
  Serial.println("PWM demo: forwards for 2 seconds, then backwards for 2 seconds.");
  // PWM is NOT a measured speed. The allowed range is -200 to +200.
  // Left is the first argument; right is the second. Positive is forwards.
  setMotorPWM(40, 40);
  waitWithStop(2000);
  stopRobot();
  waitWithStop(500);
  setMotorPWM(-40, -40);
  waitWithStop(2000);
  stopRobot();
  waitWithStop(500);
}

void demoWheelSpeed() {
  Serial.println("Speed demo: demand 300 counts/second on each wheel for 5 seconds.");
  for (int sample = 0; sample < 50; sample++) {
    // The robot now uses its speed PIDs to choose the motor PWM.
    // These are encoder counts/second, NOT PWM and NOT millimetres/second.
    // Repeating the same demand refreshes the 15-second command timeout.
    setWheelSpeed(300.0f, 300.0f);
    getWheelSpeed();
    printWheelSpeed();
    waitWithStop(100);
  }
  stopRobot(); // A zero PWM command cancels speed control and stops both motors.
  waitWithStop(500);
}

void demoHeadingTurn() {
  Serial.println("Heading demo: turn towards +90 degrees with zero forward velocity.");
  stopRobot();
  waitWithStop(500);
  setPose(0.0f, 0.0f, 0.0f); // Call the present position/heading the origin.
  waitWithStop(50);          // Let the 32U4 apply that requested pose.
  for (int sample = 0; sample < 80; sample++) {
    setHeading(HALF_PI_RAD, 0.0f);
    getPose();
    printPose();
    waitWithStop(100);
  }
  // This demo observes the heading for 8 seconds, then stops. It does not claim
  // the target was reached. The gains need tuning on your physical robot.
  stopRobot();
  waitWithStop(500);
}

void demoHeadingDrive() {
  Serial.println("Heading/drive demo: steer towards +90 degrees while moving at 50 mm/s.");
  stopRobot();
  waitWithStop(500);
  setPose(0.0f, 0.0f, 0.0f);
  waitWithStop(50);
  for (int sample = 0; sample < 50; sample++) {
    // Heading is absolute in the odometry frame. Unlike setWheelSpeed(), the
    // second argument here is forward body velocity in millimetres/second.
    setHeading(HALF_PI_RAD, 50.0f);
    getPose();
    printPose();
    waitWithStop(100);
  }
  stopRobot();
  waitWithStop(500);
}

void demoGoto() {
  Serial.println("Goto demo: x=150 mm, y=100 mm, final heading=+90 degrees.");
  stopRobot();
  waitWithStop(500);
  setPose(0.0f, 0.0f, 0.0f);
  waitWithStop(50);
  goToPose(150.0f, 100.0f, HALF_PI_RAD);

  // Send the destination ONCE, then observe its status. Status reads do not
  // refresh the command timeout, so an unfinished move times out after 15 s.
  // This makes the demo bounded without hiding the firmware's timeout behaviour.
  // Do not blindly put goToPose() in this loop: sending a target after completion
  // starts a new move. Longer tasks need a deliberate refresh policy.
  unsigned long started = millis();
  while (millis() - started < 20000) {
    getGotoStatus();
    Serial.print("Goto request ");
    Serial.print(gotoStatus.request_id);
    Serial.print("  state=");
    Serial.print(gotoStatus.state);
    Serial.print("  phase=");
    Serial.print(gotoStatus.phase);
    Serial.print("  elapsed ms=");
    Serial.print(gotoStatus.elapsed_ms);
    Serial.print("  distance error mm=");
    Serial.print(gotoStatus.distance_error_mm, 2);
    Serial.print("  final heading error rad=");
    Serial.println(gotoStatus.heading_error_rad, 3);

    // State: 0 idle, 1 running, 2 complete, 3 cancelled, 4 timeout, 5 error.
    // Phase: 0 pending, 1 align, 2 drive, 3 final heading, 4 settling.
    // Errors can be NaN just after acceptance, before the first control update.
    if (gotoStatus.state == GOTO_STATUS_COMPLETE) {
      Serial.println("Goto completed according to the robot's odometry.");
      stopRobot();
      return;
    }
    if (gotoStatus.state != GOTO_STATUS_RUNNING) {
      stopAndHalt("Goto ended without completion; see the state printed above.");
    }
    waitWithStop(100);
  }
  stopAndHalt("Master stopped waiting for goto status after 20 seconds.");
}

// --------------------------------------------------------------------------
// Small robot functions. Each command fills a packet and sends its bytes.
// The struct fields and register numbers are defined in i2c_datatypes.h.
// --------------------------------------------------------------------------

void setMotorPWM(int16_t left, int16_t right) {
  RobotMotors_t command = {{left, right}};
  sendCommand(REGISTER_SET_MOTORS, (const uint8_t *)&command, sizeof(command));
  lastDemand[0] = 0.0f; // PWM commands cancel speed control
  lastDemand[1] = 0.0f;
}

void stopRobot() {
  setMotorPWM(0, 0); // Cancels speed, heading or goto control as well as stopping PWM.
}

void setWheelSpeed(float left, float right) {
  RobotWheelSpeedDemand_t command = {{left, right}};
  sendCommand(REGISTER_SET_WHEEL_SPEED, (const uint8_t *)&command, sizeof(command));
  lastDemand[0] = left;  // Kept for logging
  lastDemand[1] = right;
}

void setLeftPIDGains(float kp, float ki, float kd) {
  RobotPIDGains_t command = {kp, ki, kd};
  sendCommand(REGISTER_SET_LEFT_PID_GAINS, (const uint8_t *)&command, sizeof(command));
}

void setRightPIDGains(float kp, float ki, float kd) {
  RobotPIDGains_t command = {kp, ki, kd};
  sendCommand(REGISTER_SET_RIGHT_PID_GAINS, (const uint8_t *)&command, sizeof(command));
}

void getLeftPIDGains() {
  readData(REGISTER_GET_LEFT_PID_GAINS, (uint8_t *)&leftPIDGains, sizeof(leftPIDGains));
}

void getRightPIDGains() {
  readData(REGISTER_GET_RIGHT_PID_GAINS, (uint8_t *)&rightPIDGains, sizeof(rightPIDGains));
}

void demoPIDGains() {
  stopRobot();
  // Edit these numbers to try other gains. Changes last until the robot resets.
  // Each valid write resets just that wheel's PID history at its next update.
  setLeftPIDGains(0.10f, 2.5f, 0.0f);
  setRightPIDGains(0.10f, 2.5f, 0.0f);
  // An I2C ACK alone does not prove the gains were valid: read them back.
  getLeftPIDGains();
  getRightPIDGains();
  Serial.print("Left Kp, Ki, Kd: ");
  Serial.print(leftPIDGains.kp, 4); Serial.print(", ");
  Serial.print(leftPIDGains.ki, 4); Serial.print(", ");
  Serial.println(leftPIDGains.kd, 6);
  Serial.print("Right Kp, Ki, Kd: ");
  Serial.print(rightPIDGains.kp, 4); Serial.print(", ");
  Serial.print(rightPIDGains.ki, 4); Serial.print(", ");
  Serial.println(rightPIDGains.kd, 6);
}

void setHeading(float heading_rad, float forward_mm_s) {
  RobotHeadingDemand_t command = {heading_rad, forward_mm_s};
  sendCommand(REGISTER_SET_HEADING, (const uint8_t *)&command, sizeof(command));
}

void goToPose(float x_mm, float y_mm, float theta_rad) {
  RobotGotoCommand_t command = {x_mm, y_mm, theta_rad};
  sendCommand(REGISTER_SET_GOTO, (const uint8_t *)&command, sizeof(command));
}

void setPose(float x_mm, float y_mm, float theta_rad) {
  // Changes the estimated pose; it does NOT move the robot to these coordinates.
  // It cancels a running goto because the coordinate frame is being changed.
  RobotPose_t command = {x_mm, y_mm, theta_rad};
  sendCommand(REGISTER_SET_POSE, (const uint8_t *)&command, sizeof(command));
}

void playTone(uint16_t frequency_hz, uint16_t duration_ms) {
  RobotBuzzer_t command = {frequency_hz, duration_ms};
  sendCommand(REGISTER_SET_BUZZER, (const uint8_t *)&command, sizeof(command));
}

void getSurface() {
  readData(REGISTER_GET_SURFACE, (uint8_t *)&surface, sizeof(surface));
}

void getEncoders() {
  readData(REGISTER_GET_ENCODERS, (uint8_t *)&encoders, sizeof(encoders));
}

void getPose() {
  readData(REGISTER_GET_POSE, (uint8_t *)&pose, sizeof(pose));
}

void getWheelSpeed() {
  readData(REGISTER_GET_WHEEL_SPEED, (uint8_t *)&wheelSpeed, sizeof(wheelSpeed));
}

void getGotoStatus() {
  readData(REGISTER_GET_GOTO_STATUS, (uint8_t *)&gotoStatus, sizeof(gotoStatus));
}

void printPose() {
  Serial.print("Pose: x mm="); Serial.print(pose.x, 2);
  Serial.print("  y mm="); Serial.print(pose.y, 2);
  Serial.print("  theta rad="); Serial.println(pose.theta, 3);
}

void printWheelSpeed() {
  if (wheelSpeed.interval_us == 0) {
    Serial.println("Waiting for the first wheel-speed measurement.");
    return;
  }
  Serial.print("Measured counts/s L/R: ");
  Serial.print(wheelSpeed.counts_per_second[0], 1);
  Serial.print(' ');
  Serial.print(wheelSpeed.counts_per_second[1], 1);
  Serial.print("  sample end us="); Serial.print(wheelSpeed.timestamp_us);
  Serial.print("  interval us="); Serial.println(wheelSpeed.interval_us);
}

// --------------------------------------------------------------------------
// Startup readiness and the I2C exchange.
// --------------------------------------------------------------------------

void waitForRobot() {
  setLED(255, 255, 0, 100); // Yellow: waiting for the robot, without needing USB.
  const uint32_t started = millis();
  while (uint32_t(millis() - started) < ROBOT_STARTUP_TIMEOUT_MS) {
    // An address-only probe asks whether the slave is listening. It sends no
    // register or command, so it cannot start the motors or renew their timeout.
    // Do not use selectRegister() here: it deliberately halts on the first error.
    Wire.beginTransmission(ROBOT_I2C_ADDR);
    if (Wire.endTransmission() == 0) return;
    waitWithStop(50); // Retry gently; the button and serial stop still work.
  }
  stopAndHalt("Robot did not respond during startup. Check robot power and I2C wiring.");
}

void selectRegister(uint8_t reg) {
  Wire.beginTransmission(ROBOT_I2C_ADDR); // Address 0x08 is the robot.
  Wire.write(reg);                      // One byte selects the operation.
  if (Wire.endTransmission() != 0) {
    stopAndHalt("I2C register selection failed. Check robot power and connection.");
  }
}

void sendCommand(uint8_t reg, const uint8_t *data, size_t length) {
  selectRegister(reg);
  // MikeFirmware expects TWO separate writes: register first, payload second.
  // Combining the register and payload into one write will not work.
  Wire.beginTransmission(ROBOT_I2C_ADDR);
  size_t written = Wire.write(data, length);
  uint8_t error = Wire.endTransmission();
  if (written != length || error != 0) {
    stopAndHalt("I2C command write failed.");
  }
  // An acknowledgement means the transaction arrived. It does not prove a
  // physical movement happened or that an out-of-range command was accepted.
}

void readData(uint8_t reg, uint8_t *data, size_t length) {
  selectRegister(reg);
  size_t received = Wire.requestFrom((uint8_t)ROBOT_I2C_ADDR, length);
  if (received != length) {
    while (Wire.available()) Wire.read(); // Discard an incomplete reply.
    stopAndHalt("I2C reply had the wrong length.");
  }
  for (size_t i = 0; i < length; i++) {
    int value = Wire.read();
    if (value < 0) stopAndHalt("I2C reply ended unexpectedly.");
    data[i] = (uint8_t)value;
  }
  // The casts at the call sites mean: treat this struct as a sequence of bytes.
  // & supplies its address; sizeof supplies its byte count. Both processors
  // use the same packed layout, little-endian integers and 32-bit floats.
}

// --------------------------------------------------------------------------
// Stop handling. Keeping waits in short pieces lets the button/Serial/Wi-Fi work.
// --------------------------------------------------------------------------

void waitWithStop(unsigned long duration_ms) {
  const uint32_t started = millis();
  while (uint32_t(millis() - started) < duration_ms) {
    serviceNetwork(); // OTA uploads and Mac commands (START/STOP/RESET/PING)
    if (digitalRead(STOP_BUTTON_PIN) == LOW) stopAndHalt("Button pressed.");
    while (Serial.available()) {
      char letter = Serial.read();
      if (letter == 's' || letter == 'S') stopAndHalt("Serial stop requested.");
    }
    uint32_t remaining = duration_ms - uint32_t(millis() - started);
    if (remaining > 0 && remaining <= duration_ms) delay(remaining < 10 ? remaining : 10);
  }
}

// Raw zero-PWM command that does not go through sendCommand(), so it is safe
// to use from error handlers. Returns true if the robot acknowledged it.
bool sendZeroPWM() {
  Wire.beginTransmission(ROBOT_I2C_ADDR);
  Wire.write((uint8_t)REGISTER_SET_MOTORS);
  uint8_t error = Wire.endTransmission();
  if (error == 0) {
    const uint8_t zeros[4] = {0, 0, 0, 0}; // Two int16_t PWM values, both zero.
    Wire.beginTransmission(ROBOT_I2C_ADDR);
    Wire.write(zeros, sizeof(zeros));
    error = Wire.endTransmission();
  }
  return error == 0;
}

void stopAndHalt(const char *reason) {
  experimentState = STATE_HALTED;
  digitalWrite(6, LOW);   // Beacon off
  setLED(255, 0, 0, 100); // Red: this run has stopped.
  Serial.println(reason);
  // Do not call sendCommand(): if the bus has failed, calling its error
  // handler from itself would repeat forever.
  if (sendZeroPWM()) Serial.println("Stop sent. Send RESET from the Mac or press Reset to run again.");
  else Serial.println("Stop could not be confirmed; the robot's command timeout remains active.");

  char line[100];
  snprintf(line, sizeof(line), "HALT %s", reason);
  sendEvent(line);
  haltForever();
}

// Stay stopped, but keep Wi-Fi alive so new code can be uploaded and
// RESET can be sent from the Mac.
void haltForever() {
  setIdlePower(true); // finished: deeper Wi-Fi sleep if in low-power mode
  while (true) {
    serviceNetwork();
    delay(10);
  }
}

// --------------------------------------------------------------------------
// StampC3 LED helper functions
// --------------------------------------------------------------------------
uint8_t LED_rOffset;
uint8_t LED_gOffset;
uint8_t LED_bOffset;
rmt_data_t led_data[24];

bool setupLED() {
  LED_rOffset = (0x12 >> 4) & 0x03;
  LED_gOffset = (0x12 >> 2) & 0x03;
  LED_bOffset = 0x12 & 0x03;
  rmt_reserve_memsize_t rmt_mem = RMT_MEM_NUM_BLOCKS_1;
  if (rmtInit(2, RMT_TX_MODE, rmt_mem, 10000000) == false) {
    return false;
  }

  for (int i = 0; i < 24; i++) {
    led_data[i].level0 = 1;
    led_data[i].duration0 = 4;
    led_data[i].level1 = 0;
    led_data[i].duration1 = 8;
  }

  setLED(255, 128, 178, 20);
  return true;
}

bool updateLED() {
  // A status indicator must not hold up startup or a motor-stop command.
  // rmtWrite returns false on a timeout; the rest of the sketch can continue.
  return rmtWrite(2, led_data, 24, 20);
}

void setLED(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
  r = (uint8_t)constrain(r, 0, 255);
  g = (uint8_t)constrain(g, 0, 255);
  b = (uint8_t)constrain(b, 0, 255);
  brightness = constrain(brightness, 0, 255);
  if (lowPower) brightness = max(brightness / LED_DIM_DIVISOR, 4); // low-power: dimmer, still visible

  uint8_t p[3];
  p[LED_rOffset] = r * brightness / 255;
  p[LED_gOffset] = g * brightness / 255;
  p[LED_bOffset] = b * brightness / 255;

  uint32_t color = p[0] << 16 | p[1] << 8 | p[2];
  for (int bit = 0; bit < 24; bit++) {
    if (color & (1 << (23 - bit))) {
      led_data[bit].level0 = 1;
      led_data[bit].duration0 = 8;
      led_data[bit].level1 = 0;
      led_data[bit].duration1 = 4;
    } else {
      led_data[bit].level0 = 1;
      led_data[bit].duration0 = 4;
      led_data[bit].level1 = 0;
      led_data[bit].duration1 = 8;
    }
  }
  updateLED();
}
