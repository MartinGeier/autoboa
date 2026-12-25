#include <SPI.h>
#include <SD.h>
#include <Ticker.h>
#include <math.h>
#include <TinyGPS++.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include <LSM303.h>
#include <ESP32Servo.h>

// Prepare the SW for use
// 1. Calibrate the compass using the Calibrate example from the LSM303 library
// 2. Calibrate the magnetometer using the Calibrate example from the LSM303 library
// 3. Update the magnetic declination value in the readCompass() function below to match the location the buoy will be used
// 4. Update the battery voltage correction value by measuring the actual battery voltage and 
//    comparing it to the indicated value of the ADC
// 5. Set the LEFT_MOTOR_DIRECTION and RIGHT_MOTOR_DIRECTION 

#define SerialMon Serial

// Wi-Fi
// The buoy joins whichever of these networks is in range (all use the same password).
#define WIFI_PASSWORD "50035003"
const char* WIFI_SSIDS[] = {
  "Martin's Pixel 10a",              // phone hotspot (straight apostrophe)
  "Martin\xE2\x80\x99s Pixel 10a",   // same name with the curly apostrophe (U+2019) Android may use
  "Pixel_5"                          // old hotspot name, fallback until the rename is confirmed
};
#define WIFI_BOOT_WAIT_MS 15000         // at power-up, wait at most this long for Wi-Fi, then carry on without it
#define WIFI_RETRY_INTERVAL_MS 10000    // while disconnected, scan for a known network this often
#define WIFI_CONNECT_TIMEOUT_MS 15000   // give up on a connection attempt after this long and scan again
bool wifiWasConnected = false;
bool otaStarted = false;                // OTA is started on the first Wi-Fi connection
WiFiClient wifiClient;


// MQTT Broker
const char* mqtt_server = "broker.hivemq.com"; 
const int mqtt_port = 1883; // Default MQTT port
String baseTopicPath = "autoboa/";
PubSubClient mqttClient(wifiClient);


// GPS (pin names from the ESP32's point of view)
int GPS_TX = 32;   // ESP32 -> NEO-6M RX (J4 pin 4). Was GPIO35, which is input-only and could never transmit.
int GPS_RX = 34;   // NEO-6M TX -> ESP32 (J4 pin 3)
HardwareSerial& SerialGPS = Serial2;  // hardware UART: reliable at 38400 baud even while WiFi is busy
TinyGPSPlus gps;
TinyGPSCustom gpsFixQuality(gps, "GPGGA", 6);  // 1 = plain GPS fix, 2 = differential (EGNOS/SBAS) fix

// GPS receiver setup, sent as u-blox UBX commands at every boot
// (the NEO-6M loses its settings without backup power, so the firmware re-applies them each time)
#define GPS_DEFAULT_BAUD 9600      // NEO-6M factory default
#define GPS_FAST_BAUD 38400
#define GPS_FAST_RATE_HZ 5         // position updates per second once configured
int gpsRateHz = 1;                 // actual update rate (stays 1 Hz if the setup fails)
String gpsConfigStatus = "not configured";


// magnetometer
LSM303 compass;
int SDAPIN = 21;
int SCLPIN = 22;


// Navigation
// Startup timing in seconds. (The old point counts of 60/120 counted each fix twice, once per GGA
// and once per RMC sentence, so they really meant about 30 s + 30 s.)
#define INITIAL_DISCARD_SECONDS 30        // discard fixes after startup to avoid initial incorrect readings
#define TARGET_AVERAGING_SECONDS 30       // then average fixes this long to get a stable target
// In between, wait for the GPS to settle: right after power-up a target was once set 5 m off (HDOP 1.7, no EGNOS)
#define GPS_SETTLED_HDOP 1.5              // HDOP must be at or below this, with EGNOS corrections (fix quality 2)...
#define GPS_SETTLED_SECONDS 15            // ...without interruption for this long
#define GPS_SETTLE_TIMEOUT_S 180          // give up waiting this long after the discard period
int initialDiscardPointCount = INITIAL_DISCARD_SECONDS;                     // in fixes; scaled by applyGpsRate()
int targetPointCount = INITIAL_DISCARD_SECONDS + TARGET_AVERAGING_SECONDS;  // in fixes; scaled by applyGpsRate()
#define RADIUS_OF_EARTH 6371000           // Earth's radius in meters
double lat,  lon;                         // working coordinates
double smoothedLat = 0.0;
double smoothedLon = 0.0;
#define GPS_ALPHA_1HZ 0.25           // Smoothing factor per second between 0 and 1; higher is less smooth but more responsive
                                     // 0.05 at 1 Hz lagged ~20 s behind the real position, causing overshoot
double gpsAlpha = GPS_ALPHA_1HZ;     // per-fix factor giving the same smoothing per second at any rate; see applyGpsRate()
double targetLat = 0.0;
double targetLon = 0.0;
double targetBearing = 0.0;        // current bearing to target
double targetDistance = 0.0;       // current distance to target
int pointCounter = 0;
int satelliteCount = 0;
int hdop = 0;


// compass
double heading = 0.0;                 // current heading of bouy
double smoothedHeading = 0.0;         // smoothed heading
#define HEADING_ALPHA 0.5             // smoothing factor for heading, smoothing factor between 0 and 1; higher is less smooth but more responsive
                                      // 0.2 lagged ~0.5 s, i.e. ~20 deg behind while rotating at 40 deg/s
#define COMPASS_READ_INTERVAL_MS 100  // Interval between compass readings in milliseconds
#define MAGNETIC_DECLINATION 3.5      // degrees east, magnetic -> true north (northern Italy, ~46.3 N 11.3 E)
#define HEADING_OFFSET 84.0           // degrees added because the sensor's X axis points to port, not to the bow:
                                      // average of (true - shown) over N/E/S/W, measured 2026-12-25
// Accelerometer zero offsets (raw units, ~16500 = 1 g), from the same recording as the compass calibration.
// This sensor reads 0.18 g too low on Z, so the buoy seemed to lean 11 deg when upright. With the steep
// magnetic field here every degree of false lean gives ~2 deg of heading error (was +/-14 deg around the circle).
#define ACC_OFFSET_X -230.0
#define ACC_OFFSET_Y -30.0
#define ACC_OFFSET_Z -3010.0
bool newHeadingAvailable = false;     // set by readCompass(), consumed by the PID so it runs once per compass sample


// Battery
#define BATT_ADC_PIN 33
#define R1 100000.0
#define R2 27000.0
#define BATT_VOLTAGE_CORRECTION 1.02375 // Correction factor for battery voltage


// station keeping
// The NEO-6M wanders 2-5 m, so the radii must be larger than the GPS noise or the buoy hunts constantly.
#define DEAD_ZONE_RADIUS 3.0       // Meters - stop the motors once inside this radius
#define RESUME_RADIUS 5.0          // Meters - after stopping, only restart once drifted beyond this radius (hysteresis)
#define HOLDING_RADIUS 6.0         // Meters - inside this radius slow down ("Fine Positioning")
bool holdingPosition = true;       // true while stopped inside the dead zone (buoy starts at its target)


// PID Navigation
#define HEADING_KP 2.0             // Proportional gain for heading correction
#define HEADING_KI 0.1             // Integral gain for heading correction (only active while driving forward)
#define HEADING_KD 0.5             // Derivative gain, applied to the measured turn rate (deg/s)
#define HEADING_INTEGRAL_LIMIT 100.0 // Anti-windup limit for the integral (deg*s); max contribution = KI * limit
#define ROTATE_ENTER_ERROR 45.0    // Degrees - start rotating in place when the heading error exceeds this
#define ROTATE_EXIT_ERROR 15.0     // Degrees - stop rotating in place and drive forward below this (hysteresis)
#define GPS_FIX_TIMEOUT_MS 3000    // stop the motors when the last GPS fix is older than this
#define MAX_MOTOR_SPEED 100        // Maximum motor speed (0-100), used when far away or when wind/current demand it
#define CRUISE_MOTOR_SPEED 50      // Forward speed at HOLDING_RADIUS; falls to MIN at DEAD_ZONE_RADIUS
#define FULL_POWER_RADIUS 15.0     // Meters - forward speed rises from CRUISE to MAX between HOLDING_RADIUS and here
#define MIN_MOTOR_SPEED 20         // Minimum motor speed to overcome friction
#define ROTATION_SPEED 30          // Normal speed for pure rotation

// Extra power while there is no progress (strong wind or current), in percent points on top of the normal speed
#define DRIVE_CHECK_MS 4000        // every so often, check whether the distance to the target has shrunk...
#define DRIVE_MIN_PROGRESS_M 0.3   // ...by at least this much; if not, add power
#define DRIVE_GOOD_PROGRESS_M 1.0  // ...by more than this: ease off
#define TURN_CHECK_MS 2000         // same for turning in place, using the heading error
#define TURN_MIN_PROGRESS_DEG 10.0
#define TURN_GOOD_PROGRESS_DEG 40.0
#define BOOST_STEP_UP 15
#define BOOST_STEP_DOWN 10
int turnDirection = 0;               // +1 right, -1 left, 0 = not turning in place
int driveBoost = 0;
int turnBoost = 0;
unsigned long driveCheckMillis = 0;  // 0 = start a new measurement
unsigned long turnCheckMillis = 0;
double driveCheckDistance = 0.0;
double turnCheckError = 0.0;
#define ENABLE_FORWARD_DRIVE true  // false = stop the motors once aligned (for testing rotation only)

// Steering direction. Positive steering means "turn right (clockwise)".
// headingError = targetBearing - heading is positive when the target is clockwise (to the right) of the bow,
// so this is +1. (It was -1 while the heading formula was mirrored, which partly hid that bug.)
// To check: watch HeadingError on MQTT. While it is positive the buoy must turn clockwise.
// If it turns the other way, a motor is swapped or reversed: fix LEFT/RIGHT_MOTOR_DIRECTION or the pins.
#define STEERING_SIGN 1

double headingError = 0.0;
double headingErrorIntegral = 0.0;
double previousPidHeading = 0.0;   // heading at the previous PID update, for the derivative
unsigned long lastNavigationUpdate = 0;
double navigationDeltaTime = 0.0;
bool rotatingInPlace = true;       // rotate/forward mode, switched with hysteresis
unsigned long lastHeadingErrorPublish = 0;
unsigned long lastPidOutputPublish = 0;


// RGB LED pins
#define LED_RED_PIN 25
#define LED_GREEN_PIN 26
#define LED_BLUE_PIN 27


// Motor control pins
#define LEFT_MOTOR_PIN 18
#define RIGHT_MOTOR_PIN 19

// ESC neutral points (may need individual calibration)
#define LEFT_MOTOR_NEUTRAL 1500
#define RIGHT_MOTOR_NEUTRAL 1500

// Motor direction (1 = normal, -1 = inverted)
#define LEFT_MOTOR_DIRECTION 1
#define RIGHT_MOTOR_DIRECTION -1

// Motor Objects
Servo leftMotor;
Servo rightMotor;

// Publish-on-change trackers
int lastLeftMotorSpeed = 999;
int lastRightMotorSpeed = 999;
String lastNavigationState = "";
String lastNavigationMode = "";
String lastStopState = "";

bool stopFlag = false;
// Dry run: navigation runs and publishes everything (including the commanded motor speeds),
// but the ESCs only ever get the neutral signal. Toggled via autoboa/dryrun ("on"/"off"), off at boot.
bool dryRun = false;

// autoboa/restart and autoboa/settarget are ignored for this long after (re)connecting to MQTT, so a
// stale retained message on those topics can't reboot the buoy or move its target on every reconnect
#define COMMAND_GRACE_MS 5000
unsigned long mqttConnectedAt = 0;
#define MAX_TARGET_JUMP_M 500.0    // settarget <lat>,<lon> refuses targets farther than this (typo guard)

// Latest values kept for the JSON telemetry (autoboa/telemetry, once per second)
double batteryVoltage = 0.0;
double lastPidOutput = 0.0;
unsigned long lastGpsFixMillis = 0;   // millis() of the last handled GPS fix, 0 = none yet
#define TELEMETRY_INTERVAL_MS 1000

// Forward declarations for change-aware publishers
void publishNavigationState(const String& state);
void publishNavigationMode(const String& mode);
void publishStopState(const String& state);
void publishHeadingErrorIfDue(double value);
void publishPidOutputIfDue(double value);
void resetHeadingPid();


void setup()
{
  SerialMon.begin(9600);
  delay(2000);

  // Initialize motor PWM channels
  setupMotors();

  setup_wifi();

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(1024);  // default 256 bytes is too small for the JSON telemetry

  Serial.println("Starting setup...");
  configureGps();
  // OTA is started by maintainWifi() as soon as Wi-Fi is connected (now, or later in the background)

  // compass setup
  Wire.begin();
  compass.init();
  compass.enableDefault();
  // enableDefault() measures the magnetic field only 7.5x/s (DLHC) or 6.25x/s (D), slower than the
  // 10x/s readCompass() polls, so some readings would repeat and jolt the PID's turn rate.
  if (compass.getDeviceType() == LSM303::device_DLHC) {
    compass.writeMagReg(LSM303::CRA_REG_M, 0x14);  // DO = 101: 30 Hz
  } else if (compass.getDeviceType() == LSM303::device_D) {
    compass.writeReg(LSM303::CTRL5, 0x6C);         // M_ODR = 011: 25 Hz, high resolution
  }
  /*
  Calibration values; the default values of +/-32767 for each axis
  lead to an assumed magnetometer bias of 0. Use the Calibrate example
  program to determine appropriate values for your particular unit.
  */
  // Ellipsoid fit (centre -/+ radius per axis) to 3463 raw samples in all orientations, recorded with
  // CompassCalbration on 2026-12-25 with the buoy fully assembled
  compass.m_min = (LSM303::vector<int16_t>){ -467, -476, -517};
  compass.m_max = (LSM303::vector<int16_t>) { +635, +664, +399};

  // Initialize RGB LED pins
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN, OUTPUT);

  // Turn LED red initially to signal the bouy is acquiring GPS position
  setLedRed();

  // Set up battery ADC pin
  pinMode(BATT_ADC_PIN, INPUT);

  Serial.println("End of setup");
}

void loop()
{
  // wifi
  maintainWifi();

  // mqtt
  if (!mqttClient.connected()) {
    reconnect();
  }
  mqttClient.loop();

  // Re-publish "connected" once a minute: after a restart the broker can publish the old session's
  // "disconnected" will message after the new "connected", leaving a wrong retained MqttState
  static unsigned long lastMqttStatePublish = 0;
  if (mqttClient.connected() && millis() - lastMqttStatePublish >= 60000) {
    mqttClient.publish((baseTopicPath + "MqttState").c_str(), "connected", true);
    lastMqttStatePublish = millis();
  }

  // get GPS coordinates
  getGPSPosition(lat, lon);

  // read compass
  readCompass();

  // read battery
  readBatteryVoltage();

  // set led
  setLed();

  // navigate to target
  navigateToTarget();

  // bring the motors step by step to the commanded speed
  updateMotorRamp();

  // one JSON message with all values from the same moment
  publishTelemetry();

  if (otaStarted) {
    ArduinoOTA.handle();
  }
  delay(10);
}

void setLed() {
  if(targetLat == 0) {
    setLedRed();    // set led to red indicating buoy does not have a target position
  } else if(holdingPosition) {
    setLedGreen();  // set led to green indicating buoy is at target position
  } else {
    setLedBlue();   // set led to blue indicating buoy is applying thrust to reach target position
  }
}

void getGPSPosition(double& lat, double& lon) {
  static unsigned long lastAcquiringPublish = 0;
  static bool acquired = false;

  // Process more GPS data per loop iteration
  unsigned long startTime = millis();
  while (SerialGPS.available() > 0 && (millis() - startTime) < 5) { // Process for up to 5ms
    char output = SerialGPS.read();
    gps.encode(output);

    if (gps.location.isUpdated()) {
      // Each fix arrives twice (GGA and RMC sentences both carry the position): only handle it once
      static uint32_t lastFixTime = 0xFFFFFFFF;
      uint32_t fixTime = gps.time.value();
      if (fixTime == lastFixTime) {
        gps.location.lat();  // reading clears the updated flag
        continue;
      }
      lastFixTime = fixTime;

      // ✅ Got a valid GPS fix
      lat = gps.location.lat();
      lon = gps.location.lng();
      lastGpsFixMillis = millis();
      satelliteCount = gps.satellites.value();
      hdop = gps.hdop.value();
      smoothCoordinates(lat, lon);
      aquireTargetPosition(lat, lon);
      targetBearing = calculateBearing(smoothedLat, smoothedLon, targetLat, targetLon);
      targetDistance = calculateDistance(smoothedLat, smoothedLon, targetLat, targetLon);
      writeGpsInfo();
      acquired = true;
      return;
    }
  }

  // Still acquiring → publish only every 5 seconds
  if (!acquired && millis() - lastAcquiringPublish >= 5000) {
    publishTopic("Log", "Acquiring GPS position...");
    lastAcquiringPublish = millis();
  }
}

void writeGpsInfo() {
  // At 5 Hz, printing and publishing every fix would saturate the 9600 baud serial monitor and flood MQTT
  static unsigned long lastGpsInfoWrite = 0;
  if (lastGpsInfoWrite != 0 && millis() - lastGpsInfoWrite < 1000) {
    return;
  }
  lastGpsInfoWrite = millis();

  if (gpsFixQuality.isValid()) {
    publishTopic("FixQuality", String(gpsFixQuality.value()));  // 1 = plain GPS, 2 = EGNOS-corrected
  }

  Serial.print("lat: "); 
  Serial.print(lat, 8);
  Serial.print(" | ");
  Serial.print("lon: "); 
  publishTopic("RawPosition", lat, lon);
  Serial.print(lon, 8);
  Serial.print(" | ");
  Serial.print("slat: "); 
  Serial.print(smoothedLat, 8);
  Serial.print(" | ");
  Serial.print("slon: "); 
  Serial.print(smoothedLon, 8);
  publishTopic("SmoothedPosition", smoothedLat, smoothedLon);
  Serial.print("   |   ");
  Serial.print("tlat: "); 
  Serial.print(targetLat, 8);
  Serial.print(" | ");
  Serial.print("tlon: "); 
  Serial.print(targetLon, 8);
  publishTopic("TargetPosition", targetLat, targetLon);
  Serial.print("   |   ");
  Serial.print("dtt: "); 
  Serial.print(targetDistance, 2);
  publishTopic("TargetDistance", targetDistance);
  Serial.print("   |   ");
  Serial.print("btt: "); 
  Serial.print(targetBearing, 0);
  publishTopic("TargetBearing", targetBearing);
  Serial.print("   |   ");
  Serial.print("sat: "); 
  Serial.print(satelliteCount, 0);
  publishTopic("SatelliteCount", satelliteCount);
  Serial.print("   |   ");
  Serial.print("hdop: "); 
  Serial.print(hdop, 0);
  publishTopic("HDOP", hdop);
  Serial.print("   |   ");
  Serial.print("herr: ");
  Serial.print(headingError, 1);
  publishHeadingErrorIfDue(headingError);
  Serial.println();
}

// The target is the plain average of the raw fixes after the discard period.
// (It used to be the smoothed position, which with more responsive GPS smoothing would be noisier.)
double targetSumLat = 0.0;
double targetSumLon = 0.0;
int targetSampleCount = 0;

// True once the GPS has settled after power-up: EGNOS-corrected fix and good HDOP without interruption for
// GPS_SETTLED_SECONDS, or after waiting GPS_SETTLE_TIMEOUT_S whatever the quality (poor sky view).
// Called once per fix at the end of the startup discard period.
bool gpsSettled() {
  static unsigned long goodSince = 0;    // 0 = quality currently not good enough
  static unsigned long waitStart = 0;
  static unsigned long lastLog = 0;
  unsigned long now = millis();
  if (waitStart == 0) waitStart = now;

  bool good = gpsFixQuality.isValid() && atoi(gpsFixQuality.value()) == 2 && hdop > 0 && hdop <= GPS_SETTLED_HDOP * 100;
  if (!good) {
    goodSince = 0;
  } else if (goodSince == 0) {
    goodSince = now;
  }

  String quality = "HDOP " + String(hdop / 100.0, 2) + ", fix quality " +
                   (gpsFixQuality.isValid() ? gpsFixQuality.value() : "?");
  if (goodSince != 0 && now - goodSince >= GPS_SETTLED_SECONDS * 1000UL) {
    publishTopic("Log", "GPS settled (" + quality + "), averaging the target");
    return true;
  }
  if (now - waitStart >= GPS_SETTLE_TIMEOUT_S * 1000UL) {
    publishTopic("Log", "GPS not settled after " + String(GPS_SETTLE_TIMEOUT_S) + " s (" + quality +
                        "), averaging the target anyway");
    return true;
  }
  if (lastLog == 0 || now - lastLog >= 15000) {
    publishTopic("Log", "Waiting for the GPS to settle (" + quality + ")");
    lastLog = now;
  }
  return false;
}

void aquireTargetPosition(double newLat, double newLon) {
  // At power-up, don't start averaging the target while the position is still drifting into place.
  // "settarget here" starts beyond this point, so it isn't held up.
  if (pointCounter == initialDiscardPointCount && !gpsSettled()) {
    return;
  }

  if (pointCounter > initialDiscardPointCount && pointCounter <= targetPointCount) {
    targetSumLat += newLat;
    targetSumLon += newLon;
    targetSampleCount++;
    targetLat = targetSumLat / targetSampleCount;
    targetLon = targetSumLon / targetSampleCount;
  }

  if (pointCounter <= targetPointCount) {
    pointCounter++;
    if (pointCounter > targetPointCount) {
      publishTopic("Log", "Target set: " + String(targetLat, 7) + ", " + String(targetLon, 7));
    }
  }
}

// Starts a new target averaging at the current position (autoboa/settarget here). Skips the startup
// discard period, since the GPS has already settled. Navigation pauses until the averaging is done.
void restartTargetAcquisition() {
  targetSumLat = 0.0;
  targetSumLon = 0.0;
  targetSampleCount = 0;
  pointCounter = initialDiscardPointCount + 1;
}

// autoboa/settarget: "here" averages a new target at the current position for TARGET_AVERAGING_SECONDS;
// "<lat>, <lon>" (decimal degrees) holds that position. An explicit target is only accepted once the
// startup target exists and if it is within MAX_TARGET_JUMP_M of the buoy.
void handleSetTarget(String message) {
  message.trim();
  String lower = message;
  lower.toLowerCase();

  if (lower == "here") {
    if (lastGpsFixMillis == 0) {
      publishTopic("Log", "settarget here ignored: no GPS fix yet");
      return;
    }
    restartTargetAcquisition();
    publishTopic("Log", "settarget here: averaging a new target for " + String(TARGET_AVERAGING_SECONDS) +
                        " s, motors paused");
    return;
  }

  int comma = message.indexOf(',');
  double newLat = comma > 0 ? message.substring(0, comma).toDouble() : 0.0;
  double newLon = comma > 0 ? message.substring(comma + 1).toDouble() : 0.0;
  if (comma <= 0 || newLat < -90 || newLat > 90 || newLon < -180 || newLon > 180 || (newLat == 0 && newLon == 0)) {
    publishTopic("Log", "settarget ignored: expected \"here\" or \"<lat>, <lon>\", got \"" + message + "\"");
    return;
  }
  if (pointCounter <= targetPointCount) {
    publishTopic("Log", "settarget ignored: wait until the startup target is set");
    return;
  }
  double jump = calculateDistance(smoothedLat, smoothedLon, newLat, newLon);
  if (jump > MAX_TARGET_JUMP_M) {
    publishTopic("Log", "settarget ignored: target is " + String(jump, 0) + " m away (limit " +
                        String(MAX_TARGET_JUMP_M, 0) + " m)");
    return;
  }

  targetLat = newLat;
  targetLon = newLon;
  targetDistance = jump;
  targetBearing = calculateBearing(smoothedLat, smoothedLon, targetLat, targetLon);
  holdingPosition = targetDistance <= DEAD_ZONE_RADIUS;  // start moving now unless already there
  publishTopic("TargetPosition", targetLat, targetLon);
  publishTopic("Log", "New target set: " + String(targetLat, 7) + ", " + String(targetLon, 7) +
                      " (" + String(jump, 1) + " m away)");
}

// Exponential Smoothing of gps coordinates
void smoothCoordinates(double newLat, double newLon) {
  if(pointCounter < initialDiscardPointCount) {
    // avoid smooting until we have a stable position
    smoothedLat = newLat;
    smoothedLon = newLon;
  }
  else {
    smoothedLat = gpsAlpha * newLat + (1 - gpsAlpha) * smoothedLat;
    smoothedLon = gpsAlpha * newLon + (1 - gpsAlpha) * smoothedLon;
  }
}

// Calculates the bearing from (lat, lon) to (targetLat, targetLon) assuming a flat Earth
double calculateBearing(double lat, double lon, double targetLat, double targetLon) {
  if(pointCounter <= targetPointCount) {
    return -1;
  }

  double deltaLon = (targetLon - lon) * 111320 * cos(toRadians(lat));  // Adjust for latitude
  double deltaLat = (targetLat - lat) * 111320;

  double bearing = atan2(deltaLon, deltaLat);  // atan2 returns radians  
  return fmod((toDegrees(bearing) + 360.0), 360.0);      // Normalize to 0-360°
}

// Converts degrees to radians
double toRadians(double degrees) {
  return degrees * PI / 180.0;
}

// Converts radians to degrees
double toDegrees(double radians) {
  return radians * 180.0 / PI;    
}

// Calculates the distance between two points
double calculateDistance(double lat1, double lon1, double lat2, double lon2) {
  if(pointCounter <= targetPointCount) {
    return 0;
  }

  lat1 = toRadians(lat1);
  lon1 = toRadians(lon1);
  lat2 = toRadians(lat2);
  lon2 = toRadians(lon2);

  double dLat = lat2 - lat1;
  double dLon = lon2 - lon1;

  double a = sin(dLat / 2) * sin(dLat / 2) +
            cos(lat1) * cos(lat2) * sin(dLon / 2) * sin(dLon / 2);
  double c = 2 * atan2(sqrt(a), sqrt(1 - a));

  return RADIUS_OF_EARTH * c;
}

void readCompass() {
  static unsigned long lastCompassRead = 0;  // timing for compass readings

  if (millis() - lastCompassRead < COMPASS_READ_INTERVAL_MS) {
    return; // enforce compass polling interval
  }

  compass.read();

  double mag_x = compass.m.x;
  double mag_y = compass.m.y;
  double mag_z = compass.m.z;

  // Apply hard-iron correction
  mag_x -= (compass.m_min.x + compass.m_max.x) / 2.0;
  mag_y -= (compass.m_min.y + compass.m_max.y) / 2.0;
  mag_z -= (compass.m_min.z + compass.m_max.z) / 2.0;

  // Apply soft-iron correction
  double avg_delta_x = (compass.m_max.x - compass.m_min.x) / 2.0;
  double avg_delta_y = (compass.m_max.y - compass.m_min.y) / 2.0;
  double avg_delta_z = (compass.m_max.z - compass.m_min.z) / 2.0;
  double avg_delta = (avg_delta_x + avg_delta_y + avg_delta_z) / 3.0;

  if (avg_delta_x != 0) mag_x *= avg_delta / avg_delta_x;
  if (avg_delta_y != 0) mag_y *= avg_delta / avg_delta_y;
  if (avg_delta_z != 0) mag_z *= avg_delta / avg_delta_z;

  // Tilt-compensated heading of the sensor's X axis, same vector method as LSM303::heading():
  // up = accelerometer, East = mag x up, North = up x East. Works for any mounting as long as X is
  // roughly horizontal; on the buoy the sensor board stands on edge (Y axis up). The previous
  // roll/pitch formula had sign errors that mirrored the heading in this position.
  double acc_x = compass.a.x - ACC_OFFSET_X;
  double acc_y = compass.a.y - ACC_OFFSET_Y;
  double acc_z = compass.a.z - ACC_OFFSET_Z;
  double acc_norm = sqrt(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);
  double east_x = mag_y * acc_z - mag_z * acc_y;
  double north_x = mag_x * (acc_y * acc_y + acc_z * acc_z) - acc_x * (mag_y * acc_y + mag_z * acc_z);

  double headingRad = atan2(east_x * acc_norm, north_x);

  // Convert to degrees, apply declination (magnetic -> true north) and the mounting offset
  heading = toDegrees(headingRad);
  heading += MAGNETIC_DECLINATION + HEADING_OFFSET;
  if (heading < 0) heading += 360;
  if (heading >= 360) heading -= 360;
  
  lastCompassRead = millis();

  // Vector-based smoothing for heading (handles wrap-around)
  static double smoothedX = 0.0;
  static double smoothedY = 0.0;
  headingRad = toRadians(heading);
  double x = cos(headingRad);
  double y = sin(headingRad);

  if (smoothedX == 0.0 && smoothedY == 0.0) {
    smoothedX = x;
    smoothedY = y;
  } else {
    smoothedX = HEADING_ALPHA * x + (1 - HEADING_ALPHA) * smoothedX;
    smoothedY = HEADING_ALPHA * y + (1 - HEADING_ALPHA) * smoothedY;
  }

  smoothedHeading = fmod((toDegrees(atan2(smoothedY, smoothedX)) + 360.0), 360.0);
  newHeadingAvailable = true;

  // Raw sensor values, same format as CompassCalbration, to check the calibration without swapping firmware
  char raw[60];
  snprintf(raw, sizeof(raw), "%d,%d,%d,%d,%d,%d",
    compass.m.x, compass.m.y, compass.m.z, compass.a.x, compass.a.y, compass.a.z);
  publishTopic("CompassRaw", raw);

  publishTopic("RawHeading", heading);
  publishTopic("SmoothedHeading", smoothedHeading);
}

void readBatteryVoltage() {
  static unsigned long lastBatteryRead = 0;
  if (millis() - lastBatteryRead < 5000) { // Read every 5 seconds
    return;
  }
  lastBatteryRead = millis();

  int adcValue = analogRead(BATT_ADC_PIN);
  // ESP32 ADC is 12-bit (0-4095) and reference voltage is 3.3V
  // An internal attenuation is set by default, giving a 0-3.3V range
  double vOut = adcValue * (3.3 / 4095.0);
  double vIn = vOut * (R1 + R2) / R2;
  vIn *= BATT_VOLTAGE_CORRECTION;
  batteryVoltage = vIn;

  publishTopic("BatteryVoltage", vIn);
  Serial.print("Battery Voltage: ");
  Serial.println(vIn, 2);
}

// ---------------- GPS receiver setup (u-blox UBX protocol, NEO-6M) ----------------

// Scales the fix-count based settings so startup timing and smoothing per second stay the same at any rate
void applyGpsRate(int hz) {
  gpsRateHz = hz;
  initialDiscardPointCount = INITIAL_DISCARD_SECONDS * hz;
  targetPointCount = (INITIAL_DISCARD_SECONDS + TARGET_AVERAGING_SECONDS) * hz;
  gpsAlpha = 1.0 - pow(1.0 - GPS_ALPHA_1HZ, 1.0 / hz);
}

// Sends one UBX frame: sync chars, class, id, little-endian length, payload, Fletcher checksum
void sendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t header[6] = {0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint8_t ckA = 0, ckB = 0;
  for (int i = 2; i < 6; i++) { ckA += header[i]; ckB += ckA; }
  for (uint16_t i = 0; i < len; i++) { ckA += payload[i]; ckB += ckA; }
  SerialGPS.write(header, sizeof(header));
  if (len > 0) SerialGPS.write(payload, len);
  SerialGPS.write(ckA);
  SerialGPS.write(ckB);
}

// Reads one byte from the GPS, or returns -1 once the deadline (millis) has passed
int readGpsByte(unsigned long deadline) {
  while ((long)(deadline - millis()) > 0) {
    if (SerialGPS.available()) return SerialGPS.read();
    delay(1);
  }
  return -1;
}

// Asks the module for its version (UBX-MON-VER). A reply proves the ESP32 -> GPS line works and
// that the module speaks u-blox UBX. Returns "" if there is no reply.
String queryGpsVersion(unsigned long timeoutMs) {
  while (SerialGPS.available()) SerialGPS.read();
  sendUbx(0x0A, 0x04, nullptr, 0);

  const uint8_t header[4] = {0xB5, 0x62, 0x0A, 0x04};
  unsigned long deadline = millis() + timeoutMs;
  int pos = 0;
  while (pos < 4) {
    int b = readGpsByte(deadline);
    if (b < 0) return "";
    if (b == header[pos]) pos++;
    else pos = (b == header[0]) ? 1 : 0;
  }

  int lo = readGpsByte(deadline), hi = readGpsByte(deadline);
  if (lo < 0 || hi < 0 || (lo | (hi << 8)) < 40) return "";
  // Payload starts with swVersion (30 chars) and hwVersion (10 chars), both zero-terminated
  char sw[31] = {0}, hw[11] = {0};
  for (int i = 0; i < 40; i++) {
    int b = readGpsByte(deadline);
    if (b < 0) return "";
    if (i < 30) sw[i] = (char)b; else hw[i - 30] = (char)b;
  }
  return String(sw) + " / HW " + String(hw);
}

// Changes the ESP32 side of the GPS UART (end + begin, rather than relying on updateBaudRate)
void setGpsBaud(unsigned long baud) {
  SerialGPS.flush();
  SerialGPS.end();
  SerialGPS.begin(baud, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(20);
  while (SerialGPS.available()) SerialGPS.read();
}

// Waits for UBX-ACK-ACK for the given command; returns false on UBX-ACK-NAK or timeout
bool waitForUbxAck(uint8_t cls, uint8_t id, unsigned long timeoutMs) {
  uint8_t ack[10] = {0xB5, 0x62, 0x05, 0x01, 0x02, 0x00, cls, id, 0, 0};
  for (int i = 2; i < 8; i++) { ack[8] += ack[i]; ack[9] += ack[8]; }

  int pos = 0;
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (!SerialGPS.available()) {
      delay(1);
      continue;
    }
    uint8_t b = SerialGPS.read();
    if (b == ack[pos]) {
      if (++pos == sizeof(ack)) return true;
    } else if (pos == 3 && b == 0x00) {
      return false;  // ACK-NAK: the module rejected the command
    } else {
      pos = (b == ack[0]) ? 1 : 0;
    }
  }
  return false;
}

bool sendUbxWithAck(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  for (int attempt = 0; attempt < 3; attempt++) {
    while (SerialGPS.available()) SerialGPS.read();  // drop pending NMEA so only the reply is seen
    sendUbx(cls, id, payload, len);
    if (waitForUbxAck(cls, id, 500)) return true;
  }
  return false;
}

// True if valid NMEA sentences arrive at the current baud rate (works without a fix)
bool gpsSentencesArrive(unsigned long timeoutMs) {
  uint32_t before = gps.passedChecksum();
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (SerialGPS.available()) gps.encode(SerialGPS.read());
    if (gps.passedChecksum() > before + 1) return true;
    delay(5);
  }
  return false;
}

// Configures the NEO-6M: 38400 baud, only GGA + RMC sentences, 5 Hz, EGNOS/SBAS on.
// Falls back to the factory defaults (9600 baud, 1 Hz) if the module doesn't respond to commands.
void configureGps() {
  SerialGPS.setRxBufferSize(1024);
  SerialGPS.begin(GPS_DEFAULT_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);

  // 0. Ask for the module's version: a reply proves the ESP32 -> GPS line works and the module speaks UBX.
  //    Also try 38400, in case the module still runs at that speed from an earlier boot.
  String gpsVersion = queryGpsVersion(1500);
  if (gpsVersion.length() == 0) {
    setGpsBaud(GPS_FAST_BAUD);
    gpsVersion = queryGpsVersion(1500);
    setGpsBaud(GPS_DEFAULT_BAUD);
  }
  String versionInfo = gpsVersion.length() > 0 ? "u-blox " + gpsVersion : String("no reply to UBX version request");
  Serial.println("GPS: " + versionInfo);

  // 1. Switch the module to GPS_FAST_BAUD. Sent at the factory 9600 baud; if the module still runs at
  //    38400 from an earlier boot, it just ignores these bytes. No ACK check: the module switches
  //    immediately, so its reply can arrive at either speed.
  const uint8_t cfgPrt[20] = {
    0x01, 0x00,                                   // port 1 (UART1), reserved
    0x00, 0x00,                                   // txReady off
    0xD0, 0x08, 0x00, 0x00,                       // 8 data bits, no parity, 1 stop bit
    (uint8_t)(GPS_FAST_BAUD & 0xFF), (uint8_t)((GPS_FAST_BAUD >> 8) & 0xFF),
    (uint8_t)((GPS_FAST_BAUD >> 16) & 0xFF), (uint8_t)((GPS_FAST_BAUD >> 24) & 0xFF),
    0x07, 0x00,                                   // input: UBX + NMEA + RTCM
    0x03, 0x00,                                   // output: UBX + NMEA
    0x00, 0x00, 0x00, 0x00                        // reserved
  };
  sendUbx(0x06, 0x00, cfgPrt, sizeof(cfgPrt));   // UBX-CFG-PRT
  SerialGPS.flush();
  delay(100);
  setGpsBaud(GPS_FAST_BAUD);

  if (!gpsSentencesArrive(2500)) {
    // The module didn't switch: the ESP32 -> GPS line isn't working (e.g. a board without the GPIO32 fix)
    setGpsBaud(GPS_DEFAULT_BAUD);
    applyGpsRate(1);
    gpsConfigStatus = versionInfo + "; " + (gpsSentencesArrive(2500)
      ? "Setup failed: module ignores commands (check ESP32 GPIO32 -> GPS RX). Using 9600 baud, 1 Hz"
      : "No GPS data at 9600 or 38400 baud");
    Serial.println("GPS: " + gpsConfigStatus);
    return;
  }

  String failed = "";

  // 2. Only GGA (position, satellites, HDOP, fix quality) and RMC (position, speed, course) are used
  bool messagesOk = true;
  const uint8_t nmeaOff[] = {0x01, 0x02, 0x03, 0x05};  // GLL, GSA, GSV, VTG
  for (uint8_t msgId : nmeaOff) {
    const uint8_t cfgMsg[3] = {0xF0, msgId, 0};
    messagesOk &= sendUbxWithAck(0x06, 0x01, cfgMsg, sizeof(cfgMsg));   // UBX-CFG-MSG
  }
  const uint8_t nmeaOn[] = {0x00, 0x04};               // GGA, RMC
  for (uint8_t msgId : nmeaOn) {
    const uint8_t cfgMsg[3] = {0xF0, msgId, 1};
    messagesOk &= sendUbxWithAck(0x06, 0x01, cfgMsg, sizeof(cfgMsg));
  }
  if (!messagesOk) failed += " messages";

  // 3. Navigation rate: one solution every 1000 / GPS_FAST_RATE_HZ ms, aligned to GPS time
  const uint16_t measRateMs = 1000 / GPS_FAST_RATE_HZ;
  const uint8_t cfgRate[6] = {(uint8_t)(measRateMs & 0xFF), (uint8_t)(measRateMs >> 8), 0x01, 0x00, 0x01, 0x00};
  bool rateOk = sendUbxWithAck(0x06, 0x08, cfgRate, sizeof(cfgRate));  // UBX-CFG-RATE
  if (!rateOk) failed += " rate";
  applyGpsRate(rateOk ? GPS_FAST_RATE_HZ : 1);

  // 4. SBAS (EGNOS in Europe): enabled, used for ranging and differential corrections,
  //    up to 3 SBAS satellites, auto-scan for all SBAS satellites
  const uint8_t cfgSbas[8] = {0x01, 0x03, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00};
  if (!sendUbxWithAck(0x06, 0x16, cfgSbas, sizeof(cfgSbas))) failed += " SBAS";  // UBX-CFG-SBAS

  // 5. Dynamic model "pedestrian": low speed and acceleration, any altitude. ("Sea" assumes the receiver is
  //    at sea level, which is wrong on a mountain lake.) Only the dynModel field is applied (mask bit 0).
  uint8_t cfgNav5[36] = {0};
  cfgNav5[0] = 0x01;  // mask: apply dynModel only
  cfgNav5[2] = 3;     // dynModel 3 = pedestrian
  if (!sendUbxWithAck(0x06, 0x24, cfgNav5, sizeof(cfgNav5))) failed += " pedestrian-model";  // UBX-CFG-NAV5

  gpsConfigStatus = versionInfo + "; 38400 baud, " + gpsRateHz + " Hz, " +
                    (failed.length() == 0 ? String("EGNOS on, pedestrian model, GGA+RMC only") : "not acknowledged:" + failed);
  Serial.println("GPS: " + gpsConfigStatus);
}

// Connect to Wi-Fi at power-up. Waits at most WIFI_BOOT_WAIT_MS: the buoy must also start (GPS setup,
// navigation) without Wi-Fi, e.g. when the phone hotspot is off. maintainWifi() keeps trying afterwards.
void setup_wifi() {
  Serial.println("Connecting to Wi-Fi...");
  WiFi.mode(WIFI_STA);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_BOOT_WAIT_MS) {
    maintainWifi();
    delay(50);
  }
  maintainWifi();  // handles the "just connected" step (log, OTA start)
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("No Wi-Fi yet, continuing without it; retrying in the background");
  }
}

// Non-blocking Wi-Fi handling, called every loop: scans in the background, joins the strongest known
// network from WIFI_SSIDS, and starts over after a drop (hotspot renamed, restarted or out of range).
// Never waits, so GPS and navigation keep running while there is no Wi-Fi.
void maintainWifi() {
  static unsigned long lastScanStart = 0;
  static unsigned long connectStart = 0;
  static bool scanning = false;
  static bool connecting = false;

  if (WiFi.status() == WL_CONNECTED) {
    connecting = false;
    if (!wifiWasConnected) {
      wifiWasConnected = true;
      Serial.println("Wi-Fi connected to " + WiFi.SSID() + ", IP " + WiFi.localIP().toString());
      if (!otaStarted) {
        setupOta();
      }
    }
    return;
  }
  if (wifiWasConnected) {
    wifiWasConnected = false;
    Serial.println("Wi-Fi lost");
  }

  if (connecting) {
    if (millis() - connectStart < WIFI_CONNECT_TIMEOUT_MS) {
      return;  // connection attempt still in progress
    }
    connecting = false;  // this attempt failed: scan again
    WiFi.disconnect();
  }

  if (scanning) {
    int found = WiFi.scanComplete();
    if (found == WIFI_SCAN_RUNNING) {
      return;
    }
    scanning = false;

    String bestSsid = "";
    int bestRssi = -1000;
    for (int i = 0; i < found; i++) {  // found < 0 (scan failed) skips the loop
      String ssid = WiFi.SSID(i);
      for (const char* known : WIFI_SSIDS) {
        if (ssid == known && WiFi.RSSI(i) > bestRssi) {
          bestSsid = ssid;
          bestRssi = WiFi.RSSI(i);
        }
      }
    }
    WiFi.scanDelete();

    if (bestSsid.length() > 0) {
      Serial.println("Joining Wi-Fi " + bestSsid + " (" + String(bestRssi) + " dBm)");
      WiFi.begin(bestSsid.c_str(), WIFI_PASSWORD);
      connecting = true;
      connectStart = millis();
    }
    return;
  }

  if (lastScanStart == 0 || millis() - lastScanStart >= WIFI_RETRY_INTERVAL_MS) {
    lastScanStart = millis();
    if (WiFi.scanNetworks(true) != WIFI_SCAN_FAILED) {  // async scan, result checked on later calls
      scanning = true;
    }
  }
}

// Over-the-air firmware updates (espota / Arduino network upload, port 3232)
void setupOta() {
  otaStarted = true;
  ArduinoOTA.setHostname("autoboa");  // also announced via mDNS as autoboa.local

  ArduinoOTA.onStart([]() {
    // Keep the motors off for the whole update. After a successful update the ESP32 reboots
    // (stop flag cleared); after a failed one the motors stay stopped until "clear" is sent to autoboa/stop.
    stopFlag = true;
    stopMotors();
    publishStopState("Engaged");
    publishTopic("Log", "OTA update started, motors stopped");
    Serial.println("OTA update started, motors stopped");
  });

  ArduinoOTA.onEnd([]() {
    publishTopic("Log", "OTA update finished, rebooting");
    Serial.println("OTA update finished, rebooting");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    String msg = "OTA update failed (error " + String((int)error) + "), motors stay stopped until cleared";
    publishTopic("Log", msg);
    Serial.println(msg);
  });

  ArduinoOTA.begin();
}

// Reconnect to MQTT broker. Makes one attempt every 5 seconds instead of blocking, so OTA updates
// and navigation keep running while the broker or the internet connection is unavailable.
void reconnect() {
  static unsigned long lastAttempt = 0;
  if (WiFi.status() != WL_CONNECTED) {
    return;  // nothing to do until maintainWifi() has a connection
  }
  if (lastAttempt != 0 && millis() - lastAttempt < 5000) {
    return;
  }
  lastAttempt = millis();

  Serial.print("Attempting MQTT connection...");
  String clientId = "ESP32Client-";
  clientId += String(random(0xffff), HEX);

  if (mqttClient.connect(clientId.c_str(), "", "", (baseTopicPath + "MqttState").c_str(), 0, true, "disconnected", false)) {
    Serial.println("connected");
    mqttClient.publish((baseTopicPath + "MqttState").c_str(), "connected", true);
    mqttClient.publish((baseTopicPath + "GpsConfig").c_str(), gpsConfigStatus.c_str(), true);
    // IP address for OTA uploads (retained, so it can be looked up any time)
    mqttClient.publish((baseTopicPath + "IpAddress").c_str(), WiFi.localIP().toString().c_str(), true);
    mqttClient.publish((baseTopicPath + "WifiNetwork").c_str(), WiFi.SSID().c_str(), true);
    // Build time of the running firmware, to confirm which version an OTA update installed
    mqttClient.publish((baseTopicPath + "Firmware").c_str(), "built " __DATE__ " " __TIME__, true);

    // Subscribe to command topics
    mqttClient.subscribe((baseTopicPath + "testmotors").c_str());
    Serial.println("Subscribed to testmotors topic");
    mqttClient.subscribe((baseTopicPath + "stop").c_str());
    Serial.println("Subscribed to stop topic");
    mqttClient.subscribe((baseTopicPath + "dryrun").c_str());
    mqttClient.subscribe((baseTopicPath + "restart").c_str());
    mqttClient.subscribe((baseTopicPath + "settarget").c_str());
    mqttConnectedAt = millis();
    publishDryRunState();
  } else {
    Serial.print("failed, rc=");
    Serial.print(mqttClient.state());
    Serial.println(" retrying in 5 seconds");
  }
}

// MQTT callback function
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String topicStr = String(topic);
  String message = "";
  
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  
  Serial.print("Message received on topic: ");
  Serial.print(topicStr);
  Serial.print(" - Message: ");
  Serial.println(message);
  
  if (topicStr == baseTopicPath + "stop") {
    String normalized = message;
    normalized.toLowerCase();

    if (normalized == "clearstop" || normalized == "clear" || normalized == "0") {
      if (stopFlag) {
        stopFlag = false;
        publishStopState("Cleared");
        publishTopic("Log", "Stop flag cleared via MQTT");
      }
    } else {
      if (!stopFlag) {
        publishTopic("Log", "Stop flag set via MQTT");
      }
      stopFlag = true;
      publishStopState("Engaged");
      stopMotors();
    }
    return;
  }

  if ((topicStr == baseTopicPath + "restart" || topicStr == baseTopicPath + "settarget") &&
      millis() - mqttConnectedAt < COMMAND_GRACE_MS) {
    publishTopic("Log", "Ignored " + topicStr + " received right after connecting (stale retained message?)");
    return;
  }

  if (topicStr == baseTopicPath + "restart") {
    publishTopic("Log", "Restarting on MQTT command");
    stopMotors();
    mqttClient.publish((baseTopicPath + "MqttState").c_str(), "restarting", true);
    mqttClient.disconnect();  // clean disconnect: no late "disconnected" will message after the reboot
    delay(300);
    ESP.restart();
  }

  if (topicStr == baseTopicPath + "settarget") {
    handleSetTarget(message);
    return;
  }

  if (topicStr == baseTopicPath + "dryrun") {
    String normalized = message;
    normalized.toLowerCase();
    if (normalized == "on" || normalized == "1" || normalized == "true") {
      dryRun = true;
      leftMotor.writeMicroseconds(LEFT_MOTOR_NEUTRAL);
      rightMotor.writeMicroseconds(RIGHT_MOTOR_NEUTRAL);
      publishTopic("Log", "Dry run on: navigation runs, motors stay in neutral");
    } else if (normalized == "off" || normalized == "0" || normalized == "false") {
      dryRun = false;
      publishTopic("Log", "Dry run off: motors follow navigation again");
    }
    publishDryRunState();
    return;
  }

  // Check if it's the testmotors command
  if (topicStr == baseTopicPath + "testmotors") {
    // Payload = speed in percent (10-100), anything else = 30. Runs even in dry run, because it is an explicit
    // command; dry run is restored afterwards, so navigation doesn't start the motors after the test.
    // "left|right|both <speed -100..100> <seconds 1..10>" runs just that and reports the pulses sent.
    char side[8] = "";
    int singleSpeed = 0, seconds = 0;
    if (sscanf(message.c_str(), "%7s %d %d", side, &singleSpeed, &seconds) == 3) {
      runMotorsFor(String(side), constrain(singleSpeed, -100, 100), constrain(seconds, 1, 10));
      return;
    }

    int testSpeed = message.toInt();
    if (testSpeed < 10 || testSpeed > 100) {
      testSpeed = 30;
    }
    bool wasDryRun = dryRun;
    dryRun = false;
    Serial.println("Executing motor test...");
    publishTopic("Log", "Starting motor test at " + String(testSpeed) + "%");
    testMotors(testSpeed);
    dryRun = wasDryRun;
    publishTopic("Log", "Motor test complete");
  }
}

void publishTopic(String topicName, double lat, double lon) {
  publishTopic(topicName, String(lat, 8) + ", " + String(lon, 8));
}

void publishTopic(String topicName, double value) {
  publishTopic(topicName, String(value, 8));
}

void publishTopic(String topicName, String message) {
  if(mqttClient.connected()) {
    mqttClient.publish((baseTopicPath + topicName).c_str(), message.c_str());
  }
}

void publishNavigationState(const String& state) {
  if (state != lastNavigationState) {
    publishTopic("NavigationState", state);
    lastNavigationState = state;
  }
}

void publishNavigationMode(const String& mode) {
  if (mode != lastNavigationMode) {
    publishTopic("NavigationMode", mode);
    lastNavigationMode = mode;
  }
}

void publishStopState(const String& state) {
  if (state != lastStopState) {
    publishTopic("StopState", state);
    lastStopState = state;
  }
}

void publishHeadingErrorIfDue(double value) {
  unsigned long now = millis();
  if (lastHeadingErrorPublish == 0 || now - lastHeadingErrorPublish >= 1000) {
    publishTopic("HeadingError", value);
    lastHeadingErrorPublish = now;
  }
}

// Retained, so a dashboard or logger sees the current mode at any time
void publishDryRunState() {
  if (mqttClient.connected()) {
    mqttClient.publish((baseTopicPath + "DryRunState").c_str(), dryRun ? "On" : "Off", true);
  }
}

// Publishes all current values as one JSON message on autoboa/telemetry, once per second.
// Fields: up = seconds since boot, gpsTime = UTC hh:mm:ss.cc of the last fix, fixAge = ms since the
// last fix (-1 = none yet), positions in degrees, dist in m, brg/hdg/rawHdg/hdgErr in degrees,
// hdop as the real value (not x100), fixQ 0/1/2 (2 = EGNOS), left/right = commanded motor speeds (-100..100),
// batt in volts. The separate topics are still published for existing dashboards.
void publishTelemetry() {
  static unsigned long lastTelemetry = 0;
  if (!mqttClient.connected() || millis() - lastTelemetry < TELEMETRY_INTERVAL_MS) {
    return;
  }
  lastTelemetry = millis();

  char gpsTime[16] = "";
  if (gps.time.isValid()) {
    snprintf(gpsTime, sizeof(gpsTime), "%02d:%02d:%02d.%02d",
             gps.time.hour(), gps.time.minute(), gps.time.second(), gps.time.centisecond());
  }
  long fixAge = lastGpsFixMillis == 0 ? -1 : (long)(millis() - lastGpsFixMillis);
  int fixQ = gpsFixQuality.isValid() ? atoi(gpsFixQuality.value()) : 0;
  int left = lastLeftMotorSpeed == 999 ? 0 : lastLeftMotorSpeed;
  int right = lastRightMotorSpeed == 999 ? 0 : lastRightMotorSpeed;

  char json[768];
  snprintf(json, sizeof(json),
    "{\"up\":%lu,\"gpsTime\":\"%s\",\"fixAge\":%ld,"
    "\"lat\":%.8f,\"lon\":%.8f,\"sLat\":%.8f,\"sLon\":%.8f,\"tLat\":%.8f,\"tLon\":%.8f,"
    "\"dist\":%.2f,\"brg\":%.1f,\"sats\":%d,\"hdop\":%.2f,\"fixQ\":%d,\"alt\":%.1f,"
    "\"hdg\":%.1f,\"rawHdg\":%.1f,\"hdgErr\":%.1f,\"pid\":%.1f,\"left\":%d,\"right\":%d,\"lUs\":%d,\"rUs\":%d,\"boost\":%d,\"turnBoost\":%d,"
    "\"state\":\"%s\",\"mode\":\"%s\",\"holding\":%s,\"stop\":%s,\"dry\":%s,\"batt\":%.2f}",
    millis() / 1000, gpsTime, fixAge,
    lat, lon, smoothedLat, smoothedLon, targetLat, targetLon,
    targetDistance, targetBearing, satelliteCount, hdop / 100.0, fixQ, gps.altitude.meters(),
    smoothedHeading, heading, headingError, lastPidOutput, left, right,
    leftMotor.readMicroseconds(), rightMotor.readMicroseconds(),  // pulse really sent (neutral in dry run)
    driveBoost, turnBoost,
    lastNavigationState.c_str(), lastNavigationMode.c_str(),
    holdingPosition ? "true" : "false", stopFlag ? "true" : "false", dryRun ? "true" : "false",
    batteryVoltage);
  mqttClient.publish((baseTopicPath + "telemetry").c_str(), json);
}

void publishPidOutputIfDue(double value) {
  lastPidOutput = value;
  unsigned long now = millis();
  if (lastPidOutputPublish == 0 || now - lastPidOutputPublish >= 1000) {
    publishTopic("PIDOutput", value);
    lastPidOutputPublish = now;
  }
}

// Motor control functions
void setupMotors() {
  Serial.println("Starting motor initialization...");

  // Attach motors. ESP32Servo defaults to a 10 bit timer: 19.5 us steps, rounded down, so neutral (1500 us)
  // really was 1484 us and the left motor crept on and off. 16 bits gives 0.3 us steps. The width is set
  // after attach() and neutral is written right away, because changing the width restarts the signal.
  leftMotor.attach(LEFT_MOTOR_PIN);
  leftMotor.setTimerWidth(16);
  leftMotor.writeMicroseconds(LEFT_MOTOR_NEUTRAL);
  delay(100);
  rightMotor.attach(RIGHT_MOTOR_PIN);
  rightMotor.setTimerWidth(16);
  rightMotor.writeMicroseconds(RIGHT_MOTOR_NEUTRAL);
  delay(100);
  
  Serial.println("Motors attached, setting to neutral...");
  publishTopic("Log", "Setting motors to neutral positions...");

  // leftMotor.writeMicroseconds(2000);
  // rightMotor.writeMicroseconds(2000);
  // delay(3000); // Wait for ESCs to recognize full throttle

  // Set directly to neutral - no calibration sequence
  leftMotor.writeMicroseconds(LEFT_MOTOR_NEUTRAL);
  rightMotor.writeMicroseconds(RIGHT_MOTOR_NEUTRAL);
  delay(3000); // Wait for ESCs to recognize neutral
  
  Serial.println("ESC arming complete");
  publishTopic("Log", "ESC arming complete");
  
  // // Test each motor individually at very low speed
  // Serial.println("Testing left motor...");
  // publishTopic("Log", "Testing left motor...");
  // setLeftMotorSpeed(30);   // Very low speed test
  // delay(500);
  // setLeftMotorSpeed(0);
  // delay(1000);
  
  // Serial.println("Testing right motor...");
  // publishTopic("Log", "Testing right motor...");
  // setRightMotorSpeed(30);   // Very low speed test
  // delay(500);
  // setRightMotorSpeed(0);
  // delay(1000);
  
  Serial.println("Motors initialized");
  publishTopic("Log", "Motors initialized successfully");
}

// Motor ramp: the left motor didn't start when told to jump from standstill to 80 %, so speeds are raised
// gradually. Slowing down and stopping are immediate; a reversal stops first, then ramps up the other way.
#define MOTOR_RAMP_PERCENT_PER_S 100.0
int leftTargetSpeed = 0;           // commanded speeds, -100..100
int rightTargetSpeed = 0;
double leftRampSpeed = 0.0;        // speeds currently sent to the ESCs
double rightRampSpeed = 0.0;

double rampStep(double current, int target, double maxStep) {
  if (target == 0) return 0.0;
  if (current * target < 0) return 0.0;                 // reversal: stop first
  if (fabs((double)target) <= fabs(current)) return target;  // slower: at once
  return target > 0 ? fmin(current + maxStep, target) : fmax(current - maxStep, target);
}

int motorPulse(double speed, int neutral) {
  return speed >= 0 ? neutral + (int)lround(speed / 100.0 * (2000 - neutral))
                    : neutral + (int)lround(speed / 100.0 * (neutral - 1000));
}

// Moves both motors one step toward their commanded speed; called every loop and while motor tests wait
void updateMotorRamp() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  double seconds = (now - lastUpdate) / 1000.0;
  if (seconds > 0.1) seconds = 0.1;  // after a pause in the loop, don't jump
  lastUpdate = now;

  if (dryRun) {
    leftRampSpeed = 0.0;   // dry run: motors stay still, the commanded speeds are still published
    rightRampSpeed = 0.0;
  } else {
    leftRampSpeed = rampStep(leftRampSpeed, leftTargetSpeed, MOTOR_RAMP_PERCENT_PER_S * seconds);
    rightRampSpeed = rampStep(rightRampSpeed, rightTargetSpeed, MOTOR_RAMP_PERCENT_PER_S * seconds);
  }
  leftMotor.writeMicroseconds(motorPulse(leftRampSpeed * LEFT_MOTOR_DIRECTION, LEFT_MOTOR_NEUTRAL));
  rightMotor.writeMicroseconds(motorPulse(rightRampSpeed * RIGHT_MOTOR_DIRECTION, RIGHT_MOTOR_NEUTRAL));
}

// delay() for the motor tests that keeps the ramp running
void delayWithRamp(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateMotorRamp();
    delay(10);
  }
}

/**
 * @brief Sets the speed of the left motor.
 * @param speed An integer from -100 (full reverse) to +100 (full forward), 0 is stopped.
 */
void setLeftMotorSpeed(int speed) {
  // Constrain speed to -100 to +100 range
  speed = constrain(speed, -100, 100);

  if (stopFlag) {
    speed = 0;
  }

  leftTargetSpeed = speed;
  if (speed == 0) {
    updateMotorRamp();  // stop at once; speeding up is done step by step from loop()
  }

  // Publish motor speed for monitoring only if it changed
  if (speed != lastLeftMotorSpeed) {
    publishTopic("LeftMotorSpeed", speed);
    lastLeftMotorSpeed = speed;
  }
}

/**
 * @brief Sets the speed of the right motor.
 * @param speed An integer from -100 (full reverse) to +100 (full forward), 0 is stopped.
 */
void setRightMotorSpeed(int speed) {
  // Constrain speed to -100 to +100 range
  speed = constrain(speed, -100, 100);

  if (stopFlag) {
    speed = 0;
  }

  rightTargetSpeed = speed;
  if (speed == 0) {
    updateMotorRamp();  // stop at once; speeding up is done step by step from loop()
  }

  // Publish motor speed for monitoring only if it changed
  if (speed != lastRightMotorSpeed) {
    publishTopic("RightMotorSpeed", speed);
    lastRightMotorSpeed = speed;
  }
}

/**
 * @brief Sets both motors to the same speed.
 * @param speed An integer from -100 (full reverse) to +100 (full forward), 0 is stopped.
 */
void setBothMotorSpeed(int speed) {
  setLeftMotorSpeed(speed);
  setRightMotorSpeed(speed);
}

/**
 * @brief Stops both motors immediately.
 */
void stopMotors() {
  setLeftMotorSpeed(0);
  setRightMotorSpeed(0);
}

// Set RGB LED colors
void setRGBLed(bool red, bool green, bool blue) {
  digitalWrite(LED_RED_PIN, red ? HIGH : LOW);
  digitalWrite(LED_GREEN_PIN, green ? HIGH : LOW);
  digitalWrite(LED_BLUE_PIN, blue ? HIGH : LOW);
}

// Convenience methods for single colors
void setLedRed() {
  setRGBLed(true, false, false);
}

void setLedGreen() {
  setRGBLed(false, true, false);
}

void setLedBlue() {
  setRGBLed(false, false, true);
}

void setLedOff() {
  setRGBLed(false, false, false);
}

// Clears all PID state; called whenever the buoy is not actively navigating
void resetHeadingPid() {
  headingErrorIntegral = 0.0;
  lastNavigationUpdate = 0;   // next PID update re-initialises timing and derivative (no huge dt after a pause)
  rotatingInPlace = true;     // re-evaluate the mode from scratch (switches to forward at once if already aligned)
  turnDirection = 0;
  turnBoost = 0;
  turnCheckMillis = 0;
  driveCheckMillis = 0;       // driveBoost itself is kept or cleared by the caller
}

// Raises the boost while there is too little progress, lowers it when progress is good
int adjustBoost(int boost, double progress, double minProgress, double goodProgress, int maxBoost) {
  if (progress < minProgress) {
    boost += BOOST_STEP_UP;
  } else if (progress > goodProgress) {
    boost -= BOOST_STEP_DOWN;
  }
  return constrain(boost, 0, maxBoost);
}

// Navigation PID Controller
void navigateToTarget() {
  if (stopFlag) {
    stopMotors();
    resetHeadingPid();
    driveBoost = 0;
    publishNavigationState("Stopped");
    return;
  }

  // Don't navigate if we don't have a target yet
  if (targetLat == 0.0 || pointCounter <= targetPointCount) {
    stopMotors();
    resetHeadingPid();
    driveBoost = 0;
    publishNavigationState("Acquiring Target");
    return;
  }

  // Failsafe: without a recent GPS fix the bearing and distance to the target are frozen at their
  // last values, so steering on them could drive the buoy anywhere. Stop until fixes come back.
  if (lastGpsFixMillis == 0 || millis() - lastGpsFixMillis > GPS_FIX_TIMEOUT_MS) {
    stopMotors();
    resetHeadingPid();
    publishNavigationState("No GPS Fix");
    return;
  }

  // Station keeping with hysteresis: stop inside DEAD_ZONE_RADIUS,
  // only restart once the buoy has drifted beyond RESUME_RADIUS
  if (holdingPosition && targetDistance > RESUME_RADIUS) {
    holdingPosition = false;
  } else if (!holdingPosition && targetDistance <= DEAD_ZONE_RADIUS) {
    holdingPosition = true;
    driveBoost /= 2;  // remember part of it: in steady wind the buoy will need it again right away
  }

  if (holdingPosition) {
    stopMotors();
    resetHeadingPid();
    publishNavigationState("In Dead Zone");
    return;
  }

  // Navigate back to target or fine-tune position
  if (targetDistance > HOLDING_RADIUS) {
    publishNavigationState("Navigating to Target");
  } else {
    publishNavigationState("Fine Positioning");
  }

  // Run the PID once per compass sample. Between samples the heading doesn't change, so updating
  // every loop made the derivative zero most of the time and 5-10x too large on each new sample.
  if (!newHeadingAvailable) {
    return;  // motors keep their last command until the next sample
  }
  newHeadingAvailable = false;

  // Calculate time delta for PID
  unsigned long currentTime = millis();
  if (lastNavigationUpdate == 0) {
    // First update after (re)starting: only initialise timing and derivative state
    lastNavigationUpdate = currentTime;
    previousPidHeading = smoothedHeading;
    return;
  }
  navigationDeltaTime = (currentTime - lastNavigationUpdate) / 1000.0; // Convert to seconds
  lastNavigationUpdate = currentTime;

  performPIDNavigation();
}

void performPIDNavigation() {
  // Heading error: shortest angle from the current heading to the target bearing (-180..+180)
  headingError = normalizeAngle(targetBearing - smoothedHeading);

  // Turn rate measured from the heading itself (deg/s). Using the measurement instead of the error
  // avoids derivative kicks when the target bearing jumps on a new GPS fix, and normalizeAngle
  // handles the 359 -> 0 wrap-around.
  double headingRate = 0.0;
  if (navigationDeltaTime > 0) {
    headingRate = normalizeAngle(smoothedHeading - previousPidHeading) / navigationDeltaTime;
  }
  previousPidHeading = smoothedHeading;

  // Rotate/forward mode with hysteresis, so the buoy doesn't flip between modes at a single threshold
  double absError = fabs(headingError);
  if (rotatingInPlace && absError < ROTATE_EXIT_ERROR) {
    rotatingInPlace = false;
  } else if (!rotatingInPlace && absError > ROTATE_ENTER_ERROR) {
    rotatingInPlace = true;
  }

  // Integral only while driving forward, where it corrects for current/wind pushing the bow.
  // While rotating in place it would wind up and cause overshoot once the turn is finished.
  if (rotatingInPlace) {
    headingErrorIntegral = 0.0;
  } else {
    headingErrorIntegral += headingError * navigationDeltaTime;
    headingErrorIntegral = constrain(headingErrorIntegral, -HEADING_INTEGRAL_LIMIT, HEADING_INTEGRAL_LIMIT);
  }

  // d(error)/dt = -d(heading)/dt while the bearing is constant, hence the minus sign on the D term
  double pidOutput = (HEADING_KP * headingError) +
                     (HEADING_KI * headingErrorIntegral) -
                     (HEADING_KD * headingRate);

  // Positive steering = turn right (clockwise); see STEERING_SIGN
  double steering = STEERING_SIGN * pidOutput;

  if (rotatingInPlace) {
    rotateInPlace(steering);
    publishNavigationMode("Rotating");
  } else if (ENABLE_FORWARD_DRIVE) {
    moveForwardWithSteering(steering);
    publishNavigationMode("Moving Forward");
  } else {
    stopMotors();
    publishNavigationMode("Aligned (forward drive disabled)");
  }

  // Publish debug info (throttled to once per second)
  publishHeadingErrorIfDue(headingError);
  publishPidOutputIfDue(pidOutput);
}

// Rotate in place - motors turn in opposite directions. steering > 0 turns right (clockwise).
void rotateInPlace(double steering) {
  // More power if the bow doesn't come around (wind, current)
  unsigned long now = millis();
  driveCheckMillis = 0;  // turning isn't expected to bring the buoy closer
  if (turnCheckMillis == 0) {
    turnCheckMillis = now;
    turnCheckError = fabs(headingError);
  } else if (now - turnCheckMillis >= TURN_CHECK_MS) {
    turnBoost = adjustBoost(turnBoost, turnCheckError - fabs(headingError), TURN_MIN_PROGRESS_DEG,
                            TURN_GOOD_PROGRESS_DEG, MAX_MOTOR_SPEED - ROTATION_SPEED);
    turnCheckMillis = now;
    turnCheckError = fabs(headingError);
  }

  int rotationSpeed = constrain(fabs(steering), MIN_MOTOR_SPEED, ROTATION_SPEED) + turnBoost;

  // With the target almost behind, noise flips the error between +180 and -180: keep turning the same way
  if (turnDirection == 0 || fabs(headingError) < 150.0) {
    turnDirection = steering > 0 ? 1 : -1;
  }

  if (turnDirection > 0) {
    // Turn right: left motor forward, right motor backward
    setLeftMotorSpeed(rotationSpeed);
    setRightMotorSpeed(-rotationSpeed);
  } else {
    // Turn left: left motor backward, right motor forward
    setLeftMotorSpeed(-rotationSpeed);
    setRightMotorSpeed(rotationSpeed);
  }
}

// Drive forward with differential steering. steering > 0 turns right (left motor faster).
void moveForwardWithSteering(double steering) {
  // Base speed by distance: MIN at the dead zone, CRUISE at HOLDING_RADIUS, MAX from FULL_POWER_RADIUS
  int baseSpeed;
  if (targetDistance < HOLDING_RADIUS) {
    baseSpeed = map(targetDistance * 100, DEAD_ZONE_RADIUS * 100, HOLDING_RADIUS * 100,
                    MIN_MOTOR_SPEED, CRUISE_MOTOR_SPEED);
  } else {
    baseSpeed = map(targetDistance * 100, HOLDING_RADIUS * 100, FULL_POWER_RADIUS * 100,
                    CRUISE_MOTOR_SPEED, MAX_MOTOR_SPEED);
  }

  // More power if the buoy isn't getting closer (wind, current)
  unsigned long now = millis();
  turnDirection = 0;
  turnBoost = 0;
  turnCheckMillis = 0;
  if (driveCheckMillis == 0) {
    driveCheckMillis = now;
    driveCheckDistance = targetDistance;
  } else if (now - driveCheckMillis >= DRIVE_CHECK_MS) {
    driveBoost = adjustBoost(driveBoost, driveCheckDistance - targetDistance, DRIVE_MIN_PROGRESS_M,
                             DRIVE_GOOD_PROGRESS_M, MAX_MOTOR_SPEED - MIN_MOTOR_SPEED);
    driveCheckMillis = now;
    driveCheckDistance = targetDistance;
  }
  baseSpeed = constrain(baseSpeed + driveBoost, MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);

  // Apply steering correction from PID, up to stopping the inner motor. (Limited to half the base speed, the
  // buoy couldn't keep its bow on the target in a simulated strong wind that kept turning it away.)
  int steeringCorrection = constrain(steering, -baseSpeed, baseSpeed);

  int leftSpeed = constrain(baseSpeed + steeringCorrection, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  int rightSpeed = constrain(baseSpeed - steeringCorrection, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  
  // Ensure minimum speed to overcome friction
  if (abs(leftSpeed) > 0 && abs(leftSpeed) < MIN_MOTOR_SPEED) {
    leftSpeed = (leftSpeed > 0) ? MIN_MOTOR_SPEED : -MIN_MOTOR_SPEED;
  }
  if (abs(rightSpeed) > 0 && abs(rightSpeed) < MIN_MOTOR_SPEED) {
    rightSpeed = (rightSpeed > 0) ? MIN_MOTOR_SPEED : -MIN_MOTOR_SPEED;
  }
  
  setLeftMotorSpeed(leftSpeed);
  setRightMotorSpeed(rightSpeed);
}

// Normalize angle to -180 to +180 range
double normalizeAngle(double angle) {
  while (angle > 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
}

// Runs one motor (or both) at a fixed speed, then stops. Works in dry run, like the full motor test.
void runMotorsFor(const String& side, int speed, int seconds) {
  bool left = side == "left" || side == "both";
  bool right = side == "right" || side == "both";
  if (!left && !right) {
    publishTopic("Log", "testmotors ignored: expected left, right or both, got \"" + side + "\"");
    return;
  }
  bool wasDryRun = dryRun;
  dryRun = false;
  setLeftMotorSpeed(left ? speed : 0);
  setRightMotorSpeed(right ? speed : 0);
  publishTopic("Log", "Motor test: " + side + " " + String(speed) + "% for " + String(seconds) + " s");
  delayWithRamp(seconds * 1000);
  String pulses = "left " + String(leftMotor.readMicroseconds()) + " us, right " +
                  String(rightMotor.readMicroseconds()) + " us";
  stopMotors();
  dryRun = wasDryRun;
  publishTopic("Log", "Motor test: " + side + " stopped, pulses at the end: " + pulses);
}

// Left forward/back, right forward/back, both forward/back: 3 s each with 3 s pauses. Blocks for ~33 s.
void testMotors(int speed) {
  const struct { const char* name; int left; int right; } steps[] = {
    {"left forward", 1, 0}, {"left back", -1, 0},
    {"right forward", 0, 1}, {"right back", 0, -1},
    {"both forward", 1, 1}, {"both back", -1, -1},
  };
  const int stepCount = sizeof(steps) / sizeof(steps[0]);
  for (int i = 0; i < stepCount; i++) {
    publishTopic("Log", String("Motor test: ") + steps[i].name);
    setLeftMotorSpeed(steps[i].left * speed);
    setRightMotorSpeed(steps[i].right * speed);
    delayWithRamp(3000);
    stopMotors();
    if (i < stepCount - 1) {
      delay(3000);
    }
  }
}