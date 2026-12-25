#include <Wire.h>
#include <LSM303.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>

// Wi-Fi: same networks as buoy.ino, so this sketch can be flashed over the air and replaced the same way
#define WIFI_PASSWORD "50035003"
const char* WIFI_SSIDS[] = {
  "Martin's Pixel 10a",              // phone hotspot (straight apostrophe)
  "Martin\xE2\x80\x99s Pixel 10a",   // same name with the curly apostrophe (U+2019)
  "Pixel_5"                          // old hotspot name
};
WiFiMulti wifiMulti;
WiFiClient wifiClient;


// MQTT Broker
const char* mqtt_server = "broker.hivemq.com"; // Replace with your MQTT broker's address
const int mqtt_port = 1883; // Default MQTT port
String baseTopicPath = "autoboa/";
PubSubClient mqttClient(wifiClient);

LSM303 compass;
LSM303::vector<int16_t> running_min = {32767, 32767, 32767}, running_max = {-32768, -32768, -32768};


char report[80];

void setup() {
  Serial.begin(9600);
  setup_wifi();
  mqttClient.setServer(mqtt_server, mqtt_port);
  // Distinct name, so it is obvious which sketch is running; flash buoy.ino back over the air when done
  ArduinoOTA.setHostname("autoboa-compass");
  ArduinoOTA.begin();

  Wire.begin(); 
  compass.init();
  compass.enableDefault();
  // Same magnetometer rate as buoy.ino; the default (7.5 / 6.25 Hz) is slower than this loop
  if (compass.getDeviceType() == LSM303::device_DLHC) {
    compass.writeMagReg(LSM303::CRA_REG_M, 0x14);  // 30 Hz
  } else if (compass.getDeviceType() == LSM303::device_D) {
    compass.writeReg(LSM303::CTRL5, 0x6C);         // 25 Hz
  }
}

void loop() {
  maintainWifi();

  // mqtt
  if (!mqttClient.connected()) {
    reconnect();
  }
  mqttClient.loop();

  compass.read();
  
  running_min.x = min(running_min.x, compass.m.x);
  running_min.y = min(running_min.y, compass.m.y);
  running_min.z = min(running_min.z, compass.m.z);

  running_max.x = max(running_max.x, compass.m.x);
  running_max.y = max(running_max.y, compass.m.y);
  running_max.z = max(running_max.z, compass.m.z);
  
  snprintf(report, sizeof(report), "min: {%+6d, %+6d, %+6d}    max: {%+6d, %+6d, %+6d}",
    running_min.x, running_min.y, running_min.z,
    running_max.x, running_max.y, running_max.z);
  Serial.println(report);
  publishTopic("CompassCalibration", report);

  // Raw samples (magnetometer x,y,z then accelerometer x,y,z) for fitting the calibration on the PC
  // and checking which orientations were covered
  char raw[60];
  snprintf(raw, sizeof(raw), "%d,%d,%d,%d,%d,%d",
    compass.m.x, compass.m.y, compass.m.z, compass.a.x, compass.a.y, compass.a.z);
  publishTopic("CompassRaw", raw);

  ArduinoOTA.handle();
  delay(100);
}

// Connect to Wi-Fi
void setup_wifi() {
  delay(10);
  Serial.println("Connecting to Wi-Fi...");
  WiFi.mode(WIFI_STA);
  for (const char* ssid : WIFI_SSIDS) {
    wifiMulti.addAP(ssid, WIFI_PASSWORD);
  }

  while (wifiMulti.run(5000) != WL_CONNECTED) {
    Serial.print(".");
  }

  Serial.println("\nWi-Fi connected to " + WiFi.SSID());
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
}

// Re-joins any known network after a drop, checked every 5 s
void maintainWifi() {
  static unsigned long lastAttempt = 0;
  if (WiFi.status() == WL_CONNECTED || millis() - lastAttempt < 5000) {
    return;
  }
  lastAttempt = millis();
  wifiMulti.run(3000);
}

void publishTopic(String topicName, String message) {
  if(mqttClient.connected()) {
    mqttClient.publish((baseTopicPath + topicName).c_str(), message.c_str());
  }
}

// One MQTT connection attempt every 5 s instead of blocking, so OTA keeps working without the broker
// (otherwise this sketch could only be replaced over USB)
void reconnect() {
  static unsigned long lastAttempt = 0;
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
    mqttClient.publish((baseTopicPath + "IpAddress").c_str(), WiFi.localIP().toString().c_str(), true);
    mqttClient.publish((baseTopicPath + "WifiNetwork").c_str(), WiFi.SSID().c_str(), true);
    mqttClient.publish((baseTopicPath + "Firmware").c_str(), "CompassCalibration, built " __DATE__ " " __TIME__, true);
  } else {
    Serial.print("failed, rc=");
    Serial.print(mqttClient.state());
    Serial.println(" retrying in 5 seconds");
  }
}
