/*
  5-DOF Robotic Arm Controller
  ESP32-CAM + PCA9685 + Serial JSON Protocol

  Wiring for AI Thinker-style ESP32-CAM:
    PCA9685 SDA -> GPIO14
    PCA9685 SCL -> GPIO15
    PCA9685 VCC -> 3.3V or 5V logic supply, matching your board setup
    PCA9685 GND -> ESP32-CAM GND

  Camera feed:
    Connect your laptop to WiFi AP "RobotArmCam"
    Open http://192.168.4.1/ or http://192.168.4.1/stream

  Serial Protocol (USB serial adapter @ 115200 baud):
    Python sends:  {"joint": <channel>, "angle": <degrees>}
    ESP32 replies: {"ok": true,  "joint": <channel>, "angle": <degrees>}
                   {"ok": false, "error": "<reason>"}

    Python sends:  {"home": true}
    ESP32 replies: {"ok": true, "home": true}
*/

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>

// AI Thinker ESP32-CAM camera pin map.
static const int CAM_PIN_PWDN = 32;
static const int CAM_PIN_RESET = -1;
static const int CAM_PIN_XCLK = 0;
static const int CAM_PIN_SIOD = 26;
static const int CAM_PIN_SIOC = 27;
static const int CAM_PIN_Y9 = 35;
static const int CAM_PIN_Y8 = 34;
static const int CAM_PIN_Y7 = 39;
static const int CAM_PIN_Y6 = 36;
static const int CAM_PIN_Y5 = 21;
static const int CAM_PIN_Y4 = 19;
static const int CAM_PIN_Y3 = 18;
static const int CAM_PIN_Y2 = 5;
static const int CAM_PIN_VSYNC = 25;
static const int CAM_PIN_HREF = 23;
static const int CAM_PIN_PCLK = 22;

// ESP32-CAM WiFi access point for the laptop camera feed.
static const char *CAM_AP_SSID = "RobotArmCam";
static const char *CAM_AP_PASSWORD = "robotarm123";

// ESP32-CAM I2C pins for the PCA9685.
// Change these if your board is wired differently.
static const int I2C_SDA_PIN = 14;
static const int I2C_SCL_PIN = 15;

// PCA9685 setup.
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

static const uint16_t SERVO_FREQ = 50;
static const uint16_t SERVO_MIN = 150;
static const uint16_t SERVO_MAX = 600;

// Servo channel assignments on PCA9685.
static const uint8_t SERVO_BASE = 0;
static const uint8_t SERVO_SHOULDER = 1;
static const uint8_t SERVO_ELBOW = 2;
static const uint8_t SERVO_WRIST = 3;
static const uint8_t SERVO_GRIPPER = 4;
static const uint8_t NUM_SERVOS = 5;

// Must match arm_controller.py so the Python side does not need edits.
static const int GRIPPER_OPEN = 32;
static const int GRIPPER_CLOSED = 90;
static const int GRIPPER_HOME = GRIPPER_CLOSED;

static int currentAngles[NUM_SERVOS] = {
  90,
  90,
  90,
  90,
  GRIPPER_OPEN,
};

StaticJsonDocument<256> jsonDoc;
static bool cameraReady = false;

static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=123456789000000000000987654321";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
static const char *STREAM_CHUNK_BOUNDARY = "\r\n--123456789000000000000987654321\r\n";

uint16_t angleToPulse(int angle) {
  return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}

int minAngleForChannel(uint8_t channel) {
  return channel == SERVO_GRIPPER ? GRIPPER_OPEN : 0;
}

int maxAngleForChannel(uint8_t channel) {
  return channel == SERVO_GRIPPER ? GRIPPER_CLOSED : 180;
}

int homeAngleForChannel(uint8_t channel) {
  return channel == SERVO_GRIPPER ? GRIPPER_HOME : 90;
}

bool isValidChannel(int channel) {
  return channel >= 0 && channel < NUM_SERVOS;
}

void writeOkMove(uint8_t channel, int angle) {
  Serial.print(F("{\"ok\":true,\"joint\":"));
  Serial.print(channel);
  Serial.print(F(",\"angle\":"));
  Serial.print(angle);
  Serial.println(F("}"));
}

void writeError(const char *message) {
  Serial.print(F("{\"ok\":false,\"error\":\""));
  Serial.print(message);
  Serial.println(F("\"}"));
}

void moveServo(uint8_t channel, int targetAngle) {
  targetAngle = constrain(
    targetAngle,
    minAngleForChannel(channel),
    maxAngleForChannel(channel)
  );

  pwm.setPWM(channel, 0, angleToPulse(targetAngle));
  currentAngles[channel] = targetAngle;
}

void moveHome() {
  for (uint8_t channel = 0; channel < NUM_SERVOS; channel++) {
    moveServo(channel, homeAngleForChannel(channel));
    delay(100);
  }
}

void handleSerialCommand() {
  if (!Serial.available()) {
    return;
  }

  String input = Serial.readStringUntil('\n');
  input.trim();

  if (input.length() == 0) {
    return;
  }

  jsonDoc.clear();
  DeserializationError error = deserializeJson(jsonDoc, input);
  if (error) {
    writeError("JSON parse error");
    return;
  }

  if (jsonDoc["home"] == true) {
    moveHome();
    Serial.println(F("{\"ok\":true,\"home\":true}"));
    return;
  }

  if (jsonDoc.containsKey("joint") && jsonDoc.containsKey("angle")) {
    int channel = jsonDoc["joint"];
    int angle = jsonDoc["angle"];

    if (!isValidChannel(channel)) {
      writeError("invalid channel");
      return;
    }

    int minAngle = minAngleForChannel(channel);
    int maxAngle = maxAngleForChannel(channel);
    if (angle < minAngle || angle > maxAngle) {
      writeError("angle out of range");
      return;
    }

    moveServo(channel, angle);
    writeOkMove(channel, currentAngles[channel]);
    return;
  }

  writeError("unknown command");
}

esp_err_t rootHandler(httpd_req_t *req) {
  static const char page[] =
    "<!doctype html><html><head>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Robot Arm Camera</title>"
    "<style>body{margin:0;background:#111;color:#eee;font-family:Arial,sans-serif;text-align:center}"
    "img{max-width:100vw;height:auto}h1{font-size:20px}</style>"
    "</head><body><h1>Robot Arm Camera</h1><img src='/stream'></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

esp_err_t streamHandler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  char partBuffer[64];

  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) {
    return res;
  }

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
      break;
    }

    size_t headerLength = snprintf(partBuffer, sizeof(partBuffer), STREAM_PART, fb->len);
    res = httpd_resp_send_chunk(req, STREAM_CHUNK_BOUNDARY, strlen(STREAM_CHUNK_BOUNDARY));
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, partBuffer, headerLength);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    }

    esp_camera_fb_return(fb);
    fb = NULL;

    if (res != ESP_OK) {
      break;
    }

    vTaskDelay(10 / portTICK_PERIOD_MS);
  }

  return res;
}

bool startCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_Y2;
  config.pin_d1 = CAM_PIN_Y3;
  config.pin_d2 = CAM_PIN_Y4;
  config.pin_d3 = CAM_PIN_Y5;
  config.pin_d4 = CAM_PIN_Y6;
  config.pin_d5 = CAM_PIN_Y7;
  config.pin_d6 = CAM_PIN_Y8;
  config.pin_d7 = CAM_PIN_Y9;
  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;
  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;
  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 12;
    config.fb_count = 2;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 14;
    config.fb_count = 1;
  }

  return esp_camera_init(&config) == ESP_OK;
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;

  httpd_handle_t server = NULL;
  if (httpd_start(&server, &config) != ESP_OK) {
    return;
  }

  httpd_uri_t rootUri;
  rootUri.uri = "/";
  rootUri.method = HTTP_GET;
  rootUri.handler = rootHandler;
  rootUri.user_ctx = NULL;
  httpd_register_uri_handler(server, &rootUri);

  httpd_uri_t streamUri;
  streamUri.uri = "/stream";
  streamUri.method = HTTP_GET;
  streamUri.handler = streamHandler;
  streamUri.user_ctx = NULL;
  httpd_register_uri_handler(server, &streamUri);
}

void startCameraAccessPoint() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(CAM_AP_SSID, CAM_AP_PASSWORD);

  cameraReady = startCamera();
  if (cameraReady) {
    startCameraServer();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(250);
  delay(500);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  if (pwm.begin()) {
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(SERVO_FREQ);
    delay(10);
    moveHome();
  }

  startCameraAccessPoint();

  // Keep this as the first JSON line arm_controller.py can reliably detect.
  Serial.print(F("{\"ready\":true,\"camera\":"));
  Serial.print(cameraReady ? F("true") : F("false"));
  Serial.println(F(",\"camera_url\":\"http://192.168.4.1/\"}"));
}

void loop() {
  handleSerialCommand();
}
