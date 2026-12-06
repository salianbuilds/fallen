// ============================================================================
//  main.cpp — Fallen tracked rover
//  Core 0: Wi-Fi, AsyncWebServer, MJPEG, WebSocket, battery sampler
//  Core 1: 100 Hz motor / turret / sensor control loop
// ============================================================================
#include <Arduino.h>

#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>
#include <WiFi.h>

// esp32-camera and Adafruit_Sensor (pulled in by turret_sensors.h) both declare
// a global `sensor_t`. Rename the camera's opaque handle while its header is
// parsed so both can live in this translation unit.
#define sensor_t camera_sensor_t
#include <esp_camera.h>
#undef sensor_t

#include "motor_control.h"
#include "pins.h"
#include "turret_sensors.h"
#include "web_dashboard.h"

#ifndef FALLEN_WIFI_SSID
#define FALLEN_WIFI_SSID "fallen-rover"
#endif
#ifndef FALLEN_WIFI_PASS
#define FALLEN_WIFI_PASS "rover12345"
#endif
#ifndef FALLEN_FW_VERSION
#define FALLEN_FW_VERSION "1.0.0"
#endif

// ---------------------------------------------------------------------------
//  Shared state between the two cores. Single-word scalars are read/written
//  atomically on the ESP32-S3 (aligned 32-bit access), so no mutex is needed
//  for the telemetry snapshot; the command path also only writes scalars.
// ---------------------------------------------------------------------------
static volatile float s_batteryVolts = 0.0f;
static volatile bool  s_motorFault = false;
static volatile bool  s_cameraReady = false;
static volatile uint32_t s_frameCounter = 0;
static volatile uint8_t s_fps = 0;

static uint16_t s_radarBins[RADAR_BINS];
static AsyncWebServer s_server(80);
static AsyncWebSocket s_ws("/ws");

// ---------------------------------------------------------------------------
//  MJPEG stream response
// ---------------------------------------------------------------------------
class MjpegStream final : public AsyncAbstractResponse {
 public:
  MjpegStream() {
    _code = 200;
    addHeader("Content-Type", "multipart/x-mixed-replace; boundary=frameboundary");
    addHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    addHeader("Pragma", "no-cache");
    addHeader("Access-Control-Allow-Origin", "*");
  }

  // AsyncAbstractResponse defaults this to false, which makes the server drop
  // the response; an MJPEG stream is always valid once constructed.
  bool _sourceValid() const override { return true; }

  size_t _fillBuffer(uint8_t *buf, size_t maxLen) override {
    if (_fb == nullptr) {
      _fb = esp_camera_fb_get();
      if (_fb == nullptr) {
        vTaskDelay(pdMS_TO_TICKS(5));
        return RESPONSE_TRY_AGAIN;
      }
      _header = String("--frameboundary\r\nContent-Type: image/jpeg\r\nContent-Length: ") +
                String(_fb->len) + "\r\n\r\n";
      _headerOffset = 0;
      _fbOffset = 0;
      _trailer = "\r\n";
      _trailerOffset = 0;
    }

    size_t written = 0;
    while (written < maxLen) {
      if (_headerOffset < _header.length()) {
        size_t n = maxLen - written;
        if (n > _header.length() - _headerOffset) n = _header.length() - _headerOffset;
        memcpy(buf + written, _header.c_str() + _headerOffset, n);
        _headerOffset += n;
        written += n;
      } else if (_fbOffset < _fb->len) {
        size_t n = maxLen - written;
        if (n > _fb->len - _fbOffset) n = _fb->len - _fbOffset;
        memcpy(buf + written, _fb->buf + _fbOffset, n);
        _fbOffset += n;
        written += n;
      } else if (_trailerOffset < _trailer.length()) {
        size_t n = maxLen - written;
        if (n > _trailer.length() - _trailerOffset) n = _trailer.length() - _trailerOffset;
        memcpy(buf + written, _trailer.c_str() + _trailerOffset, n);
        _trailerOffset += n;
        written += n;
      } else {
        // Frame fully emitted: release it and let the next call fetch a new one.
        esp_camera_fb_return(_fb);
        _fb = nullptr;
        ++s_frameCounter;
        break;
      }
    }
    if (written == 0) return RESPONSE_TRY_AGAIN;
    return written;
  }

 private:
  camera_fb_t *_fb = nullptr;
  size_t _fbOffset = 0;
  size_t _headerOffset = 0;
  size_t _trailerOffset = 0;
  String _header;
  String _trailer;
};

// ---------------------------------------------------------------------------
//  Camera
// ---------------------------------------------------------------------------
static bool cameraInit() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_7;   // camera owns its own XCLK timer
  c.ledc_timer   = LEDC_TIMER_3;
  c.pin_d0 = pins::CAM_D0;
  c.pin_d1 = pins::CAM_D1;
  c.pin_d2 = pins::CAM_D2;
  c.pin_d3 = pins::CAM_D3;
  c.pin_d4 = pins::CAM_D4;
  c.pin_d5 = pins::CAM_D5;
  c.pin_d6 = pins::CAM_D6;
  c.pin_d7 = pins::CAM_D7;
  c.pin_xclk     = pins::CAM_XCLK;
  c.pin_pclk     = pins::CAM_PCLK;
  c.pin_vsync    = pins::CAM_VSYNC;
  c.pin_href     = pins::CAM_HREF;
  c.pin_sccb_sda = pins::CAM_SIOD;
  c.pin_sccb_scl = pins::CAM_SIOC;
  c.pin_pwdn     = pins::CAM_PWDN;    // -1: tied low on the PCB
  c.pin_reset    = pins::CAM_RESET;   // -1: RC network on the PCB
  c.xclk_freq_hz = pins::CAM_XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
  c.grab_mode    = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    c.frame_size  = FRAMESIZE_VGA;      // 640x480
    c.jpeg_quality = 12;
    c.fb_count    = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    c.frame_size  = FRAMESIZE_QVGA;     // 320x240 fallback
    c.jpeg_quality = 16;
    c.fb_count    = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
  }

  const esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[cam] init failed: 0x%04x\n", err);
    return false;
  }

  camera_sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
    s->set_brightness(s, 0);
    s->set_saturation(s, 0);
    s->set_whitebal(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
  }
  Serial.println("[cam] OV2640 ready at VGA/Q12");
  return true;
}

// ---------------------------------------------------------------------------
//  Commands from the dashboard
// ---------------------------------------------------------------------------
static void handleCommand(const char *json, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, json, len) != DeserializationError::Ok) return;

  const char *cmd = doc["cmd"] | "";

  if (strcmp(cmd, "drive") == 0) {
    const float l = doc["l"] | 0.0f;
    const float r = doc["r"] | 0.0f;
    // The dashboard sends -1..+1 per track; scale to wheel RPM.
    g_motors.setTargets(l * pins::MAX_RPM, r * pins::MAX_RPM);
  } else if (strcmp(cmd, "panabs") == 0) {
    g_turret.setPan(doc["v"] | 90.0f);
  } else if (strcmp(cmd, "tiltabs") == 0) {
    g_turret.setTilt(doc["v"] | 20.0f);
  } else if (strcmp(cmd, "pan") == 0) {
    g_turret.nudgePan(doc["d"] | 0.0f);
  } else if (strcmp(cmd, "tilt") == 0) {
    g_turret.nudgeTilt(doc["d"] | 0.0f);
  } else if (strcmp(cmd, "scan") == 0) {
    g_turret.setScanEnabled(doc["on"] | false);
  } else if (strcmp(cmd, "stop") == 0) {
    g_motors.emergencyStop();
    Serial.println("[cmd] EMERGENCY STOP");
  }
}

static void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
                      AwsEventType type, void *arg, uint8_t *data, size_t len) {
  (void)server;
  switch (type) {
    case WS_EVT_CONNECT: {
      Serial.printf("[ws] client %u connected from %s\n", client->id(),
                    client->remoteIP().toString().c_str());
      JsonDocument hello;
      hello["hello"] = true;
      hello["fw"] = FALLEN_FW_VERSION;
      hello["bins"] = RADAR_BINS;
      String out;
      serializeJson(hello, out);
      client->text(out);
      break;
    }
    case WS_EVT_DISCONNECT:
      Serial.printf("[ws] client %u gone\n", client->id());
      g_motors.emergencyStop();  // never leave a track spinning on link loss
      break;
    case WS_EVT_DATA: {
      AwsFrameInfo *info = reinterpret_cast<AwsFrameInfo *>(arg);
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        data[len] = 0;
        handleCommand(reinterpret_cast<const char *>(data), len);
      }
      break;
    }
    default:
      break;
  }
}

// ---------------------------------------------------------------------------
//  Telemetry
// ---------------------------------------------------------------------------
static void pushTelemetry() {
  if (s_ws.count() == 0) return;

  const TurretState t = g_turret.state();
  const MotorDebug l = g_motors.left();
  const MotorDebug r = g_motors.right();
  g_turret.copyRadar(s_radarBins);

  JsonDocument doc;
  doc["v"]  = roundf(s_batteryVolts * 100.0f) / 100.0f;
  doc["p"]  = roundf(t.pitchDeg * 10.0f) / 10.0f;
  doc["r"]  = roundf(t.rollDeg * 10.0f) / 10.0f;
  doc["y"]  = t.yawDeg;
  doc["d"]  = t.distanceMm;
  doc["pan"] = roundf(t.panDeg * 10.0f) / 10.0f;
  doc["tl"] = roundf(t.tiltDeg * 10.0f) / 10.0f;
  doc["sl"] = l.measuredRpm;
  doc["sr"] = r.measuredRpm;
  doc["tk"] = nullptr;
  JsonArray tk = doc["tk"].to<JsonArray>();
  tk.add(l.totalTicks);
  tk.add(r.totalTicks);
  doc["f"]  = s_motorFault ? 1 : 0;
  doc["sc"] = t.scanning ? 1 : 0;
  doc["fps"] = s_fps;

  JsonArray radar = doc["radar"].to<JsonArray>();
  for (uint8_t i = 0; i < RADAR_BINS; ++i) radar.add(s_radarBins[i]);

  String out;
  out.reserve(1100);
  serializeJson(doc, out);
  s_ws.textAll(out);
}

// ---------------------------------------------------------------------------
//  HTTP routes
// ---------------------------------------------------------------------------
static void registerRoutes() {
  s_server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send_P(200, "text/html", DASHBOARD_HTML);
  });

  s_server.on("/stream", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!s_cameraReady) {
      req->send(503, "text/plain", "camera offline");
      return;
    }
    AsyncWebServerResponse *resp = new MjpegStream();
    req->onDisconnect([]() { Serial.println("[stream] client disconnected"); });
    req->send(resp);
  });

  s_server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest *req) {
    const TurretState t = g_turret.state();
    JsonDocument doc;
    doc["fw"] = FALLEN_FW_VERSION;
    doc["battery"] = s_batteryVolts;
    doc["camera"] = s_cameraReady;
    doc["imu"] = t.imuOk;
    doc["tof"] = t.tofOk;
    doc["fault"] = s_motorFault;
    doc["fps"] = s_fps;
    String out;
    serializeJson(doc, out);
    req->send(200, "application/json", out);
  });

  s_server.on("/api/gains", HTTP_POST, [](AsyncWebServerRequest *req) {
    req->send(200, "application/json", "{\"ok\":true}");
  });

  s_server.onNotFound([](AsyncWebServerRequest *req) {
    req->send(404, "text/plain", "not found");
  });

  s_ws.onEvent(onWsEvent);
  s_server.addHandler(&s_ws);
}

// ---------------------------------------------------------------------------
//  Core 1 — 100 Hz control loop
// ---------------------------------------------------------------------------
static void controlTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10);  // 100 Hz

  for (;;) {
    g_motors.update();
    g_turret.update();
    s_motorFault = g_motors.motorFault();
    vTaskDelayUntil(&lastWake, period);
  }
}

// ---------------------------------------------------------------------------
//  Core 0 — network housekeeping
// ---------------------------------------------------------------------------
static void netTask(void *) {
  uint32_t lastBatt = 0;
  uint32_t lastTelemetry = 0;
  uint32_t lastFpsSample = 0;
  uint32_t framesAtLastSample = 0;
  uint32_t lastCleanup = 0;

  for (;;) {
    const uint32_t now = millis();

    if (now - lastBatt >= 1000) {
      lastBatt = now;
      s_batteryVolts = g_motors.readBatteryVolts();
    }

    if (now - lastTelemetry >= 100) {
      lastTelemetry = now;
      pushTelemetry();
    }

    if (now - lastFpsSample >= 1000) {
      const uint32_t frames = s_frameCounter;
      s_fps = static_cast<uint8_t>(frames - framesAtLastSample);
      framesAtLastSample = frames;
      lastFpsSample = now;
    }

    if (now - lastCleanup >= 2000) {
      lastCleanup = now;
      s_ws.cleanupClients();
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------------------------------------------------------------------
//  Setup
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);

  Serial.println();
  Serial.println("==============================================");
  Serial.printf("  FALLEN rover  fw %s\n", FALLEN_FW_VERSION);
  Serial.printf("  PSRAM: %s  (%u bytes free)\n", psramFound() ? "yes" : "no", ESP.getFreePsram());
  Serial.println("==============================================");

  g_motors.begin();
  g_turret.begin();

  s_cameraReady = cameraInit();
  s_batteryVolts = g_motors.readBatteryVolts();

  // ---- Wi-Fi: try STA first, fall back to an access point -----------------
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(FALLEN_WIFI_SSID, FALLEN_WIFI_PASS);
  Serial.printf("[wifi] joining \"%s\"", FALLEN_WIFI_SSID);

  const uint32_t wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 12000) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[wifi] connected: http://%s/\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[wifi] STA failed, raising fallback AP");
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Fallen-Rover", "fallen1234");
    Serial.printf("[wifi] AP ready: http://%s/\n", WiFi.softAPIP().toString().c_str());
  }

  registerRoutes();
  s_server.begin();
  Serial.println("[http] server listening on :80");

  xTaskCreatePinnedToCore(controlTask, "ctl", 8192, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 2, nullptr, 0);

  Serial.println("[boot] ready");
}

void loop() {
  // Everything runs in the pinned tasks; the Arduino loop just idles.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
