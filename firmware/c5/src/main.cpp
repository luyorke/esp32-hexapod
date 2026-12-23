/* 六足主程序
 *
 * 移植自项目: [https://github.com/SmallpTsai/hexapod-v2-7697, https://github.com/ViolinLee/PiHexa18]
 * 
 * 腿索引:
 *     leg5   leg0
 *     /        \
 *    /          \
 * leg4          leg1
 *    \          /
 *     \        /
 *    leg3    leg2
 */


#include <Arduino.h>
#include <Wire.h>
#include <ESPAsyncWebServer.h>
#include <Wifi.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <HardwareSerial.h>

#include "debug.h"
#include "hexapod.h"
#include "config.h"
#include "calibration.h"
#include "PinDefines.h"
#include "ap_config.h"
#include "device_settings.h"
#include "robot.h"
#include "motion_controller.h"
#include "imu_types.h"
#include "serial_protocol.h"

// 宏定义
#define REACT_DELAY hexapod::config::movementInterval
#define CALIBRATESTART "CALIBRATESTART"
#define CALIBRATESAVE "CALIBRATESAVE"
#define CALIBRATESTART_EXISTING "CALIBRATESTART_EXISTING"

// 机型信息（用于 Web UI 自适配）
static constexpr const char* kRobotType = "hexa";
static constexpr int kRobotLegCount = 6;
static constexpr const char* kCalibrationFilePath = "/calibration.json";

// 调试模式控制
// #define DEBUG_ADC_MONITOR  // 注释此行可关闭电池电压ADC调试输出
// #define DEBUG_FRAME_RECEIVE  // 启用帧接收调试输出

// 常量定义

// 串口配置
#define UART2_BAUD_RATE 115200

// 静态变量
static int8_t _mode = 0;  // 六足工作模式：0-运动模式 1-校准模式
static int16_t flag = 0;   // 六足运动模式: 见枚举hexapod:MovementMode
static float test_angle = 0.;

// flag访问保护
SemaphoreHandle_t flagMutex;

// 串口通讯相关变量
static const unsigned long SERIAL_TIMEOUT = 1000;
static unsigned long lastSerialDataTime = 0;

// Cached state for status reporting
static hexapod::MovementMode cachedMovementMode = hexapod::MOVEMENT_STANDBY;

// IMU stream and status report control
static bool imuEnabled = false;        // master IMU compensation switch (default off)
static bool imuStreamEnabled = false;  // C6 is sending IMU binary frames
static bool selfLeveling = false;         // self-leveling demo mode (STANDBY IMU compensation)
static bool statusReportEnabled = false;
static unsigned long lastStatusReportMs = 0;
static unsigned long lastHeartbeatMs = 0;
static constexpr unsigned long kHeartbeatIntervalMs = 1000;
static unsigned long statusReportIntervalMs = 1000;  // mutable, configurable via intervalMs field
static hexapod::ImuData latestImuData;  // latest received IMU data for normal_loop
static bool tiltWarningActive = false;   // 倾角超限告警去重标志

// 电池监测相关变量
static const float LOW_VOLTAGE_THRESHOLD = 6.4f; // 低电压阈值(V)
// ADC voltage divider: Vbat * 47k/(100k+47k), ADC ref 3.3V, 12-bit
// C5 calibration: verify with multimeter, adjust if needed
static const uint16_t ADC_THRESHOLD = (uint16_t)(LOW_VOLTAGE_THRESHOLD * 47.0f / (100.0f + 47.0f) / 3.3f * 4095.0f); // ADC阈值
// 低电量锁存：一旦置 true，只能通过重启恢复（避免 ADC 电压波动导致忽高忽低）
static bool lowBatteryLatched = false;
static bool lowBatteryHandled = false; // 是否已执行过"强制待机/清队列/通知"动作
static constexpr const char* kLowBatteryUiMessage = "电量低，请关闭电源后进行充电！";
SemaphoreHandle_t voltageMutex;
static SemaphoreHandle_t serialTxMutex = NULL;  // guards Serial1 writes (main loop vs SerialCommandTask)
static float cachedBatteryVoltage = 0.0f;
static float getBatteryVoltage() { return cachedBatteryVoltage; }

// 实例
AsyncWebServer server(80);
AsyncWebSocket wsRoverCmd("/cmd");

// 函数声明
void handleRoot(AsyncWebServerRequest *request);
void handleCalibrationPage(AsyncWebServerRequest *request);
void handleCalibrationData(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total);
void handleCalibrationGet(AsyncWebServerRequest *request);
void handleNotFound(AsyncWebServerRequest *request);
void handleMotionPlanner(AsyncWebServerRequest *request);
void sendHtmlFromSpiffs(AsyncWebServerRequest *request, const char *path);
void onRobotCmdWebSocketEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);
void normal_loop();
void setting_loop();
static void log_output(const char* log);
CalibrationData parseCalibrationData(const String& jsonString);
void printWelcomeMessage();
void handleBinaryPacket(hexapod::protocol::BinaryType type, const uint8_t* payload, size_t len);
void sendStatusReport();
void sendHeartbeat();

// AP 配置接口声明
void handleApConfigGet(AsyncWebServerRequest *request);
void handleApConfigPostBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total);
void handleApConfigConfirm(AsyncWebServerRequest *request);
void handleApConfigReset(AsyncWebServerRequest *request);

// 最小能力探测接口（仅返回机型与腿数）
void handleCapsGet(AsyncWebServerRequest *request);

// 通用设置接口（用于承载未来更多配置项）
void handleSettingsGet(AsyncWebServerRequest *request);
void handleSettingsPostBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total);

void BatteryMonitorTask(void *pvParameters);
void LEDControllerTask(void *pvParameters);

// 串口通讯相关函数声明
void parseSerialMovementCommand(const String& jsonString);
void SerialCommandTask(void *pvParameters);
void sendSerialResponse(const String& message);
void clearMovementFlag();
static void disableSelfLeveling();
static void broadcastModeChange();

// 低电量锁存辅助
static bool isLowBatteryLatched();
static void handleLowBatteryLatchedOnce();
static void sendLowBatteryErrorToWebSocket(AsyncWebSocketClient *client);
static void sendLowBatteryErrorToSerial();
static void handleTiltWarning(const hexapod::ImuData& imu);

struct AdvancedCommandResult {
  bool handled = false; 
  bool success = false;
  uint32_t sequenceId = 0;
  String message;
};

static void handleSequenceComplete(uint32_t sequenceId);
static AdvancedCommandResult handleAdvancedMotionCommand(JsonVariantConst json);
static bool parseMovementModeField(JsonVariantConst value, hexapod::MovementMode& mode);
static bool parseMovementFlagField(JsonVariantConst value, int16_t& outFlag, hexapod::MovementMode& outMode);
static bool setMovementFlagFromJson(JsonVariantConst value, const char* source, String* error, hexapod::MovementMode* outMode = nullptr);
static bool buildActionFromJson(JsonVariantConst obj, motion::Action& action, String& error);

void setup() {
  // 初始化串口
  Serial.begin(115200);
  Serial.println("Starting...");

  // 初始化UART1用于接收运动指令
  Serial1.begin(UART2_BAUD_RATE, SERIAL_8N1, COMMAND_UART_RX_PIN, COMMAND_UART_TX_PIN);
  Serial1.setTimeout(100);
  Serial1.flush(); // 清空串口缓冲区
  Serial.printf("UART1 initialized: %d baud (GPIO%d-RX, GPIO%d-TX)\n", UART2_BAUD_RATE, COMMAND_UART_RX_PIN, COMMAND_UART_TX_PIN);

  // 初始化电池监测相关硬件
  pinMode(BAT_ADC, INPUT);
  pinMode(BAT_LED, OUTPUT);
  // 立即采样一次，避免 STATUS_REPORT 前几秒显示 0mV
  cachedBatteryVoltage = (float)analogRead(BAT_ADC) * 3.3f / 4095.0f * (100.0f + 47.0f) / 47.0f * 1000.0f;
  voltageMutex = xSemaphoreCreateMutex();
  flagMutex = xSemaphoreCreateMutex();
  serialTxMutex = xSemaphoreCreateMutex();

  // 初始化I2C
  Wire.setPins(I2C_SDA_PIN, I2C_SCL_PIN);

  // 挂载LittleFS文件系统
  if (!LittleFS.begin(true)) {
      Serial.println("An Error has occurred while mounting LittleFS");
      return;
  }

  // 初始化WiFi（动态 AP 配置）
  apconfig::init();
  apconfig::printCurrentAPInfo(Serial);

  // 读取设备设置（NVS）
  devsettings::init();
  Serial.printf("Power: lowBatteryProtectionEnabled=%s\n", devsettings::isLowBatteryProtectionEnabled() ? "true" : "false");

  // 初始化Web服务
  server.on("/", HTTP_GET, handleRoot);
  server.on("/planner", HTTP_GET, handleMotionPlanner);
  server.on("/planner.html", HTTP_GET, handleMotionPlanner);
  server.on("/calibration", HTTP_GET, handleCalibrationPage);
  server.on("/calibration", HTTP_POST, 
    [](AsyncWebServerRequest *request)
    {
      //Serial.println("1");
    },
    [](AsyncWebServerRequest *request, const String& filename, size_t index, uint8_t *data, size_t len, bool final)
    {
      //Serial.println("2");
    },
    handleCalibrationData);
  server.on("/api/calibration", HTTP_GET, handleCalibrationGet);
  server.onNotFound(handleNotFound);

  // AP 配置接口（先注册更具体的路径，再注册通用路径，避免潜在前缀匹配冲突）
  server.on("/api/ap-config/confirm", HTTP_POST, handleApConfigConfirm);
  server.on("/api/ap-config/reset", HTTP_GET, handleApConfigReset);
  server.on("/api/ap-config", HTTP_GET, handleApConfigGet);
  server.on("/api/ap-config", HTTP_POST,
    [](AsyncWebServerRequest *request) {},
    [](AsyncWebServerRequest *request, const String& filename, size_t index, uint8_t *data, size_t len, bool final) {},
    handleApConfigPostBody);

  // UI 能力探测（用于校准页适配四足/六足）
  server.on("/api/caps", HTTP_GET, handleCapsGet);

  // 通用设置接口（承载 WiFi 之外的设置项）
  server.on("/api/settings", HTTP_GET, handleSettingsGet);
  server.on("/api/settings", HTTP_POST,
    [](AsyncWebServerRequest *request) {},
    [](AsyncWebServerRequest *request, const String& filename, size_t index, uint8_t *data, size_t len, bool final) {},
    handleSettingsPostBody);

  wsRoverCmd.onEvent(onRobotCmdWebSocketEvent);
  server.addHandler(&wsRoverCmd);

  server.begin();
  Serial.println("HTTP server started");

  // 初始化日志记录回调函数&机器人工作模式
  hexapod::initLogOutput(log_output, millis);
  if (hexapod::Robot) {
    hexapod::Robot->init(_mode == 1);
  }
  motion::controller().begin();
  motion::controller().setSequenceCallback(handleSequenceComplete);

  // 创建电池监测任务
  xTaskCreate(
    BatteryMonitorTask,
    "BatteryMonitor",
    4096,
    NULL,
    1,
    NULL
  );

  // 创建LED控制任务
  xTaskCreate(
    LEDControllerTask,
    "LEDController",
    4096,
    NULL,
    1,
    NULL
  );

  // 清空UART缓冲区，丢弃C6启动期间可能产生的垃圾数据
  // （C6可能在C5的SerialCommandTask就绪前就开始发送数据）
  while (Serial1.available()) {
    Serial1.read();
  }

  // 创建串口指令处理任务
  xTaskCreate(
    SerialCommandTask,
    "SerialCommand",
    4096,
    NULL,
    2,  // 提高优先级到2，确保串口数据及时处理
    NULL
  );

  printWelcomeMessage();

  // 测试UART1连接
  Serial.print("Started, mode=");
  Serial.println(_mode);
}

void loop() {
  // 低电量锁存后：强制回到运动模式（standby），并屏蔽所有控制
  if (isLowBatteryLatched()) {
    if (_mode != 0) {
      _mode = 0;
      broadcastModeChange();
    }
    normal_loop();
    return;
  }

  if (_mode == 0) {
    normal_loop();
  }
  else if (_mode == 1) {
    setting_loop();
  }
}

// 函数定义
/* 日志输出
*/
static void log_output(const char* log) {
  Serial.println(log);
}

/* 常规（运动）循环模式
*/
void normal_loop() {
  // if(wsRoverCmd.count() == 0) {
  //   delay(1000 - REACT_DELAY);
  // }

  const bool lowBattery = isLowBatteryLatched();
  if (lowBattery) {
    handleLowBatteryLatchedOnce();
    if (selfLeveling) {
      disableSelfLeveling();
    }
  }

  auto t0 = millis();

  auto mode = hexapod::MOVEMENT_STANDBY;
  if (!lowBattery) {
    if (motion::controller().hasActiveAction()) {
      mode = motion::controller().activeMode();
    } else {
      if (xSemaphoreTake(flagMutex, portMAX_DELAY) == pdTRUE) {
        for (auto m = hexapod::MOVEMENT_STANDBY; m < hexapod::MOVEMENT_TOTAL; m++) {
          if (flag & (1<<m)) {
            mode = m;
            break;
          }
        }
        xSemaphoreGive(flagMutex);
      }
    }
  } else {
    // 低电量锁存后：强制待机
    mode = hexapod::MOVEMENT_STANDBY;
  }

  // Read latest IMU data for closed-loop compensation (only when enabled)
  hexapod::ImuData imu;
  if (imuEnabled) {
    imu = hexapod::g_imuBuffer.read();
    if (imu.fresh) {
      latestImuData = imu;
      handleTiltWarning(imu);
    }
  }

  cachedMovementMode = mode;

  if (hexapod::Robot) {
    hexapod::Robot->setImuData((imuEnabled && imu.fresh) ? &latestImuData : nullptr);
    hexapod::Robot->processMovement(mode, REACT_DELAY);
  }
  // 对四足：动作切换存在"等待 entry/对齐"的过渡期，此时实际执行 mode 可能不同。
  // 为保证序列单位(cycles)的计时准确，应以"实际执行的 mode"来累计 completedCycles。
  const auto executedMode = hexapod::Robot ? hexapod::Robot->executedMovementMode(mode) : mode;
  motion::controller().onLoopTick(executedMode, REACT_DELAY);

  auto spent = millis() - t0;

  // Periodic status report to C6
  unsigned long now = millis();
  hexapod::protocol::updateC6Connection(now);
  if (statusReportEnabled && (now - lastStatusReportMs >= statusReportIntervalMs)) {
    lastStatusReportMs = now;
    sendStatusReport();
  }

  // Periodic heartbeat to C6 (always on, independent of statusReport)
  if (now - lastHeartbeatMs >= kHeartbeatIntervalMs) {
    lastHeartbeatMs = now;
    sendHeartbeat();
  }

  if(spent < REACT_DELAY) {
    // Serial.println(spent);
    delay(REACT_DELAY-spent);
  }
  else {
    Serial.println(spent);
  }
}

/* 配置循环模式
*/
void setting_loop() {
  // 即使在校准模式下，也保持与C6的心跳连接
  unsigned long now = millis();
  hexapod::protocol::updateC6Connection(now);
  if (now - lastHeartbeatMs >= kHeartbeatIntervalMs) {
    lastHeartbeatMs = now;
    sendHeartbeat();
  }
}

/* HandleRoot
*/
void sendHtmlFromSpiffs(AsyncWebServerRequest *request, const char *path) {
  if (LittleFS.exists(path)) {
    // 显式声明 UTF-8，避免不同浏览器对中文编码推断不一致导致乱码
    request->send(LittleFS, path, "text/html; charset=utf-8");
  } else {
    String message = "File not found: ";
    message += path;
    request->send(404, "text/plain", message);
  }
}

void handleRoot(AsyncWebServerRequest *request) {
    apconfig::autoConfirmIfPending();
    sendHtmlFromSpiffs(request, "/web_controller.html");
}

/* HandleCalibrationPage
*/
void handleCalibrationPage(AsyncWebServerRequest *request) {
  apconfig::autoConfirmIfPending();
  sendHtmlFromSpiffs(request, "/calibration.html");
}

/* handleCalibrationData
*/
void handleCalibrationData(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
  String body = String((char*)data).substring(0, len);

  // 低电量锁存后：禁止校准动作（避免电压波动导致舵机异常）
  if (isLowBatteryLatched()) {
    request->send(200, "application/json", String("{\"status\":\"error\",\"message\":\"") + kLowBatteryUiMessage + "\"}");
    return;
  }

  CalibrationData calibrationData = parseCalibrationData(body);
  if (calibrationData.modeChanged) {
    if ((calibrationData.operation == CALIBRATESTART) && (_mode == 0)) {
      _mode = 1;
      broadcastModeChange();
      LOG_INFO("Enter Calibration Mode.");
      if (hexapod::Robot) {
        hexapod::Robot->clearOffset();
        hexapod::Robot->calibrationTestAllLeg(test_angle);
      }

      request->send(200, "application/json", "{\"status\":\"success\"}");
    } else if ((calibrationData.operation == CALIBRATESTART_EXISTING) && (_mode == 0)) {
      // 进入校准模式，但不清零现有偏移；舵机转到90°+offset
      _mode = 1;
      broadcastModeChange();
      LOG_INFO("Enter Calibration Mode (use existing offsets).");
      if (hexapod::Robot) {
        hexapod::Robot->calibrationTestAllLeg(test_angle);
      }

      request->send(200, "application/json", "{\"status\":\"success\"}");
    } else if ((calibrationData.operation == CALIBRATESAVE) && (_mode == 1)) {
      if (hexapod::Robot) {
        hexapod::Robot->calibrationSave();
        hexapod::Robot->init(_mode == 1, true);
      }
      _mode = 0;
      broadcastModeChange();
      LOG_INFO("Leave Calibration Mode.");
      handleRoot(request);
    }
  } else {
    if (_mode == 1) {
      if (hexapod::Robot) {
        hexapod::Robot->calibrationSet(calibrationData);
        hexapod::Robot->calibrationTest(calibrationData.legIndex, calibrationData.partIndex, test_angle);
      }
      request->send(200, "application/json", "{\"status\":\"success\"}");
    }
  }
}

/* 查询当前校准状态与偏移 */
void handleCalibrationGet(AsyncWebServerRequest *request) {
  StaticJsonDocument<1024> doc;

  bool exists = LittleFS.exists(kCalibrationFilePath);
  doc["exists"] = exists;

  JsonArray offsets = doc.createNestedArray("offsets");
  // 按机型导出校准数据（四足=4条腿，六足=6条腿）
  for (int i = 0; i < kRobotLegCount; i++) {
    JsonArray leg = offsets.createNestedArray();
    for (int j = 0; j < 3; j++) {
      int offset = 0;
      if (hexapod::Robot) {
        hexapod::Robot->calibrationGet(i, j, offset);
      }
      leg.add(offset);
    }
  }

  String responseStr;
  serializeJson(doc, responseStr);
  request->send(200, "application/json", responseStr);
}

/* UI 能力探测：仅返回 robot.type + legCount */
void handleCapsGet(AsyncWebServerRequest *request) {
  StaticJsonDocument<256> doc;
  JsonObject robot = doc.createNestedObject("robot");
  robot["type"] = kRobotType;
  robot["legCount"] = kRobotLegCount;
  robot["locomotionEngine"] = hexapod::Robot ? hexapod::Robot->getLocomotionEngine() : 0;
  JsonObject power = doc.createNestedObject("power");
  power["lowBatteryLatched"] = isLowBatteryLatched();
  power["lowBatteryProtectionEnabled"] = devsettings::isLowBatteryProtectionEnabled();
  doc["imuEnabled"] = imuEnabled;
  doc["selfLeveling"] = selfLeveling;

  String responseStr;
  serializeJson(doc, responseStr);
  request->send(200, "application/json", responseStr);
}



/* HandleNotFound
*/
void handleNotFound(AsyncWebServerRequest *request) {
    request->send(404, "text/plain", "File Not Found");
}

void handleMotionPlanner(AsyncWebServerRequest *request) {
  sendHtmlFromSpiffs(request, "/motion_planner.html");
}

/* AP 配置接口处理
*/
void handleApConfigGet(AsyncWebServerRequest *request) {
  apconfig::APConfig cfg = apconfig::getConfig();
  
  // 检查是否包含密码参数（仅用于调试）
  bool includePassword = false;
  if (request->hasParam("includePassword")) {
    includePassword = request->getParam("includePassword")->value() == "true";
  }
  
  StaticJsonDocument<256> json;
  json["status"] = "success";
  json["ssid"] = cfg.ssid;
  json["pending"] = cfg.pending;
  
  if (cfg.pending) {
    // 如果处于 pending 状态，返回待确认的配置（即当前配置）
    json["nextSSID"] = cfg.ssid;
    if (includePassword) {
      json["nextPassword"] = cfg.password;
    }
    json["currentSSID"] = cfg.prevSsid;
  } else {
    // 正常状态，返回当前配置
    if (includePassword) {
      json["password"] = cfg.password;
    }
  }
  
  String response;
  serializeJson(json, response);
  request->send(200, "application/json", response);
}

void handleApConfigPostBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
  String body = String((char*)data).substring(0, len);
  
  StaticJsonDocument<256> doc;
  DeserializationError error = deserializeJson(doc, body);
  
  if (error) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
    Serial.printf("AP Config: JSON parse error: %s\n", error.c_str());
    return;
  }
  
  if (!doc.containsKey("ssid")) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Missing ssid field\"}");
    return;
  }
  
  String ssid = doc["ssid"].as<String>();
  String password = doc.containsKey("password") ? doc["password"].as<String>() : "";
  
  // 验证 SSID 长度（ESP32 限制）
  if (ssid.length() == 0 || ssid.length() > 31) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"SSID length must be 1-31 characters\"}");
    return;
  }
  
  // 验证密码长度（WPA2 要求 8-63 字符，空密码表示开放网络）
  if (password.length() > 0 && password.length() < 8) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Password must be at least 8 characters or empty for open network\"}");
    return;
  }
  
  // 设置新配置
  bool success = apconfig::setNewConfig(ssid, password);
  
  if (success) {
    StaticJsonDocument<256> response;
    response["status"] = "success";
    response["message"] = "AP configuration updated, device will reboot in 3 seconds";
    response["pending"] = true;
    response["nextSSID"] = ssid;
    response["nextPassword"] = password;
    
    String responseStr;
    serializeJson(response, responseStr);
    request->send(200, "application/json", responseStr);
    
    Serial.printf("AP Config: New configuration set - SSID: %s, will reboot...\n", ssid.c_str());
    
    // 延迟重启，让 HTTP 响应先发送
    apconfig::requestReboot(3000);
  } else {
    request->send(500, "application/json", "{\"status\":\"error\",\"message\":\"Failed to set configuration\"}");
  }
}

void handleApConfigConfirm(AsyncWebServerRequest *request) {
  Serial.println("AP Config: Confirm endpoint hit");
  apconfig::confirm();
  
  StaticJsonDocument<128> response;
  response["status"] = "success";
  response["message"] = "AP configuration confirmed";
  
  String responseStr;
  serializeJson(response, responseStr);
  request->send(200, "application/json", responseStr);
  
  Serial.println("AP Config: Configuration confirmed by user");
}

void handleApConfigReset(AsyncWebServerRequest *request) {
  apconfig::resetToDefault();
  
  StaticJsonDocument<128> response;
  response["status"] = "success";
  response["message"] = "AP configuration reset to default, device will reboot";
  
  String responseStr;
  serializeJson(response, responseStr);
  request->send(200, "application/json", responseStr);
  
  Serial.println("AP Config: Reset to default configuration");

  // 延迟重启，确保HTTP响应发出
  apconfig::requestReboot(3000);
  Serial.println("AP Config: Reboot scheduled in 3000 ms");
}

/* 通用设置接口：GET/POST /api/settings
 * - GET: 返回当前设置
 * - POST: 仅允许更新已支持的字段（当前：lowBatteryProtectionEnabled）
 */
void handleSettingsGet(AsyncWebServerRequest *request) {
  StaticJsonDocument<192> json;
  json["status"] = "success";
  JsonObject power = json.createNestedObject("power");
  power["lowBatteryProtectionEnabled"] = devsettings::isLowBatteryProtectionEnabled();
  json["imuEnabled"] = imuEnabled;
  String response;
  serializeJson(json, response);
  request->send(200, "application/json", response);
}

void handleSettingsPostBody(AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
  (void)index;
  (void)total;
  String body = String((char*)data).substring(0, len);

  StaticJsonDocument<256> doc;
  DeserializationError error = deserializeJson(doc, body);
  if (error) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid JSON\"}");
    return;
  }

  bool handled = false;
  StaticJsonDocument<192> resp;
  resp["status"] = "success";

  // Handle power.lowBatteryProtectionEnabled
  if (doc.containsKey("power") && doc["power"].is<JsonObjectConst>()) {
    JsonObjectConst p = doc["power"].as<JsonObjectConst>();
    if (p.containsKey("lowBatteryProtectionEnabled")) {
      const bool enabled = p["lowBatteryProtectionEnabled"].as<bool>();
      if (!devsettings::setLowBatteryProtectionEnabled(enabled)) {
        request->send(500, "application/json", "{\"status\":\"error\",\"message\":\"Failed to persist settings\"}");
        return;
      }
      if (devsettings::isLowBatteryProtectionEnabled()) {
        lowBatteryHandled = false;
      }
      JsonObject power = resp.createNestedObject("power");
      power["lowBatteryProtectionEnabled"] = devsettings::isLowBatteryProtectionEnabled();
      handled = true;
    }
  }

  // Handle imuEnabled
  if (doc.containsKey("imuEnabled")) {
    imuEnabled = doc["imuEnabled"].as<bool>();
    imuStreamEnabled = imuEnabled;  // keep in sync
    if (!imuEnabled && selfLeveling) {
      disableSelfLeveling();
    }
    resp["imuEnabled"] = imuEnabled;
    handled = true;

    // Forward to C6 so it starts/stops IMU telemetry
    StaticJsonDocument<128> fwd;
    if (imuEnabled) {
      fwd["imuStream"] = true;
      fwd["rateHz"] = 50;
    } else {
      fwd["imuStream"] = false;
    }
    String fwdPayload;
    serializeJson(fwd, fwdPayload);
    sendSerialResponse(fwdPayload);
  }

  if (!handled) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"No supported setting found\"}");
    return;
  }

  String response;
  serializeJson(resp, response);
  request->send(200, "application/json", response);
}

/* 机器人指令回调处理
*/
void onRobotCmdWebSocketEvent(AsyncWebSocket *server, 
                              AsyncWebSocketClient *client, 
                              AwsEventType type,
                              void *arg, 
                              uint8_t *data, 
                              size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("WebSocket client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("WebSocket client #%u disconnected\n", client->id());
      // 使用短超时时间获取锁
      if (xSemaphoreTake(flagMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        flag = 0;  
        xSemaphoreGive(flagMutex);
      }
      break;
    case WS_EVT_DATA:
      AwsFrameInfo *info;
      info = (AwsFrameInfo*)arg;
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        // 为了支持包含 sequence 数组的高级运动指令，将文档容量从 128 增大，并显式传入长度
        StaticJsonDocument<1024> json;
        DeserializationError err = deserializeJson(json, data, len);
        if (err) {
          Serial.print(F("deserializeJson() failed with code: "));
          Serial.println(err.c_str());
          return;
        }

        // 低电量锁存后：屏蔽所有控制指令（包括运动模式/速度/步态/序列）
        if (isLowBatteryLatched()) {
          motion::controller().clear("[Power] low battery, command ignored");
          clearMovementFlag();
          disableSelfLeveling();
          sendLowBatteryErrorToWebSocket(client);
          return;
        }
        
        AdvancedCommandResult adv = handleAdvancedMotionCommand(json.as<JsonVariantConst>());
        if (adv.handled) {
          StaticJsonDocument<160> ack;
          ack["status"] = adv.success ? "success" : "error";
          ack["message"] = adv.message;
          if (adv.sequenceId) {
            ack["sequenceId"] = adv.sequenceId;
          }
          String payload;
          serializeJson(ack, payload);
          if (adv.success) {
            Serial.println("[WebSocket] Advanced motion command accepted");
          } else {
            Serial.printf("[WebSocket] Advanced command failed: %s\n", adv.message.c_str());
          }
          if (client) {
            client->text(payload);
          }
          return;
        }

        if (json.containsKey("movementMode")) {
          disableSelfLeveling();
          String error;

          // 使用短超时时间获取锁
          if (!setMovementFlagFromJson(json["movementMode"], "WebSocket", &error)) {
            Serial.printf("WebSocket: %s\n", error.c_str());
          } else {
            Serial.println("WebSocket: movement command accepted");
          }
        }
        
        // Handle speed control
        if (json.containsKey("speed")) {
          float speed = json["speed"];
          if (hexapod::Robot) {
            hexapod::Robot->setMovementSpeed(speed);
          }
          Serial.printf("WebSocket: Speed set to %.2f\n", speed);
        }
        
        // Handle speed level control
        if (json.containsKey("speedLevel")) {
          int level = json["speedLevel"];
          if (level >= hexapod::SPEED_SLOWEST && level <= hexapod::SPEED_FAST) {
            if (hexapod::Robot) {
              hexapod::Robot->setMovementSpeedLevel((hexapod::SpeedLevel)level);
            }
            Serial.printf("WebSocket: Speed level set to %d\n", level);
          } else {
            Serial.printf("WebSocket: Invalid speed level %d\n", level);
          }
        }

        // Handle gait mode control (可选字段，六足实现会忽略)
        if (json.containsKey("gaitMode")) {
          int gaitMode = json["gaitMode"];
          if (hexapod::Robot) {
            hexapod::Robot->setGaitMode(gaitMode);
          }
          Serial.printf("WebSocket: Gait mode set to %d\n", gaitMode);
        }

        if (json.containsKey("locomotionEngine")) {
          int engine = json["locomotionEngine"];
          // Discrete tables lack IMU compensation — disable self-leveling
          if (engine == 0 && selfLeveling) {
            disableSelfLeveling();
          }
          if (hexapod::Robot) {
            hexapod::Robot->setLocomotionEngine(engine);
          }
          Serial.printf("WebSocket: Locomotion engine set to %d\n", engine);
        }

        // ---- IMU / status report control (mirrors parseSerialMovementCommand) ----
        if (json.containsKey("imuEnabled")) {
          imuEnabled = json["imuEnabled"].as<bool>();
          imuStreamEnabled = imuEnabled;  // keep in sync
          if (!imuEnabled && selfLeveling) {
            disableSelfLeveling();
          }

          // Forward to C6 so it starts/stops IMU telemetry
          StaticJsonDocument<128> fwd;
          if (imuEnabled) {
            fwd["imuStream"] = true;
            fwd["rateHz"] = 50;
          } else {
            fwd["imuStream"] = false;
          }
          String fwdPayload;
          serializeJson(fwd, fwdPayload);
          sendSerialResponse(fwdPayload);
          Serial.printf("IMU: %s, forwarded imuStream to C6\n",
                        imuEnabled ? "enabled" : "disabled");

          StaticJsonDocument<128> ack;
          ack["status"] = "success";
          ack["imuEnabled"] = imuEnabled;
          ack["imuStream"] = imuEnabled;
          String payload;
          serializeJson(ack, payload);
          if (client) client->text(payload);
        }

        if (json.containsKey("imuStream")) {
          imuStreamEnabled = json["imuStream"].as<bool>();
          StaticJsonDocument<128> ack;
          ack["status"] = "success";
          ack["imuStream"] = imuStreamEnabled;
          String payload;
          serializeJson(ack, payload);
          if (client) client->text(payload);
        }

        // ---- Self-leveling demo mode ----
        if (json.containsKey("selfLeveling")) {
          bool enable = json["selfLeveling"].as<bool>();
          if (enable) {
            // Auto-enable IMU if not already on
            if (!imuEnabled) {
              imuEnabled = true;
              imuStreamEnabled = true;
              StaticJsonDocument<128> fwd;
              fwd["imuStream"] = true;
              fwd["rateHz"] = 50;
              String fwdPayload;
              serializeJson(fwd, fwdPayload);
              sendSerialResponse(fwdPayload);
            }
            selfLeveling = true;
            if (hexapod::Robot) hexapod::Robot->setSelfLeveling(true);
          } else {
            selfLeveling = false;
            if (hexapod::Robot) hexapod::Robot->setSelfLeveling(false);
          }
          StaticJsonDocument<160> ack;
          ack["status"] = "success";
          ack["selfLeveling"] = selfLeveling;
          ack["imuEnabled"] = imuEnabled;   // sync UI when auto-enabled
          String payload;
          serializeJson(ack, payload);
          if (client) client->text(payload);
        }

        if (json.containsKey("statusReport")) {
          statusReportEnabled = json["statusReport"].as<bool>();
          if (statusReportEnabled) lastStatusReportMs = millis();
          if (json.containsKey("intervalMs")) {
            unsigned long interval = json["intervalMs"].as<unsigned long>();
            if (interval < 200) interval = 200;
            if (interval > 60000) interval = 60000;
            statusReportIntervalMs = interval;
          }
          StaticJsonDocument<128> ack;
          ack["status"] = "success";
          ack["statusReport"] = statusReportEnabled;
          String payload;
          serializeJson(ack, payload);
          if (client) client->text(payload);
        }

        if (json.containsKey("imuGains")) {
          JsonObject gains = json["imuGains"];
          float pg = gains["pitch"]  | -1.0f;
          float rg = gains["roll"]   | -1.0f;
          float hg = gains["height"] | -1.0f;
          float yd = gains["yawDamping"] | -1.0f;
          if (pg >= 0.0f && rg >= 0.0f && hg >= 0.0f && yd >= 0.0f) {
            if (hexapod::Robot) hexapod::Robot->setImuGains(pg, rg, hg, yd);
          }
          StaticJsonDocument<192> ack;
          ack["status"] = "success";
          if (client) {
            String payload;
            serializeJson(ack, payload);
            client->text(payload);
          }
        }

        if (json.containsKey("query")) {
          const char* q = json["query"];
          if (strcmp(q, "status") == 0) {
            StaticJsonDocument<192> ack;
            ack["status"] = "success";
            ack["battery"] = getBatteryVoltage();
            if (hexapod::Robot) ack["speed"] = hexapod::Robot->getMovementSpeed();
            ack["c6_connected"] = hexapod::protocol::isC6Connected();
            ack["imu_enabled"] = imuEnabled;
            ack["imu_stream"] = imuStreamEnabled;
            ack["selfLeveling"] = selfLeveling;
            String payload;
            serializeJson(ack, payload);
            if (client) client->text(payload);
          }
        }
      }
      break;
    case WS_EVT_PONG:
    case WS_EVT_ERROR:
      break;
    default:
      break;
  }
}

/* 解析舵机校准数据
*/
CalibrationData parseCalibrationData(const String& jsonString) {
  // {"legIndex": 0, "partIndex": 0, "offset": 0}

  CalibrationData data;

  StaticJsonDocument<200> doc;
  DeserializationError error = deserializeJson(doc, jsonString);

  if (error) {
      Serial.print(F("deserializeJson() failed: "));
      Serial.println(error.f_str());
      return data; // 返回默认数据
  }

  // 赋值给结构体
  data.modeChanged = doc["modeChanged"];
  if (!data.modeChanged) {
    data.legIndex = doc["legIndex"];
    data.partIndex = doc["partIndex"];
    data.offset = doc["offset"];
  } else {
    data.operation = doc["operation"].as<String>();
  }

  return data;
}

// 电池监测任务
void BatteryMonitorTask(void *pvParameters) {
  const uint8_t SAMPLE_SIZE = 10;
  uint16_t adcReadings[SAMPLE_SIZE] = {0};
  uint8_t readIndex = 0;
  uint32_t adcSum = 0;
  uint8_t actualSampleCount = 0;  // 实际采集的样本数量

  while(1) {
    // 采集ADC值并做移动平均滤波
    if (actualSampleCount < SAMPLE_SIZE) {
      // 采样初期，直接累加
      adcReadings[actualSampleCount] = analogRead(BAT_ADC);
      adcSum += adcReadings[actualSampleCount];
      actualSampleCount++;
    } else {
      // 采样数量达到设定值后，使用移动平均
      adcSum -= adcReadings[readIndex];
      adcReadings[readIndex] = analogRead(BAT_ADC);
      adcSum += adcReadings[readIndex];
      readIndex = (readIndex + 1) % SAMPLE_SIZE;
    }

    uint16_t adcAverage = adcSum / actualSampleCount;

    // Update cached battery voltage (in mV) for status reporting
    cachedBatteryVoltage = (float)adcAverage * 3.3f / 4095.0f * (100.0f + 47.0f) / 47.0f * 1000.0f;

    // 打印ADC调试信息
    #ifdef DEBUG_ADC_MONITOR
    // 计算实际电压值 (V)
    float voltage = cachedBatteryVoltage / 1000.0f;
    Serial.printf("ADC Debug - Raw: %d, Average: %d, SampleCount: %d, Voltage: %.2fV, Threshold: %.2fV\n",
                  adcReadings[actualSampleCount < SAMPLE_SIZE ? actualSampleCount - 1 : readIndex == 0 ? SAMPLE_SIZE - 1 : readIndex - 1],
                  adcAverage,
                  actualSampleCount,
                  voltage,
                  LOW_VOLTAGE_THRESHOLD);
    #endif

    const bool isLow = (adcAverage < ADC_THRESHOLD);

    // 低电量锁存：只要检测到一次低电压，就保持为 true，直到重启
    if (isLow) {
      xSemaphoreTake(voltageMutex, portMAX_DELAY);
      if (!lowBatteryLatched) {
        lowBatteryLatched = true;
        lowBatteryHandled = false; // 允许主循环执行一次强制待机/通知

        #ifdef DEBUG_ADC_MONITOR
        Serial.println("WARNING: Low voltage detected! (latched)");
        #endif
      }
      xSemaphoreGive(voltageMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// LED控制任务
void LEDControllerTask(void *pvParameters) {
  bool lastState = false;

  while(1) {
    // 读取电压标志（使用"共享变量+互斥锁"这种FreeRTOS中常见的线程安全通信方式）
    xSemaphoreTake(voltageMutex, portMAX_DELAY);
    bool currentState = lowBatteryLatched;
    xSemaphoreGive(voltageMutex);

    if(currentState) {
      // 低电压时闪烁
      digitalWrite(BAT_LED, !digitalRead(BAT_LED));
      vTaskDelay(pdMS_TO_TICKS(300));
    } else {
      // 正常时常灭
      if (lastState) {
        digitalWrite(BAT_LED, LOW);
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
    lastState = currentState;
  }
}

// 打印欢迎语（用于确认LittleFS文件系统正常工作）
void printWelcomeMessage() {
  File file = LittleFS.open("/text.txt");
  if(!file){
    Serial.println("Failed to open file for reading");
    return;
  }
  
  while(file.available()){
    Serial.write(file.read());
  }
  Serial.println();
  file.close();
}

void clearMovementFlag() {
  if (xSemaphoreTake(flagMutex, portMAX_DELAY) == pdTRUE) {
    flag = 0;
    xSemaphoreGive(flagMutex);
  }
}

static void disableSelfLeveling() {
  if (!selfLeveling) return;
  selfLeveling = false;
  if (hexapod::Robot) hexapod::Robot->setSelfLeveling(false);
  // Notify WebSocket clients that the toggle closed
  StaticJsonDocument<128> doc;
  doc["selfLeveling"] = false;
  String payload;
  serializeJson(doc, payload);
  wsRoverCmd.textAll(payload);
}

static void broadcastModeChange() {
  StaticJsonDocument<128> doc;
  doc["event"] = "modeChange";
  doc["mode"] = (_mode == 1) ? "calibration" : "normal";
  String payload;
  serializeJson(doc, payload);
  wsRoverCmd.textAll(payload);
  sendSerialResponse(payload);
}

static bool isLowBatteryLatched() {
  const bool protectEnabled = devsettings::isLowBatteryProtectionEnabled();
  if (!protectEnabled) {
    return false;
  }
  if (!voltageMutex) {
    return lowBatteryLatched;
  }
  bool value = lowBatteryLatched;
  if (xSemaphoreTake(voltageMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    value = lowBatteryLatched;
    xSemaphoreGive(voltageMutex);
  }
  return value;
}

static void sendLowBatteryErrorToWebSocket(AsyncWebSocketClient *client) {
  StaticJsonDocument<160> ack;
  ack["status"] = "error";
  ack["message"] = kLowBatteryUiMessage;
  String payload;
  serializeJson(ack, payload);
  if (client) {
    client->text(payload);
  }
}

static void sendLowBatteryErrorToSerial() {
  StaticJsonDocument<160> ack;
  ack["status"] = "error";
  ack["message"] = kLowBatteryUiMessage;
  String payload;
  serializeJson(ack, payload);
  sendSerialResponse(payload);
}

static void handleLowBatteryLatchedOnce() {
  bool doHandle = false;
  if (voltageMutex && xSemaphoreTake(voltageMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    if (lowBatteryLatched && !lowBatteryHandled) {
      lowBatteryHandled = true;
      doHandle = true;
    }
    xSemaphoreGive(voltageMutex);
  } else {
    if (lowBatteryLatched && !lowBatteryHandled) {
      lowBatteryHandled = true;
      doHandle = true;
    }
  }

  if (!doHandle) {
    return;
  }

  motion::controller().clear("[Power] low battery, force standby");
  clearMovementFlag();

  StaticJsonDocument<192> doc;
  doc["event"] = "lowBattery";
  doc["message"] = kLowBatteryUiMessage;

  String payload;
  serializeJson(doc, payload);

  // 主动广播给所有 WebSocket 客户端 + 串口，方便 UI 弹窗提示
  wsRoverCmd.textAll(payload);
  sendSerialResponse(payload);

  Serial.println("[Power] Low battery latched: force standby and block commands.");
}

static void handleTiltWarning(const hexapod::ImuData& imu) {
  const bool excessive = (std::abs(imu.roll_deg) > hexapod::config::kImuTiltSafetyDeg ||
                          std::abs(imu.pitch_deg) > hexapod::config::kImuTiltSafetyDeg);

  if (excessive && !tiltWarningActive) {
    tiltWarningActive = true;
    StaticJsonDocument<128> doc;
    doc["event"] = "tiltWarning";
    doc["pitch"] = imu.pitch_deg;
    doc["message"] = "Excessive tilt - stopping";

    String payload;
    serializeJson(doc, payload);

    sendSerialResponse(payload);
    wsRoverCmd.textAll(payload);

    // Force standby and clear movement
    if (xSemaphoreTake(flagMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      flag = 0;
      xSemaphoreGive(flagMutex);
    }
    motion::controller().clear("[IMU] excessive tilt, force standby");

    Serial.printf("[IMU] Tilt warning: roll=%.1f pitch=%.1f\n", imu.roll_deg, imu.pitch_deg);
  } else if (!excessive && tiltWarningActive) {
    tiltWarningActive = false;
    Serial.printf("[IMU] Tilt recovered: roll=%.1f pitch=%.1f\n", imu.roll_deg, imu.pitch_deg);
  }
}

static void handleSequenceComplete(uint32_t sequenceId) {
  StaticJsonDocument<128> doc;
  doc["event"] = "sequenceComplete";
  doc["sequenceId"] = sequenceId;

  String payload;
  serializeJson(doc, payload);

  sendSerialResponse(payload);
  wsRoverCmd.textAll(payload);
  Serial.printf("[MotionController] Sequence %u completed\n", sequenceId);
}

struct ModeNameEntry {
  const char* name;
  hexapod::MovementMode mode;
};

static bool parseMovementModeField(JsonVariantConst value, hexapod::MovementMode& mode) {
  if (value.isNull()) {
    return false;
  }

  if (value.is<int>()) {
    int raw = value.as<int>();
    if (raw >= 0 && raw < hexapod::MOVEMENT_TOTAL) {
      mode = static_cast<hexapod::MovementMode>(raw);
      return true;
    }
    for (int i = 0; i < hexapod::MOVEMENT_TOTAL; ++i) {
      if (raw & (1 << i)) {
        mode = static_cast<hexapod::MovementMode>(i);
        return true;
      }
    }
    return false;
  }

  if (value.is<const char*>()) {
    static constexpr ModeNameEntry kModeNames[] = {
      {"standby", hexapod::MOVEMENT_STANDBY},
      {"forward", hexapod::MOVEMENT_FORWARD},
      {"forwardfast", hexapod::MOVEMENT_FORWARDFAST},
      {"forward_fast", hexapod::MOVEMENT_FORWARDFAST},
      {"backward", hexapod::MOVEMENT_BACKWARD},
      {"turnleft", hexapod::MOVEMENT_TURNLEFT},
      {"turn_left", hexapod::MOVEMENT_TURNLEFT},
      {"turnright", hexapod::MOVEMENT_TURNRIGHT},
      {"turn_right", hexapod::MOVEMENT_TURNRIGHT},
      {"shiftleft", hexapod::MOVEMENT_SHIFTLEFT},
      {"shift_left", hexapod::MOVEMENT_SHIFTLEFT},
      {"shiftright", hexapod::MOVEMENT_SHIFTRIGHT},
      {"shift_right", hexapod::MOVEMENT_SHIFTRIGHT},
      {"climb", hexapod::MOVEMENT_CLIMB},
      {"rotatex", hexapod::MOVEMENT_ROTATEX},
      {"rotate_x", hexapod::MOVEMENT_ROTATEX},
      {"rotatey", hexapod::MOVEMENT_ROTATEY},
      {"rotate_y", hexapod::MOVEMENT_ROTATEY},
      {"rotatez", hexapod::MOVEMENT_ROTATEZ},
      {"rotate_z", hexapod::MOVEMENT_ROTATEZ},
      {"twist", hexapod::MOVEMENT_TWIST},
    };
    String lower = value.as<const char*>();
    lower.toLowerCase();
    for (auto entry : kModeNames) {
      if (lower == entry.name) {
        mode = entry.mode;
        return true;
      }
    }
  }

  return false;
}

static bool parseMovementFlagField(JsonVariantConst value, int16_t& outFlag, hexapod::MovementMode& outMode) {
  if (value.isNull()) {
    return false;
  }

  if (value.is<const char*>()) {
    if (!parseMovementModeField(value, outMode)) {
      return false;
    }
    outFlag = static_cast<int16_t>(1 << outMode);
    return true;
  }

  if (value.is<int>()) {
    int raw = value.as<int>();
    if (raw < 0) {
      return false;
    }
    if (raw == 0) {
      outMode = hexapod::MOVEMENT_STANDBY;
      outFlag = 0;
      return true;
    }
    if ((raw & (raw - 1)) == 0) {
      for (int i = 0; i < hexapod::MOVEMENT_TOTAL; ++i) {
        if (raw == (1 << i)) {
          outMode = static_cast<hexapod::MovementMode>(i);
          outFlag = static_cast<int16_t>(raw);
          return true;
        }
      }
      return false;
    }
    if (raw < hexapod::MOVEMENT_TOTAL) {
      outMode = static_cast<hexapod::MovementMode>(raw);
      outFlag = static_cast<int16_t>(1 << outMode);
      return true;
    }
  }

  return false;
}

static bool setMovementFlagFromJson(JsonVariantConst value, const char* source, String* error, hexapod::MovementMode* outMode) {
  int16_t nextFlag = 0;
  hexapod::MovementMode mode = hexapod::MOVEMENT_STANDBY;
  if (!parseMovementFlagField(value, nextFlag, mode)) {
    if (error) *error = "Invalid movement mode";
    return false;
  }

  if (xSemaphoreTake(flagMutex, pdMS_TO_TICKS(10)) != pdTRUE) {
    if (error) *error = "System busy, command ignored";
    return false;
  }

  if (flag != nextFlag) {
    flag = nextFlag;
    Serial.printf("%s: Receive Movement Command mode=%d flag=%d\n", source, static_cast<int>(mode), nextFlag);
  }
  xSemaphoreGive(flagMutex);

  if (outMode) {
    *outMode = mode;
  }
  return true;
}

static bool buildActionFromJson(JsonVariantConst obj, motion::Action& action, String& error) {
  JsonVariantConst modeField = obj["movementMode"];
  if (modeField.isNull()) {
    modeField = obj["mode"];
  }
  if (!parseMovementModeField(modeField, action.mode)) {
    error = "movementMode missing or invalid";
    return false;
  }

  if (obj.containsKey("speedOverride")) {
    action.speed = obj["speedOverride"].as<float>();
  }

  if (obj.containsKey("durationMs")) {
    error = "durationMs is not supported (use cycles/steps/distance/angle)";
    return false;
  }

  if (obj.containsKey("cycles")) {
    action.unit = motion::Unit::Cycles;
    action.value = obj["cycles"].as<float>();
  } else if (obj.containsKey("steps")) {
    action.unit = motion::Unit::Steps;
    action.value = obj["steps"].as<float>();
  } else if (obj.containsKey("distance")) {
    action.unit = motion::Unit::Distance;
    action.value = obj["distance"].as<float>();
  } else if (obj.containsKey("angle")) {
    action.unit = motion::Unit::Angle;
    action.value = obj["angle"].as<float>();
  } else {
    error = "missing cycles/steps/distance/angle";
    return false;
  }

  if (action.value <= 0.0f) {
    error = "value must be positive";
    return false;
  }
  return true;
}

static bool hasActionParameters(JsonVariantConst json) {
  return json.containsKey("cycles")
      || json.containsKey("steps")
      || json.containsKey("distance")
      || json.containsKey("angle");
}

static AdvancedCommandResult handleAdvancedMotionCommand(JsonVariantConst json) {
  AdvancedCommandResult result;

  if (json.containsKey("stop") && json["stop"].as<bool>()) {
    result.handled = true;
    disableSelfLeveling();
    motion::controller().clear("[Motion] stop command");
    clearMovementFlag();
    result.success = true;
    result.message = "Motion stopped";
    return result;
  }

  if (json.containsKey("clearQueue") && json["clearQueue"].as<bool>()) {
    result.handled = true;
    disableSelfLeveling();
    motion::controller().clear("[Motion] queue cleared");
    result.success = true;
    result.message = "Queue cleared";
    return result;
  }

  if (json.containsKey("sequence")) {
    result.handled = true;
    JsonArrayConst seq = json["sequence"].as<JsonArrayConst>();
    if (seq.isNull() || seq.size() == 0 || seq.size() > 5) {
      result.success = false;
      result.message = "sequence size must be 1-5";
      return result;
    }

    bool append = json["append"] | false;
    uint32_t seqId = json["sequenceId"] | (uint32_t)millis();
    motion::Action actions[5];
    for (size_t i = 0; i < seq.size(); ++i) {
      String err;
      if (!buildActionFromJson(seq[i], actions[i], err)) {
        result.success = false;
        result.message = err;
        return result;
      }
      actions[i].sequenceId = seqId;
      actions[i].sequenceTail = (i == seq.size() - 1);
    }

    if (!append) {
      motion::controller().clear("[Motion] sequence override");
    }

    if (!motion::controller().enqueueSequence(actions, seq.size())) {
      result.success = false;
      result.message = "queue full";
      return result;
    }

    disableSelfLeveling();
    clearMovementFlag();
    result.success = true;
    result.sequenceId = seqId;
    result.message = "sequence accepted";
    return result;
  }

  if (hasActionParameters(json)) {
    result.handled = true;
    motion::Action action;
    String error;
    if (!buildActionFromJson(json, action, error)) {
      result.success = false;
      result.message = error;
      return result;
    }

    if (json.containsKey("sequenceId")) {
      action.sequenceId = json["sequenceId"].as<uint32_t>();
      action.sequenceTail = true;
    }

    bool append = json["append"] | false;
    if (!append) {
      motion::controller().clear("[Motion] single action override");
    }

    if (!motion::controller().enqueue(action)) {
      result.success = false;
      result.message = "queue full";
      return result;
    }

    disableSelfLeveling();
    clearMovementFlag();
    result.success = true;
    result.sequenceId = action.sequenceId;
    result.message = "action accepted";
    return result;
  }

  return result;
}


/* 解析串口运动指令
*/
void parseSerialMovementCommand(const String& jsonString) {
  StaticJsonDocument<512> json;
  DeserializationError err = deserializeJson(json, jsonString);
  
  if (err) {
    Serial.print(F("Serial deserializeJson() failed with code: "));
    Serial.println(err.c_str());
    // 发送错误响应
    sendSerialResponse("{\"status\":\"error\",\"message\":\"Invalid JSON format\"}");
    return;
  }

  // 低电量锁存后：屏蔽所有控制指令（包括运动模式/速度/步态/序列）
  if (isLowBatteryLatched()) {
    motion::controller().clear("[Power] low battery, command ignored");
    clearMovementFlag();
    disableSelfLeveling();
    sendLowBatteryErrorToSerial();
    return;
  }
  
  AdvancedCommandResult adv = handleAdvancedMotionCommand(json.as<JsonVariantConst>());
  if (adv.handled) {
    StaticJsonDocument<192> response;
    response["status"] = adv.success ? "success" : "error";
    response["message"] = adv.message;
    if (adv.sequenceId) {
      response["sequenceId"] = adv.sequenceId;
    }
    String payload;
    serializeJson(response, payload);
    sendSerialResponse(payload);
    return;
  }

  bool hasValidCommand = false;

  // 检查是否包含movementMode字段
  if (json.containsKey("movementMode")) {
    disableSelfLeveling();
    hasValidCommand = true;
    String error;
    hexapod::MovementMode mode;
    if (setMovementFlagFromJson(json["movementMode"], "UART1", &error, &mode)) {
      StaticJsonDocument<128> response;
      response["status"] = "success";
      response["movementMode"] = static_cast<int>(mode);
      response["message"] = "Movement command executed";

      String responseStr;
      serializeJson(response, responseStr);
      sendSerialResponse(responseStr);
    } else {
      StaticJsonDocument<128> response;
      response["status"] = "error";
      response["message"] = error;

      String responseStr;
      serializeJson(response, responseStr);
      sendSerialResponse(responseStr);
    }
  }

  // Handle speed control
  if (json.containsKey("speed")) {
    hasValidCommand = true;
    float speed = json["speed"];
    if (hexapod::Robot) {
      hexapod::Robot->setMovementSpeed(speed);
    }
    Serial.printf("UART1: Speed set to %.2f\n", speed);
    
    StaticJsonDocument<128> response;
    response["status"] = "success";
    response["speed"] = hexapod::Robot ? hexapod::Robot->getMovementSpeed() : 0.0f;
    response["message"] = "Speed updated";
    
    String responseStr;
    serializeJson(response, responseStr);
    sendSerialResponse(responseStr);
  }
  
  // Handle speed level control
  if (json.containsKey("speedLevel")) {
    hasValidCommand = true;
    int level = json["speedLevel"];
    if (level >= hexapod::SPEED_SLOWEST && level <= hexapod::SPEED_FAST) {
      if (hexapod::Robot) {
        hexapod::Robot->setMovementSpeedLevel((hexapod::SpeedLevel)level);
      }
      Serial.printf("UART1: Speed level set to %d\n", level);
      
      StaticJsonDocument<128> response;
      response["status"] = "success";
      response["speedLevel"] = level;
      response["speed"] = hexapod::Robot ? hexapod::Robot->getMovementSpeed() : 0.0f;
      response["message"] = "Speed level updated";
      
      String responseStr;
      serializeJson(response, responseStr);
      sendSerialResponse(responseStr);
    } else {
      sendSerialResponse("{\"status\":\"error\",\"message\":\"Invalid speed level\"}");
    }
  }

  // Handle gait mode control (可选字段，六足实现会忽略)
  if (json.containsKey("gaitMode")) {
    hasValidCommand = true;
    int gaitMode = json["gaitMode"];
    if (hexapod::Robot) {
      hexapod::Robot->setGaitMode(gaitMode);
    }
    Serial.printf("UART1: Gait mode set to %d\n", gaitMode);
  }

  if (json.containsKey("locomotionEngine")) {
    hasValidCommand = true;
    int engine = json["locomotionEngine"];
    // Discrete tables lack IMU compensation — disable self-leveling
    if (engine == 0 && selfLeveling) {
      disableSelfLeveling();
    }
    if (hexapod::Robot) {
      hexapod::Robot->setLocomotionEngine(engine);
    }
    Serial.printf("UART1: Locomotion engine set to %d\n", engine);
  }

  // ---- IMU master switch ----
  if (json.containsKey("imuEnabled")) {
    hasValidCommand = true;
    imuEnabled = json["imuEnabled"].as<bool>();
    imuStreamEnabled = imuEnabled;  // keep in sync
    if (!imuEnabled && selfLeveling) {
      disableSelfLeveling();
    }

    // Forward imuStream to C6 so it starts/stops IMU telemetry
    StaticJsonDocument<128> fwd;
    if (imuEnabled) {
      fwd["imuStream"] = true;
      fwd["rateHz"] = 50;
    } else {
      fwd["imuStream"] = false;
    }
    String fwdPayload;
    serializeJson(fwd, fwdPayload);
    sendSerialResponse(fwdPayload);

    // Send ack back to C6
    StaticJsonDocument<128> resp;
    resp["status"] = "success";
    resp["imuEnabled"] = imuEnabled;
    resp["imuStream"] = imuEnabled;
    String payload;
    serializeJson(resp, payload);
    sendSerialResponse(payload);
    // Also notify via WebSocket if connected
    wsRoverCmd.textAll(payload);
  }

  // ---- IMU / status report control ----
  if (json.containsKey("imuStream")) {
    hasValidCommand = true;
    imuStreamEnabled = json["imuStream"];
    StaticJsonDocument<128> resp;
    resp["status"] = "success";
    resp["imuStream"] = imuStreamEnabled;
    String payload;
    serializeJson(resp, payload);
    sendSerialResponse(payload);
  }

  if (json.containsKey("statusReport")) {
    hasValidCommand = true;
    statusReportEnabled = json["statusReport"];
    if (statusReportEnabled) {
      lastStatusReportMs = millis(); // send first report immediately
    }
    // Respect intervalMs if provided (minimum 200ms, clamp to prevent flooding)
    if (json.containsKey("intervalMs")) {
      unsigned long interval = json["intervalMs"].as<unsigned long>();
      if (interval < 200) interval = 200;
      if (interval > 60000) interval = 60000;
      statusReportIntervalMs = interval;
    }
    StaticJsonDocument<128> resp;
    resp["status"] = "success";
    resp["statusReport"] = statusReportEnabled;
    String payload;
    serializeJson(resp, payload);
    sendSerialResponse(payload);
  }

  if (json.containsKey("imuGains")) {
    hasValidCommand = true;
    JsonObject gains = json["imuGains"];
    float pg = gains["pitch"]  | -1.0f;
    float rg = gains["roll"]   | -1.0f;
    float hg = gains["height"] | -1.0f;
    float yd = gains["yawDamping"] | -1.0f;
    if (pg >= 0.0f && rg >= 0.0f && hg >= 0.0f && yd >= 0.0f) {
      if (hexapod::Robot) {
        hexapod::Robot->setImuGains(pg, rg, hg, yd);
      }
    }
    StaticJsonDocument<192> resp;
    resp["status"] = "success";
    resp["imuGains"] = json["imuGains"];
    String payload;
    serializeJson(resp, payload);
    sendSerialResponse(payload);
  }

  // ---- Query support ----
  if (json.containsKey("query")) {
    hasValidCommand = true;
    const char* q = json["query"];
    if (strcmp(q, "status") == 0) {
      StaticJsonDocument<192> resp;
      resp["status"] = "success";
      resp["battery"] = getBatteryVoltage();
      if (hexapod::Robot) {
        resp["speed"] = hexapod::Robot->getMovementSpeed();
      }
      resp["c6_connected"] = hexapod::protocol::isC6Connected();
      resp["imu_enabled"] = imuEnabled;
      resp["imu_stream"] = imuStreamEnabled;
      resp["selfLeveling"] = selfLeveling;
      String payload;
      serializeJson(resp, payload);
      sendSerialResponse(payload);
    } else {
      sendSerialResponse("{\"status\":\"error\",\"message\":\"Unknown query type\"}");
    }
  }

  if (!hasValidCommand) {
    // 如果不是有效的指令格式，发送错误响应
    sendSerialResponse("{\"status\":\"error\",\"message\":\"No valid command field found\"}");
  }
}

/* 串口指令处理任务 (升级版：双协议分派)
*/
void SerialCommandTask(void *pvParameters) {
  Serial.println("SerialCommandTask started - dual protocol (JSON + Binary) on UART1...");
  hexapod::protocol::FrameParser parser;

  while(1) {
    // 检查UART1是否有可用数据
    while (Serial1.available()) {
      char c = Serial1.read();
      lastSerialDataTime = millis();

      #ifdef DEBUG_FRAME_RECEIVE
      Serial.printf("UART1: char '%c' (0x%02X)\n", (c >= 0x20 && c < 0x7F) ? c : '.', (uint8_t)c);
      #endif

      auto event = parser.feed(static_cast<uint8_t>(c));

      if (event == hexapod::protocol::FrameParser::Event::JSON_COMPLETE) {
        const char* json = parser.jsonData();
        Serial.printf("UART1 JSON frame: [%s]\n", json);

        // Handle legacy test message
        if (strcmp(json, "Hello from NodeMCU!") == 0) {
          Serial.println("Received test message from NodeMCU!");
          sendSerialResponse("{\"status\":\"success\",\"message\":\"Hello back from Hexapod!\"}");
        } else {
          parseSerialMovementCommand(String(json));
        }
      }
      else if (event == hexapod::protocol::FrameParser::Event::BINARY_COMPLETE) {
        handleBinaryPacket(parser.binaryType(), parser.binaryPayload(), parser.binaryPayloadLen());
      }
    }

    // 检查串口数据超时（适用所有非空闲状态：JSON和二进制帧）
    if (!parser.isIdle() && (millis() - lastSerialDataTime) > SERIAL_TIMEOUT) {
      Serial.println("UART1 timeout, resetting parser");
      parser.reset();
    }

    vTaskDelay(pdMS_TO_TICKS(5));  // 5ms polling for lower IMU latency
  }
}

/* 发送串口响应
*/
void sendSerialResponse(const String& message) {
  if (!serialTxMutex) return;
  xSemaphoreTake(serialTxMutex, portMAX_DELAY);
  Serial1.print("$");
  Serial1.print(message);
  Serial1.print("\n");
  xSemaphoreGive(serialTxMutex);

  Serial.printf("Response sent via UART1: $%s\n", message.c_str());
}

/* 测试UART1连接
*/
/* 处理二进制帧 (UART1 双协议)
*/
void handleBinaryPacket(hexapod::protocol::BinaryType type, const uint8_t* payload, size_t len) {
  using namespace hexapod::protocol;

  switch (type) {
  case BinaryType::IMU_TELEMETRY:
  case BinaryType::IMU_RAW:
    if (len >= 28) {
      hexapod::ImuData imu;
      size_t off = 0;
      auto r32 = [&]() -> uint32_t {
        uint32_t v = payload[off] | (static_cast<uint32_t>(payload[off+1]) << 8)
                   | (static_cast<uint32_t>(payload[off+2]) << 16)
                   | (static_cast<uint32_t>(payload[off+3]) << 24);
        off += 4; return v;
      };
      auto rf = [&]() -> float {
        uint32_t u = r32();
        float f;
        memcpy(&f, &u, 4);
        return f;
      };

      imu.timestamp_ms = r32();
      imu.roll_deg     = rf();
      imu.pitch_deg    = rf();
      imu.yaw_rate_dps = rf();
      imu.accel_x_mg   = rf();
      imu.accel_y_mg   = rf();
      imu.accel_z_mg   = rf();

      // Reject corrupted frames: NaN/Inf floats silently bypass all safety
      // checks (NaN > 45° is false) and produce garbage servo commands that
      // can stall or burn out the driver board.
      if (!std::isfinite(imu.roll_deg) || !std::isfinite(imu.pitch_deg) ||
          !std::isfinite(imu.yaw_rate_dps) ||
          !std::isfinite(imu.accel_x_mg) || !std::isfinite(imu.accel_y_mg) ||
          !std::isfinite(imu.accel_z_mg)) {
        break;
      }

      hexapod::g_imuBuffer.write(imu);
    }
    break;

  case BinaryType::HEARTBEAT:
    if (len >= 4) {
      uint32_t ts = payload[0] | (static_cast<uint32_t>(payload[1]) << 8)
                  | (static_cast<uint32_t>(payload[2]) << 16)
                  | (static_cast<uint32_t>(payload[3]) << 24);
      (void)ts;
      heartbeatReceived(millis());
    }
    break;

  case BinaryType::PING:
    if (len >= 5) {
      uint8_t pongBuf[32];
      pongBuf[0] = 0xAA;
      pongBuf[1] = 0x55;
      pongBuf[2] = static_cast<uint8_t>(BinaryType::PONG);
      pongBuf[3] = 5;
      pongBuf[4] = 0;
      memcpy(pongBuf + 5, payload, 5);
      uint16_t crc = crc16(pongBuf + 2, 3 + 5);
      pongBuf[10] = crc & 0xFF;
      pongBuf[11] = (crc >> 8) & 0xFF;
      if (serialTxMutex && xSemaphoreTake(serialTxMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        Serial1.write(pongBuf, 12);
        xSemaphoreGive(serialTxMutex);
      }
    }
    break;

  default:
    // Unknown type, ignore
    break;
  }
}

/* 发送 HEARTBEAT 二进制帧到 C6（每秒，始终开启）
*/
void sendHeartbeat() {
  using namespace hexapod::protocol;

  uint32_t ts = millis();
  uint8_t buf[16];
  buf[0] = FRAME_MARKER_0;
  buf[1] = FRAME_MARKER_1;
  buf[2] = static_cast<uint8_t>(BinaryType::HEARTBEAT);
  buf[3] = 4;          // payload len = 4 (LE)
  buf[4] = 0;
  buf[5] = ts & 0xFF;
  buf[6] = (ts >> 8) & 0xFF;
  buf[7] = (ts >> 16) & 0xFF;
  buf[8] = (ts >> 24) & 0xFF;

  uint16_t crc = crc16(buf + 2, 3 + 4);  // over type(1) + len(2) + payload(4)
  buf[9]  = crc & 0xFF;
  buf[10] = (crc >> 8) & 0xFF;

  if (serialTxMutex && xSemaphoreTake(serialTxMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    Serial1.write(buf, 11);
    xSemaphoreGive(serialTxMutex);
  }
}

/* 发送 STATUS_REPORT 二进制帧到 C6（需 C6 开启 statusReport）
*/
void sendStatusReport() {
  using namespace hexapod::protocol;

  StatusReport report;
  report.timestamp_ms = millis();
  float batteryMv = cachedBatteryVoltage;
  if (batteryMv < 0.0f) batteryMv = 0.0f;
  if (batteryMv > 65535.0f) batteryMv = 65535.0f;
  report.battery_mv = static_cast<uint16_t>(batteryMv + 0.5f);

  report.movement_mode = static_cast<uint8_t>(cachedMovementMode);
  report.speed_percent = 50;
  if (hexapod::Robot) {
    report.speed_percent = static_cast<uint8_t>(hexapod::Robot->getMovementSpeed() * 100.0f);
  }

  report.flags = 0;
  if (isLowBatteryLatched()) {
    report.flags |= 0x01;
  }
  if (hexapod::Robot && hexapod::Robot->getLocomotionEngine() == 1) {
    report.flags |= 0x04;
  }
  if (selfLeveling) {
    report.flags |= 0x08;  // bit3 = selfLeveling active
  }

  report.queue_depth = motion::controller().queueDepth();
  report.loop_time_us = 0;

  uint8_t buf[64];
  size_t frameLen = encodeStatusReport(report, buf, sizeof(buf));
  if (frameLen > 0 && serialTxMutex
      && xSemaphoreTake(serialTxMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    Serial1.write(buf, frameLen);
    xSemaphoreGive(serialTxMutex);
  }
}
