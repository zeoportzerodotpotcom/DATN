#define BLYNK_PRINT Serial
#define BLYNK_FIRMWARE_VERSION "1.3.0"
#define BLYNK_TIMEOUT_MS 6000UL
#define BLYNK_HEARTBEAT 20
#define BLYNK_TEMPLATE_ID ""
#define BLYNK_TEMPLATE_NAME ""
#define BLYNK_AUTH_TOKEN ""
// Optional credentials. Leave blank to use the Wi-Fi setup portal and disable Blynk until configured.
// Enter credentials here only when needed; no separate secrets.h file is required.
#ifndef FARMSYNC_WIFI_SSID_1
#define FARMSYNC_WIFI_SSID_1 " "
#endif
#ifndef FARMSYNC_WIFI_PASSWORD_1
#define FARMSYNC_WIFI_PASSWORD_1 ""
#endif
#ifndef FARMSYNC_WIFI_SSID_2
#define FARMSYNC_WIFI_SSID_2 ""
#endif
#ifndef FARMSYNC_WIFI_PASSWORD_2
#define FARMSYNC_WIFI_PASSWORD_2 ""
#endif
#ifndef FARMSYNC_WIFI_SSID_3
#define FARMSYNC_WIFI_SSID_3 ""
#endif
#ifndef FARMSYNC_WIFI_PASSWORD_3
#define FARMSYNC_WIFI_PASSWORD_3 ""
#endif

#include <Arduino.h>
#include <stdint.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include <BlynkSimpleEsp32_SSL.h>
#include <HTTPClient.h>
#include <Update.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <BH1750.h>
#include <RTClib.h>
#include "esp_task_wdt.h"
#include "esp_idf_version.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include <time.h>
#include <sys/time.h>
#include <math.h>
#include <pgmspace.h>
// ================================================================
// Hardware and timing
// ================================================================
static constexpr uint8_t PIN_I2C_SDA = 0;
static constexpr uint8_t PIN_I2C_SCL = 1;
static constexpr uint8_t PIN_RAIN_ANALOG = 3;
static constexpr uint8_t PIN_RAIN_DIGITAL = 4;
// New hardware additions. GPIO2 is ADC1_CH2; keep the soil module AO below 3.3 V.
static constexpr uint8_t PIN_SOIL_ANALOG = 2;
static constexpr uint8_t PIN_RELAY_PUMP = 5;
static constexpr uint8_t PIN_RELAY_LIGHT = 6;
// Existing button is now SELECT. PREV/NEXT are added for display pages and menu.
static constexpr uint8_t PIN_BUTTON = 10; // SELECT
static constexpr uint8_t PIN_BUTTON_PREV = 7;
static constexpr uint8_t PIN_BUTTON_NEXT = 20; // UART0 RX pin; use USB CDC for Serial
// Most relay modules are active-low. Change to false for active-high relay boards.
static constexpr bool RELAY_ACTIVE_LOW = true;
// Initial soil ADC calibration: measure your own probe and adjust these two values.
static constexpr uint16_t SOIL_ADC_DRY = 3000;
static constexpr uint16_t SOIL_ADC_WET = 1500;
// Default automatic thresholds. The user can change them in the OLED menu;
// the selected values are persisted in ESP32 Preferences.
static constexpr uint16_t DEFAULT_LIGHT_ON_LUX = 100;
static constexpr uint16_t DEFAULT_LIGHT_OFF_LUX = 150;
static constexpr uint16_t MAX_LIGHT_THRESHOLD_LUX = 65000;
static constexpr uint8_t DEFAULT_SOIL_PUMP_ON_PERCENT = 30;
static constexpr uint8_t DEFAULT_SOIL_PUMP_OFF_PERCENT = 45;
uint16_t lightOnLuxThreshold = DEFAULT_LIGHT_ON_LUX;
uint16_t lightOffLuxThreshold = DEFAULT_LIGHT_OFF_LUX;
uint8_t soilPumpOnThresholdPct = DEFAULT_SOIL_PUMP_ON_PERCENT;
uint8_t soilPumpOffThresholdPct = DEFAULT_SOIL_PUMP_OFF_PERCENT;
static constexpr uint8_t OLED_WIDTH = 128;
static constexpr uint8_t OLED_HEIGHT = 64;
static constexpr int8_t OLED_RESET = -1;
static constexpr uint8_t OLED_ADDR = 0x3C;
static constexpr uint8_t BH1750_ADDR = 0x23;
static constexpr uint8_t BMP280_ADDR_1 = 0x76;
static constexpr uint8_t BMP280_ADDR_2 = 0x77;
static constexpr uint32_t WIFI_NO_CONNECTION_AP_MS = 30000UL;
static constexpr uint32_t WIFI_RECONNECT_MS = 7000UL; // Wait between connection attempts
static constexpr uint32_t WIFI_CONNECT_ATTEMPT_TIMEOUT_MS = 15000UL;

static constexpr uint32_t SELECT_LONG_PRESS_MS = 1200UL;
static constexpr uint32_t DEVICE_IP_OVERLAY_MS = 15000UL;

static constexpr uint32_t BLYNK_RECONNECT_MS = 5000UL;
static constexpr uint32_t BLYNK_CONNECT_TIMEOUT_MS = 6000UL;
static constexpr uint32_t SENSOR_INTERVAL_MS = 1000UL;
static constexpr uint32_t DISPLAY_INTERVAL_MS = 250UL;
// Sensor and relay noise rejection.
static constexpr uint8_t ADC_MEDIAN_SAMPLE_COUNT = 9;
static constexpr float ADC_EMA_ALPHA = 0.25F;
static constexpr float ENV_EMA_ALPHA = 0.25F;
static constexpr uint8_t LUX_MEDIAN_WINDOW = 5;
static constexpr uint8_t RAIN_DIGITAL_CONFIRM_SAMPLES = 3;
static constexpr uint8_t AUTO_CONFIRM_SAMPLES = 8;
static constexpr uint32_t AUTO_CONFIRM_MS = 7000UL;
static constexpr uint32_t AUTO_OUTPUT_STARTUP_LOCKOUT_MS = 300000UL;
static constexpr uint32_t AUTO_RELAY_MIN_DWELL_MS = 15000UL;
static constexpr uint32_t SERIAL_DIAGNOSTIC_INTERVAL_MS = 1000UL;
static constexpr uint32_t RTC_SYNC_CHECK_INTERVAL_MS = 60000UL;
static constexpr uint32_t UI_TIMEOUT_MS = 10000UL;
static constexpr uint32_t BUTTON_DEBOUNCE_MS = 80UL;
static constexpr uint32_t BLYNK_FAST_INTERVAL_MS = 5000UL;
static constexpr uint32_t BLYNK_SLOW_INTERVAL_MS = 600000UL;
static constexpr uint32_t OTA_HTTP_TIMEOUT_MS = 15000UL;
static constexpr uint32_t AUTO_REBOOT_MS = 12UL * 60UL * 60UL * 1000UL;
static constexpr uint32_t WDT_TIMEOUT_SECONDS = 35UL;
static constexpr uint32_t MANUAL_DEEP_SLEEP_SECONDS = 300UL;
static constexpr uint64_t MANUAL_DEEP_SLEEP_US =
    (uint64_t)MANUAL_DEEP_SLEEP_SECONDS * 1000000ULL;
static constexpr char AP_SSID[] = "SmartMonitor-Setup";
static constexpr char AP_PASSWORD[] = ""; // Open setup AP
// ================================================================
// Optional default Wi-Fi profiles. Leave blank to use the setup portal.
// Optional Wi-Fi profiles can be entered in the credential definitions at the top of this file.
// ================================================================
struct DefaultWiFiNetwork {
  const char* ssid;
  const char* password;
};
static const DefaultWiFiNetwork DEFAULT_WIFI_NETWORKS[] = {
  {FARMSYNC_WIFI_SSID_1, FARMSYNC_WIFI_PASSWORD_1},
  {FARMSYNC_WIFI_SSID_2, FARMSYNC_WIFI_PASSWORD_2},
  {FARMSYNC_WIFI_SSID_3, FARMSYNC_WIFI_PASSWORD_3}
};
static constexpr uint8_t DEFAULT_WIFI_NETWORK_COUNT =
    sizeof(DEFAULT_WIFI_NETWORKS) / sizeof(DEFAULT_WIFI_NETWORKS[0]);
static constexpr uint8_t MAX_WIFI_CANDIDATES = DEFAULT_WIFI_NETWORK_COUNT + 1;
struct WiFiCandidate {
  String ssid;
  String password;
};
static WiFiCandidate wifiCandidates[MAX_WIFI_CANDIDATES];
static uint8_t wifiCandidateCount = 0;
static uint8_t wifiCandidateIndex = 0;
static bool wifiAttemptInProgress = false;
static uint32_t wifiAttemptStartedMs = 0;
static bool systemClockReady = false;
static bool ntpStarted = false;
static uint32_t lastClockWaitLogMs = 0;
static bool savedWiFiPortalPriority = false;
static constexpr char WIFI_PREF_NAMESPACE[] = "wifi_cfg";
static constexpr char WIFI_PREF_SSID_KEY[] = "ssid";
static constexpr char WIFI_PREF_PASS_KEY[] = "pass";
static constexpr char WIFI_PREF_PORTAL_PRIORITY_KEY[] = "portal_prio";
static constexpr char RESET_PREF_NAMESPACE[] = "reset_ctrl";
static constexpr char RESET_PREF_KEY[] = "pending_sleep";
static constexpr char BLYNK_CONNECTION_EVENT_CODE[] = "blynk_connection_log";
WiFiManager wifiManager;
Preferences wifiPreferences;
Preferences resetPreferences;
String savedWiFiSSID;
String savedWiFiPassword;
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET);
Adafruit_AHTX0 aht20;
Adafruit_BMP280 bmp280;
BH1750 bh1750;
RTC_DS3231 rtc;
Preferences gardenPreferences;
struct SensorData {
  float temperatureC = NAN;
  float humidityPct = NAN;
  float pressureHpa = NAN;
  float altitudeM = NAN;
  float lux = NAN;
  uint16_t rainAnalog = 0;          // Filtered rain AO value
  uint16_t rainAnalogRawMedian = 0; // Median of current ADC burst
  bool rainActive = false;          // Debounced rain DO state
  bool rainDigitalRaw = false;
  uint16_t soilAnalog = 0;          // EMA-filtered soil AO value
  uint16_t soilAnalogRawMedian = 0;
  int16_t soilMoisturePct = -1;
  bool soilAdcValid = false;
  bool luxValid = false;
  bool ahtSampleValid = false;
  bool bmpSampleValid = false;
  float chipTempC = NAN;
};
SensorData sensors;

struct AutoRelayConfirmState {
  bool initialized = false;
  bool candidate = false;
  uint8_t consecutiveSamples = 0;
  uint32_t candidateSinceMs = 0;
  uint32_t lastProcessedSample = 0;
};
static AutoRelayConfirmState pumpAutoConfirm;
static AutoRelayConfirmState lightAutoConfirm;
static float soilAdcEma = NAN;
static float rainAdcEma = NAN;
static float luxEma = NAN;
static float temperatureEma = NAN;
static float humidityEma = NAN;
static float pressureEma = NAN;
static float altitudeEma = NAN;
static bool soilAdcFilterReady = false;
static bool rainAdcFilterReady = false;
static bool luxFilterReady = false;
static bool temperatureFilterReady = false;
static bool humidityFilterReady = false;
static bool pressureFilterReady = false;
static bool altitudeFilterReady = false;
static float luxSamples[LUX_MEDIAN_WINDOW] = {};
static uint8_t luxSampleCount = 0;
static uint8_t luxSampleIndex = 0;
static uint8_t rainDigitalCandidateCount = 0;
static bool rainDigitalCandidate = false;
static uint16_t soilGoodSampleCount = 0;
static uint16_t luxGoodSampleCount = 0;
static uint32_t sensorSampleSequence = 0;
static uint32_t pumpLastSwitchMs = 0;
static uint32_t lightLastSwitchMs = 0;
static uint32_t lastAutoGuardLogMs = 0;
static uint32_t lastSensorWarningLogMs = 0;
static uint32_t lastRelayDiagLogMs = 0;

static bool deviceIpOverlayActive = false;
static uint32_t deviceIpOverlayUntilMs = 0;
bool oledOk = false;
bool ahtOk = false;
bool bmpOk = false;
bool bh1750Ok = false;
bool rtcOk = false;
// True only if the RTC retained a valid clock or has been synchronized from NTP.
bool rtcTimeValid = false;
bool rtcNtpSyncDone = false;
uint32_t lastRtcNtpSyncMs = 0;
bool modeChordAtBoot = false;
bool oledEnabled = true;
bool configPortalActive = false;
bool blynkConfigured = false;
bool fastBlynkMode = false;
bool wifiCredentialsAreSaved = false;
bool wifiEverConnected = false;
bool wifiOfflineTimerActive = false;
bool blynkEverConnected = false;
bool blynkOfflineTimerActive = false;
bool blynkDisconnectPending = false;
bool blynkConnectionLogPending = false;
bool otaRequested = false;
bool otaInProgress = false;
bool loopTaskWatchdogSubscribed = false;
uint32_t wifiOfflineSinceMs = 0;
uint32_t lastWiFiReconnectMs = 0;
uint32_t lastBlynkReconnectMs = 0;
uint32_t blynkOfflineSinceMs = 0;
uint32_t blynkDisconnectMillis = 0;
uint32_t blynkDisconnectUptimeMs = 0;
uint32_t blynkDisconnectEpoch = 0;
uint32_t nextBlynkSendMs = 0;
uint32_t bootMillis = 0;
uint32_t lastDisplayMs = 0;
uint32_t lastUserInteractionMs = 0;
String blynkConnectionLogMessage;
String otaURL;
enum DisplayState : uint8_t {
  DISPLAY_DASHBOARD = 0,
  DISPLAY_AIR = 1,          // AHT20: temperature + relative humidity
  DISPLAY_ENVIRONMENT = 2, // BH1750 + BMP280: lux, pressure, altitude
  DISPLAY_RAIN_SOIL = 3,    // Rain AO/DO + soil ADC/percentage
  DISPLAY_NETWORK = 4,     // Wi-Fi + Blynk + IP + RSSI
  DISPLAY_SYSTEM = 5       // Chip temperature + RTC + uptime + firmware
};
DisplayState displayState = DISPLAY_DASHBOARD;
enum OperatingMode : uint8_t {
  MODE_AUTO_SENSOR = 0,
  MODE_AUTO_SCHEDULE = 1,
  MODE_MANUAL = 2
};
static const char* modeName(uint8_t modeValue);
static void setOperatingMode(uint8_t newModeValue, bool syncCloud = true);
static void setPumpRelay(bool on, bool syncCloud = true, const char* reason = "CONTROL");
static void setLightRelay(bool on, bool syncCloud = true, const char* reason = "CONTROL");
static uint16_t readMedianAdc(uint8_t pin);
static bool confirmAutoRelayRequest(AutoRelayConfirmState& state, bool target,
                                    bool current, bool valid, uint32_t lastSwitchMs);
static void resetAutoRelayConfirmations();
static void monitorRelayOutputPins();
static void syncRTCFromNTPIfNeeded(bool forceSync = false);
static bool seedSystemClockFromRTC();
static void startNTP();
enum UiState : uint8_t {
  UI_NORMAL = 0,
  UI_MENU = 1,
  UI_MODE_PICK = 2,
  UI_EDIT_TIME = 3,
  UI_EDIT_THRESHOLD = 4,
  UI_MANUAL_CONTROL = 5 // OLED-local control page; independent of Blynk commands
};
struct TimeOfDay {
  uint8_t hour;
  uint8_t minute;
};
struct GardenSchedule {
  TimeOfDay lightOn  = {18, 0};
  TimeOfDay lightOff = {6, 0};
  // Same ON/OFF time means disabled until the user sets a pump schedule.
  TimeOfDay pumpOn   = {0, 0};
  TimeOfDay pumpOff  = {0, 0};
};
struct ButtonDebounce {
  bool rawState = HIGH;
  bool stableState = HIGH;
  uint32_t changedAtMs = 0;
  uint32_t pressedAtMs = 0;
  bool longActionTriggered = false;
};
static constexpr uint8_t BUTTON_SELECT_INDEX = 0;
static constexpr uint8_t BUTTON_PREV_INDEX = 1;
static constexpr uint8_t BUTTON_NEXT_INDEX = 2;
static constexpr uint8_t BUTTON_COUNT = 3;
static const uint8_t BUTTON_PINS[BUTTON_COUNT] = {
  PIN_BUTTON, PIN_BUTTON_PREV, PIN_BUTTON_NEXT
};
ButtonDebounce buttonStates[BUTTON_COUNT];
static uint32_t buttonStartupGuardUntilMs = 0;
static uint32_t lastBlynkNavigationCommandMs[BUTTON_COUNT] = {0, 0, 0};
OperatingMode activeMode = MODE_MANUAL; // Safe first boot: outputs stay OFF until a mode is selected.
OperatingMode lastAutomaticMode = MODE_AUTO_SENSOR;
GardenSchedule gardenSchedule;
UiState uiState = UI_NORMAL;
uint8_t menuIndex = 0;
uint8_t modePickIndex = 0;
uint8_t manualControlSelection = 0; // 0=light, 1=pump, 2=exit
uint8_t editingMenuItem = 1;
uint8_t editingField = 0; // 0=hour, 1=minute
TimeOfDay editTime = {0, 0};
uint8_t editingThresholdItem = 7;
int32_t editThresholdValue = 0;
static constexpr uint8_t MENU_ITEM_COUNT = 12;
bool pumpRelayOn = false;
bool lightRelayOn = false;
// ================================================================
// OLED 12x12 monochrome bitmap icons (stored in Flash / PROGMEM)
// ================================================================
static const uint8_t icon_settings[24] PROGMEM = {
  0x00,0x40, 0x04,0x22, 0x02,0x24, 0x01,0x68,
  0x00,0x90, 0x09,0x6C, 0x07,0x6B, 0x00,0x90,
  0x01,0x68, 0x02,0x44, 0x04,0x22, 0x00,0x20
};
static const uint8_t icon_light[24] PROGMEM = {
  0x00,0x60, 0x00,0x90, 0x01,0x08, 0x01,0x08,
  0x01,0x08, 0x01,0x08, 0x00,0x90, 0x00,0x60,
  0x00,0xF0, 0x00,0xF0, 0x00,0x60, 0x00,0x00
};
static const uint8_t icon_water[24] PROGMEM = {
  0x00,0x20, 0x00,0x60, 0x00,0x90, 0x00,0x90,
  0x01,0x08, 0x02,0x04, 0x02,0xF4, 0x05,0x02,
  0x05,0x02, 0x02,0x02, 0x02,0x04, 0x01,0xF8
};
static const uint8_t icon_clock[24] PROGMEM = {
  0x00,0x00, 0x00,0xF0, 0x01,0x28, 0x02,0x24,
  0x04,0x22, 0x04,0x22, 0x04,0x32, 0x04,0x0E,
  0x02,0x04, 0x01,0x08, 0x00,0xF0, 0x00,0x00
};
static const uint8_t icon_sensor[24] PROGMEM = {
  0x00,0x90, 0x00,0x90, 0x03,0xFC, 0x02,0x04,
  0x0E,0x07, 0x02,0x44, 0x02,0x24, 0x0E,0x07,
  0x02,0x04, 0x03,0xFC, 0x00,0x90, 0x00,0x90
};


// PlatformIO/C++ forward declarations (replaces Arduino IDE auto-prototypes).
static void feedWatchdog();
static String formatUptime(uint32_t uptimeMs);
static uint32_t getCurrentLocalEpoch();
static String formatLocalDateTime(uint32_t epoch);
static void startWiFiOfflineTimer();
static void clearWiFiOfflineTimer();
static void startBlynkOfflineTimer();
static void clearBlynkOfflineTimer();
static void recordBlynkDisconnect();
static void prepareBlynkConnectionLog();
static void sendPendingBlynkConnectionLog();
static void enterManualDeepSleepIfRequested();
static void scanI2CBus();
static void showBootMessage(const char* line1, const char* line2);
static void showAPPortalScreen();
static void drawClock();
static void drawThermometerIcon(int16_t x, int16_t y);
static void drawDropletIcon(int16_t x, int16_t y);
static void drawSmallCloudIcon(int16_t x, int16_t y, bool rain);
static void drawDateCompact();
static void drawPageHeader(const char* title, uint8_t pageNumber);
static void drawDashboardPage();
static void drawSensorAirPage();
static void drawEnvironmentPage();
static void drawRainSoilPage();
static void drawNetworkPage();
static void drawSystemPage();
static void drawOTAProgress(int percent, const char* stateText);
static const char* menuItemName(uint8_t item);
static uint8_t getScheduleHour(uint8_t item);
static uint8_t getScheduleMinute(uint8_t item);
static void setScheduleTime(uint8_t item, uint8_t hour, uint8_t minute);
static int32_t getThresholdValue(uint8_t item);
static int32_t clampThresholdEdit(uint8_t item, int32_t value);
static void applyThresholdEdit(uint8_t item, int32_t value);
static const uint8_t* menuItemIcon(uint8_t item);
static void drawMenuUI();
static void drawManualControlUI();
static void drawDeviceIpOverlay();
static void drawCurrentUI();
static void setOledEnabled(bool enabled);
static float readInternalChipTemperature();
static void readSensors();
static void advanceDisplayState();
static void retreatDisplayState();
static uint8_t relayOffLevel();
static uint8_t relayOnLevel();
static void saveGardenConfig();
static void loadGardenConfig();
static void syncBlynkControls();
static bool getCurrentHourMinute(uint8_t& hour, uint8_t& minute);
static bool scheduleIsActive(uint16_t nowMinutes, uint8_t onHour, uint8_t onMinute, uint8_t offHour, uint8_t offMinute);
static void serviceActuatorControl();
static void activateMenuSelection();
static void showDeviceIpOverlay();
static void handleButtonPress(uint8_t buttonIndex);
static void handleButton();
static bool isUsableWiFiSSID(const String& ssid);
static void addWiFiCandidate(const String& ssid, const String& password);
static void rebuildWiFiCandidateList();
static void selectWiFiCandidateBySSID(const String& ssid);
static bool saveWiFiCredentialsToNVS(const String& ssid, const String& password, bool portalPriority);
static bool loadWiFiCredentialsFromNVS();
static void onWiFiManagerAPStart(WiFiManager* manager);
static void onWiFiManagerSave();
static void configureWiFiManager();
static void startProvisioningPortal();
static void onWiFiConnected();
static bool startNextWiFiAttempt();
static void startInitialWiFiAttempt();
static void serviceWiFiProvisioning();
static void serviceNTP();
static bool serviceSystemClockForTLS();
static void sendSensorDataToBlynk();
static void serviceBlynk();
static bool suspendLoopTaskWatchdogForOTA(bool& restoreAfterOTA);
static void restoreLoopTaskWatchdog(bool restoreAfterOTA);
static bool performBlynkAirOTA(const String& url);
static void serviceOTA();
static void logGardenStatus();
static void setupWatchdog();

// ================================================================
// General helpers
// ================================================================
static void feedWatchdog() {
  if (loopTaskWatchdogSubscribed) esp_task_wdt_reset();
}
static String formatUptime(uint32_t uptimeMs) {
  uint32_t s = uptimeMs / 1000UL;
  const uint32_t days = s / 86400UL;
  s %= 86400UL;
  const uint32_t hours = s / 3600UL;
  s %= 3600UL;
  const uint32_t minutes = s / 60UL;
  const uint32_t seconds = s % 60UL;
  char buffer[40];
  if (days > 0) {
    snprintf(buffer, sizeof(buffer), "%lud %02luh %02lum %02lus",
      (unsigned long)days, (unsigned long)hours,
      (unsigned long)minutes, (unsigned long)seconds);
  } else if (hours > 0) {
    snprintf(buffer, sizeof(buffer), "%luh %02lum %02lus",
      (unsigned long)hours, (unsigned long)minutes,
      (unsigned long)seconds);
  } else if (minutes > 0) {
    snprintf(buffer, sizeof(buffer), "%lum %02lus",
      (unsigned long)minutes, (unsigned long)seconds);
  } else {
    snprintf(buffer, sizeof(buffer), "%lus", (unsigned long)seconds);
  }
  return String(buffer);
}
static uint32_t getCurrentLocalEpoch() {
  const time_t now = time(nullptr);
  return now >= 1700000000 ? (uint32_t)now : 0UL;
}
static String formatLocalDateTime(uint32_t epoch) {
  if (epoch == 0) return "--/--/---- --:--:--";
  const time_t rawTime = (time_t)epoch;
  struct tm timeInfo;
  if (localtime_r(&rawTime, &timeInfo) == nullptr) return "--/--/---- --:--:--";
  char buffer[24];
  snprintf(buffer, sizeof(buffer), "%02d/%02d/%04d %02d:%02d:%02d",
    timeInfo.tm_mday, timeInfo.tm_mon + 1, timeInfo.tm_year + 1900,
    timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
  return String(buffer);
}
static void startWiFiOfflineTimer() {
  if (wifiOfflineTimerActive) return;
  wifiOfflineSinceMs = millis();
  wifiOfflineTimerActive = true;
  Serial.println(F("WiFi offline timer started."));
}
static void clearWiFiOfflineTimer() {
  wifiOfflineTimerActive = false;
  wifiOfflineSinceMs = 0;
}
static void startBlynkOfflineTimer() {
  if (blynkOfflineTimerActive) return;
  blynkOfflineSinceMs = millis();
  blynkOfflineTimerActive = true;
  Serial.println(F("Blynk offline timer started."));
}
static void clearBlynkOfflineTimer() {
  blynkOfflineTimerActive = false;
  blynkOfflineSinceMs = 0;
}
static void recordBlynkDisconnect() {
  if (!blynkEverConnected || blynkDisconnectPending) return;
  blynkDisconnectPending = true;
  blynkDisconnectMillis = millis();
  blynkDisconnectUptimeMs = blynkDisconnectMillis - bootMillis;
  blynkDisconnectEpoch = getCurrentLocalEpoch();
  Serial.println(F("Blynk disconnect recorded."));
  Serial.print(F("Disconnect time: "));
  Serial.println(formatLocalDateTime(blynkDisconnectEpoch));
  Serial.print(F("Disconnect uptime: "));
  Serial.println(formatUptime(blynkDisconnectUptimeMs));
}
static void prepareBlynkConnectionLog() {
  const uint32_t now = millis();
  const uint32_t uptime = now - bootMillis;
  const uint32_t epoch = getCurrentLocalEpoch();
  if (blynkDisconnectPending) {
    blynkConnectionLogMessage =
      "DISCONNECTED: " + formatLocalDateTime(blynkDisconnectEpoch) +
      " | uptime " + formatUptime(blynkDisconnectUptimeMs) +
      "\nRECONNECTED: " + formatLocalDateTime(epoch) +
      " | uptime " + formatUptime(uptime) +
      " | offline " + formatUptime(now - blynkDisconnectMillis);
    blynkDisconnectPending = false;
  } else {
    blynkConnectionLogMessage =
      "CONNECTED: " + formatLocalDateTime(epoch) +
      " | uptime " + formatUptime(uptime);
  }
  blynkConnectionLogPending = true;
}
static void sendPendingBlynkConnectionLog() {
  if (!blynkConnectionLogPending || !Blynk.connected()) return;
  Blynk.logEvent(BLYNK_CONNECTION_EVENT_CODE, blynkConnectionLogMessage);
  Serial.println(F("Blynk connection log sent."));
  Serial.println(blynkConnectionLogMessage);
  blynkConnectionLogMessage = "";
  blynkConnectionLogPending = false;
}
static void enterManualDeepSleepIfRequested() {
  Preferences prefs;
  if (!prefs.begin(RESET_PREF_NAMESPACE, false)) return;
  const bool pending = prefs.getBool(RESET_PREF_KEY, false);
  if (pending) prefs.putBool(RESET_PREF_KEY, false);
  prefs.end();
  if (!pending) return;
  Serial.println(F("Manual sleep request found in NVS. Device will sleep for 300 seconds."));
  if (oledOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("MANUAL SLEEP"));
    display.println();
    display.println(F("Sleeping for 5 min"));
    display.println(F("Then auto wake"));
    display.display();
  }
  delay(1200);
  esp_sleep_enable_timer_wakeup(MANUAL_DEEP_SLEEP_US);
  esp_deep_sleep_start();
}
// ================================================================
// OLED rendering
// ================================================================
static void scanI2CBus() {
  const uint8_t addresses[] = {0x3C, 0x38, 0x23, 0x76, 0x77, 0x68};
  Serial.println(F("I2C device scan:"));
  for (uint8_t i = 0; i < sizeof(addresses); ++i) {
    Wire.beginTransmission(addresses[i]);
    const uint8_t error = Wire.endTransmission();
    Serial.print(F("  0x"));
    if (addresses[i] < 16) Serial.print('0');
    Serial.print(addresses[i], HEX);
    Serial.println(error == 0 ? F(" FOUND") : F(" not found"));
  }
}
static void showBootMessage(const char* line1, const char* line2 = nullptr) {
  if (!oledOk || !oledEnabled) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("Smart Environmental"));
  display.setCursor(0, 16);
  display.println(line1);
  if (line2) {
    display.setCursor(0, 30);
    display.println(line2);
  }
  display.display();
}
static void showAPPortalScreen() {
  if (!oledOk || !oledEnabled) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("WiFi SETUP MODE"));
  display.setCursor(0, 14);
  display.print(F("SSID: "));
  display.println(AP_SSID);
  display.setCursor(0, 28);
  display.print(F("IP: "));
  display.println(WiFi.softAPIP());
  display.setCursor(0, 42);
  display.println(F("Open browser / captive"));
  display.setCursor(0, 54);
  display.println(F("No AP password"));
  display.display();
}
static void drawClock() {
  // Once the DS3231 clock is known to be valid, it is the primary time source.
  // This keeps the display and schedule working even while Wi-Fi is offline.
  if (rtcOk && rtcTimeValid) {
    const DateTime now = rtc.now();
    char clockText[9];
    snprintf(clockText, sizeof(clockText), "%02u:%02u:%02u",
             (unsigned)now.hour(), (unsigned)now.minute(), (unsigned)now.second());
    display.print(clockText);
  } else {
    // Use the ESP32 SNTP-synchronized system clock until the RTC is valid.
    const time_t epoch = time(nullptr);
    if (epoch >= 1700000000) {
      struct tm localTime;
      if (localtime_r(&epoch, &localTime) != nullptr) {
        char clockText[9];
        snprintf(clockText, sizeof(clockText), "%02d:%02d:%02d",
                 localTime.tm_hour, localTime.tm_min, localTime.tm_sec);
        display.print(clockText);
      } else {
        display.print(F("--:--:--"));
      }
    } else {
      display.print(F("--:--:--"));
    }
  }
}
static void drawThermometerIcon(int16_t x, int16_t y) {
  display.drawRoundRect(x + 3, y, 5, 9, 2, SSD1306_WHITE);
  display.drawLine(x + 5, y + 3, x + 5, y + 9, SSD1306_WHITE);
  display.fillCircle(x + 5, y + 10, 3, SSD1306_WHITE);
}
static void drawDropletIcon(int16_t x, int16_t y) {
  display.drawLine(x + 5, y, x + 1, y + 6, SSD1306_WHITE);
  display.drawLine(x + 5, y, x + 9, y + 6, SSD1306_WHITE);
  display.drawLine(x + 1, y + 6, x + 2, y + 8, SSD1306_WHITE);
  display.drawLine(x + 2, y + 8, x + 5, y + 9, SSD1306_WHITE);
  display.drawLine(x + 5, y + 9, x + 8, y + 8, SSD1306_WHITE);
  display.drawLine(x + 8, y + 8, x + 9, y + 6, SSD1306_WHITE);
}
static void drawSmallCloudIcon(int16_t x, int16_t y, bool rain) {
  display.drawCircle(x + 3, y + 5, 2, SSD1306_WHITE);
  display.drawCircle(x + 6, y + 3, 3, SSD1306_WHITE);
  display.drawCircle(x + 9, y + 5, 2, SSD1306_WHITE);
  display.drawLine(x + 2, y + 6, x + 10, y + 6, SSD1306_WHITE);
  if (rain) {
    display.drawLine(x + 4, y + 7, x + 3, y + 9, SSD1306_WHITE);
    display.drawLine(x + 8, y + 7, x + 7, y + 9, SSD1306_WHITE);
  }
}
static void drawDateCompact() {
  if (rtcOk && rtcTimeValid) {
    const DateTime now = rtc.now();
    char dateText[12];
    snprintf(dateText, sizeof(dateText), "%02u/%02u/%02u",
             (unsigned)now.day(), (unsigned)now.month(),
             (unsigned)(now.year() % 100));
    display.print(dateText);
  } else {
    display.print(F("--/--/--"));
  }
}
static void drawPageHeader(const char* title, uint8_t pageNumber) {
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(title);
  display.setCursor(104, 0);
  display.print(pageNumber);
  display.print(F("/6"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
}
static void drawDashboardPage() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  // Clock and date occupy separate rows so both remain readable on 128x64.
  display.setCursor(1, 0);
  drawClock();
  display.setCursor(104, 0);
  display.print(F("1/6"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(2, 13);
  display.print(F("DATE: "));
  drawDateCompact();
  display.drawLine(0, 25, 127, 25, SSD1306_WHITE);
  display.drawBitmap(2, 29, icon_sensor, 12, 12, SSD1306_WHITE);
  display.setCursor(18, 31);
  display.print(F("MODE: "));
  if (activeMode == MODE_MANUAL) display.print(F("THU CONG"));
  else if (activeMode == MODE_AUTO_SCHEDULE) display.print(F("AUTO GIO"));
  else display.print(F("AUTO CB"));
  display.drawLine(0, 45, 127, 45, SSD1306_WHITE);
  display.drawRect(1, 48, 61, 15, SSD1306_WHITE);
  display.drawBitmap(4, 49, icon_light, 12, 12, SSD1306_WHITE);
  display.setCursor(18, 52);
  display.print(lightRelayOn ? F("DEN ON") : F("DEN OFF"));
  display.drawRect(66, 48, 61, 15, SSD1306_WHITE);
  display.drawBitmap(69, 49, icon_water, 12, 12, SSD1306_WHITE);
  display.setCursor(83, 52);
  display.print(pumpRelayOn ? F("BOM ON") : F("BOM OFF"));
  display.display();
}
static void drawSensorAirPage() {
  display.clearDisplay();
  drawPageHeader("KHONG KHI", 2);
  drawThermometerIcon(3, 16);
  display.setTextSize(1);
  display.setCursor(18, 18);
  display.print(F("NHIET DO"));
  display.setTextSize(2);
  display.setCursor(66, 15);
  if (!ahtOk || isnan(sensors.temperatureC)) display.print(F("--.-C"));
  else {
    display.print(sensors.temperatureC, 1);
    display.print(F("C"));
  }
  display.drawLine(0, 34, 127, 34, SSD1306_WHITE);
  drawDropletIcon(3, 43);
  display.setTextSize(1);
  display.setCursor(18, 46);
  display.print(F("DO AM KK"));
  display.setTextSize(2);
  display.setCursor(78, 42);
  if (!ahtOk || isnan(sensors.humidityPct)) display.print(F("--%"));
  else {
    display.print(sensors.humidityPct, 0);
    display.print('%');
  }
  display.display();
}
static void drawEnvironmentPage() {
  display.clearDisplay();
  drawPageHeader("MOI TRUONG", 3);
  display.drawBitmap(2, 13, icon_sensor, 12, 12, SSD1306_WHITE);
  display.setCursor(18, 16);
  display.print(F("LUX"));
  display.setCursor(55, 16);
  if (!bh1750Ok || isnan(sensors.lux)) display.print(F("-- lx"));
  else {
    display.print((uint32_t)(sensors.lux + 0.5F));
    display.print(F(" lx"));
  }
  display.drawLine(0, 29, 127, 29, SSD1306_WHITE);
  display.drawBitmap(2, 33, icon_sensor, 12, 12, SSD1306_WHITE);
  display.setCursor(18, 36);
  display.print(F("AP SUAT"));
  display.setCursor(75, 36);
  if (!bmpOk || isnan(sensors.pressureHpa)) display.print(F("---- hPa"));
  else {
    display.print((int)lroundf(sensors.pressureHpa));
    display.print(F(" hPa"));
  }
  display.drawLine(0, 49, 127, 49, SSD1306_WHITE);
  display.setCursor(2, 53);
  display.print(F("DO CAO: "));
  if (!bmpOk || isnan(sensors.altitudeM)) display.print(F("-- m"));
  else {
    display.print(sensors.altitudeM, 1);
    display.print(F(" m"));
  }
  display.display();
}
static void drawRainSoilPage() {
  display.clearDisplay();
  drawPageHeader("MUA / DAT", 4);
  drawSmallCloudIcon(2, 13, sensors.rainActive);
  display.setCursor(18, 16);
  display.print(F("MUA: "));
  display.print(sensors.rainActive ? F("CO MUA") : F("KHONG"));
  display.setCursor(18, 27);
  display.print(F("RAIN ADC: "));
  display.print(sensors.rainAnalog);
  display.drawLine(0, 39, 127, 39, SSD1306_WHITE);
  display.drawBitmap(2, 43, icon_water, 12, 12, SSD1306_WHITE);
  display.setCursor(18, 43);
  display.print(F("DAT: "));
  if (sensors.soilMoisturePct < 0) display.print(F("--%"));
  else {
    display.print(sensors.soilMoisturePct);
    display.print('%');
  }
  display.setCursor(18, 54);
  display.print(F("SOIL ADC: "));
  display.print(sensors.soilAnalog);
  display.display();
}
static void drawNetworkPage() {
  display.clearDisplay();
  drawPageHeader("NETWORK", 5);
  const bool wifiConnected = WiFi.status() == WL_CONNECTED;
  display.setCursor(1, 13);
  display.print(F("WIFI: "));
  display.print(wifiConnected ? F("CONNECTED") : F("OFFLINE"));
  display.setCursor(1, 24);
  display.print(F("SSID: "));
  if (wifiConnected) {
    String ssid = WiFi.SSID();
    if (ssid.length() > 14) ssid = ssid.substring(0, 14);
    display.print(ssid);
  } else display.print(F("--"));
  display.setCursor(1, 35);
  display.print(F("IP: "));
  if (wifiConnected) display.print(WiFi.localIP());
  else if (configPortalActive) display.print(WiFi.softAPIP());
  else display.print(F("--"));
  display.setCursor(1, 46);
  display.print(F("RSSI: "));
  if (wifiConnected) {
    display.print(WiFi.RSSI());
    display.print(F(" dBm"));
  } else display.print(F("--"));
  display.setCursor(1, 57);
  display.print(F("BLYNK: "));
  display.print(Blynk.connected() ? F("ONLINE") : F("OFFLINE"));
  display.display();
}
static void drawSystemPage() {
  display.clearDisplay();
  drawPageHeader("HE THONG", 6);
  display.setCursor(1, 13);
  display.print(F("FW: "));
  display.print(BLYNK_FIRMWARE_VERSION);
  display.setCursor(1, 25);
  display.print(F("CHIP: "));
  if (isnan(sensors.chipTempC)) display.print(F("--.- C"));
  else {
    display.print(sensors.chipTempC, 1);
    display.print(F(" C"));
  }
  display.setCursor(1, 37);
  display.print(F("RTC: "));
  if (!rtcOk) display.print(F("NOT FOUND"));
  else display.print(rtcTimeValid ? F("OK") : F("WAIT NTP"));
  display.setCursor(1, 49);
  display.print(F("UP: "));
  display.print(formatUptime(millis() - bootMillis));
  display.display();
}
static void drawOTAProgress(int percent, const char* stateText) {
  if (!oledOk || !oledEnabled) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("Updating Firmware..."));
  display.setCursor(0, 15);
  display.println(stateText);
  display.drawRect(4, 30, 120, 12, SSD1306_WHITE);
  int barWidth = (percent * 116) / 100;
  if (barWidth > 116) barWidth = 116;
  if (barWidth > 0) display.fillRect(6, 32, barWidth, 8, SSD1306_WHITE);
  display.setCursor(49, 49);
  display.print(percent);
  display.print('%');
  display.display();
}
static const char* modeName(uint8_t modeValue) {
  switch ((OperatingMode)modeValue) {
    case MODE_AUTO_SENSOR: return "AUTO CAM BIEN";
    case MODE_AUTO_SCHEDULE: return "AUTO THEO GIO";
    case MODE_MANUAL: return "THU CONG";
    default: return "KHONG RO";
  }
}
static const char* menuItemName(uint8_t item) {
  switch (item) {
    case 0: return "CHON CHE DO";
    case 1: return "DEN BAT";
    case 2: return "DEN TAT";
    case 3: return "BOM BAT";
    case 4: return "BOM TAT";
    case 5: return "DIEU KHIEN TAY";
    case 6: return "XEM CAM BIEN";
    case 7: return "LUX DEN BAT";
    case 8: return "LUX DEN TAT";
    case 9: return "DAT BOM BAT";
    case 10: return "DAT BOM TAT";
    default: return "THOAT MENU";
  }
}
static uint8_t getScheduleHour(uint8_t item) {
  switch (item) {
    case 1: return gardenSchedule.lightOn.hour;
    case 2: return gardenSchedule.lightOff.hour;
    case 3: return gardenSchedule.pumpOn.hour;
    default: return gardenSchedule.pumpOff.hour;
  }
}
static uint8_t getScheduleMinute(uint8_t item) {
  switch (item) {
    case 1: return gardenSchedule.lightOn.minute;
    case 2: return gardenSchedule.lightOff.minute;
    case 3: return gardenSchedule.pumpOn.minute;
    default: return gardenSchedule.pumpOff.minute;
  }
}
static void setScheduleTime(uint8_t item, uint8_t hour, uint8_t minute) {
  switch (item) {
    case 1:
      gardenSchedule.lightOn.hour = hour;
      gardenSchedule.lightOn.minute = minute;
      break;
    case 2:
      gardenSchedule.lightOff.hour = hour;
      gardenSchedule.lightOff.minute = minute;
      break;
    case 3:
      gardenSchedule.pumpOn.hour = hour;
      gardenSchedule.pumpOn.minute = minute;
      break;
    default:
      gardenSchedule.pumpOff.hour = hour;
      gardenSchedule.pumpOff.minute = minute;
      break;
  }
}
static int32_t getThresholdValue(uint8_t item) {
  switch (item) {
    case 7: return lightOnLuxThreshold;
    case 8: return lightOffLuxThreshold;
    case 9: return soilPumpOnThresholdPct;
    case 10: return soilPumpOffThresholdPct;
    default: return 0;
  }
}
static int32_t clampThresholdEdit(uint8_t item, int32_t value) {
  int32_t low = 0;
  int32_t high = 100;
  if (item == 7) {
    high = (int32_t)lightOffLuxThreshold - 10;
    if (high < 0) high = 0;
    if (value < low) value = low;
    if (value > high) value = high;
  } else if (item == 8) {
    low = (int32_t)lightOnLuxThreshold + 10;
    high = MAX_LIGHT_THRESHOLD_LUX;
    if (value < low) value = low;
    if (value > high) value = high;
  } else if (item == 9) {
    high = (int32_t)soilPumpOffThresholdPct - 1;
    if (high < 0) high = 0;
    if (value < low) value = low;
    if (value > high) value = high;
  } else if (item == 10) {
    low = (int32_t)soilPumpOnThresholdPct + 1;
    high = 100;
    if (value < low) value = low;
    if (value > high) value = high;
  }
  return value;
}
static void applyThresholdEdit(uint8_t item, int32_t value) {
  value = clampThresholdEdit(item, value);
  switch (item) {
    case 7: lightOnLuxThreshold = (uint16_t)value; break;
    case 8: lightOffLuxThreshold = (uint16_t)value; break;
    case 9: soilPumpOnThresholdPct = (uint8_t)value; break;
    case 10: soilPumpOffThresholdPct = (uint8_t)value; break;
  }
}
static const uint8_t* menuItemIcon(uint8_t item) {
  switch (item) {
    case 0: return icon_sensor;
    case 1: case 2: case 3: case 4: return icon_clock;
    case 5: return icon_settings;
    case 6: case 7: case 8: return icon_sensor;
    case 9: case 10: return icon_water;
    default: return icon_settings;
  }
}
static void drawMenuUI() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  if (uiState == UI_MENU) {
    display.setCursor(1, 1);
    display.print(F("CAI DAT"));
    display.setCursor(92, 1);
    if (menuIndex + 1 < 10) display.print('0');
    display.print(menuIndex + 1);
    display.print(F("/12"));
    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
    uint8_t first = (menuIndex == 0) ? 0 : (uint8_t)(menuIndex - 1);
    if (first > MENU_ITEM_COUNT - 3) first = MENU_ITEM_COUNT - 3;
    for (uint8_t row = 0; row < 3; ++row) {
      const uint8_t item = first + row;
      const int16_t y = 13 + row * 17;
      const bool selected = item == menuIndex;
      if (selected) display.fillRect(0, y - 1, 128, 15, SSD1306_WHITE);
      const uint16_t color = selected ? SSD1306_BLACK : SSD1306_WHITE;
      display.drawBitmap(3, y, menuItemIcon(item), 12, 12, color);
      display.setTextColor(color);
      display.setCursor(19, y + 3);
      display.print(menuItemName(item));
      display.setCursor(91, y + 3);
      if (item >= 1 && item <= 4) {
        char hhmm[6];
        snprintf(hhmm, sizeof(hhmm), "%02u:%02u",
                 (unsigned)getScheduleHour(item), (unsigned)getScheduleMinute(item));
        display.print(hhmm);
      } else if (item == 7 || item == 8) {
        display.print(item == 7 ? lightOnLuxThreshold : lightOffLuxThreshold);
        display.print(F("lx"));
      } else if (item == 9 || item == 10) {
        display.print(item == 9 ? soilPumpOnThresholdPct : soilPumpOffThresholdPct);
        display.print('%');
      }
      display.setTextColor(SSD1306_WHITE);
    }
    display.display();
    return;
  }
  if (uiState == UI_MODE_PICK) {
    display.setCursor(1, 1);
    display.print(F("CHON CHE DO"));
    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
    const char* choices[] = {"AUTO CAM BIEN", "AUTO THEO GIO", "THU CONG"};
    for (uint8_t i = 0; i < 3; ++i) {
      const int16_t y = 14 + i * 14;
      const bool selected = i == modePickIndex;
      if (selected) display.fillRect(1, y - 1, 126, 13, SSD1306_WHITE);
      const uint16_t color = selected ? SSD1306_BLACK : SSD1306_WHITE;
      display.setTextColor(color);
      display.setCursor(7, y + 2);
      display.print(selected ? '>' : ' ');
      display.setCursor(20, y + 2);
      display.print(choices[i]);
    }
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(1, 57);
    display.print(F("PREV/NEXT  OK=SAVE"));
    display.display();
    return;
  }
  if (uiState == UI_EDIT_TIME) {
    display.setCursor(1, 1);
    display.print(F("EDIT: "));
    display.print(menuItemName(editingMenuItem));
    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
    display.setCursor(4, 16);
    display.print(F("GIO BAT/TAT"));
    char hhmm[6];
    snprintf(hhmm, sizeof(hhmm), "%02u:%02u",
             (unsigned)editTime.hour, (unsigned)editTime.minute);
    display.setTextSize(2);
    display.setCursor(28, 29);
    display.print(hhmm);
    display.setTextSize(1);
    if (editingField == 0) display.drawRect(25, 27, 27, 21, SSD1306_WHITE);
    else display.drawRect(62, 27, 27, 21, SSD1306_WHITE);
    display.setCursor(1, 55);
    display.print(editingField == 0 ? F("PREV/NEXT: GIO") : F("PREV/NEXT: PHUT"));
    display.setCursor(108, 55);
    display.print(F("OK"));
    display.display();
    return;
  }
  if (uiState == UI_EDIT_THRESHOLD) {
    const bool isLux = editingThresholdItem == 7 || editingThresholdItem == 8;
    const int32_t maxValue = isLux ? 1000 : 100;
    int32_t barValue = editThresholdValue;
    if (barValue < 0) barValue = 0;
    if (barValue > maxValue) barValue = maxValue;
    display.setCursor(1, 1);
    display.print(F("EDIT NGUONG"));
    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
    display.setCursor(2, 14);
    display.print(menuItemName(editingThresholdItem));
    display.setTextSize(2);
    display.setCursor(26, 25);
    display.print((long)editThresholdValue);
    display.setTextSize(1);
    display.print(isLux ? F(" lx") : F(" %"));
    display.drawRect(4, 46, 120, 8, SSD1306_WHITE);
    const int16_t fillWidth = (int16_t)((barValue * 116L) / maxValue);
    if (fillWidth > 0) display.fillRect(6, 48, fillWidth, 4, SSD1306_WHITE);
    display.setCursor(1, 57);
    display.print(F("PREV/NEXT DOI OK LUU"));
    display.display();
  }
}
static void drawManualControlUI() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(1, 1);
  display.print(F("DIEU KHIEN TAY"));
  display.setCursor(91, 1);
  display.print(F("LOCAL"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  const char* labels[] = {"DEN", "MAY BOM", "THOAT"};
  const uint8_t* icons[] = {icon_light, icon_water, icon_settings};
  for (uint8_t i = 0; i < 3; ++i) {
    const int16_t y = 13 + i * 14;
    const bool selected = i == manualControlSelection;
    if (selected) display.fillRect(0, y - 1, 128, 13, SSD1306_WHITE);
    const uint16_t color = selected ? SSD1306_BLACK : SSD1306_WHITE;
    display.drawBitmap(3, y, icons[i], 12, 12, color);
    display.setTextColor(color);
    display.setCursor(20, y + 2);
    display.print(labels[i]);
    display.setCursor(91, y + 2);
    if (i == 0) display.print(lightRelayOn ? F("ON") : F("OFF"));
    else if (i == 1) display.print(pumpRelayOn ? F("ON") : F("OFF"));
    else display.print(F("BACK"));
  }
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(1, 57);
  display.print(F("PREV/NEXT CHON  OK"));
  display.display();
}
static void drawDeviceIpOverlay() {
  if (!oledOk || !oledEnabled) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("FARMSYNC - ESP32 IP"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(0, 17);
  if (WiFi.status() == WL_CONNECTED) {
    display.println(F("IP ADDRESS:"));
    display.setCursor(0, 29);
    display.setTextSize(1);
    display.println(WiFi.localIP());
  } else {
    display.println(F("WIFI NOT CONNECTED"));
    display.setCursor(0, 31);
    display.println(F("Check WiFi status"));
  }
  const uint32_t remainingMs = (int32_t)(deviceIpOverlayUntilMs - millis()) > 0
      ? (uint32_t)(deviceIpOverlayUntilMs - millis()) : 0;
  display.setCursor(0, 56);
  display.print(F("Hide in "));
  display.print((remainingMs + 999UL) / 1000UL);
  display.print(F("s"));
  display.display();
}

static void drawCurrentUI() {
  if (!oledOk || !oledEnabled) return;
  if (deviceIpOverlayActive) {
    if ((int32_t)(millis() - deviceIpOverlayUntilMs) >= 0) {
      deviceIpOverlayActive = false;
    } else {
      drawDeviceIpOverlay();
      return;
    }
  }
  if (uiState == UI_MANUAL_CONTROL) {
    drawManualControlUI();
    return;
  }
  if (uiState != UI_NORMAL) {
    drawMenuUI();
    return;
  }
  switch (displayState) {
    case DISPLAY_DASHBOARD: drawDashboardPage(); break;
    case DISPLAY_AIR: drawSensorAirPage(); break;
    case DISPLAY_ENVIRONMENT: drawEnvironmentPage(); break;
    case DISPLAY_RAIN_SOIL: drawRainSoilPage(); break;
    case DISPLAY_NETWORK: drawNetworkPage(); break;
    case DISPLAY_SYSTEM: drawSystemPage(); break;
  }
}
static void setOledEnabled(bool enabled) {
  oledEnabled = enabled;
  if (!oledOk) return;
  if (oledEnabled) {
    display.ssd1306_command(SSD1306_DISPLAYON);
    lastDisplayMs = 0;
    drawCurrentUI();
  } else {
    display.clearDisplay();
    display.display();
    display.ssd1306_command(SSD1306_DISPLAYOFF);
  }
}
// ================================================================
// Sensors and local button
// ================================================================
static float readInternalChipTemperature() {
  return temperatureRead();
}
static uint16_t readMedianAdc(uint8_t pin) {
  uint16_t samples[ADC_MEDIAN_SAMPLE_COUNT];
  (void)analogRead(pin); // Discard the first conversion after channel switching.
  for (uint8_t i = 0; i < ADC_MEDIAN_SAMPLE_COUNT; ++i) {
    samples[i] = (uint16_t)analogRead(pin);
    delayMicroseconds(250);
  }
  for (uint8_t i = 1; i < ADC_MEDIAN_SAMPLE_COUNT; ++i) {
    const uint16_t value = samples[i];
    int j = (int)i - 1;
    while (j >= 0 && samples[j] > value) {
      samples[j + 1] = samples[j];
      --j;
    }
    samples[j + 1] = value;
  }
  return samples[ADC_MEDIAN_SAMPLE_COUNT / 2U];
}

static float medianLuxWindow() {
  float values[LUX_MEDIAN_WINDOW];
  for (uint8_t i = 0; i < luxSampleCount; ++i) values[i] = luxSamples[i];
  for (uint8_t i = 1; i < luxSampleCount; ++i) {
    const float value = values[i];
    int j = (int)i - 1;
    while (j >= 0 && values[j] > value) {
      values[j + 1] = values[j];
      --j;
    }
    values[j + 1] = value;
  }
  if (luxSampleCount == 0) return NAN;
  return values[luxSampleCount / 2U];
}

static float updateEma(float previous, float sample, bool& ready, float alpha) {
  if (!ready || !isfinite(previous)) {
    ready = true;
    return sample;
  }
  return previous + alpha * (sample - previous);
}

static void readSensors() {
  ++sensorSampleSequence;

  // Analog channels use a 9-point median burst followed by a slow EMA.
  sensors.rainAnalogRawMedian = readMedianAdc(PIN_RAIN_ANALOG);
  sensors.soilAnalogRawMedian = readMedianAdc(PIN_SOIL_ANALOG);

  rainAdcEma = updateEma(rainAdcEma, (float)sensors.rainAnalogRawMedian,
                         rainAdcFilterReady, ADC_EMA_ALPHA);
  sensors.rainAnalog = (uint16_t)lroundf(rainAdcEma);

  // Reject floating/open-circuit ADC extremes instead of converting them into
  // a false 0% or 100% soil reading that could operate the pump.
  const bool soilRawInRange = sensors.soilAnalogRawMedian >= 50U &&
                              sensors.soilAnalogRawMedian <= 4045U;
  sensors.soilAdcValid = soilRawInRange;
  if (soilRawInRange) {
    soilAdcEma = updateEma(soilAdcEma, (float)sensors.soilAnalogRawMedian,
                           soilAdcFilterReady, ADC_EMA_ALPHA);
    sensors.soilAnalog = (uint16_t)lroundf(soilAdcEma);
    if (soilGoodSampleCount < 65535U) ++soilGoodSampleCount;
    if (SOIL_ADC_WET != SOIL_ADC_DRY) {
      const float pct = ((soilAdcEma - (float)SOIL_ADC_DRY) * 100.0F) /
                        ((float)SOIL_ADC_WET - (float)SOIL_ADC_DRY);
      int soilPct = (int)lroundf(pct);
      if (soilPct < 0) soilPct = 0;
      if (soilPct > 100) soilPct = 100;
      sensors.soilMoisturePct = (int16_t)soilPct;
    } else {
      sensors.soilMoisturePct = -1;
      sensors.soilAdcValid = false;
    }
  } else {
    soilGoodSampleCount = 0;
    sensors.soilMoisturePct = -1;
  }

  // Debounce the digital rain output: it must agree for 3 sensor cycles.
  sensors.rainDigitalRaw = digitalRead(PIN_RAIN_DIGITAL) == LOW;
  if (sensors.rainDigitalRaw == rainDigitalCandidate) {
    if (rainDigitalCandidateCount < RAIN_DIGITAL_CONFIRM_SAMPLES) {
      ++rainDigitalCandidateCount;
    }
  } else {
    rainDigitalCandidate = sensors.rainDigitalRaw;
    rainDigitalCandidateCount = 1;
  }
  if (rainDigitalCandidateCount >= RAIN_DIGITAL_CONFIRM_SAMPLES) {
    sensors.rainActive = rainDigitalCandidate;
  }

  if (ahtOk) {
    sensors_event_t humidityEvent;
    sensors_event_t temperatureEvent;
    aht20.getEvent(&humidityEvent, &temperatureEvent);
    const float t = temperatureEvent.temperature;
    const float h = humidityEvent.relative_humidity;
    sensors.ahtSampleValid = isfinite(t) && isfinite(h) &&
                             t >= -40.0F && t <= 85.0F &&
                             h >= 0.0F && h <= 100.0F;
    if (sensors.ahtSampleValid) {
      temperatureEma = updateEma(temperatureEma, t, temperatureFilterReady, ENV_EMA_ALPHA);
      humidityEma = updateEma(humidityEma, h, humidityFilterReady, ENV_EMA_ALPHA);
      sensors.temperatureC = temperatureEma;
      sensors.humidityPct = humidityEma;
    }
  } else {
    sensors.ahtSampleValid = false;
  }

  if (bmpOk) {
    const float pressure = bmp280.readPressure() / 100.0F;
    const float altitude = bmp280.readAltitude(1013.25F);
    sensors.bmpSampleValid = isfinite(pressure) && isfinite(altitude) &&
                             pressure >= 300.0F && pressure <= 1100.0F &&
                             altitude >= -1000.0F && altitude <= 10000.0F;
    if (sensors.bmpSampleValid) {
      pressureEma = updateEma(pressureEma, pressure, pressureFilterReady, ENV_EMA_ALPHA);
      altitudeEma = updateEma(altitudeEma, altitude, altitudeFilterReady, ENV_EMA_ALPHA);
      sensors.pressureHpa = pressureEma;
      sensors.altitudeM = altitudeEma;
    }
  } else {
    sensors.bmpSampleValid = false;
  }

  if (bh1750Ok) {
    const float value = bh1750.readLightLevel();
    if (isfinite(value) && value >= 0.0F && value <= 100000.0F) {
      luxSamples[luxSampleIndex] = value;
      luxSampleIndex = (uint8_t)((luxSampleIndex + 1U) % LUX_MEDIAN_WINDOW);
      if (luxSampleCount < LUX_MEDIAN_WINDOW) ++luxSampleCount;
      const float medianLux = medianLuxWindow();
      luxEma = updateEma(luxEma, medianLux, luxFilterReady, ENV_EMA_ALPHA);
      sensors.lux = luxEma;
      sensors.luxValid = luxSampleCount >= 3U;
      if (luxGoodSampleCount < 65535U) ++luxGoodSampleCount;
    } else {
      sensors.luxValid = false;
    }
  } else {
    sensors.luxValid = false;
  }

  sensors.chipTempC = readInternalChipTemperature();

  // Keep diagnostics meaningful when a sensor disappears or returns invalid data.
  if (!sensors.soilAdcValid || (bh1750Ok && !sensors.luxValid) ||
      (ahtOk && !sensors.ahtSampleValid) || (bmpOk && !sensors.bmpSampleValid)) {
    const uint32_t now = millis();
    if ((uint32_t)(now - lastSensorWarningLogMs) >= 10000UL) {
      lastSensorWarningLogMs = now;
      Serial.printf("[SENSOR-WARN] soilADC=%s raw=%u, lux=%s, AHT=%s, BMP=%s\n",
                    sensors.soilAdcValid ? "OK" : "INVALID",
                    sensors.soilAnalogRawMedian,
                    sensors.luxValid ? "OK" : "INVALID",
                    sensors.ahtSampleValid ? "OK" : (ahtOk ? "INVALID" : "NOT_FOUND"),
                    sensors.bmpSampleValid ? "OK" : (bmpOk ? "INVALID" : "NOT_FOUND"));
    }
  }
}

static void advanceDisplayState() {
  displayState = static_cast<DisplayState>((static_cast<uint8_t>(displayState) + 1U) % 6U);
  lastUserInteractionMs = millis();
}
static void retreatDisplayState() {
  displayState = static_cast<DisplayState>((static_cast<uint8_t>(displayState) + 5U) % 6U);
  lastUserInteractionMs = millis();
}
static uint8_t relayOffLevel() {
  return RELAY_ACTIVE_LOW ? HIGH : LOW;
}
static uint8_t relayOnLevel() {
  return RELAY_ACTIVE_LOW ? LOW : HIGH;
}
static void setPumpRelay(bool on, bool syncCloud, const char* reason) {
  if (pumpRelayOn == on) return;
  const bool oldState = pumpRelayOn;
  pumpRelayOn = on;
  digitalWrite(PIN_RELAY_PUMP, on ? relayOnLevel() : relayOffLevel());
  pumpLastSwitchMs = millis();
  const String uptimeText = formatUptime(millis() - bootMillis);
  Serial.printf("[RELAY] PUMP %s -> %s | GPIO%u level=%s(%u) | source=%s | uptime=%s\n",
                oldState ? "ON" : "OFF", on ? "ON" : "OFF",
                PIN_RELAY_PUMP, on ? "ACTIVE" : "INACTIVE",
                on ? relayOnLevel() : relayOffLevel(),
                reason ? reason : "UNKNOWN", uptimeText.c_str());
  if (syncCloud && Blynk.connected()) {
    Blynk.virtualWrite(V16, on ? 1 : 0);
    Blynk.virtualWrite(V20, on ? 1 : 0);
  }
}
static void setLightRelay(bool on, bool syncCloud, const char* reason) {
  if (lightRelayOn == on) return;
  const bool oldState = lightRelayOn;
  lightRelayOn = on;
  digitalWrite(PIN_RELAY_LIGHT, on ? relayOnLevel() : relayOffLevel());
  lightLastSwitchMs = millis();
  const String uptimeText = formatUptime(millis() - bootMillis);
  Serial.printf("[RELAY] LIGHT %s -> %s | GPIO%u level=%s(%u) | source=%s | uptime=%s\n",
                oldState ? "ON" : "OFF", on ? "ON" : "OFF",
                PIN_RELAY_LIGHT, on ? "ACTIVE" : "INACTIVE",
                on ? relayOnLevel() : relayOffLevel(),
                reason ? reason : "UNKNOWN", uptimeText.c_str());
  if (syncCloud && Blynk.connected()) {
    Blynk.virtualWrite(V13, on ? 1 : 0);
    Blynk.virtualWrite(V17, on ? 1 : 0);
  }
}

static void resetAutoRelayConfirmations() {
  pumpAutoConfirm = AutoRelayConfirmState{};
  lightAutoConfirm = AutoRelayConfirmState{};
}

static bool confirmAutoRelayRequest(AutoRelayConfirmState& state, bool target,
                                    bool current, bool valid, uint32_t lastSwitchMs) {
  if (!valid || target == current) {
    state.initialized = false;
    state.consecutiveSamples = 0;
    return false;
  }

  // Count only fresh sensor snapshots, never the fast main-loop iterations.
  if (state.lastProcessedSample == sensorSampleSequence) return false;
  state.lastProcessedSample = sensorSampleSequence;

  const uint32_t now = millis();
  if (!state.initialized || state.candidate != target) {
    state.initialized = true;
    state.candidate = target;
    state.consecutiveSamples = 1;
    state.candidateSinceMs = now;
    return false;
  }

  if (state.consecutiveSamples < AUTO_CONFIRM_SAMPLES) {
    ++state.consecutiveSamples;
  }
  if (state.consecutiveSamples < AUTO_CONFIRM_SAMPLES) return false;
  if ((uint32_t)(now - state.candidateSinceMs) < AUTO_CONFIRM_MS) return false;
  if ((uint32_t)(now - lastSwitchMs) < AUTO_RELAY_MIN_DWELL_MS) return false;
  return true;
}

static void monitorRelayOutputPins() {
  static uint32_t lastCheckMs = 0;
  static uint8_t pumpMismatchCount = 0;
  static uint8_t lightMismatchCount = 0;
  static bool pumpFaultReported = false;
  static bool lightFaultReported = false;

  const uint32_t now = millis();
  if ((uint32_t)(now - lastCheckMs) < 5UL) return;
  lastCheckMs = now;

  const bool pumpMismatch = digitalRead(PIN_RELAY_PUMP) !=
      (pumpRelayOn ? relayOnLevel() : relayOffLevel());
  const bool lightMismatch = digitalRead(PIN_RELAY_LIGHT) !=
      (lightRelayOn ? relayOnLevel() : relayOffLevel());

  if (pumpMismatch) {
    if (pumpMismatchCount < 3U) ++pumpMismatchCount;
    if (pumpMismatchCount >= 3U && !pumpFaultReported) {
      pumpFaultReported = true;
      Serial.printf("[GPIO-FAULT] PUMP output readback mismatch on GPIO%u; commanded=%u read=%u\n",
                    PIN_RELAY_PUMP,
                    pumpRelayOn ? relayOnLevel() : relayOffLevel(),
                    digitalRead(PIN_RELAY_PUMP));
    }
  } else {
    pumpMismatchCount = 0;
    if (pumpFaultReported) {
      pumpFaultReported = false;
      Serial.println(F("[GPIO-RECOVERED] PUMP relay output level returned to commanded state."));
    }
  }

  if (lightMismatch) {
    if (lightMismatchCount < 3U) ++lightMismatchCount;
    if (lightMismatchCount >= 3U && !lightFaultReported) {
      lightFaultReported = true;
      Serial.printf("[GPIO-FAULT] LIGHT output readback mismatch on GPIO%u; commanded=%u read=%u\n",
                    PIN_RELAY_LIGHT,
                    lightRelayOn ? relayOnLevel() : relayOffLevel(),
                    digitalRead(PIN_RELAY_LIGHT));
    }
  } else {
    lightMismatchCount = 0;
    if (lightFaultReported) {
      lightFaultReported = false;
      Serial.println(F("[GPIO-RECOVERED] LIGHT relay output level returned to commanded state."));
    }
  }
}

static void saveGardenConfig() {
  if (!gardenPreferences.begin("garden_cfg", false)) {
    Serial.println(F("Garden settings could not open Preferences."));
    return;
  }
  gardenPreferences.putUChar("mode", (uint8_t)activeMode);
  gardenPreferences.putUChar("autoMode", (uint8_t)lastAutomaticMode);
  gardenPreferences.putUChar("lightOnH", gardenSchedule.lightOn.hour);
  gardenPreferences.putUChar("lightOnM", gardenSchedule.lightOn.minute);
  gardenPreferences.putUChar("lightOffH", gardenSchedule.lightOff.hour);
  gardenPreferences.putUChar("lightOffM", gardenSchedule.lightOff.minute);
  gardenPreferences.putUChar("pumpOnH", gardenSchedule.pumpOn.hour);
  gardenPreferences.putUChar("pumpOnM", gardenSchedule.pumpOn.minute);
  gardenPreferences.putUChar("pumpOffH", gardenSchedule.pumpOff.hour);
  gardenPreferences.putUChar("pumpOffM", gardenSchedule.pumpOff.minute);
  gardenPreferences.putUShort("lightOnLux", lightOnLuxThreshold);
  gardenPreferences.putUShort("lightOffLux", lightOffLuxThreshold);
  gardenPreferences.putUChar("soilOnPct", soilPumpOnThresholdPct);
  gardenPreferences.putUChar("soilOffPct", soilPumpOffThresholdPct);
  gardenPreferences.end();
}
static void loadGardenConfig() {
  if (!gardenPreferences.begin("garden_cfg", true)) {
    Serial.println(F("No saved garden settings; using defaults."));
    return;
  }
  const uint8_t savedMode = gardenPreferences.getUChar("mode", (uint8_t)MODE_MANUAL);
  const uint8_t savedAuto = gardenPreferences.getUChar("autoMode", (uint8_t)MODE_AUTO_SENSOR);

  // Safety policy: every reboot starts in MANUAL with both outputs OFF.
  // The previous operating mode is intentionally not restored, because an old
  // AUTO mode could switch the pump/light ON before the user checks the system.
  activeMode = MODE_MANUAL;
  if (savedAuto <= (uint8_t)MODE_AUTO_SCHEDULE) {
    lastAutomaticMode = (OperatingMode)savedAuto;
  }
  (void)savedMode;
  gardenSchedule.lightOn.hour = min((uint8_t)23, gardenPreferences.getUChar("lightOnH", 18));
  gardenSchedule.lightOn.minute = min((uint8_t)59, gardenPreferences.getUChar("lightOnM", 0));
  gardenSchedule.lightOff.hour = min((uint8_t)23, gardenPreferences.getUChar("lightOffH", 6));
  gardenSchedule.lightOff.minute = min((uint8_t)59, gardenPreferences.getUChar("lightOffM", 0));
  gardenSchedule.pumpOn.hour = min((uint8_t)23, gardenPreferences.getUChar("pumpOnH", 0));
  gardenSchedule.pumpOn.minute = min((uint8_t)59, gardenPreferences.getUChar("pumpOnM", 0));
  gardenSchedule.pumpOff.hour = min((uint8_t)23, gardenPreferences.getUChar("pumpOffH", 0));
  gardenSchedule.pumpOff.minute = min((uint8_t)59, gardenPreferences.getUChar("pumpOffM", 0));
  const uint16_t savedLightOnLux = gardenPreferences.getUShort("lightOnLux", DEFAULT_LIGHT_ON_LUX);
  const uint16_t savedLightOffLux = gardenPreferences.getUShort("lightOffLux", DEFAULT_LIGHT_OFF_LUX);
  const uint8_t savedSoilOnPct = gardenPreferences.getUChar("soilOnPct", DEFAULT_SOIL_PUMP_ON_PERCENT);
  const uint8_t savedSoilOffPct = gardenPreferences.getUChar("soilOffPct", DEFAULT_SOIL_PUMP_OFF_PERCENT);
  if ((uint32_t)savedLightOnLux + 10UL <= savedLightOffLux &&
      savedLightOffLux <= MAX_LIGHT_THRESHOLD_LUX) {
    lightOnLuxThreshold = savedLightOnLux;
    lightOffLuxThreshold = savedLightOffLux;
  } else {
    lightOnLuxThreshold = DEFAULT_LIGHT_ON_LUX;
    lightOffLuxThreshold = DEFAULT_LIGHT_OFF_LUX;
  }
  if (savedSoilOnPct < savedSoilOffPct && savedSoilOffPct <= 100) {
    soilPumpOnThresholdPct = savedSoilOnPct;
    soilPumpOffThresholdPct = savedSoilOffPct;
  } else {
    soilPumpOnThresholdPct = DEFAULT_SOIL_PUMP_ON_PERCENT;
    soilPumpOffThresholdPct = DEFAULT_SOIL_PUMP_OFF_PERCENT;
  }
  gardenPreferences.end();
  Serial.print(F("Thresholds: light ON <= "));
  Serial.print(lightOnLuxThreshold);
  Serial.print(F(" lx, light OFF >= "));
  Serial.print(lightOffLuxThreshold);
  Serial.print(F(" lx, soil pump ON <= "));
  Serial.print(soilPumpOnThresholdPct);
  Serial.print(F("%, OFF >= "));
  Serial.print(soilPumpOffThresholdPct);
  Serial.println('%');
  Serial.print(F("Saved mode value (not restored at boot): "));
  Serial.println(savedMode);
  Serial.print(F("Startup mode forced to: "));
  Serial.println(modeName(activeMode));
  Serial.print(F("Last automatic mode available for user selection: "));
  Serial.println(modeName(lastAutomaticMode));
}
static void syncBlynkControls() {
  if (!Blynk.connected()) return;
  Blynk.virtualWrite(V11, activeMode == MODE_MANUAL ? 0 : 1);
  Blynk.virtualWrite(V12, activeMode == MODE_MANUAL ? 1 : 0);
  Blynk.virtualWrite(V13, lightRelayOn ? 1 : 0);
  Blynk.virtualWrite(V16, pumpRelayOn ? 1 : 0);
  Blynk.virtualWrite(V17, lightRelayOn ? 1 : 0);
  Blynk.virtualWrite(V18, (int)activeMode);
  Blynk.virtualWrite(V20, pumpRelayOn ? 1 : 0);
}
static void setOperatingMode(uint8_t newModeValue, bool syncCloud) {
  if (newModeValue > (uint8_t)MODE_MANUAL) return;
  const OperatingMode newMode = (OperatingMode)newModeValue;
  if (newMode == activeMode) {
    if (syncCloud) syncBlynkControls();
    return;
  }
  const OperatingMode oldMode = activeMode;
  if ((newMode == MODE_MANUAL && activeMode != MODE_MANUAL) ||
      (newMode != MODE_MANUAL && activeMode == MODE_MANUAL)) {
    // Clear stale outputs when crossing the manual/automatic boundary.
    setPumpRelay(false, syncCloud, "MODE_CHANGE_SAFE_OFF");
    setLightRelay(false, syncCloud, "MODE_CHANGE_SAFE_OFF");
  }
  resetAutoRelayConfirmations();
  activeMode = newMode;
  if (newMode != MODE_MANUAL) lastAutomaticMode = newMode;
  saveGardenConfig();
  const String uptimeText = formatUptime(millis() - bootMillis);
  Serial.printf("[MODE] %s -> %s | source=USER_OR_BLYNK | uptime=%s\n",
                modeName(oldMode), modeName(activeMode), uptimeText.c_str());
  if (syncCloud) syncBlynkControls();
}
static bool getCurrentHourMinute(uint8_t& hour, uint8_t& minute) {
  if (rtcOk && rtcTimeValid) {
    const DateTime now = rtc.now();
    hour = now.hour();
    minute = now.minute();
    return true;
  }
  const time_t epoch = time(nullptr);
  if (epoch >= 1700000000) {
    struct tm localTime;
    if (localtime_r(&epoch, &localTime) == nullptr) return false;
    hour = (uint8_t)localTime.tm_hour;
    minute = (uint8_t)localTime.tm_min;
    return true;
  }
  return false;
}
static bool scheduleIsActive(uint16_t nowMinutes, uint8_t onHour, uint8_t onMinute,
                             uint8_t offHour, uint8_t offMinute) {
  const uint16_t onMinutes = (uint16_t)onHour * 60U + onMinute;
  const uint16_t offMinutes = (uint16_t)offHour * 60U + offMinute;
  if (onMinutes == offMinutes) return false;
  if (onMinutes < offMinutes) return nowMinutes >= onMinutes && nowMinutes < offMinutes;
  return nowMinutes >= onMinutes || nowMinutes < offMinutes;
}
static void serviceActuatorControl() {
  if (activeMode == MODE_MANUAL) return;

  const uint32_t now = millis();
  const uint32_t uptime = now - bootMillis;
  // Inhibit every automatic output during the first five minutes after power-up.
  // This covers sensor stabilization and prevents an early saved schedule from
  // operating an actuator while the power/sensor rails are settling.
  if (uptime < AUTO_OUTPUT_STARTUP_LOCKOUT_MS) {
    resetAutoRelayConfirmations();
    if (pumpRelayOn) setPumpRelay(false, true, "AUTO_STARTUP_LOCKOUT");
    if (lightRelayOn) setLightRelay(false, true, "AUTO_STARTUP_LOCKOUT");
    if ((uint32_t)(now - lastAutoGuardLogMs) >= 15000UL) {
      lastAutoGuardLogMs = now;
      Serial.printf("[AUTO-GUARD] Automatic outputs locked during startup; remaining=%lu s\n",
                    (unsigned long)((AUTO_OUTPUT_STARTUP_LOCKOUT_MS - uptime + 999UL) / 1000UL));
    }
    return;
  }

  if (activeMode == MODE_AUTO_SENSOR) {
    bool lightTarget = lightRelayOn;
    const bool lightValid = bh1750Ok && sensors.luxValid && isfinite(sensors.lux);
    if (lightValid) {
      if (!lightRelayOn && sensors.lux <= lightOnLuxThreshold) lightTarget = true;
      else if (lightRelayOn && sensors.lux >= lightOffLuxThreshold) lightTarget = false;
    }
    if (confirmAutoRelayRequest(lightAutoConfirm, lightTarget, lightRelayOn,
                                lightValid, lightLastSwitchMs)) {
      setLightRelay(lightTarget, true, "AUTO_SENSOR_STABLE_LUX");
      lightAutoConfirm.initialized = false;
      lightAutoConfirm.consecutiveSamples = 0;
    }

    bool pumpTarget = pumpRelayOn;
    const bool pumpValid = sensors.soilAdcValid && sensors.soilMoisturePct >= 0 &&
                           soilGoodSampleCount >= AUTO_CONFIRM_SAMPLES;
    if (pumpValid) {
      if (!pumpRelayOn && sensors.soilMoisturePct <= soilPumpOnThresholdPct) pumpTarget = true;
      else if (pumpRelayOn && sensors.soilMoisturePct >= soilPumpOffThresholdPct) pumpTarget = false;
    }
    if (confirmAutoRelayRequest(pumpAutoConfirm, pumpTarget, pumpRelayOn,
                                pumpValid, pumpLastSwitchMs)) {
      setPumpRelay(pumpTarget, true, "AUTO_SENSOR_STABLE_SOIL");
      pumpAutoConfirm.initialized = false;
      pumpAutoConfirm.consecutiveSamples = 0;
    }
    return;
  }

  uint8_t hour = 0, minute = 0;
  if (!getCurrentHourMinute(hour, minute)) {
    if (pumpRelayOn) setPumpRelay(false, true, "SCHEDULE_NO_VALID_TIME");
    if (lightRelayOn) setLightRelay(false, true, "SCHEDULE_NO_VALID_TIME");
    return;
  }
  const uint16_t nowMinutes = (uint16_t)hour * 60U + minute;
  const bool lightScheduled = scheduleIsActive(nowMinutes,
      gardenSchedule.lightOn.hour, gardenSchedule.lightOn.minute,
      gardenSchedule.lightOff.hour, gardenSchedule.lightOff.minute);
  const bool pumpScheduled = scheduleIsActive(nowMinutes,
      gardenSchedule.pumpOn.hour, gardenSchedule.pumpOn.minute,
      gardenSchedule.pumpOff.hour, gardenSchedule.pumpOff.minute);
  setLightRelay(lightScheduled, true, "AUTO_SCHEDULE_LIGHT");
  setPumpRelay(pumpScheduled, true, "AUTO_SCHEDULE_PUMP");
}

static void activateMenuSelection() {
  if (menuIndex == 0) {
    modePickIndex = (uint8_t)activeMode;
    uiState = UI_MODE_PICK;
    return;
  }
  if (menuIndex >= 1 && menuIndex <= 4) {
    editingMenuItem = menuIndex;
    editTime.hour = getScheduleHour(editingMenuItem);
    editTime.minute = getScheduleMinute(editingMenuItem);
    editingField = 0;
    uiState = UI_EDIT_TIME;
    return;
  }
  if (menuIndex == 5) {
    // This page is controlled only by the physical OLED buttons.
    // It is not entered by Blynk V10 and does not send Blynk control writes.
    manualControlSelection = 0;
    uiState = UI_MANUAL_CONTROL;
    return;
  }
  if (menuIndex == 6) {
    uiState = UI_NORMAL;
    displayState = DISPLAY_AIR;
    lastUserInteractionMs = millis();
    return;
  }
  if (menuIndex >= 7 && menuIndex <= 10) {
    editingThresholdItem = menuIndex;
    editThresholdValue = getThresholdValue(editingThresholdItem);
    uiState = UI_EDIT_THRESHOLD;
    return;
  }
  uiState = UI_NORMAL;
  lastUserInteractionMs = millis();
}
static void showDeviceIpOverlay() {
  if (!oledOk) {
    Serial.println(F("[IP OVERLAY] OLED unavailable; cannot show ESP32 IP."));
    return;
  }
  if (!oledEnabled) setOledEnabled(true);
  deviceIpOverlayActive = true;
  deviceIpOverlayUntilMs = millis() + DEVICE_IP_OVERLAY_MS;
  lastUserInteractionMs = millis();
  Serial.print(F("[IP OVERLAY] ESP32 IP shown for 15 seconds: "));
  if (WiFi.status() == WL_CONNECTED) Serial.println(WiFi.localIP());
  else Serial.println(F("WiFi not connected"));
  drawDeviceIpOverlay();
}

static void handleButtonPress(uint8_t buttonIndex) {
  deviceIpOverlayActive = false;
  lastUserInteractionMs = millis();
  // A physical button always wakes the display. This also prevents an OLED
  // that was switched OFF remotely from appearing as if the buttons failed.
  if (!oledEnabled) {
    Serial.println(F("[BUTTON] OLED was OFF; waking display."));
    setOledEnabled(true);
    if (Blynk.connected()) Blynk.virtualWrite(V9, 1);
  }
  Serial.print(F("[BUTTON] PRESSED: "));
  switch (buttonIndex) {
    case BUTTON_SELECT_INDEX: Serial.println(F("SELECT / GPIO10")); break;
    case BUTTON_PREV_INDEX: Serial.println(F("PREV / GPIO7")); break;
    case BUTTON_NEXT_INDEX: Serial.println(F("NEXT / GPIO20")); break;
    default: Serial.println(F("UNKNOWN")); break;
  }
  if (uiState == UI_NORMAL) {
    if (buttonIndex == BUTTON_SELECT_INDEX) {
      uiState = UI_MENU;
      menuIndex = 0;
    } else if (buttonIndex == BUTTON_PREV_INDEX) {
      retreatDisplayState();
    } else if (buttonIndex == BUTTON_NEXT_INDEX) {
      advanceDisplayState();
    }
    return;
  }
  if (uiState == UI_MENU) {
    if (buttonIndex == BUTTON_PREV_INDEX) menuIndex = (menuIndex + MENU_ITEM_COUNT - 1U) % MENU_ITEM_COUNT;
    else if (buttonIndex == BUTTON_NEXT_INDEX) menuIndex = (menuIndex + 1U) % MENU_ITEM_COUNT;
    else activateMenuSelection();
    return;
  }
  if (uiState == UI_MANUAL_CONTROL) {
    if (buttonIndex == BUTTON_PREV_INDEX) {
      manualControlSelection = (manualControlSelection + 2U) % 3U;
    } else if (buttonIndex == BUTTON_NEXT_INDEX) {
      manualControlSelection = (manualControlSelection + 1U) % 3U;
    } else if (manualControlSelection == 2) {
      uiState = UI_MENU;
    } else {
      // OLED-local control path: no V13/V20 writes and no Blynk callbacks.
      // A manual local action moves the controller into MANUAL and persists it.
      if (activeMode != MODE_MANUAL) setOperatingMode(MODE_MANUAL, false);
      if (manualControlSelection == 0) {
        setLightRelay(!lightRelayOn, false, "OLED_MANUAL_LIGHT");
      } else {
        setPumpRelay(!pumpRelayOn, false, "OLED_MANUAL_PUMP");
      }
      Serial.print(F("[OLED LOCAL] "));
      Serial.print(manualControlSelection == 0 ? F("LIGHT -> ") : F("PUMP -> "));
      Serial.println((manualControlSelection == 0 ? lightRelayOn : pumpRelayOn) ? F("ON") : F("OFF"));
    }
    return;
  }
  if (uiState == UI_MODE_PICK) {
    if (buttonIndex == BUTTON_PREV_INDEX) modePickIndex = (modePickIndex + 2U) % 3U;
    else if (buttonIndex == BUTTON_NEXT_INDEX) modePickIndex = (modePickIndex + 1U) % 3U;
    else {
      setOperatingMode((OperatingMode)modePickIndex);
      uiState = UI_NORMAL;
    }
    return;
  }
  if (uiState == UI_EDIT_THRESHOLD) {
    if (buttonIndex == BUTTON_SELECT_INDEX) {
      applyThresholdEdit(editingThresholdItem, editThresholdValue);
      saveGardenConfig();
      Serial.print(F("Threshold saved: "));
      Serial.print(menuItemName(editingThresholdItem));
      Serial.print(F(" = "));
      Serial.println((long)getThresholdValue(editingThresholdItem));
      uiState = UI_MENU;
    } else {
      int32_t step = (editingThresholdItem <= 8) ? 10 : 1;
      editThresholdValue += (buttonIndex == BUTTON_NEXT_INDEX) ? step : -step;
      editThresholdValue = clampThresholdEdit(editingThresholdItem, editThresholdValue);
    }
    return;
  }
  if (uiState == UI_EDIT_TIME) {
    if (buttonIndex == BUTTON_SELECT_INDEX) {
      if (editingField == 0) {
        editingField = 1;
      } else {
        setScheduleTime(editingMenuItem, editTime.hour, editTime.minute);
        saveGardenConfig();
        Serial.print(F("Schedule saved: "));
        Serial.print(menuItemName(editingMenuItem));
        Serial.print(' ');
        if (editTime.hour < 10) Serial.print('0');
        Serial.print(editTime.hour);
        Serial.print(':');
        if (editTime.minute < 10) Serial.print('0');
        Serial.println(editTime.minute);
        uiState = UI_MENU;
      }
    } else {
      if (editingField == 0) {
        if (buttonIndex == BUTTON_NEXT_INDEX) editTime.hour = (editTime.hour + 1U) % 24U;
        else editTime.hour = (editTime.hour + 23U) % 24U;
      } else {
        if (buttonIndex == BUTTON_NEXT_INDEX) editTime.minute = (editTime.minute + 1U) % 60U;
        else editTime.minute = (editTime.minute + 59U) % 60U;
      }
    }
  }
}
static void handleButton() {
  const uint32_t now = millis();
  if ((int32_t)(now - buttonStartupGuardUntilMs) < 0) {
    // Ignore input transitions while GPIO levels and external pull-ups settle.
    for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
      const bool raw = digitalRead(BUTTON_PINS[i]);
      buttonStates[i].rawState = raw;
      buttonStates[i].stableState = raw;
      buttonStates[i].changedAtMs = now;
      buttonStates[i].pressedAtMs = 0;
      buttonStates[i].longActionTriggered = false;
    }
    return;
  }
  for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
    const bool raw = digitalRead(BUTTON_PINS[i]);
    if (raw != buttonStates[i].rawState) {
      buttonStates[i].rawState = raw;
      buttonStates[i].changedAtMs = now;
    }
    if ((uint32_t)(now - buttonStates[i].changedAtMs) >= BUTTON_DEBOUNCE_MS &&
        buttonStates[i].stableState != buttonStates[i].rawState) {
      buttonStates[i].stableState = buttonStates[i].rawState;
      if (buttonStates[i].stableState == LOW) {
        if (i == BUTTON_SELECT_INDEX) {
          buttonStates[i].pressedAtMs = now;
          buttonStates[i].longActionTriggered = false;
        } else {
          handleButtonPress(i);
        }
      } else {
        if (i == BUTTON_SELECT_INDEX && !buttonStates[i].longActionTriggered) {
          handleButtonPress(BUTTON_SELECT_INDEX);
        }
        Serial.print(F("[BUTTON] RELEASED: GPIO"));
        Serial.println(BUTTON_PINS[i]);
      }
    }
    if (i == BUTTON_SELECT_INDEX && buttonStates[i].stableState == LOW &&
        !buttonStates[i].longActionTriggered &&
        (uint32_t)(now - buttonStates[i].pressedAtMs) >= SELECT_LONG_PRESS_MS) {
      buttonStates[i].longActionTriggered = true;
      showDeviceIpOverlay();
    }
  }
  if (!deviceIpOverlayActive && uiState == UI_NORMAL && displayState != DISPLAY_DASHBOARD &&
      (uint32_t)(now - lastUserInteractionMs) >= UI_TIMEOUT_MS) {
    displayState = DISPLAY_DASHBOARD;
  }
}
// ================================================================
// Wi-Fi credentials, candidate failover and WiFiManager portal
// ================================================================
static bool isUsableWiFiSSID(const String& ssid) {
  if (ssid.length() == 0) return false;
  // Do not try the template placeholders as real network names.
  if (ssid == "REPLACE_WITH_WIFI_1_SSID" ||
      ssid == "REPLACE_WITH_WIFI_2_SSID" ||
      ssid == "REPLACE_WITH_WIFI_3_SSID" ||
      ssid.startsWith("REPLACE_WITH_")) {
    return false;
  }
  return true;
}
static void addWiFiCandidate(const String& ssid, const String& password) {
  if (!isUsableWiFiSSID(ssid)) return;
  // Keep one entry per SSID. The caller determines which credential source
  // is inserted first, so the intended priority is preserved.
  for (uint8_t i = 0; i < wifiCandidateCount; ++i) {
    if (wifiCandidates[i].ssid == ssid) return;
  }
  if (wifiCandidateCount >= MAX_WIFI_CANDIDATES) return;
  wifiCandidates[wifiCandidateCount].ssid = ssid;
  wifiCandidates[wifiCandidateCount].password = password;
  ++wifiCandidateCount;
}
static void rebuildWiFiCandidateList() {
  wifiCandidateCount = 0;
  wifiCandidateIndex = 0;
  if (savedWiFiPortalPriority) addWiFiCandidate(savedWiFiSSID, savedWiFiPassword);
  for (uint8_t i = 0; i < DEFAULT_WIFI_NETWORK_COUNT; ++i) {
    const String defaultSSID = DEFAULT_WIFI_NETWORKS[i].ssid;
    const String defaultPassword = DEFAULT_WIFI_NETWORKS[i].password;
    if (defaultPassword.startsWith("REPLACE_WITH_")) continue;
    addWiFiCandidate(defaultSSID, defaultPassword);
  }
  if (!savedWiFiPortalPriority) addWiFiCandidate(savedWiFiSSID, savedWiFiPassword);
  Serial.print(F("Wi-Fi candidates available: "));
  Serial.println(wifiCandidateCount);
}
static void selectWiFiCandidateBySSID(const String& ssid) {
  for (uint8_t i = 0; i < wifiCandidateCount; ++i) {
    if (wifiCandidates[i].ssid == ssid) {
      wifiCandidateIndex = i;
      return;
    }
  }
}
static bool saveWiFiCredentialsToNVS(const String& ssid, const String& password, bool portalPriority = false) {
  if (ssid.length() == 0) {
    Serial.println(F("Cannot save WiFi: SSID is empty."));
    return false;
  }
  if (!wifiPreferences.begin(WIFI_PREF_NAMESPACE, false)) {
    Serial.println(F("Cannot open WiFi Preferences namespace."));
    return false;
  }
  const size_t ssidWritten = wifiPreferences.putString(WIFI_PREF_SSID_KEY, ssid);
  const size_t passWritten = wifiPreferences.putString(WIFI_PREF_PASS_KEY, password);
  if (portalPriority) wifiPreferences.putBool(WIFI_PREF_PORTAL_PRIORITY_KEY, true);
  wifiPreferences.end();
  if (ssidWritten == 0 || (password.length() > 0 && passWritten == 0)) {
    Serial.println(F("WiFi credentials could not be written to NVS."));
    return false;
  }
  savedWiFiSSID = ssid;
  savedWiFiPassword = password;
  if (portalPriority) savedWiFiPortalPriority = true;
  wifiCredentialsAreSaved = true;
  Serial.print(F("WiFi credentials saved. SSID="));
  Serial.println(savedWiFiSSID);
  return true;
}
static bool loadWiFiCredentialsFromNVS() {
  savedWiFiSSID = "";
  savedWiFiPassword = "";
  if (wifiPreferences.begin(WIFI_PREF_NAMESPACE, true)) {
    savedWiFiSSID = wifiPreferences.getString(WIFI_PREF_SSID_KEY, "");
    savedWiFiPassword = wifiPreferences.getString(WIFI_PREF_PASS_KEY, "");
    savedWiFiPortalPriority = wifiPreferences.getBool(WIFI_PREF_PORTAL_PRIORITY_KEY, false);
    wifiPreferences.end();
  }
  // Keep compatibility with WiFiManager credentials from older firmware.
  if (savedWiFiSSID.length() == 0) {
    const String wmSSID = wifiManager.getWiFiSSID(true);
    const String wmPassword = wifiManager.getWiFiPass(true);
    if (wmSSID.length() > 0) {
      Serial.println(F("Migrating WiFiManager credentials to application NVS."));
      saveWiFiCredentialsToNVS(wmSSID, wmPassword);
    }
  }
  wifiCredentialsAreSaved = savedWiFiSSID.length() > 0;
  rebuildWiFiCandidateList();
  if (wifiCandidateCount > 0) {
    if (savedWiFiSSID.length() > 0) {
      Serial.print(F("Found saved WiFi credentials. SSID="));
      Serial.println(savedWiFiSSID);
    } else {
      Serial.println(F("No custom WiFi credentials in NVS; using compiled defaults."));
    }
    return true;
  }
  Serial.println(F("No usable WiFi credentials found."));
  return false;
}
static void onWiFiManagerAPStart(WiFiManager* manager) {
  (void)manager;
  configPortalActive = true;
  showAPPortalScreen();
  Serial.println();
  Serial.println(F("=== WiFi provisioning AP active ==="));
  Serial.print(F("SSID: "));
  Serial.println(AP_SSID);
  Serial.print(F("IP: "));
  Serial.println(WiFi.softAPIP());
}
static void onWiFiManagerSave() {
  // WiFiManager invokes this callback after a successful connection
  // (unless configured to break after saving on failure).
  const String ssid = wifiManager.getWiFiSSID(true);
  const String password = wifiManager.getWiFiPass(true);
  if (saveWiFiCredentialsToNVS(ssid, password, true)) {
    rebuildWiFiCandidateList();
    Serial.println(F("New WiFi credentials saved after successful connection."));
  } else {
    Serial.println(F("Saving new WiFi credentials failed."));
  }
}
static void configureWiFiManager() {
  wifiManager.setConfigPortalBlocking(false);
  wifiManager.setConfigPortalTimeout(0);
  wifiManager.setAPClientCheck(false);
  wifiManager.setWebPortalClientCheck(true);
  wifiManager.setShowPassword(false);
  wifiManager.setDebugOutput(false);
  wifiManager.setAPCallback(onWiFiManagerAPStart);
  wifiManager.setSaveConfigCallback(onWiFiManagerSave);
}
static void startProvisioningPortal() {
  if (configPortalActive) return;
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(F("Skipping WiFi portal start: station is already connected."));
    return;
  }
  Serial.println(F("Starting SmartMonitor-Setup AP and WiFi configuration portal."));
  configureWiFiManager();
  wifiAttemptInProgress = false;
  wifiAttemptStartedMs = 0;
  WiFi.disconnect(false, false);
  // Keep the setup AP active while WiFiManager processes submitted credentials.
  // IMPORTANT: do not call WiFi.begin() from our retry logic while this portal runs.
  WiFi.mode(WIFI_AP_STA);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  wifiManager.startConfigPortal(AP_SSID, AP_PASSWORD);
  configPortalActive = wifiManager.getConfigPortalActive();
  if (configPortalActive) {
    showAPPortalScreen();
  } else {
    Serial.println(F("WiFi setup portal did not start; retry will be scheduled."));
  }
}
static bool seedSystemClockFromRTC() {
  if (!rtcOk || !rtcTimeValid) return false;

  const DateTime rtcLocalTime = rtc.now();
  if (rtcLocalTime.year() < 2024 || rtcLocalTime.year() > 2099) {
    Serial.println(F("DS3231 time is outside the accepted range; NTP is required before Blynk SSL."));
    return false;
  }

  // The DS3231 is stored as local UTC+7 time. ESP32 system time must be UTC.
  const uint32_t localEpoch = rtcLocalTime.unixtime();
  const uint32_t utcOffsetSeconds = 7UL * 3600UL;
  if (localEpoch <= utcOffsetSeconds) return false;

  struct timeval tv;
  tv.tv_sec = (time_t)(localEpoch - utcOffsetSeconds);
  tv.tv_usec = 0;
  if (settimeofday(&tv, nullptr) != 0) {
    Serial.println(F("Could not initialize ESP32 system clock from DS3231."));
    return false;
  }

  setenv("TZ", "ICT-7", 1);
  tzset();
  systemClockReady = true;
  Serial.println(F("System clock initialized from DS3231. Blynk SSL will be tried before starting NTP."));
  return true;
}

static void startNTP() {
  if (ntpStarted || WiFi.status() != WL_CONNECTED) return;
  Serial.println(F("[TIME] Starting SNTP synchronization."));

  // SNTP is deferred until after the first Blynk SSL attempt when a valid
  // DS3231 clock is available. If RTC time is unavailable, TLS requires NTP first.
  configTzTime("ICT-7", "pool.ntp.org", "time.google.com", "time.nist.gov");
  ntpStarted = true;
  systemClockReady = time(nullptr) >= 1700000000;
  Serial.println(F("SNTP started (UTC system clock, ICT-7 local time)."));
}

static void onWiFiConnected() {
  const String connectedSSID = WiFi.SSID();
  Serial.println();
  Serial.println(F("WiFi connected."));
  Serial.print(F("SSID: "));
  Serial.println(connectedSSID);
  Serial.print(F("IP: "));
  Serial.println(WiFi.localIP());
  Serial.print(F("RSSI: "));
  Serial.print(WiFi.RSSI());
  Serial.println(F(" dBm"));
  // Do not read a possibly stale password from WiFiManager and save it under
  // another SSID. Portal credentials are saved only by onWiFiManagerSave().
  wifiCredentialsAreSaved = savedWiFiSSID.length() > 0;
  selectWiFiCandidateBySSID(connectedSSID);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  wifiEverConnected = true;
  wifiAttemptInProgress = false;
  wifiAttemptStartedMs = 0;
  clearWiFiOfflineTimer();
  // Prepare the local timezone first. A valid DS3231 clock is used to
  // bootstrap TLS time so Blynk can get its first connection attempt before NTP.
  setenv("TZ", "ICT-7", 1);
  tzset();
  systemClockReady = false;
  lastClockWaitLogMs = 0;
  if (rtcOk && rtcTimeValid) {
    seedSystemClockFromRTC();
  } else {
    Serial.println(F("No valid DS3231 time. NTP must run before Blynk SSL certificate validation."));
  }
  if (!blynkConfigured) {
    if (strlen(BLYNK_AUTH_TOKEN) == 0) {
      Serial.println(F("Blynk setup skipped: BLYNK_AUTH_TOKEN is empty."));
    } else {
      Blynk.config(BLYNK_AUTH_TOKEN, "blynk.cloud", 443);
      blynkConfigured = true;
      Serial.println(F("Blynk SSL client configured for blynk.cloud:443."));
    }
  }
  lastBlynkReconnectMs = millis() - BLYNK_RECONNECT_MS;
  nextBlynkSendMs = millis() + 1000UL;
}
static bool startNextWiFiAttempt() {
  if (configPortalActive || WiFi.status() == WL_CONNECTED || wifiAttemptInProgress) return false;
  if (wifiCandidateCount == 0) {
    Serial.println(F("WiFi attempt skipped: no configured networks."));
    return false;
  }
  if (wifiCandidateIndex >= wifiCandidateCount) wifiCandidateIndex = 0;
  const uint8_t candidateIndex = wifiCandidateIndex;
  const String ssid = wifiCandidates[candidateIndex].ssid;
  const String password = wifiCandidates[candidateIndex].password;
  wifiCandidateIndex = (candidateIndex + 1U) % wifiCandidateCount;
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.disconnect(false, false);
  delay(50);
  Serial.print(F("Starting WiFi attempt "));
  Serial.print(candidateIndex + 1);
  Serial.print(F("/"));
  Serial.print(wifiCandidateCount);
  Serial.print(F(" for SSID: "));
  Serial.println(ssid);
  WiFi.begin(ssid.c_str(), password.c_str());
  WiFi.setTxPower(WIFI_POWER_15dBm);
  wifiAttemptStartedMs = millis();
  lastWiFiReconnectMs = wifiAttemptStartedMs;
  wifiAttemptInProgress = true;
  return true;
}
static void startInitialWiFiAttempt() {
  if (!loadWiFiCredentialsFromNVS()) {
    startProvisioningPortal();
    return;
  }
  startWiFiOfflineTimer();
  Serial.println(F("Starting first configured WiFi connection attempt..."));
  startNextWiFiAttempt();
}
static void serviceWiFiProvisioning() {
  const uint32_t now = millis();
  if (configPortalActive) {
    wifiManager.process();
    if (WiFi.status() == WL_CONNECTED) {
      wifiManager.stopConfigPortal();
      configPortalActive = false;
      onWiFiConnected();
      return;
    }
    if (!wifiManager.getConfigPortalActive()) {
      configPortalActive = false;
      WiFi.mode(WIFI_STA);
      WiFi.setAutoReconnect(true);
      lastWiFiReconnectMs = now;
      Serial.println(F("WiFi setup portal stopped; normal retry will resume."));
    }
    return;
  }
  if (WiFi.status() == WL_CONNECTED) {
    wifiAttemptInProgress = false;
    wifiAttemptStartedMs = 0;
    if (!wifiEverConnected) onWiFiConnected();
    else clearWiFiOfflineTimer();
    selectWiFiCandidateBySSID(WiFi.SSID());
    return;
  }
  if (!wifiOfflineTimerActive) startWiFiOfflineTimer();
  // Do not disconnect and restart an authentication attempt every few seconds.
  // Wait for a full connection window before rotating to the next candidate.
  if (wifiAttemptInProgress &&
      (uint32_t)(now - wifiAttemptStartedMs) >= WIFI_CONNECT_ATTEMPT_TIMEOUT_MS) {
    Serial.print(F("WiFi attempt timed out. Status="));
    Serial.println((int)WiFi.status());
    wifiAttemptInProgress = false;
    wifiAttemptStartedMs = 0;
    lastWiFiReconnectMs = now;
  }
  if ((uint32_t)(now - wifiOfflineSinceMs) >= WIFI_NO_CONNECTION_AP_MS) {
    startProvisioningPortal();
    if (configPortalActive) return;
    wifiOfflineSinceMs = now;
    wifiOfflineTimerActive = true;
  }
  if (!wifiAttemptInProgress && wifiCandidateCount > 0 &&
      (uint32_t)(now - lastWiFiReconnectMs) >= WIFI_RECONNECT_MS) {
    startNextWiFiAttempt();
  }
}
// ================================================================
// SNTP and Blynk data transfer
// ================================================================
static void syncRTCFromNTPIfNeeded(bool forceSync) {
  if (!rtcOk || WiFi.status() != WL_CONNECTED) return;
  const time_t utcEpoch = time(nullptr);
  if (utcEpoch < 1700000000) return;

  const uint32_t nowMs = millis();
  const uint32_t sixHoursMs = 6UL * 60UL * 60UL * 1000UL;
  if (!forceSync && rtcTimeValid && rtcNtpSyncDone &&
      (uint32_t)(nowMs - lastRtcNtpSyncMs) < sixHoursMs) return;

  // DS3231 stores local UTC+7 time, while the ESP32 system clock remains UTC.
  rtc.adjust(DateTime((uint32_t)utcEpoch + 7UL * 3600UL));
  Serial.printf("[TIME] DS3231 updated from NTP, local epoch=%lu\n",
                (unsigned long)(utcEpoch + 7UL * 3600UL));
  rtcTimeValid = true;
  rtcNtpSyncDone = true;
  lastRtcNtpSyncMs = nowMs;
  Serial.println(F("DS3231 synchronized from ESP32 SNTP clock (UTC+7)."));
}

static void serviceNTP() {
  // SNTP runs in the background after startNTP(). This function only copies
  // a valid synchronized system clock into the DS3231.
  static uint32_t lastSyncCheckMs = 0;
  const uint32_t now = millis();
  if (!ntpStarted || !rtcOk || WiFi.status() != WL_CONNECTED) return;

  // Retry promptly while the RTC has not yet been synchronized after startup.
  if (!rtcTimeValid || !rtcNtpSyncDone) {
    syncRTCFromNTPIfNeeded(false);
    return;
  }

  if ((uint32_t)(now - lastSyncCheckMs) < RTC_SYNC_CHECK_INTERVAL_MS) return;
  lastSyncCheckMs = now;
  syncRTCFromNTPIfNeeded(false);
}

static bool serviceSystemClockForTLS() {
  if (time(nullptr) >= 1700000000) {
    if (!systemClockReady) Serial.println(F("System clock synchronized; TLS certificate validation is ready."));
    systemClockReady = true;
    return true;
  }
  systemClockReady = false;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastClockWaitLogMs) >= 10000UL) {
    lastClockWaitLogMs = now;
    Serial.println(F("Waiting for valid system time before Blynk SSL connection..."));
  }
  return false;
}
// Blynk navigation widgets are momentary commands. A value of 1 dispatches
// the same state-machine action as the corresponding physical button; the
// datastream is then reset to 0 so Switch-style widgets can also be used.
static void dispatchBlynkNavigationButton(uint8_t buttonIndex, uint8_t virtualPin,
                                          int commandValue, const char* label) {
  if (commandValue != 1) return;
  if (buttonIndex >= BUTTON_COUNT) {
    Serial.printf("[BLYNK-REMOTE] Invalid button index for %s\n", label ? label : "UNKNOWN");
    Blynk.virtualWrite(virtualPin, 0);
    return;
  }

  const uint32_t now = millis();
  if ((int32_t)(now - buttonStartupGuardUntilMs) < 0) {
    Serial.printf("[BLYNK-REMOTE] %s ignored during startup GPIO guard\n",
                  label ? label : "BUTTON");
    Blynk.virtualWrite(virtualPin, 0);
    return;
  }

  // Reject duplicate packets / rapid repeated transitions from a bouncing UI.
  if ((uint32_t)(now - lastBlynkNavigationCommandMs[buttonIndex]) < 180UL) {
    Serial.printf("[BLYNK-REMOTE] %s duplicate ignored\n",
                  label ? label : "BUTTON");
    Blynk.virtualWrite(virtualPin, 0);
    return;
  }
  lastBlynkNavigationCommandMs[buttonIndex] = now;

  Serial.printf("[BLYNK-REMOTE] %s pressed on V%u; dispatching shared button handler\n",
                label ? label : "BUTTON", virtualPin);
  handleButtonPress(buttonIndex);
  Blynk.virtualWrite(virtualPin, 0);
}

BLYNK_CONNECTED() {
  const String connectedTime = formatLocalDateTime(getCurrentLocalEpoch());
  Serial.printf("[NETWORK] Blynk connected | WiFi RSSI=%d dBm | systemTime=%s\n",
                WiFi.RSSI(), connectedTime.c_str());
  blynkEverConnected = true;
  startNTP();
  clearBlynkOfflineTimer();
  prepareBlynkConnectionLog();
  Blynk.syncVirtual(V2);
  // Do not sync V9 from the server: an old OFF value can switch the OLED
  // off immediately after reconnect. The device state is authoritative.
  Blynk.virtualWrite(V9, oledEnabled ? 1 : 0);
  // Navigation pins are momentary commands and must always reconnect in OFF state.
  Blynk.virtualWrite(V19, 0);  // NEXT
  Blynk.virtualWrite(V21, 0);  // SELECT
  Blynk.virtualWrite(V22, 0);  // PREVIOUS
  syncBlynkControls();
  nextBlynkSendMs = millis() + 500UL;
}
BLYNK_DISCONNECTED() {
  Serial.println(F("Blynk disconnected."));
  recordBlynkDisconnect();
  if (WiFi.status() == WL_CONNECTED) startBlynkOfflineTimer();
}
BLYNK_WRITE(V2) {
  fastBlynkMode = param.asInt() != 0;
  Serial.print(F("Blynk interval mode V2 = "));
  Serial.println(fastBlynkMode ? F("FAST (5s)") : F("SLOW (10min)"));
  nextBlynkSendMs = millis() + 100UL;
}
BLYNK_WRITE(V9) {
  const bool enableOLED = param.asInt() != 0;
  Serial.print(F("Blynk V9 OLED = "));
  Serial.println(enableOLED ? F("ON (1)") : F("OFF (0)"));
  if (enableOLED != oledEnabled) setOledEnabled(enableOLED);
}
BLYNK_WRITE(V10) {
  if (param.asInt() == 1) {
    Serial.println(F("Blynk V10 pressed -> next OLED information page"));
    // V10 remains a page-only shortcut. V19 mirrors the full physical NEXT key.
    if (uiState == UI_NORMAL) advanceDisplayState();
  }
}
// Remote navigation mirrors the three physical buttons and shares their UI state machine.
// V19=NEXT (GPIO20 equivalent), V21=SELECT (GPIO10 equivalent), V22=PREVIOUS (GPIO7 equivalent).
// These are momentary command datastreams, not persistent ON/OFF controls.
BLYNK_WRITE(V19) {
  dispatchBlynkNavigationButton(BUTTON_NEXT_INDEX, 19, param.asInt(), "NEXT");
}
BLYNK_WRITE(V21) {
  dispatchBlynkNavigationButton(BUTTON_SELECT_INDEX, 21, param.asInt(), "SELECT");
}
BLYNK_WRITE(V22) {
  dispatchBlynkNavigationButton(BUTTON_PREV_INDEX, 22, param.asInt(), "PREVIOUS");
}
// Existing Blynk controls stay on their original Virtual Pins.
// V11=automatic mode, V12=manual mode, V13=manual light switch.
// V20 is the additional manual pump switch.
BLYNK_WRITE(V11) {
  Serial.printf("[BLYNK-CMD] V11 automatic-mode switch=%d\n", param.asInt());
  if (param.asInt() == 1) {
    setOperatingMode(lastAutomaticMode);
  } else if (activeMode != MODE_MANUAL) {
    setOperatingMode(MODE_MANUAL);
  }
}
BLYNK_WRITE(V12) {
  Serial.printf("[BLYNK-CMD] V12 manual-mode switch=%d\n", param.asInt());
  if (param.asInt() == 1) {
    setOperatingMode(MODE_MANUAL);
  } else if (activeMode == MODE_MANUAL) {
    setOperatingMode(lastAutomaticMode);
  }
}
BLYNK_WRITE(V13) {
  const bool turnOn = param.asInt() != 0;
  if (activeMode != MODE_MANUAL) setOperatingMode(MODE_MANUAL);
  Serial.printf("[BLYNK-CMD] V13 manual light command=%u\n", turnOn ? 1U : 0U);
  setLightRelay(turnOn, true, "BLYNK_V13_LIGHT");
  syncBlynkControls();
}
BLYNK_WRITE(V20) {
  const bool turnOn = param.asInt() != 0;
  // Operating the pump from Blynk explicitly changes the controller to MANUAL.
  if (activeMode != MODE_MANUAL) setOperatingMode(MODE_MANUAL);
  Serial.printf("[BLYNK-CMD] V20 manual pump command=%u\n", turnOn ? 1U : 0U);
  setPumpRelay(turnOn, true, "BLYNK_V20_PUMP");
  syncBlynkControls();
}
BLYNK_WRITE(V100) {
  if (param.asInt() != 1) return;
  Serial.println(F("Blynk V100 active -> reset + 300s deep sleep."));
  if (!resetPreferences.begin(RESET_PREF_NAMESPACE, false)) {
    Serial.println(F("Could not open reset control NVS."));
    Blynk.virtualWrite(V100, 0);
    return;
  }
  const size_t written = resetPreferences.putBool(RESET_PREF_KEY, true);
  resetPreferences.end();
  if (written == 0) {
    Serial.println(F("Could not save deep-sleep request. Reset aborted."));
    Blynk.virtualWrite(V100, 0);
    return;
  }
  Blynk.virtualWrite(V100, 0);
  delay(100);
  ESP.restart();
}
static void sendSensorDataToBlynk() {
  if (!Blynk.connected()) return;
  if (!isnan(sensors.temperatureC)) Blynk.virtualWrite(V0, sensors.temperatureC);
  if (!isnan(sensors.humidityPct)) Blynk.virtualWrite(V1, sensors.humidityPct);
  Blynk.virtualWrite(V2, fastBlynkMode ? 1 : 0);
  if (!isnan(sensors.altitudeM)) Blynk.virtualWrite(V3, sensors.altitudeM);
  if (!isnan(sensors.pressureHpa)) {
    Blynk.virtualWrite(V4, (int)lroundf(sensors.pressureHpa));
  }
  Blynk.virtualWrite(V5, sensors.rainAnalog);
  Blynk.virtualWrite(V6, sensors.rainActive ? 1 : 0);
  if (!isnan(sensors.lux)) Blynk.virtualWrite(V7, sensors.lux);
  if (!isnan(sensors.chipTempC)) Blynk.virtualWrite(V8, sensors.chipTempC);
  if (sensors.soilMoisturePct >= 0) Blynk.virtualWrite(V14, sensors.soilMoisturePct);
  Blynk.virtualWrite(V15, sensors.soilAnalog);
  Blynk.virtualWrite(V16, pumpRelayOn ? 1 : 0);
  Blynk.virtualWrite(V17, lightRelayOn ? 1 : 0);
  Blynk.virtualWrite(V18, (int)activeMode);
  uint8_t hour = 0, minute = 0;
  if (getCurrentHourMinute(hour, minute)) {
    char timeText[6];
    snprintf(timeText, sizeof(timeText), "%02u:%02u", (unsigned)hour, (unsigned)minute);
    Blynk.virtualWrite(V23, timeText);  // Local time display; V19 is reserved for NEXT button.
  }
  Serial.println(F("Blynk sensor update sent."));
}
static void serviceBlynk() {
  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED || configPortalActive) {
    if (Blynk.connected()) {
      Blynk.disconnect();
      Serial.println(F("Blynk disconnected because WiFi is unavailable."));
    }
    return;
  }
  if (!blynkConfigured) {
    startNTP();
    return;
  }
  if (!serviceSystemClockForTLS()) {
    startNTP();
    return;
  }
  if (!Blynk.connected()) {
    startBlynkOfflineTimer();
    if ((uint32_t)(now - lastBlynkReconnectMs) >= BLYNK_RECONNECT_MS) {
      lastBlynkReconnectMs = now;
      Serial.println(F("Trying Blynk reconnect..."));
      const bool connected = Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS);
      Serial.println(connected ? F("Blynk reconnect OK.") : F("Blynk reconnect failed."));
      if (!connected) startNTP();
    }
    return;
  }
  clearBlynkOfflineTimer();
  Blynk.run();
  if (!Blynk.connected()) {
    startBlynkOfflineTimer();
    lastBlynkReconnectMs = now;
    Serial.println(F("Blynk transport lost; reconnect scheduled."));
    return;
  }
  sendPendingBlynkConnectionLog();
  if ((int32_t)(now - nextBlynkSendMs) >= 0) {
    sendSensorDataToBlynk();
    const uint32_t interval = fastBlynkMode ?
      BLYNK_FAST_INTERVAL_MS : BLYNK_SLOW_INTERVAL_MS;
    nextBlynkSendMs = now + interval;
  }
}
// ================================================================
// Blynk.Air OTA
// ================================================================
BLYNK_WRITE(InternalPinOTA) {
  otaURL = param.asString();
  if (otaURL.length() == 0) {
    Serial.println(F("OTA callback received empty URL."));
    return;
  }
  otaRequested = true;
  Serial.println();
  Serial.println(F("=== Blynk.Air OTA requested ==="));
  Serial.print(F("URL: "));
  Serial.println(otaURL);
}
static bool suspendLoopTaskWatchdogForOTA(bool& restoreAfterOTA) {
  restoreAfterOTA = false;
  if (!loopTaskWatchdogSubscribed) return true;
  const esp_err_t err = esp_task_wdt_delete(NULL);
  if (err == ESP_OK) {
    restoreAfterOTA = true;
    loopTaskWatchdogSubscribed = false;
    return true;
  }
  Serial.print(F("Could not suspend loop watchdog, err="));
  Serial.println((int)err);
  return false;
}
static void restoreLoopTaskWatchdog(bool restoreAfterOTA) {
  if (!restoreAfterOTA) return;
  const esp_err_t err = esp_task_wdt_add(NULL);
  if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
    loopTaskWatchdogSubscribed = true;
  } else {
    Serial.print(F("Warning: watchdog re-add failed, err="));
    Serial.println((int)err);
  }
}
static bool performBlynkAirOTA(const String& url) {
  otaInProgress = true;
  drawOTAProgress(0, "Preparing...");
  if (configPortalActive) {
    wifiManager.stopConfigPortal();
    configPortalActive = false;
  }
  Blynk.disconnect();
  bool restoreWatchdog = false;
  if (!suspendLoopTaskWatchdogForOTA(restoreWatchdog)) {
    Serial.println(F("Continuing OTA with active watchdog."));
  }
  HTTPClient http;
  http.setConnectTimeout(OTA_HTTP_TIMEOUT_MS);
  http.setTimeout(OTA_HTTP_TIMEOUT_MS);
  http.setReuse(false);
  bool success = false;
  bool updateSessionStarted = false;
  do {
    Serial.println(F("Starting firmware download..."));
    if (!http.begin(url)) {
      Serial.println(F("HTTP begin() failed."));
      break;
    }
    const char* headerKeys[] = {"x-MD5"};
    http.collectHeaders(headerKeys, 1);
    drawOTAProgress(1, "Downloading...");
    const int httpCode = http.GET();
    if (httpCode != HTTP_CODE_OK) {
      Serial.print(F("OTA HTTP error: "));
      Serial.println(httpCode);
      break;
    }
    const int contentLength = http.getSize();
    if (contentLength <= 0) {
      Serial.println(F("OTA Content-Length invalid."));
      break;
    }
    Serial.print(F("Firmware size: "));
    Serial.print(contentLength);
    Serial.println(F(" bytes"));
    if (!Update.begin((size_t)contentLength, U_FLASH)) {
      Serial.print(F("Update.begin failed, error="));
      Serial.println(Update.getError());
      break;
    }
    updateSessionStarted = true;
    if (http.hasHeader("x-MD5")) {
      String md5 = http.header("x-MD5");
      md5.toLowerCase();
      if (md5.length() == 32) {
        Update.setMD5(md5.c_str());
        Serial.print(F("MD5: "));
        Serial.println(md5);
      }
    }
    Client& stream = http.getStream();
    uint8_t buffer[2048];
    size_t writtenTotal = 0;
    uint32_t lastProgressDrawMs = 0;
    int lastPercent = -1;
    while (writtenTotal < (size_t)contentLength) {
      feedWatchdog();
      const size_t availableBytes = stream.available();
      if (availableBytes > 0) {
        const size_t toRead = availableBytes > sizeof(buffer) ?
          sizeof(buffer) : availableBytes;
        const size_t readBytes = stream.readBytes(buffer, toRead);
        if (readBytes == 0) {
          Serial.println(F("OTA stream read returned 0."));
          break;
        }
        const size_t written = Update.write(buffer, readBytes);
        if (written != readBytes) {
          Serial.print(F("Flash write error. Written="));
          Serial.print(written);
          Serial.print(F(" expected="));
          Serial.println(readBytes);
          break;
        }
        writtenTotal += written;
        const int percent = (int)((writtenTotal * 100ULL) / (size_t)contentLength);
        const uint32_t progressNow = millis();
        if (percent != lastPercent &&
            (uint32_t)(progressNow - lastProgressDrawMs) >= 100UL) {
          lastPercent = percent;
          lastProgressDrawMs = progressNow;
          drawOTAProgress(percent, "Flashing...");
        }
      } else {
        feedWatchdog();
        yield();
      }
    }
    if (writtenTotal != (size_t)contentLength) {
      Serial.println(F("OTA transfer incomplete."));
      break;
    }
    const bool updateEndOK = Update.end();
    updateSessionStarted = false; // Update.end() closes/aborts its session on failure too.
    if (!updateEndOK) {
      Serial.print(F("Update.end failed, error="));
      Serial.println(Update.getError());
      break;
    }
    if (!Update.isFinished()) {
      Serial.println(F("OTA image is not marked finished."));
      break;
    }
    success = true;
  } while (false);
  // If download/flash writing stopped before Update.end(), abandon the open
  // update transaction so a partial image cannot be treated as complete.
  if (!success && updateSessionStarted) {
    Update.abort();
    updateSessionStarted = false;
    Serial.println(F("Incomplete OTA transaction aborted."));
  }
  http.end();
  restoreLoopTaskWatchdog(restoreWatchdog);
  if (success) {
    drawOTAProgress(100, "Update complete");
    Serial.println(F("=== OTA SUCCESS ==="));
    Serial.println(F("Rebooting..."));
    delay(300);
    ESP.restart();
  }
  otaInProgress = false;
  if (oledOk) showBootMessage("OTA FAILED", "Continuing normal operation");
  Serial.println(F("=== OTA FAILED ==="));
  return false;
}
static void serviceOTA() {
  if (!otaRequested || otaInProgress) return;
  otaRequested = false;
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("OTA ignored: WiFi is offline."));
    return;
  }
  const String urlCopy = otaURL;
  performBlynkAirOTA(urlCopy);
}
static void logGardenStatus() {
  static uint32_t lastLogMs = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastLogMs) < SERIAL_DIAGNOSTIC_INTERVAL_MS) return;
  lastLogMs = now;

  const uint32_t uptimeMs = now - bootMillis;
  const uint32_t guardRemaining = uptimeMs < AUTO_OUTPUT_STARTUP_LOCKOUT_MS
      ? (AUTO_OUTPUT_STARTUP_LOCKOUT_MS - uptimeMs) : 0UL;
  const int wifiStatus = (int)WiFi.status();
  const int wifiRssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  const uint8_t pumpPinLevel = (uint8_t)digitalRead(PIN_RELAY_PUMP);
  const uint8_t lightPinLevel = (uint8_t)digitalRead(PIN_RELAY_LIGHT);
  const uint8_t pumpExpectedLevel = pumpRelayOn ? relayOnLevel() : relayOffLevel();
  const uint8_t lightExpectedLevel = lightRelayOn ? relayOnLevel() : relayOffLevel();
  const bool pumpPinMismatch = pumpPinLevel != pumpExpectedLevel;
  const bool lightPinMismatch = lightPinLevel != lightExpectedLevel;
  const String uptimeText = formatUptime(uptimeMs);
  const String ipText = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-");
  char clockBuffer[24] = "--/--/---- --:--:--";
  if (rtcOk && rtcTimeValid) {
    const DateTime rtcNow = rtc.now();
    snprintf(clockBuffer, sizeof(clockBuffer), "%02u/%02u/%04u %02u:%02u:%02u",
             (unsigned)rtcNow.day(), (unsigned)rtcNow.month(), (unsigned)rtcNow.year(),
             (unsigned)rtcNow.hour(), (unsigned)rtcNow.minute(), (unsigned)rtcNow.second());
  } else {
    const String systemClockText = formatLocalDateTime(getCurrentLocalEpoch());
    snprintf(clockBuffer, sizeof(clockBuffer), "%s", systemClockText.c_str());
  }

  Serial.printf("[DIAG] up=%s clock=%s sample=%lu mode=%s | WIFI=%s status=%d RSSI=%d IP=%s | BLYNK=%s NTP=%s RTC=%s | ",
                uptimeText.c_str(), clockBuffer,
                (unsigned long)sensorSampleSequence,
                modeName(activeMode),
                WiFi.status() == WL_CONNECTED ? "CONNECTED" : "OFFLINE",
                wifiStatus, wifiRssi, ipText.c_str(),
                Blynk.connected() ? "ONLINE" : "OFFLINE",
                ntpStarted ? (systemClockReady ? "READY" : "WAIT") : "NOT_STARTED",
                rtcOk ? (rtcTimeValid ? "VALID" : "INVALID") : "NOT_FOUND");

  Serial.printf("AHT(ok=%u sample=%u T=%.2fC RH=%.1f%%) BMP(ok=%u sample=%u P=%.1fhPa Alt=%.1fm) BH1750(ok=%u valid=%u Lux=%.1f) CHIP=%.1fC | ",
                ahtOk ? 1U : 0U, sensors.ahtSampleValid ? 1U : 0U,
                sensors.temperatureC, sensors.humidityPct,
                bmpOk ? 1U : 0U, sensors.bmpSampleValid ? 1U : 0U,
                sensors.pressureHpa, sensors.altitudeM,
                bh1750Ok ? 1U : 0U, sensors.luxValid ? 1U : 0U,
                sensors.lux, sensors.chipTempC);

  Serial.printf("SOIL(raw=%u ema=%u pct=%d valid=%u good=%u) RAIN(AOraw=%u AOema=%u DOraw=%u DOstable=%u DOconfirm=%u/%u) | ",
                sensors.soilAnalogRawMedian, sensors.soilAnalog,
                (int)sensors.soilMoisturePct, sensors.soilAdcValid ? 1U : 0U,
                soilGoodSampleCount, sensors.rainAnalogRawMedian,
                sensors.rainAnalog, sensors.rainDigitalRaw ? 1U : 0U,
                sensors.rainActive ? 1U : 0U,
                rainDigitalCandidateCount, RAIN_DIGITAL_CONFIRM_SAMPLES);

  Serial.printf("THRESH(LUX_ON<=%u OFF>=%u SOIL_ON<=%u OFF>=%u) | ",
                lightOnLuxThreshold, lightOffLuxThreshold,
                soilPumpOnThresholdPct, soilPumpOffThresholdPct);

  Serial.printf("BUTTON(raw S=%u P=%u N=%u stable S=%u P=%u N=%u) | ",
                digitalRead(PIN_BUTTON), digitalRead(PIN_BUTTON_PREV),
                digitalRead(PIN_BUTTON_NEXT),
                buttonStates[BUTTON_SELECT_INDEX].stableState,
                buttonStates[BUTTON_PREV_INDEX].stableState,
                buttonStates[BUTTON_NEXT_INDEX].stableState);

  Serial.printf("RELAY(PUMP=%s GPIO%u=%u expect=%u mismatch=%u LIGHT=%s GPIO%u=%u expect=%u mismatch=%u activeLOW=%u) | ",
                pumpRelayOn ? "ON" : "OFF", PIN_RELAY_PUMP,
                pumpPinLevel, pumpExpectedLevel, pumpPinMismatch ? 1U : 0U,
                lightRelayOn ? "ON" : "OFF", PIN_RELAY_LIGHT,
                lightPinLevel, lightExpectedLevel, lightPinMismatch ? 1U : 0U,
                RELAY_ACTIVE_LOW ? 1U : 0U);

  Serial.printf("AUTO(confirmPump=%u/%u candidate=%u confirmLight=%u/%u candidate=%u luxGood=%u guardRemaining=%lu s)\n",
                pumpAutoConfirm.consecutiveSamples, AUTO_CONFIRM_SAMPLES,
                pumpAutoConfirm.candidate ? 1U : 0U,
                lightAutoConfirm.consecutiveSamples, AUTO_CONFIRM_SAMPLES,
                lightAutoConfirm.candidate ? 1U : 0U,
                luxGoodSampleCount,
                (unsigned long)((guardRemaining + 999UL) / 1000UL));
  if (pumpPinMismatch || lightPinMismatch) {
    Serial.printf("[GPIO-FAULT] Relay GPIO readback differs from commanded level. PUMP mismatch=%u LIGHT mismatch=%u\n",
                  pumpPinMismatch ? 1U : 0U, lightPinMismatch ? 1U : 0U);
  }

  if (WiFi.status() == WL_CONNECTED && (uint32_t)(now - lastRelayDiagLogMs) >= 30000UL) {
    lastRelayDiagLogMs = now;
    Serial.printf("[HEALTH] heap=%u minHeap=%u wifiChannel=%d blynkConfigured=%u sensorInit(AHT=%u BMP=%u BH1750=%u RTC=%u)\n",
                  ESP.getFreeHeap(), ESP.getMinFreeHeap(), WiFi.channel(),
                  blynkConfigured ? 1U : 0U,
                  ahtOk ? 1U : 0U, bmpOk ? 1U : 0U,
                  bh1750Ok ? 1U : 0U, rtcOk ? 1U : 0U);
  }
}

// ================================================================
// Task watchdog
// ================================================================
static void setupWatchdog() {
#if ESP_IDF_VERSION_MAJOR >= 5
  // ESP-IDF 5.x changed esp_task_wdt_init() to accept a configuration struct.
  // ESP32-C3 is single-core, so bit 0 selects the CPU0 idle task.
  esp_task_wdt_config_t wdtConfig = {};
  wdtConfig.timeout_ms = (uint32_t)(WDT_TIMEOUT_SECONDS * 1000UL);
  wdtConfig.idle_core_mask = 1U;
  wdtConfig.trigger_panic = true;
  const esp_err_t initErr = esp_task_wdt_init(&wdtConfig);
  if (initErr == ESP_OK) {
    Serial.println(F("Task WDT initialized (ESP-IDF 5.x)."));
  } else if (initErr == ESP_ERR_INVALID_STATE) {
    // Arduino-ESP32 may initialize the WDT before setup(). Reconfigure it so
    // the project's 35-second timeout is applied instead of the core default.
    const esp_err_t configErr = esp_task_wdt_reconfigure(&wdtConfig);
    if (configErr == ESP_OK) {
      Serial.println(F("Existing Task WDT reconfigured to project settings."));
    } else {
      Serial.print(F("Task WDT reconfigure error="));
      Serial.println((int)configErr);
    }
  } else {
    Serial.print(F("Task WDT init error="));
    Serial.println((int)initErr);
  }
#else
  // Compatibility with Arduino-ESP32 2.x / ESP-IDF 4.x.
  const esp_err_t initErr = esp_task_wdt_init(WDT_TIMEOUT_SECONDS, true);
  if (initErr == ESP_OK) {
    Serial.println(F("Task WDT initialized (ESP-IDF 4.x)."));
  } else if (initErr == ESP_ERR_INVALID_STATE) {
    Serial.println(F("Task WDT was already initialized by the core."));
  } else {
    Serial.print(F("Task WDT init error="));
    Serial.println((int)initErr);
  }
#endif
  // Subscribe loopTask. INVALID_STATE means it was already subscribed.
  const esp_err_t addErr = esp_task_wdt_add(NULL);
  if (addErr == ESP_OK || addErr == ESP_ERR_INVALID_STATE) {
    loopTaskWatchdogSubscribed = true;
    Serial.println(F("loopTask subscribed to Task WDT."));
  } else {
    Serial.print(F("Task WDT add error="));
    Serial.println((int)addErr);
    loopTaskWatchdogSubscribed = false;
  }
}
// ================================================================
// Setup
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("=============================================="));
  Serial.println(F("Smart Environmental Monitor + Garden Controller"));
  Serial.println(F("ESP32-C3 SuperMini / Arduino-ESP32 Core 2.x-3.x compatible"));
  Serial.println(F("Firmware version: " BLYNK_FIRMWARE_VERSION));
  Serial.println(F("Garden additions: soil ADC, DS3231, pump/light relays, 3-button menu"));
  Serial.println(F("OLED UI: 6 info pages + separate OLED-local manual control page"));
  Serial.println(F("Buttons: SELECT=GPIO10, PREV=GPIO7, NEXT=GPIO20"));
  Serial.println(F("OLED wake-on-button: ENABLED; Blynk V9 startup sync: DEVICE-TO-APP"));
  Serial.println(F("Hold SELECT / GPIO10 for 1.2s to show ESP32 IP for 15s."));
  Serial.println(F("WiFi fallback AP timeout: 30 seconds"));
  Serial.println(F("WiFi retries are non-blocking with a 15-second per-network window."));
  Serial.println(F("Blynk-first startup uses DS3231 time; NTP is started after the first Blynk attempt."));
  Serial.println(F("Sensor filtering: 9-sample ADC median + EMA, 5-sample lux median + EMA."));
  Serial.println(F("Auto sensor guard: 300 seconds; relay request: 8 stable samples + 15-second minimum dwell."));
  Serial.println(F("Serial diagnostics: full sensor/network/relay snapshot every 1 second."));
  Serial.println(F("Button filtering: 80ms debounce + 2s startup input settling guard."));
  Serial.println(F("=============================================="));
  Serial.print(F("ESP reset reason: "));
  Serial.println((int)esp_reset_reason());
  bootMillis = millis();
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BUTTON_PREV, INPUT_PULLUP);
  pinMode(PIN_BUTTON_NEXT, INPUT_PULLUP);
  pinMode(PIN_RAIN_DIGITAL, INPUT_PULLUP);
  pinMode(PIN_SOIL_ANALOG, INPUT);
  // Preload the inactive HIGH level before switching these active-LOW pins
  // to OUTPUT, then write it again to keep both relay inputs OFF at startup.
  digitalWrite(PIN_RELAY_PUMP, relayOffLevel());
  digitalWrite(PIN_RELAY_LIGHT, relayOffLevel());
  pinMode(PIN_RELAY_PUMP, OUTPUT);
  pinMode(PIN_RELAY_LIGHT, OUTPUT);
  digitalWrite(PIN_RELAY_PUMP, relayOffLevel());
  digitalWrite(PIN_RELAY_LIGHT, relayOffLevel());
  pumpRelayOn = false;
  lightRelayOn = false;
  pumpLastSwitchMs = millis();
  lightLastSwitchMs = millis();
  resetAutoRelayConfirmations();
  Serial.printf("[BOOT-RELAY] PUMP GPIO%u=%u OFF, LIGHT GPIO%u=%u OFF, activeLow=%u\n",
                PIN_RELAY_PUMP, digitalRead(PIN_RELAY_PUMP),
                PIN_RELAY_LIGHT, digitalRead(PIN_RELAY_LIGHT),
                RELAY_ACTIVE_LOW ? 1U : 0U);
  // Hold PREV + NEXT for about 0.7 s during power-up to enter mode selection.
  if (digitalRead(PIN_BUTTON_PREV) == LOW && digitalRead(PIN_BUTTON_NEXT) == LOW) {
    const uint32_t chordStart = millis();
    while (digitalRead(PIN_BUTTON_PREV) == LOW && digitalRead(PIN_BUTTON_NEXT) == LOW &&
           (uint32_t)(millis() - chordStart) < 1200UL) {
      delay(10);
    }
    modeChordAtBoot = (uint32_t)(millis() - chordStart) >= 700UL;
  }
  for (uint8_t i = 0; i < BUTTON_COUNT; ++i) {
    buttonStates[i].rawState = digitalRead(BUTTON_PINS[i]);
    buttonStates[i].stableState = buttonStates[i].rawState;
    buttonStates[i].changedAtMs = millis();
  }
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_RAIN_ANALOG, ADC_11db);
  analogSetPinAttenuation(PIN_SOIL_ANALOG, ADC_11db);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000UL);
  Wire.setTimeOut(50);
  scanI2CBus();
  // Initialize the OLED first, following the known-working base sketch.
  // Wire has already been started on the explicit SDA/SCL pins above, so
  // periphBegin=false prevents the SSD1306 library from starting I2C again.
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  Serial.print(F("OLED SSD1306 at 0x3C: "));
  Serial.println(oledOk ? F("OK") : F("FAIL - check power, SDA=GPIO1, SCL=GPIO0, address"));
  if (oledOk) {
    oledEnabled = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("Smart Environmental"));
    display.println(F("OLED initialized"));
    display.println(F("SDA GPIO1 / SCL GPIO0"));
    display.display();
    delay(400);
  }
  // Check the pending manual-sleep request only after OLED and Serial are ready.
  // If an old V100 request was stored, the display now explains the 5-minute wait.
  enterManualDeepSleepIfRequested();
  rtcOk = rtc.begin();
  Serial.print(F("DS3231 RTC: "));
  Serial.println(rtcOk ? F("OK") : F("NOT FOUND; will use NTP if available"));
  if (rtcOk) {
    if (rtc.lostPower()) {
      // Do not pretend the compile timestamp is the real current time.
      // The clock stays unavailable until NTP supplies a valid time.
      rtcTimeValid = false;
      rtcNtpSyncDone = false;
      Serial.println(F("RTC backup time was lost; waiting for NTP to set DS3231."));
    } else {
      const DateTime retainedTime = rtc.now();
      if (retainedTime.year() >= 2024 && retainedTime.year() <= 2099) {
        rtcTimeValid = true;
        Serial.println(F("RTC retained a plausible time; it can bootstrap Blynk SSL."));
      } else {
        rtcTimeValid = false;
        rtcNtpSyncDone = false;
        Serial.println(F("RTC time is invalid/out of range; NTP is required before Blynk SSL."));
      }
    }
  }
  loadGardenConfig();
  if (modeChordAtBoot) {
    uiState = UI_MODE_PICK;
    modePickIndex = (uint8_t)activeMode;
  }
  showBootMessage("Initializing sensors...");
  ahtOk = aht20.begin(&Wire);
  Serial.print(F("AHT20: "));
  Serial.println(ahtOk ? F("OK") : F("FAIL"));
  bh1750Ok = bh1750.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH1750_ADDR, &Wire);
  Serial.print(F("BH1750: "));
  Serial.println(bh1750Ok ? F("OK") : F("FAIL"));
  bmpOk = bmp280.begin(BMP280_ADDR_1);
  if (!bmpOk) bmpOk = bmp280.begin(BMP280_ADDR_2);
  Serial.print(F("BMP280: "));
  Serial.println(bmpOk ? F("OK") : F("FAIL"));
  if (bmpOk) {
    bmp280.setSampling(
      Adafruit_BMP280::MODE_NORMAL,
      Adafruit_BMP280::SAMPLING_X2,
      Adafruit_BMP280::SAMPLING_X16,
      Adafruit_BMP280::FILTER_X16,
      Adafruit_BMP280::STANDBY_MS_500);
  }
  readSensors();
  Serial.print(F("Soil ADC initial median/filtered: "));
  Serial.print(sensors.soilAnalogRawMedian);
  Serial.print('/');
  Serial.println(sensors.soilAnalog);
  // Re-assert the inactive level after peripheral initialization.
  digitalWrite(PIN_RELAY_PUMP, relayOffLevel());
  digitalWrite(PIN_RELAY_LIGHT, relayOffLevel());
  pumpRelayOn = false;
  lightRelayOn = false;
  pumpLastSwitchMs = millis();
  lightLastSwitchMs = millis();
  Serial.println(F("Relay outputs initialized OFF and re-asserted after sensor startup."));
  Serial.printf("[BOOT-CONFIG] relay active-low=%u | ADC median samples=%u | ADC EMA alpha=%.2f | auto warmup=%lu s | auto confirm=%u samples/%lu ms | min dwell=%lu ms\n",
                RELAY_ACTIVE_LOW ? 1U : 0U, ADC_MEDIAN_SAMPLE_COUNT,
                ADC_EMA_ALPHA, (unsigned long)(AUTO_OUTPUT_STARTUP_LOCKOUT_MS / 1000UL),
                AUTO_CONFIRM_SAMPLES, (unsigned long)AUTO_CONFIRM_MS,
                (unsigned long)AUTO_RELAY_MIN_DWELL_MS);
  drawCurrentUI();
  setupWatchdog();
  feedWatchdog();
  showBootMessage("Connecting WiFi...", "AP fallback after 30s");
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  configureWiFiManager();
  startInitialWiFiAttempt();
  lastUserInteractionMs = millis();
  lastDisplayMs = 0;
  buttonStartupGuardUntilMs = millis() + 2000UL;
  Serial.println(F("[BUTTON-GUARD] Physical buttons ignored for 2 seconds while GPIO levels settle; debounce=80ms."));
}
// ================================================================
// Main loop
// ================================================================
void loop() {
  const uint32_t now = millis();
  feedWatchdog();
  static uint32_t lastSensorMs = 0;
  if ((uint32_t)(now - lastSensorMs) >= SENSOR_INTERVAL_MS) {
    lastSensorMs = now;
    readSensors();
  }
  serviceActuatorControl();
  monitorRelayOutputPins();
  logGardenStatus();
  handleButton();
  serviceWiFiProvisioning();
  if (!configPortalActive) {
    serviceBlynk();
    feedWatchdog();
    serviceNTP();
    feedWatchdog();
    serviceOTA();
  }
  if ((uint32_t)(now - lastDisplayMs) >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    if (oledEnabled) {
      if (configPortalActive) showAPPortalScreen();
      else if (!otaInProgress) drawCurrentUI();
    }
  }
  if (!otaInProgress &&
      (uint32_t)(now - bootMillis) >= AUTO_REBOOT_MS) {
    Serial.println(F("12-hour uptime reached. Controlled restart..."));
    delay(100);
    ESP.restart();
  }
  yield();
}
