// Touch-driven hardware test for the FNK0104AB ESP32-S3 display board.
#include <Arduino.h>
#include <FS.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <SD_MMC.h>
#include <Wire.h>
#include <I2C_RTC.h>
#include <ESP_I2S.h>
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include <WiFi.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Freenove_WS2812_Lib_for_ESP32.h>
#include <FT6336U.h>

#define FNK0104AB_2P8_240x320_ILI9341
#include <TFT_eSPI.h>

static constexpr uint16_t SCREEN_WIDTH = 240;
static constexpr uint16_t SCREEN_HEIGHT = 320;
static constexpr uint8_t BAT_ADC_PIN = 9;
static constexpr uint8_t KEY_PIN = 0;
static constexpr uint8_t DISPLAY_BACKLIGHT_PIN = 45;
static constexpr uint8_t LED_PIN = 42;
static constexpr uint8_t I2C_SDA = 16;
static constexpr uint8_t I2C_SCL = 15;
static constexpr uint8_t TOUCH_RST_PIN = 18;
static constexpr uint8_t TOUCH_INT_PIN = 17;

static constexpr uint8_t SD_CLK = 38;
static constexpr uint8_t SD_CMD = 40;
static constexpr uint8_t SD_D0 = 39;
static constexpr uint8_t SD_D1 = 41;
static constexpr uint8_t SD_D2 = 48;
static constexpr uint8_t SD_D3 = 47;

static constexpr uint8_t I2S_MCK = 4;
static constexpr uint8_t I2S_BCK = 5;
static constexpr uint8_t I2S_DIN = 6;
static constexpr uint8_t I2S_DOUT = 8;
static constexpr uint8_t I2S_WS = 7;
static constexpr uint8_t AMP_ENABLE = 1;
static constexpr uint8_t GPS_UART_RX_PIN = 44;
static constexpr uint8_t GPS_UART_TX_PIN = 43;

static constexpr uint8_t LED_CHANNEL = 0;
static constexpr uint8_t ES8311_I2C_ADDRESS = 0x18;
static constexpr uint8_t FT6336U_I2C_ADDRESS = 0x38;
static constexpr uint8_t RTC_I2C_ADDRESS = 0x68;
static constexpr uint32_t GPS_UART_BAUD = 9600;
static constexpr uint32_t GPS_DATA_TIMEOUT_MS = 5000;
static constexpr uint32_t GPS_CLOCK_REFRESH_MS = 50;
static constexpr uint32_t GPS_MILLISECONDS_PER_DAY = 86400000UL;
static constexpr size_t GPS_NMEA_LINE_SIZE = 128;
static constexpr uint8_t RTC_INPUT_DIGITS = 14;
static constexpr char STARTUP_PASSCODE[] = "15350";
static constexpr uint8_t STARTUP_PASSCODE_LENGTH =
    sizeof(STARTUP_PASSCODE) - 1;
static constexpr size_t NOTE_BUFFER_SIZE = 512;
static constexpr uint16_t GPS_COORDINATE_FILE_LIMIT = 128;
static constexpr uint8_t GPS_COORDINATES_PER_PAGE = 6;
static constexpr uint8_t NOTE_VISIBLE_LINES = 8;
static constexpr uint8_t NOTE_LINE_LENGTH = 37;
static constexpr uint8_t NOTE_LINE_BUFFER_SIZE = NOTE_LINE_LENGTH + 1;
static constexpr uint16_t NOTE_FILE_LIMIT = 999;
static constexpr uint8_t NOTE_FILES_PER_PAGE = 6;
static constexpr uint8_t NOTE_KEY_WIDTH = 60;
static constexpr uint8_t NOTE_KEY_ROW_HEIGHT = 28;
static constexpr uint8_t NOTE_KEY_ROW_SPACING = 32;
static constexpr uint8_t NOTE_KEY_TOP = 100;
static constexpr uint32_t SENSOR_INTERVAL_MS = 1000;
static constexpr uint32_t TOUCH_INTERVAL_MS = 40;
static constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
static constexpr uint32_t AUDIO_INPUT_STALL_MS = 10000;
static constexpr uint32_t BATTERY_TREND_INTERVAL_MS = 30000;
static constexpr uint16_t BATTERY_CHARGING_RISE_MV = 15;
static constexpr uint32_t AUDIO_SAMPLE_RATE_HZ = 16000;
static constexpr uint32_t AUDIO_ANALYSIS_SAMPLE_RATE_HZ = 48000;
static constexpr uint16_t AUDIO_BITS_PER_SAMPLE = 16;
static constexpr uint16_t WAV_HEADER_SIZE = 44;
// Keep each RIFF/WAV segment below the 32-bit file-size ceiling and chunk-aligned.
static constexpr uint32_t MAX_WAV_DATA_BYTES = 0xFFFFF000UL;
static constexpr uint8_t AUDIO_VOLUME_STEP = 10;
static constexpr size_t AUDIO_IO_CHUNK_SIZE = 4096;
static constexpr uint16_t AUDIO_RECORDING_LIMIT = 999;
static constexpr uint8_t AUDIO_FILES_PER_PAGE = 5;
static constexpr uint16_t AUDIO_FFT_SIZE = 2048;
static constexpr uint16_t AUDIO_ANALYSIS_MAX_BIN =
    (20000UL * AUDIO_FFT_SIZE) / AUDIO_ANALYSIS_SAMPLE_RATE_HZ;
static constexpr uint8_t AUDIO_SPECTRUM_BAR_COUNT = 40;
static constexpr uint8_t STATUS_ROW_COUNT = 8;
static constexpr uint8_t LED_BRIGHTNESS_STEP = 15;
static constexpr uint8_t WIFI_CHANNEL_MAX = 14;
static constexpr uint32_t WIFI_SCAN_TIMEOUT_MS = 20000;
static constexpr uint8_t WIFI_NETWORK_LIMIT = 32;
static constexpr uint8_t WIFI_NETWORKS_PER_PAGE = 5;
static constexpr uint8_t BLE_DEVICE_LIMIT = 32;
static constexpr uint8_t BLE_DEVICES_PER_PAGE = 5;
static constexpr uint32_t BLE_SCAN_SECONDS = 5;

enum StatusRow : uint8_t {
  DISPLAY_ROW,
  TOUCH_ROW,
  BATTERY_ROW,
  BOOT_ROW,
  RGB_ROW,
  SD_ROW,
  AUDIO_ROW,
  MIC_ROW
};

enum MenuPage : uint8_t {
  MAIN_MENU,
  SENSOR_MENU,
  LED_MENU,
  RADIO_MENU,
  WIRELESS_MENU,
  AUDIO_ANALYZER_MENU,
  AUDIO_MENU,
  NOTES_MENU,
  NOTES_LIST_MENU,
  BATTERY_MENU,
  GPS_MENU,
  GPS_COORDINATES_MENU,
  GPS_COORDINATE_VIEW_MENU,
  RTC_MENU,
  RTC_SET_MENU,
  INFO_MENU,
  WLAN_RESULTS_MENU,
  BLE_RESULTS_MENU,
  POWER_OFF_CONFIRM_MENU
};

enum BatteryChargeState : uint8_t {
  BATTERY_CHARGE_UNKNOWN,
  BATTERY_CHARGE_RISING,
  BATTERY_CHARGE_NOT_RISING
};

struct LedColorChoice {
  const char *label;
  uint8_t red;
  uint8_t green;
  uint8_t blue;
  uint16_t displayColor;
  uint16_t textColor;
};

struct WifiNetworkInfo {
  char ssid[33];
  char bssid[18];
  uint16_t frequencyMHz;
  int16_t rssi;
};

struct BleDeviceInfo {
  char name[33];
  char address[18];
  int16_t rssi;
};

struct AudioRecordingInfo {
  uint16_t number;
  uint32_t fileSize;
};

struct RtcDateTime {
  uint16_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
};

enum RtcWriteResult : uint8_t {
  RTC_WRITE_SUCCESS,
  RTC_WRITE_INVALID,
  RTC_WRITE_NOT_FOUND,
  RTC_WRITE_VERIFY_FAILED
};

static constexpr LedColorChoice LED_COLORS[] = {
    {"OFF", 0, 0, 0, TFT_DARKGREY, TFT_WHITE},
    {"RED", 255, 0, 0, TFT_RED, TFT_WHITE},
    {"GREEN", 0, 255, 0, TFT_GREEN, TFT_BLACK},
    {"BLUE", 0, 0, 255, TFT_BLUE, TFT_WHITE},
    {"YELLOW", 255, 255, 0, TFT_YELLOW, TFT_BLACK},
    {"CYAN", 0, 255, 255, TFT_CYAN, TFT_BLACK},
    {"MAGENTA", 255, 0, 255, TFT_MAGENTA, TFT_WHITE},
    {"WHITE", 255, 255, 255, TFT_WHITE, TFT_BLACK},
    {"ORANGE", 255, 80, 0, TFT_ORANGE, TFT_BLACK},
};

TFT_eSPI tft(SCREEN_WIDTH, SCREEN_HEIGHT);
FT6336U touchController(I2C_SDA, I2C_SCL, TOUCH_RST_PIN, TOUCH_INT_PIN);
FT6336U_TouchPointType touchPoints;
Freenove_ESP32_WS2812 statusLed(1, LED_PIN, LED_CHANNEL, TYPE_GRB);
I2SClass codecI2S;
HardwareSerial gpsUart(1);
DS3231 rtcDs3231;

char statusText[STATUS_ROW_COUNT][48] = {
    "Display: waiting", "Touch: waiting", "Battery: waiting",
    "BOOT button: waiting", "RGB LED: waiting", "SD card: waiting",
    "Audio codec: waiting", "Voice: open AUDIO RECORDER"};
uint16_t statusColor[STATUS_ROW_COUNT] = {
    TFT_YELLOW, TFT_WHITE, TFT_WHITE, TFT_WHITE,
    TFT_WHITE, TFT_WHITE, TFT_WHITE, TFT_WHITE};

bool sdMounted = false;
bool codecReady = false;
uint16_t nextVoiceRecordingNumber = 1;
AudioRecordingInfo audioRecordings[AUDIO_RECORDING_LIMIT] = {};
uint16_t audioRecordingCount = 0;
uint16_t selectedAudioRecording = 0;
uint16_t audioPageIndex = 0;
File activeRecordingFile;
File activePlaybackFile;
uint8_t audioIoBuffer[AUDIO_IO_CHUNK_SIZE] = {};
char activeAudioPath[16] = {};
uint32_t audioDataBytes = 0;
uint32_t playbackBytesRemaining = 0;
uint16_t audioRecordingPendingBytes = 0;
uint16_t audioAnalysisPendingBytes = 0;
uint32_t lastAudioInputProgressAt = 0;
uint32_t lastAnalyzerInputProgressAt = 0;
uint32_t audioRecordingStartedAt = 0;
uint32_t audioPauseStartedAt = 0;
uint32_t audioPausedDuration = 0;
uint32_t playbackDataBytesTotal = 0;
uint32_t lastAudioStatusRefresh = 0;
uint16_t activeRecordingNumber = 0;
uint8_t audioVolumePercent = 85;
bool audioRecording = false;
bool audioPlaying = false;
bool audioPaused = false;
bool audioVolumeWriteFailed = false;
bool deleteConfirmation = false;
char audioStatusText[48] = "Ready";
uint16_t audioStatusColor = TFT_WHITE;
char noteBuffer[NOTE_BUFFER_SIZE] = {};
char noteStatus[32] = "Type a note";
bool noteDirty = false;
uint32_t noteFileNumbers[NOTE_FILE_LIMIT] = {};
uint16_t noteFileCount = 0;
uint16_t selectedNoteFile = 0;
uint16_t noteFilePageIndex = 0;
bool noteFileListTruncated = false;
char noteFileListStatus[32] = "Open saved notes";
float batteryVoltage = 0.0f;
uint16_t batteryMillivolts = 0;
uint8_t batteryPercentage = 0;
BatteryChargeState batteryChargeState = BATTERY_CHARGE_UNKNOWN;
uint16_t batteryTrendReferenceMv = 0;
uint32_t batteryTrendReferenceAt = 0;
bool batteryTrendReferenceReady = false;
char gpsNmeaLine[GPS_NMEA_LINE_SIZE] = {};
size_t gpsNmeaLineLength = 0;
uint32_t gpsRxByteCount = 0;
uint32_t gpsLastDisplayedRxByteCount = 0;
uint32_t gpsLastSentenceAt = 0;
uint32_t lastGpsDisplayAt = 0;
uint32_t gpsClockBaseMs = 0;
uint32_t gpsClockReceivedAt = 0;
uint32_t lastGpsClockDisplayAt = 0;
uint32_t gpsCoordinateFileNumbers[GPS_COORDINATE_FILE_LIMIT] = {};
uint16_t gpsCoordinateFileCount = 0;
uint16_t selectedGpsCoordinateFile = 0;
uint16_t gpsCoordinatePageIndex = 0;
char gpsTimestamp[40] = "GPS time unavailable";
char gpsCoordinateStatus[40] = {};
char gpsCoordinateContent[256] = {};
bool gpsTimestampValid = false;
bool gpsCoordinateListTruncated = false;
uint8_t gpsSatellites = 0;
double gpsLatitude = 0.0;
double gpsLongitude = 0.0;
float gpsAltitudeMeters = 0.0f;
bool gpsHasData = false;
bool gpsFixValid = false;
bool gpsAltitudeValid = false;
bool gpsDiscardLine = false;
bool gpsUiRefreshPending = false;
char rtcStatus[48] = "Checking RTC at 0x68";
char rtcBusStatus[48] = "I2C scan pending";
char rtcInput[RTC_INPUT_DIGITS + 1] = {};
uint8_t rtcInputLength = 0;
uint32_t lastRtcDisplayAt = 0;
bool rtcAvailable = false;
bool rtcClockStopped = false;
bool rtcShowSetSuccess = false;
RtcDateTime rtcCurrent = {};
bool audioAnalyzing = false;
uint16_t audioAnalysisSampleCount = 0;
float audioFftReal[AUDIO_FFT_SIZE] = {};
float audioFftImag[AUDIO_FFT_SIZE] = {};
float audioFftMagnitude[AUDIO_FFT_SIZE / 2 + 1] = {};
uint8_t audioSpectrumBars[AUDIO_SPECTRUM_BAR_COUNT] = {};
uint8_t audioPeakBar = 0;
float measuredAudioFrequency = 0.0f;
bool audioSignalDetected = false;
uint32_t lastAudioGraphRefresh = 0;
char audioAnalyzerStatus[48] = "Ready";
uint32_t lastBatteryRead = 0;
uint32_t lastButtonRead = 0;
uint32_t lastTouchRead = 0;
uint32_t lastTouchStatusUpdate = 0;
uint32_t buttonChangedAt = 0;
bool buttonState = HIGH;
bool buttonCandidate = HIGH;
bool touchActive = false;
bool touchReadFailed = false;
bool passcodeUnlocked = false;
char passcodeInput[sizeof(STARTUP_PASSCODE)] = {};
uint8_t passcodeLength = 0;
char passcodeStatus[32] = "Enter the 5-digit code";
MenuPage currentPage = MAIN_MENU;
uint8_t selectedLedColor = 0;
uint8_t ledBrightness = 30;
uint16_t wifiChannelCounts[WIFI_CHANNEL_MAX + 1] = {};
uint16_t wifiTotalCount = 0;
int16_t wifiStrongestRssi[WIFI_CHANNEL_MAX + 1] = {};
WifiNetworkInfo wifiNetworks[WIFI_NETWORK_LIMIT] = {};
uint8_t wifiNetworkCount = 0;
uint8_t wifiPageIndex = 0;
bool wifiEnabled = false;
bool wifiScanDone = false;
bool wifiScanFailed = false;
bool wifiScanning = false;
uint32_t wifiScanStartedAt = 0;
uint32_t bleDeviceCount = 0;
int16_t bleStrongestRssi = -127;
BleDeviceInfo bleDevices[BLE_DEVICE_LIMIT] = {};
uint8_t bleStoredDeviceCount = 0;
uint8_t blePageIndex = 0;
bool bluetoothEnabled = false;
bool bleScanDone = false;
bool bleScanFailed = false;
bool bleScanning = false;
bool bleInitialized = false;
volatile bool bleScanFinished = false;
bool scanBleAfterWifi = false;
uint32_t bleScanStartedAt = 0;
BLEScan *bleScanner = nullptr;

static void storeBleDevice(const String &name, const String &address,
                           int16_t rssi) {
  for (uint8_t i = 0; i < bleStoredDeviceCount; ++i) {
    BleDeviceInfo &stored = bleDevices[i];
    if (strncmp(stored.address, address.c_str(), sizeof(stored.address)) == 0) {
      if (rssi > stored.rssi) {
        stored.rssi = rssi;
      }
      if ((stored.name[0] == '\0' ||
           strcmp(stored.name, "(unnamed)") == 0) &&
          name.length() > 0) {
        name.toCharArray(stored.name, sizeof(stored.name));
      }
      return;
    }
  }

  if (bleStoredDeviceCount >= BLE_DEVICE_LIMIT) {
    return;
  }
  BleDeviceInfo &stored = bleDevices[bleStoredDeviceCount++];
  name.toCharArray(stored.name, sizeof(stored.name));
  if (stored.name[0] == '\0') {
    snprintf(stored.name, sizeof(stored.name), "(unnamed)");
  }
  address.toCharArray(stored.address, sizeof(stored.address));
  stored.rssi = rssi;
}

class PassiveBleScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice device) override {
    ++bleDeviceCount;
    const int16_t rssi = device.getRSSI();
    if (rssi > bleStrongestRssi) {
      bleStrongestRssi = rssi;
    }
    String name;
    if (device.haveName()) {
      name = device.getName();
    }
    storeBleDevice(name, device.getAddress().toString(), rssi);
  }
};

PassiveBleScanCallbacks bleScanCallbacks;

static void onBleScanComplete(BLEScanResults) {
  bleScanFinished = true;
}

static void setStatus(StatusRow row, uint16_t color, const char *text);
static void drawAudioAnalyzerMenu();

static void drawStatusRow(uint8_t row) {
  const int16_t y = 30 + row * 16;
  tft.fillRect(5, y, SCREEN_WIDTH - 10, 14, TFT_BLACK);
  tft.setTextColor(statusColor[row], TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(9, y + 3);
  tft.print(statusText[row]);
  tft.drawFastHLine(5, y + 15, SCREEN_WIDTH - 10, TFT_DARKGREY);
}

static void setStatus(StatusRow row, uint16_t color, const char *text) {
  snprintf(statusText[row], sizeof(statusText[row]), "%s", text);
  statusColor[row] = color;
  if (currentPage == SENSOR_MENU) {
    drawStatusRow(row);
  }
}

static void drawMenuButton(int16_t x, int16_t y, int16_t width,
                           int16_t height, const char *label,
                           uint16_t color, uint16_t textColor = TFT_WHITE) {
  tft.fillRoundRect(x, y, width, height, 4, color);
  tft.drawRoundRect(x, y, width, height, 4, TFT_WHITE);
  tft.setTextColor(textColor, color);
  tft.drawCentreString(label, x + width / 2, y + (height - 16) / 2, 2);
}

static void drawHeader(const char *title) {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, SCREEN_WIDTH, 26, TFT_BLUE);
  tft.setTextColor(TFT_WHITE, TFT_BLUE);
  tft.drawCentreString(title, SCREEN_WIDTH / 2, 5, 2);
}

static uint32_t audioRecordingElapsedMs() {
  const uint32_t now = millis();
  const uint32_t currentPause =
      audioPaused ? now - audioPauseStartedAt : 0;
  return now - audioRecordingStartedAt - audioPausedDuration - currentPause;
}

static void drawAudioStatusLine() {
  tft.fillRect(5, 29, SCREEN_WIDTH - 10, 23, TFT_BLACK);
  tft.setTextColor(audioVolumeWriteFailed ? TFT_RED : audioStatusColor,
                   TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(8, 33);
  if (audioVolumeWriteFailed) {
    tft.print("Speaker volume write failed");
  } else if (audioRecording) {
    const uint32_t elapsedSeconds = audioRecordingElapsedMs() / 1000;
    char text[48];
    snprintf(text, sizeof(text), "%s %lu:%02lu:%02lu",
             audioPaused ? "REC PAUSED" : "REC",
             static_cast<unsigned long>(elapsedSeconds / 3600),
             static_cast<unsigned long>((elapsedSeconds / 60) % 60),
             static_cast<unsigned long>(elapsedSeconds % 60));
    tft.print(text);
  } else if (audioPlaying) {
    const uint32_t playedSeconds =
        playbackDataBytesTotal > playbackBytesRemaining
            ? (playbackDataBytesTotal - playbackBytesRemaining) /
                  (AUDIO_SAMPLE_RATE_HZ * (AUDIO_BITS_PER_SAMPLE / 8))
            : 0;
    const uint32_t totalSeconds =
        playbackDataBytesTotal /
        (AUDIO_SAMPLE_RATE_HZ * (AUDIO_BITS_PER_SAMPLE / 8));
    char text[48];
    snprintf(text, sizeof(text), "%s %02lu:%02lu/%02lu:%02lu",
             audioPaused ? "PLAY PAUSED" : "PLAY",
             static_cast<unsigned long>(playedSeconds / 60),
             static_cast<unsigned long>(playedSeconds % 60),
             static_cast<unsigned long>(totalSeconds / 60),
             static_cast<unsigned long>(totalSeconds % 60));
    tft.print(text);
  } else {
    tft.print(audioStatusText);
  }

  char volumeText[16];
  snprintf(volumeText, sizeof(volumeText), "VOL %u%%",
           static_cast<unsigned>(audioVolumePercent));
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawRightString(volumeText, SCREEN_WIDTH - 7, 33, 1);

  char telemetry[48];
  if (batteryTrendReferenceReady) {
    snprintf(telemetry, sizeof(telemetry), "BAT %u%% %.2fV  RGB %s %u%%",
             static_cast<unsigned>(batteryPercentage), batteryVoltage,
             LED_COLORS[selectedLedColor].label,
             static_cast<unsigned>(ledBrightness));
  } else {
    snprintf(telemetry, sizeof(telemetry), "BAT --  RGB %s %u%%",
             LED_COLORS[selectedLedColor].label,
             static_cast<unsigned>(ledBrightness));
  }
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(8, 43);
  tft.print(telemetry);
}

static void setAudioStatus(uint16_t color, const char *text) {
  snprintf(audioStatusText, sizeof(audioStatusText), "%s", text);
  audioStatusColor = color;
  if (currentPage == AUDIO_MENU) {
    drawAudioStatusLine();
  }
}

static uint8_t batteryPercentFromVoltage(float voltage) {
  if (voltage <= 3.3f) {
    return 0;
  }
  if (voltage >= 4.2f) {
    return 100;
  }
  return static_cast<uint8_t>(((voltage - 3.3f) / 0.9f) * 100.0f + 0.5f);
}

static void sampleBattery() {
  uint32_t adcMillivoltTotal = 0;
  for (uint8_t sample = 0; sample < 8; ++sample) {
    adcMillivoltTotal += analogReadMilliVolts(BAT_ADC_PIN);
  }
  batteryMillivolts =
      static_cast<uint16_t>((adcMillivoltTotal * 2 + 4) / 8);
  batteryVoltage = batteryMillivolts / 1000.0f;
  batteryPercentage = batteryPercentFromVoltage(batteryVoltage);

  const uint32_t now = millis();
  if (!batteryTrendReferenceReady) {
    batteryTrendReferenceMv = batteryMillivolts;
    batteryTrendReferenceAt = now;
    batteryTrendReferenceReady = true;
  } else if (now - batteryTrendReferenceAt >= BATTERY_TREND_INTERVAL_MS) {
    const int32_t voltageChangeMv =
        static_cast<int32_t>(batteryMillivolts) - batteryTrendReferenceMv;
    if (voltageChangeMv >= BATTERY_CHARGING_RISE_MV) {
      batteryChargeState = BATTERY_CHARGE_RISING;
    } else if (voltageChangeMv <= -BATTERY_CHARGING_RISE_MV) {
      batteryChargeState = BATTERY_CHARGE_NOT_RISING;
    } else {
      batteryChargeState = BATTERY_CHARGE_UNKNOWN;
    }
    batteryTrendReferenceMv = batteryMillivolts;
    batteryTrendReferenceAt = now;
  }

  const char *chargeText =
      batteryChargeState == BATTERY_CHARGE_RISING
          ? "charging likely"
          : batteryChargeState == BATTERY_CHARGE_NOT_RISING
                ? "not rising"
                : "status unknown";
  char text[48];
  snprintf(text, sizeof(text), "Battery: %u%% %u mV; %s",
           static_cast<unsigned>(batteryPercentage),
           static_cast<unsigned>(batteryMillivolts), chargeText);
  setStatus(BATTERY_ROW, TFT_WHITE, text);
  if (currentPage == AUDIO_MENU) {
    drawAudioStatusLine();
  }
}

static void drawBatteryMenu() {
  drawHeader("BATTERY LEVEL");
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Estimated Li-ion state of charge",
                       SCREEN_WIDTH / 2, 48, 1);
  char percentText[12];
  snprintf(percentText, sizeof(percentText), "%u%%",
           static_cast<unsigned>(batteryPercentage));
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawCentreString(percentText, SCREEN_WIDTH / 2, 83, 4);
  char voltageText[32];
  snprintf(voltageText, sizeof(voltageText), "Battery: %u mV",
           static_cast<unsigned>(batteryMillivolts));
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(voltageText, SCREEN_WIDTH / 2, 145, 2);
  const char *chargeText =
      batteryChargeState == BATTERY_CHARGE_RISING
          ? "Charging likely (voltage rising)"
          : batteryChargeState == BATTERY_CHARGE_NOT_RISING
                ? "No charging rise detected"
                : "Charging status unknown";
  tft.setTextColor(batteryChargeState == BATTERY_CHARGE_RISING
                       ? TFT_GREEN
                       : TFT_YELLOW,
                   TFT_BLACK);
  tft.drawCentreString(chargeText, SCREEN_WIDTH / 2, 183, 1);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.drawCentreString("Charge status inferred from voltage trend",
                       SCREEN_WIDTH / 2, 204, 1);

  tft.drawRoundRect(19, 229, 202, 20, 3, TFT_WHITE);
  tft.fillRect(21, 231, 198, 16, TFT_BLACK);
  const uint16_t fillWidth =
      static_cast<uint16_t>(198 * batteryPercentage / 100);
  if (fillWidth > 0) {
    tft.fillRect(21, 231, fillWidth, 16,
                 batteryPercentage < 20 ? TFT_RED : TFT_GREEN);
  }
  drawMenuButton(5, 278, 230, 34, "BACK TO MENU", TFT_DARKGREY);
}

static double nmeaCoordinateToDecimal(const char *value,
                                      bool isLatitude) {
  if (value == nullptr || value[0] == '\0') {
    return NAN;
  }
  char *end = nullptr;
  const double raw = strtod(value, &end);
  if (*end != '\0' || !isfinite(raw) || raw < 0.0) {
    return NAN;
  }
  const double degrees = floor(raw / 100.0);
  const double minutes = raw - degrees * 100.0;
  const double maxDegrees = isLatitude ? 90.0 : 180.0;
  if (minutes >= 60.0 || degrees > maxDegrees ||
      (degrees == maxDegrees && minutes != 0.0)) {
    return NAN;
  }
  return degrees + minutes / 60.0;
}

static bool isValidNmeaChecksum(const char *line) {
  if (line == nullptr || line[0] != '$') {
    return false;
  }
  const char *checksumStart = strchr(line, '*');
  if (checksumStart == nullptr) {
    return true;
  }
  if (checksumStart[1] == '\0' || checksumStart[2] == '\0') {
    return false;
  }
  char *checksumEnd = nullptr;
  const long expected = strtol(checksumStart + 1, &checksumEnd, 16);
  if (checksumEnd != checksumStart + 3 || *checksumEnd != '\0' ||
      expected < 0 || expected > 255) {
    return false;
  }
  uint8_t actual = 0;
  for (const char *character = line + 1; character < checksumStart;
       ++character) {
    actual ^= static_cast<uint8_t>(*character);
  }
  return actual == static_cast<uint8_t>(expected);
}

static bool readNmeaDigits(const char *text, size_t count,
                           uint8_t &value) {
  uint16_t parsed = 0;
  for (size_t i = 0; i < count; ++i) {
    if (text[i] < '0' || text[i] > '9') {
      return false;
    }
    parsed = parsed * 10 + static_cast<uint8_t>(text[i] - '0');
  }
  value = static_cast<uint8_t>(parsed);
  return true;
}

static void processGpsNmeaLine(char *line) {
  if (!isValidNmeaChecksum(line)) {
    return;
  }
  char *checksumStart = strchr(line, '*');
  if (checksumStart != nullptr) {
    *checksumStart = '\0';
  }

  char *fields[16] = {};
  uint8_t fieldCount = 1;
  fields[0] = line;
  for (char *character = line; *character != '\0'; ++character) {
    if (*character == ',') {
      *character = '\0';
      if (fieldCount < sizeof(fields) / sizeof(fields[0])) {
        fields[fieldCount++] = character + 1;
      }
    }
  }
  const size_t sentenceLength = strlen(fields[0]);
  if (sentenceLength < 6) {
    return;
  }

  const char *sentenceType = fields[0] + sentenceLength - 3;
  if (strcmp(sentenceType, "RMC") == 0 && fieldCount >= 10 &&
      (fields[2][0] == 'A' || fields[2][0] == 'V') &&
      strlen(fields[1]) >= 6 &&
      strlen(fields[9]) == 6) {
    uint8_t hour, minute, second, day, month, year;
    uint16_t milliseconds = 0;
    const char *fraction = fields[1] + 6;
    bool validFraction = true;
    if (*fraction != '\0') {
      if (*fraction != '.' || fraction[1] == '\0') {
        validFraction = false;
      } else {
        uint16_t placeValue = 100;
        for (const char *digit = fraction + 1; *digit != '\0'; ++digit) {
          if (*digit < '0' || *digit > '9') {
            validFraction = false;
            break;
          }
          if (placeValue > 0) {
            milliseconds +=
                static_cast<uint16_t>(*digit - '0') * placeValue;
            placeValue /= 10;
          }
        }
      }
    }
    if (readNmeaDigits(fields[1], 2, hour) &&
        readNmeaDigits(fields[1] + 2, 2, minute) &&
        readNmeaDigits(fields[1] + 4, 2, second) &&
        readNmeaDigits(fields[9], 2, day) &&
        readNmeaDigits(fields[9] + 2, 2, month) &&
        readNmeaDigits(fields[9] + 4, 2, year) &&
        validFraction &&
        hour < 24 && minute < 60 && second < 60 &&
        day >= 1 && day <= 31 && month >= 1 && month <= 12) {
      const uint16_t fullYear = year >= 80 ? 1900 + year : 2000 + year;
        gpsClockBaseMs =
            ((static_cast<uint32_t>(hour) * 60 + minute) * 60 + second) *
                1000 +
            milliseconds;
        gpsClockReceivedAt = millis();
      snprintf(gpsTimestamp, sizeof(gpsTimestamp),
               "%04u-%02u-%02u %02u:%02u:%02u.%03u UTC",
               static_cast<unsigned>(fullYear), static_cast<unsigned>(month),
               static_cast<unsigned>(day), static_cast<unsigned>(hour),
               static_cast<unsigned>(minute), static_cast<unsigned>(second),
               static_cast<unsigned>(milliseconds));
      gpsTimestampValid = true;
      gpsUiRefreshPending = true;
    }
    return;
  }

  if (strcmp(sentenceType, "GGA") != 0 || fieldCount < 10) {
    return;
  }
  char *qualityEnd = nullptr;
  char *satellitesEnd = nullptr;
  const long quality = strtol(fields[6], &qualityEnd, 10);
  const long satellites = strtol(fields[7], &satellitesEnd, 10);
  if (fields[6][0] == '\0' || *qualityEnd != '\0' ||
      fields[7][0] == '\0' || *satellitesEnd != '\0' ||
      quality < 0 || quality > 8 || satellites < 0 || satellites > 99) {
    return;
  }

  gpsLastSentenceAt = millis();
  gpsHasData = true;
  gpsSatellites = static_cast<uint8_t>(satellites);
  gpsFixValid = quality > 0;
  gpsAltitudeValid = false;
  if (gpsFixValid) {
    double latitude = nmeaCoordinateToDecimal(fields[2], true);
    double longitude = nmeaCoordinateToDecimal(fields[4], false);
    if (fields[3][0] == 'S') {
      latitude = -latitude;
    } else if (fields[3][0] != 'N') {
      latitude = NAN;
    }
    if (fields[5][0] == 'W') {
      longitude = -longitude;
    } else if (fields[5][0] != 'E') {
      longitude = NAN;
    }
    gpsFixValid = isfinite(latitude) && isfinite(longitude);
    if (gpsFixValid) {
      gpsLatitude = latitude;
      gpsLongitude = longitude;
      char *altitudeEnd = nullptr;
      const float altitude = strtof(fields[9], &altitudeEnd);
      if (fields[9][0] != '\0' && *altitudeEnd == '\0' &&
          isfinite(altitude)) {
        gpsAltitudeMeters = altitude;
        gpsAltitudeValid = true;
      }
    }
  }
  gpsUiRefreshPending = true;
}

static void serviceGps() {
  while (gpsUart.available() > 0) {
    const int incoming = gpsUart.read();
    if (incoming < 0) {
      break;
    }
    ++gpsRxByteCount;
    const char character = static_cast<char>(incoming);
    if (character == '\r') {
      continue;
    }
    if (character == '\n') {
      if (!gpsDiscardLine && gpsNmeaLineLength > 0) {
        gpsNmeaLine[gpsNmeaLineLength] = '\0';
        processGpsNmeaLine(gpsNmeaLine);
      }
      gpsNmeaLineLength = 0;
      gpsDiscardLine = false;
      continue;
    }
    if (gpsDiscardLine) {
      continue;
    }
    if (gpsNmeaLineLength + 1 >= sizeof(gpsNmeaLine)) {
      gpsNmeaLineLength = 0;
      gpsDiscardLine = true;
      continue;
    }
    gpsNmeaLine[gpsNmeaLineLength++] = character;
  }

  const uint32_t now = millis();
  if (gpsHasData && now - gpsLastSentenceAt >= GPS_DATA_TIMEOUT_MS) {
    gpsHasData = false;
    gpsFixValid = false;
    gpsAltitudeValid = false;
    gpsUiRefreshPending = true;
  }
  if (currentPage == GPS_MENU &&
      (gpsUiRefreshPending ||
       gpsRxByteCount != gpsLastDisplayedRxByteCount) &&
      now - lastGpsDisplayAt >= 1000) {
    lastGpsDisplayAt = now;
    gpsUiRefreshPending = false;
    gpsLastDisplayedRxByteCount = gpsRxByteCount;
    drawGpsDataArea();
  }
  if (currentPage == GPS_MENU &&
      now - lastGpsClockDisplayAt >= GPS_CLOCK_REFRESH_MS) {
    drawGpsClock();
  }
}

static void formatCoordinateDms(double coordinate, bool latitude,
                                char *output, size_t outputSize) {
  const bool negative = signbit(coordinate);
  const double absolute = fabs(coordinate);
  long degrees = static_cast<long>(floor(absolute));
  double minutesWithSeconds = (absolute - degrees) * 60.0;
  long minutes = static_cast<long>(floor(minutesWithSeconds));
  double seconds = (minutesWithSeconds - minutes) * 60.0;
  if (seconds >= 59.995) {
    seconds = 0.0;
    ++minutes;
  }
  if (minutes >= 60) {
    minutes = 0;
    ++degrees;
  }
  const char hemisphere =
      latitude ? (negative ? 'S' : 'N') : (negative ? 'W' : 'E');
  snprintf(output, outputSize, "%0*ldd %02ld' %05.2f\" %c",
           latitude ? 2 : 3, degrees, minutes, seconds, hemisphere);
}

static void drawGpsMenu() {
  drawHeader("GPS / GNSS");
  drawGpsDataArea();
  drawMenuButton(5, 224, 110, 34, "SAVE COORDS",
                 gpsFixValid ? TFT_DARKGREEN : TFT_DARKGREY);
  drawMenuButton(125, 224, 110, 34, "VIEW SAVED", TFT_DARKCYAN);
  drawMenuButton(5, 278, 230, 34, "BACK TO MENU", TFT_DARKGREY);
}

static void drawGpsClock() {
  const uint32_t now = millis();
  lastGpsClockDisplayAt = now;
  tft.fillRect(4, 153, SCREEN_WIDTH - 8, 14, TFT_BLACK);
  char text[40];
  if (gpsTimestampValid &&
      now - gpsClockReceivedAt <= GPS_DATA_TIMEOUT_MS) {
    const uint32_t timeOfDay =
        (gpsClockBaseMs + now - gpsClockReceivedAt) %
        GPS_MILLISECONDS_PER_DAY;
    const uint32_t hour = timeOfDay / 3600000UL;
    const uint32_t minute = (timeOfDay / 60000UL) % 60;
    const uint32_t second = (timeOfDay / 1000UL) % 60;
    const uint32_t milliseconds = timeOfDay % 1000;
    snprintf(text, sizeof(text), "GPS UTC: %02lu:%02lu:%02lu:%03lu",
             static_cast<unsigned long>(hour),
             static_cast<unsigned long>(minute),
             static_cast<unsigned long>(second),
             static_cast<unsigned long>(milliseconds));
  } else {
    snprintf(text, sizeof(text), "GPS UTC: --:--:--:---");
  }
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(text, SCREEN_WIDTH / 2, 157, 1);
}

static void drawGpsDataArea() {
  tft.fillRect(4, 38, SCREEN_WIDTH - 8, 20, TFT_BLACK);
  tft.fillRect(4, 58, SCREEN_WIDTH - 8, 22, TFT_BLACK);
  tft.fillRect(4, 84, SCREEN_WIDTH - 8, 17, TFT_BLACK);
  tft.fillRect(4, 102, SCREEN_WIDTH - 8, 17, TFT_BLACK);
  tft.fillRect(4, 124, SCREEN_WIDTH - 8, 23, TFT_BLACK);
  tft.fillRect(4, 153, SCREEN_WIDTH - 8, 14, TFT_BLACK);
  tft.fillRect(4, 180, SCREEN_WIDTH - 8, 14, TFT_BLACK);
  tft.fillRect(4, 200, SCREEN_WIDTH - 8, 18, TFT_BLACK);
  const char *status = !gpsHasData
                           ? gpsRxByteCount == 0
                                 ? "No UART bytes; check wiring"
                                 : "UART bytes; waiting for GGA"
                           : gpsFixValid ? "Position fix available"
                                         : "Searching for satellites";
  tft.setTextColor(gpsFixValid ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  tft.drawCentreString(status, SCREEN_WIDTH / 2, 42, 2);

  char value[48];
  if (gpsHasData) {
    snprintf(value, sizeof(value), "Satellites: %u",
             static_cast<unsigned>(gpsSatellites));
  } else {
    snprintf(value, sizeof(value), "Satellites: --");
  }
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(value, SCREEN_WIDTH / 2, 60, 2);

  if (gpsFixValid) {
    char dms[40];
    formatCoordinateDms(gpsLatitude, true, dms, sizeof(dms));
    snprintf(value, sizeof(value), "LAT %s", dms);
  } else {
    snprintf(value, sizeof(value), "LAT --");
  }
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawCentreString(value, SCREEN_WIDTH / 2, 88, 1);

  if (gpsFixValid) {
    char dms[40];
    formatCoordinateDms(gpsLongitude, false, dms, sizeof(dms));
    snprintf(value, sizeof(value), "LON %s", dms);
  } else {
    snprintf(value, sizeof(value), "LON --");
  }
  tft.drawCentreString(value, SCREEN_WIDTH / 2, 106, 1);

  if (gpsAltitudeValid) {
    snprintf(value, sizeof(value), "Altitude: %.1f m", gpsAltitudeMeters);
  } else {
    snprintf(value, sizeof(value), "Altitude: --");
  }
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(value, SCREEN_WIDTH / 2, 128, 2);
  drawGpsClock();
  snprintf(value, sizeof(value), "UART RX: %lu chars",
           static_cast<unsigned long>(gpsRxByteCount));
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.drawCentreString(value, SCREEN_WIDTH / 2, 184, 1);
  if (gpsCoordinateStatus[0] != '\0') {
    tft.setTextColor(strncmp(gpsCoordinateStatus, "Saved ", 6) == 0
                         ? TFT_GREEN
                         : TFT_YELLOW,
                     TFT_BLACK);
    tft.drawCentreString(gpsCoordinateStatus, SCREEN_WIDTH / 2, 204, 1);
  }
}

static bool parseGpsCoordinateNumber(const char *path, uint32_t &number) {
  const char *filename = strrchr(path, '/');
  filename = filename == nullptr ? path : filename + 1;
  static constexpr char PREFIX[] = "coordinates";
  static constexpr char SUFFIX[] = ".txt";
  const size_t filenameLength = strlen(filename);
  const size_t prefixLength = sizeof(PREFIX) - 1;
  const size_t suffixLength = sizeof(SUFFIX) - 1;
  if (filenameLength <= prefixLength + suffixLength ||
      strncmp(filename, PREFIX, prefixLength) != 0 ||
      strcmp(filename + filenameLength - suffixLength, SUFFIX) != 0) {
    return false;
  }
  uint32_t parsed = 0;
  for (size_t i = prefixLength; i < filenameLength - suffixLength; ++i) {
    const char digit = filename[i];
    if (digit < '0' || digit > '9') {
      return false;
    }
    const uint8_t value = static_cast<uint8_t>(digit - '0');
    if (parsed > (0xFFFFFFFFUL - value) / 10) {
      return false;
    }
    parsed = parsed * 10 + value;
  }
  number = parsed;
  return true;
}

static void insertGpsCoordinateNumber(uint32_t number) {
  uint16_t insertAt = 0;
  while (insertAt < gpsCoordinateFileCount &&
         gpsCoordinateFileNumbers[insertAt] < number) {
    ++insertAt;
  }
  if (insertAt < gpsCoordinateFileCount &&
      gpsCoordinateFileNumbers[insertAt] == number) {
    return;
  }
  if (gpsCoordinateFileCount == GPS_COORDINATE_FILE_LIMIT) {
    gpsCoordinateListTruncated = true;
    if (insertAt >= GPS_COORDINATE_FILE_LIMIT) {
      return;
    }
  } else {
    ++gpsCoordinateFileCount;
  }
  for (int16_t i = gpsCoordinateFileCount - 1; i > insertAt; --i) {
    gpsCoordinateFileNumbers[i] = gpsCoordinateFileNumbers[i - 1];
  }
  gpsCoordinateFileNumbers[insertAt] = number;
}

static bool refreshGpsCoordinateFiles() {
  gpsCoordinateFileCount = 0;
  gpsCoordinateListTruncated = false;
  if (!sdMounted && !runSdTest()) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "SD card unavailable");
    return false;
  }
  File root = SD_MMC.open("/");
  if (!root || !root.isDirectory()) {
    if (root) {
      root.close();
    }
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Cannot read SD root");
    return false;
  }
  for (File entry = root.openNextFile(); entry;
       entry = root.openNextFile()) {
    uint32_t number = 0;
    if (!entry.isDirectory() &&
        parseGpsCoordinateNumber(entry.path(), number)) {
      insertGpsCoordinateNumber(number);
    }
    entry.close();
  }
  root.close();
  selectedGpsCoordinateFile = 0;
  gpsCoordinatePageIndex = 0;
  snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
           gpsCoordinateFileCount == 0 ? "No saved coordinates"
                                       : "%u saved coordinate files",
           static_cast<unsigned>(gpsCoordinateFileCount));
  return true;
}

static uint16_t gpsCoordinatePageCount() {
  return (gpsCoordinateFileCount + GPS_COORDINATES_PER_PAGE - 1) /
         GPS_COORDINATES_PER_PAGE;
}

static void gpsCoordinateFilePath(uint32_t number, char *path,
                                  size_t pathSize) {
  snprintf(path, pathSize, "/coordinates%lu.txt",
           static_cast<unsigned long>(number));
}

static bool findNextGpsCoordinateNumber(uint32_t &number) {
  number = SD_MMC.exists("/coordinates0.txt") ? 2 : 0;
  while (number < 0xFFFFFFFFUL) {
    char path[32];
    gpsCoordinateFilePath(number, path, sizeof(path));
    if (!SD_MMC.exists(path)) {
      return true;
    }
    ++number;
  }
  return false;
}

static bool saveGpsCoordinates() {
  if (!gpsFixValid) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "No valid GPS fix to save");
    drawGpsDataArea();
    return false;
  }
  if (!sdMounted && !runSdTest()) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "SD card unavailable");
    drawGpsDataArea();
    return false;
  }
  uint32_t number;
  if (!findNextGpsCoordinateNumber(number)) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Cannot name coordinate file");
    drawGpsDataArea();
    return false;
  }

  char latitude[40];
  char longitude[40];
  formatCoordinateDms(gpsLatitude, true, latitude, sizeof(latitude));
  formatCoordinateDms(gpsLongitude, false, longitude, sizeof(longitude));
  char altitude[24];
  if (gpsAltitudeValid) {
    snprintf(altitude, sizeof(altitude), "%.1f m", gpsAltitudeMeters);
  } else {
    snprintf(altitude, sizeof(altitude), "unavailable");
  }
  char content[256];
  const int contentLength = snprintf(
      content, sizeof(content),
      "GPS COORDINATE RECORD\nUTC: %s\nLatitude: %s\nLongitude: %s\n"
      "Altitude: %s\nSatellites: %u\n",
      gpsTimestampValid ? gpsTimestamp : "unavailable", latitude, longitude,
      altitude,
      static_cast<unsigned>(gpsSatellites));
  if (contentLength < 0 ||
      static_cast<size_t>(contentLength) >= sizeof(content)) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Coordinate record too large");
    drawGpsDataArea();
    return false;
  }

  char path[32];
  gpsCoordinateFilePath(number, path, sizeof(path));
  File coordinateFile = SD_MMC.open(path, FILE_WRITE);
  if (!coordinateFile) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Could not create coordinate file");
    drawGpsDataArea();
    return false;
  }
  const size_t bytesWritten = coordinateFile.write(
      reinterpret_cast<const uint8_t *>(content),
      static_cast<size_t>(contentLength));
  coordinateFile.flush();
  coordinateFile.close();
  if (bytesWritten != static_cast<size_t>(contentLength)) {
    SD_MMC.remove(path);
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Coordinate save failed");
    drawGpsDataArea();
    return false;
  }
  snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
           "Saved coordinates%lu.txt", static_cast<unsigned long>(number));
  drawGpsDataArea();
  return true;
}

static bool readSelectedGpsCoordinate() {
  if (selectedGpsCoordinateFile >= gpsCoordinateFileCount) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Select a saved coordinate");
    drawGpsCoordinatesMenu();
    return false;
  }
  char path[32];
  gpsCoordinateFilePath(gpsCoordinateFileNumbers[selectedGpsCoordinateFile],
                         path, sizeof(path));
  File coordinateFile = SD_MMC.open(path, FILE_READ);
  if (!coordinateFile) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Could not open coordinate file");
    drawGpsCoordinatesMenu();
    return false;
  }
  const size_t bytesToRead =
      coordinateFile.size() < sizeof(gpsCoordinateContent) - 1
          ? coordinateFile.size()
          : sizeof(gpsCoordinateContent) - 1;
  const size_t bytesRead =
      coordinateFile.readBytes(gpsCoordinateContent, bytesToRead);
  coordinateFile.close();
  if (bytesRead != bytesToRead) {
    snprintf(gpsCoordinateStatus, sizeof(gpsCoordinateStatus),
             "Coordinate read failed");
    drawGpsCoordinatesMenu();
    return false;
  }
  gpsCoordinateContent[bytesRead] = '\0';
  currentPage = GPS_COORDINATE_VIEW_MENU;
  drawCurrentPage();
  return true;
}

static void drawGpsCoordinatesMenu() {
  drawHeader("SAVED COORDINATES");
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString(gpsCoordinateStatus, SCREEN_WIDTH / 2, 29, 1);
  const uint16_t pageCount = gpsCoordinatePageCount();
  const uint16_t firstIndex =
      gpsCoordinatePageIndex * GPS_COORDINATES_PER_PAGE;
  for (uint8_t row = 0; row < GPS_COORDINATES_PER_PAGE; ++row) {
    const uint16_t index = firstIndex + row;
    if (index >= gpsCoordinateFileCount) {
      break;
    }
    char filename[32];
    snprintf(filename, sizeof(filename), "coordinates%lu.txt",
             static_cast<unsigned long>(gpsCoordinateFileNumbers[index]));
    drawMenuButton(10, 43 + row * 29, 220, 25, filename,
                   index == selectedGpsCoordinateFile ? TFT_DARKCYAN
                                                       : TFT_BLACK,
                   TFT_WHITE);
  }
  if (pageCount > 0) {
    char pageText[28];
    snprintf(pageText, sizeof(pageText), "Page %u/%u",
             static_cast<unsigned>(gpsCoordinatePageIndex + 1),
             static_cast<unsigned>(pageCount));
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawCentreString(pageText, SCREEN_WIDTH / 2, 220, 1);
  }
  drawMenuButton(5, 238, 110, 28, "PREV",
                 gpsCoordinatePageIndex > 0 ? TFT_DARKCYAN
                                            : TFT_DARKGREY);
  drawMenuButton(125, 238, 110, 28, "NEXT",
                 gpsCoordinatePageIndex + 1 < pageCount ? TFT_DARKCYAN
                                                        : TFT_DARKGREY);
  drawMenuButton(5, 278, 110, 34, "READ",
                 gpsCoordinateFileCount > 0 ? TFT_DARKGREEN
                                            : TFT_DARKGREY);
  drawMenuButton(125, 278, 110, 34, "BACK", TFT_DARKGREY);
}

static void drawGpsCoordinateViewMenu() {
  drawHeader("SAVED GPS COORDINATE");
  if (selectedGpsCoordinateFile < gpsCoordinateFileCount) {
    char filename[32];
    snprintf(filename, sizeof(filename), "coordinates%lu.txt",
             static_cast<unsigned long>(
                 gpsCoordinateFileNumbers[selectedGpsCoordinateFile]));
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawCentreString(filename, SCREEN_WIDTH / 2, 30, 1);
  }
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextWrap(true, true);
  tft.setCursor(10, 55);
  tft.print(gpsCoordinateContent);
  tft.setTextWrap(false, false);
  drawMenuButton(5, 278, 230, 34, "BACK TO LIST", TFT_DARKGREY);
}

static uint8_t daysInRtcMonth(uint16_t year, uint8_t month) {
  static constexpr uint8_t DAYS_PER_MONTH[] = {
      31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month == 0 || month > 12) {
    return 0;
  }
  if (month == 2 && year % 4 == 0) {
    return 29;
  }
  return DAYS_PER_MONTH[month - 1];
}

static bool isValidRtcDateTime(const RtcDateTime &dateTime) {
  return dateTime.year >= 2000 && dateTime.year <= 2099 &&
         dateTime.month >= 1 && dateTime.month <= 12 &&
         dateTime.day >= 1 &&
         dateTime.day <= daysInRtcMonth(dateTime.year, dateTime.month) &&
         dateTime.hour <= 23 && dateTime.minute <= 59 &&
         dateTime.second <= 59;
}

static uint32_t rtcSecondsSince2000(const RtcDateTime &dateTime) {
  uint32_t days = 0;
  for (uint16_t year = 2000; year < dateTime.year; ++year) {
    days += year % 4 == 0 ? 366 : 365;
  }
  for (uint8_t month = 1; month < dateTime.month; ++month) {
    days += daysInRtcMonth(dateTime.year, month);
  }
  days += dateTime.day - 1;
  return ((days * 24UL + dateTime.hour) * 60UL + dateTime.minute) * 60UL +
         dateTime.second;
}

static bool rtcDateTimeMatches(const RtcDateTime &actual,
                               const RtcDateTime &requested) {
  if (!isValidRtcDateTime(actual) || !isValidRtcDateTime(requested)) {
    return false;
  }
  const uint32_t actualSeconds = rtcSecondsSince2000(actual);
  const uint32_t requestedSeconds = rtcSecondsSince2000(requested);
  const uint32_t difference = actualSeconds > requestedSeconds
                                  ? actualSeconds - requestedSeconds
                                  : requestedSeconds - actualSeconds;
  return difference <= 2;
}

static bool rtcAddressResponds() {
  Wire.setClock(100000);
  Wire.beginTransmission(RTC_I2C_ADDRESS);
  const bool responds = Wire.endTransmission() == 0;
  Wire.setClock(400000);
  return responds;
}

static void scanRtcI2cBus() {
  Wire.setClock(100000);
  size_t used = snprintf(rtcBusStatus, sizeof(rtcBusStatus), "I2C ACK:");
  uint8_t found = 0;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) {
      continue;
    }
    if (found < 5 && used < sizeof(rtcBusStatus)) {
      const int written =
          snprintf(rtcBusStatus + used, sizeof(rtcBusStatus) - used,
                   " 0x%02X", address);
      if (written > 0) {
        used += static_cast<size_t>(written);
      }
    }
    ++found;
  }
  Wire.setClock(400000);
  if (found == 0) {
    snprintf(rtcBusStatus, sizeof(rtcBusStatus), "I2C scan: no devices");
  } else if (found > 5 && used + 4 < sizeof(rtcBusStatus)) {
    snprintf(rtcBusStatus + used, sizeof(rtcBusStatus) - used, " ...");
  }
}

static bool readRtcDateTime(RtcDateTime &dateTime) {
  if (!rtcAddressResponds()) {
    return false;
  }

  dateTime.second = rtcDs3231.getSeconds();
  dateTime.minute = rtcDs3231.getMinutes();
  const uint8_t storedHour = rtcDs3231.getHours();
  if (rtcDs3231.getHourMode() == CLOCK_H12) {
    dateTime.hour = static_cast<uint8_t>(
        (storedHour % 12) +
        (rtcDs3231.getMeridiem() == HOUR_PM ? 12 : 0));
  } else {
    dateTime.hour = storedHour;
  }
  dateTime.day = rtcDs3231.getDay();
  dateTime.month = rtcDs3231.getMonth();
  dateTime.year = rtcDs3231.getYear();
  rtcClockStopped = !rtcDs3231.isRunning();
  return isValidRtcDateTime(dateTime);
}

static RtcWriteResult writeRtcDateTime(const RtcDateTime &dateTime) {
  if (!isValidRtcDateTime(dateTime)) {
    return RTC_WRITE_INVALID;
  }
  if (!rtcAddressResponds()) {
    return RTC_WRITE_NOT_FOUND;
  }

  static constexpr const char *MONTH_NAMES[] = {
      "Jan", "Feb", "Mar", "Apr", "May", "Jun",
      "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  char dateText[12];
  char timeText[9];
  snprintf(dateText, sizeof(dateText), "%s %02u %04u",
           MONTH_NAMES[dateTime.month - 1],
           static_cast<unsigned>(dateTime.day),
           static_cast<unsigned>(dateTime.year));
  snprintf(timeText, sizeof(timeText), "%02u:%02u:%02u",
           static_cast<unsigned>(dateTime.hour),
           static_cast<unsigned>(dateTime.minute),
           static_cast<unsigned>(dateTime.second));
  rtcDs3231.setDateTime(String(dateText), String(timeText));
  rtcDs3231.startClock();

  RtcDateTime readBack = {};
  return readRtcDateTime(readBack) &&
                 rtcDateTimeMatches(readBack, dateTime)
             ? RTC_WRITE_SUCCESS
             : RTC_WRITE_VERIFY_FAILED;
}

static void drawRtcDataArea() {
  tft.fillRect(4, 32, SCREEN_WIDTH - 8, 144, TFT_BLACK);
  tft.setTextColor(rtcAvailable ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  tft.drawCentreString(rtcStatus, SCREEN_WIDTH / 2, 39, 1);

  if (rtcAvailable) {
    char dateText[16];
    char timeText[12];
    snprintf(dateText, sizeof(dateText), "%04u-%02u-%02u",
             static_cast<unsigned>(rtcCurrent.year),
             static_cast<unsigned>(rtcCurrent.month),
             static_cast<unsigned>(rtcCurrent.day));
    snprintf(timeText, sizeof(timeText), "%02u:%02u:%02u",
             static_cast<unsigned>(rtcCurrent.hour),
             static_cast<unsigned>(rtcCurrent.minute),
             static_cast<unsigned>(rtcCurrent.second));
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawCentreString(dateText, SCREEN_WIDTH / 2, 73, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawCentreString(timeText, SCREEN_WIDTH / 2, 105, 4);
  } else {
    tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    tft.drawCentreString("---- -- --", SCREEN_WIDTH / 2, 73, 2);
    tft.drawCentreString("--:--:--", SCREEN_WIDTH / 2, 105, 4);
  }
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("I2C GPIO16 SDA / GPIO15 SCL",
                       SCREEN_WIDTH / 2, 149, 1);
  tft.drawCentreString(rtcBusStatus, SCREEN_WIDTH / 2, 164, 1);
}

static void refreshRtcDisplay() {
  rtcAvailable = readRtcDateTime(rtcCurrent);
  if (rtcShowSetSuccess && rtcAvailable) {
    snprintf(rtcStatus, sizeof(rtcStatus), "Date/time set successfully");
  } else if (rtcAvailable) {
    snprintf(rtcStatus, sizeof(rtcStatus), rtcClockStopped
                                               ? "Clock stopped; set time"
                                               : "RTC clock running");
  } else if (rtcAddressResponds()) {
    snprintf(rtcStatus, sizeof(rtcStatus),
             "RTC found; invalid time, set it manually");
  } else {
    snprintf(rtcStatus, sizeof(rtcStatus), "RTC not found at 0x68");
  }
  rtcShowSetSuccess = false;
  lastRtcDisplayAt = millis();
  drawRtcDataArea();
}

static void drawRtcMenu() {
  drawHeader("REAL-TIME CLOCK");
  scanRtcI2cBus();
  refreshRtcDisplay();
  drawMenuButton(5, 190, 112, 42, "SET DATE/TIME", TFT_DARKGREEN);
  drawMenuButton(123, 190, 112, 42, "REFRESH", TFT_DARKCYAN);
  drawMenuButton(5, 278, 230, 34, "BACK TO MENU", TFT_DARKGREY);
}

static void formatRtcInput(char *output, size_t outputSize) {
  char digits[RTC_INPUT_DIGITS];
  for (uint8_t i = 0; i < RTC_INPUT_DIGITS; ++i) {
    digits[i] = i < rtcInputLength ? rtcInput[i] : '_';
  }
  snprintf(output, outputSize, "%c%c%c%c-%c%c-%c%c %c%c:%c%c:%c%c",
           digits[0], digits[1], digits[2], digits[3], digits[4],
           digits[5], digits[6], digits[7], digits[8], digits[9],
           digits[10], digits[11], digits[12], digits[13]);
}

static void drawRtcSetMenu() {
  drawHeader("SET RTC DATE/TIME");
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Enter YYYYMMDDHHMMSS (24-hour)",
                       SCREEN_WIDTH / 2, 32, 1);
  char inputText[24];
  formatRtcInput(inputText, sizeof(inputText));
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawCentreString(inputText, SCREEN_WIDTH / 2, 52, 2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawCentreString(rtcStatus, SCREEN_WIDTH / 2, 76, 1);

  static constexpr const char *KEYS[4][3] = {
      {"1", "2", "3"}, {"4", "5", "6"},
      {"7", "8", "9"}, {"CLR", "0", "DEL"}};
  for (uint8_t row = 0; row < 4; ++row) {
    for (uint8_t column = 0; column < 3; ++column) {
      drawMenuButton(18 + column * 72, 91 + row * 36, 60, 30,
                     KEYS[row][column], TFT_DARKCYAN);
    }
  }
  drawMenuButton(5, 242, 110, 34, "SET RTC",
                 rtcInputLength == RTC_INPUT_DIGITS ? TFT_DARKGREEN
                                                     : TFT_DARKGREY);
  drawMenuButton(125, 242, 110, 34, "CANCEL", TFT_DARKGREY);
}

static bool parseRtcInput(RtcDateTime &dateTime) {
  if (rtcInputLength != RTC_INPUT_DIGITS) {
    return false;
  }
  dateTime.year = static_cast<uint16_t>((rtcInput[0] - '0') * 1000 +
                                        (rtcInput[1] - '0') * 100 +
                                        (rtcInput[2] - '0') * 10 +
                                        (rtcInput[3] - '0'));
  dateTime.month = static_cast<uint8_t>((rtcInput[4] - '0') * 10 +
                                        (rtcInput[5] - '0'));
  dateTime.day = static_cast<uint8_t>((rtcInput[6] - '0') * 10 +
                                      (rtcInput[7] - '0'));
  dateTime.hour = static_cast<uint8_t>((rtcInput[8] - '0') * 10 +
                                       (rtcInput[9] - '0'));
  dateTime.minute = static_cast<uint8_t>((rtcInput[10] - '0') * 10 +
                                         (rtcInput[11] - '0'));
  dateTime.second = static_cast<uint8_t>((rtcInput[12] - '0') * 10 +
                                         (rtcInput[13] - '0'));
  return isValidRtcDateTime(dateTime);
}

static void startRtcSetMenu() {
  rtcInput[0] = '\0';
  rtcInputLength = 0;
  snprintf(rtcStatus, sizeof(rtcStatus), "Enter all 14 date/time digits");
  currentPage = RTC_SET_MENU;
  drawCurrentPage();
}

static void handleRtcSetTouch(uint16_t x, uint16_t y) {
  if (pointInRect(x, y, 5, 242, 110, 34)) {
    RtcDateTime requested = {};
    if (!parseRtcInput(requested)) {
      snprintf(rtcStatus, sizeof(rtcStatus),
               rtcInputLength == RTC_INPUT_DIGITS
                   ? "Invalid date/time; check entered values"
                   : "Enter all 14 date/time digits");
      drawRtcSetMenu();
      return;
    }
    const RtcWriteResult writeResult = writeRtcDateTime(requested);
    if (writeResult != RTC_WRITE_SUCCESS) {
      switch (writeResult) {
        case RTC_WRITE_NOT_FOUND:
          snprintf(rtcStatus, sizeof(rtcStatus),
                   "RTC not found at 0x68; check SDA/SCL");
          break;
        case RTC_WRITE_VERIFY_FAILED:
          snprintf(rtcStatus, sizeof(rtcStatus),
                   "RTC write not verified; check connection");
          break;
        case RTC_WRITE_INVALID:
          snprintf(rtcStatus, sizeof(rtcStatus),
                   "Invalid date/time; check entered values");
          break;
        default:
          snprintf(rtcStatus, sizeof(rtcStatus),
                   "RTC write failed; check I2C connection");
          break;
      }
      drawRtcSetMenu();
      return;
    }
    rtcCurrent = requested;
    rtcAvailable = true;
    rtcClockStopped = false;
    rtcShowSetSuccess = true;
    snprintf(rtcStatus, sizeof(rtcStatus), "Date/time set successfully");
    currentPage = RTC_MENU;
    lastRtcDisplayAt = millis();
    drawCurrentPage();
    return;
  }
  if (pointInRect(x, y, 125, 242, 110, 34)) {
    currentPage = RTC_MENU;
    drawCurrentPage();
    return;
  }

  static constexpr char KEYS[4][3] = {
      {'1', '2', '3'}, {'4', '5', '6'},
      {'7', '8', '9'}, {'\0', '0', '\b'}};
  for (uint8_t row = 0; row < 4; ++row) {
    for (uint8_t column = 0; column < 3; ++column) {
      if (!pointInRect(x, y, 18 + column * 72, 91 + row * 36, 60, 30)) {
        continue;
      }
      const char key = KEYS[row][column];
      if (row == 3 && column == 0) {
        rtcInputLength = 0;
        rtcInput[0] = '\0';
      } else if (key == '\b') {
        if (rtcInputLength > 0) {
          rtcInput[--rtcInputLength] = '\0';
        }
      } else if (rtcInputLength < RTC_INPUT_DIGITS) {
        rtcInput[rtcInputLength++] = key;
        rtcInput[rtcInputLength] = '\0';
      }
      if (rtcInputLength == RTC_INPUT_DIGITS) {
        snprintf(rtcStatus, sizeof(rtcStatus), "Tap SET RTC to save");
      } else {
        snprintf(rtcStatus, sizeof(rtcStatus), "%u of 14 digits",
                 static_cast<unsigned>(rtcInputLength));
      }
      drawRtcSetMenu();
      return;
    }
  }
}

static void serviceRtcClock() {
  const uint32_t now = millis();
  if (currentPage == RTC_MENU && now - lastRtcDisplayAt >= 1000) {
    refreshRtcDisplay();
  }
}

static void drawInfoMenu() {
  drawHeader("PROJECT INFO");
  static constexpr uint64_t REPOSITORY_QR_ROWS[33] = {
      0x1FCE03C7FULL, 0x10473B141ULL, 0x17564585DULL,
      0x175D5995DULL, 0x17496E85DULL, 0x104722141ULL,
      0x1FD55557FULL, 0x000FE5200ULL, 0x0AB0E7FDFULL,
      0x1C4B56180ULL, 0x0B925AA63ULL, 0x05796FB3DULL,
      0x03A039375ULL, 0x18C935836ULL, 0x09E57ADF7ULL,
      0x04F405F00ULL, 0x09B223F4EULL, 0x1A4D204B2ULL,
      0x0A757A5D5ULL, 0x0439A5ABAULL, 0x0902631E4ULL,
      0x1A4A6283FULL, 0x0AF0FA54DULL, 0x07E587F05ULL,
      0x11F5D9C69ULL, 0x17132C300ULL, 0x0B5AF057FULL,
      0x0F1B05C41ULL, 0x19F39715DULL, 0x09BA4BB5DULL,
      0x06467A95DULL, 0x06CAA3D41ULL, 0x0A1A53F7FULL};
  static constexpr int16_t MODULE_SCALE = 4;
  static constexpr int16_t QUIET_ZONE = 4;
  static constexpr int16_t QR_SIZE = 33 * MODULE_SCALE;
  const int16_t qrX = (SCREEN_WIDTH - QR_SIZE) / 2;
  const int16_t qrY = 44;
  tft.fillRect(qrX - QUIET_ZONE * MODULE_SCALE,
               qrY - QUIET_ZONE * MODULE_SCALE,
               QR_SIZE + 2 * QUIET_ZONE * MODULE_SCALE,
               QR_SIZE + 2 * QUIET_ZONE * MODULE_SCALE, TFT_WHITE);
  for (uint8_t row = 0; row < 33; ++row) {
    for (uint8_t column = 0; column < 33; ++column) {
      if ((REPOSITORY_QR_ROWS[row] & (1ULL << column)) != 0) {
        tft.fillRect(qrX + column * MODULE_SCALE,
                     qrY + row * MODULE_SCALE, MODULE_SCALE, MODULE_SCALE,
                     TFT_BLACK);
      }
    }
  }
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawCentreString("FNK0104AB | ESP32-S3R8 | 2.8in 240x320",
                       SCREEN_WIDTH / 2, 211, 1);
  tft.drawCentreString("FT6336U touch | ES8311 audio | microSD",
                       SCREEN_WIDTH / 2, 225, 1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString("Developed by H.S. (hydrargium)",
                       SCREEN_WIDTH / 2, 248, 2);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Scan QR for GitHub repository",
                       SCREEN_WIDTH / 2, 270, 1);
  drawMenuButton(5, 284, 230, 30, "BACK TO MENU", TFT_DARKGREY);
}

static void drawMainMenu() {
  drawHeader("ALAMET ARIF LEVENT");
  static constexpr const char *LABELS[] = {
      "SENSORS", "RGB LED", "AUDIO", "NOTES",
      "BATTERY", "GPS/GNSS", "RADIO", "RADIO PWR",
      "RTC CLOCK", "INFO QR"};
  static constexpr uint16_t COLORS[] = {
      TFT_DARKCYAN, TFT_DARKGREEN, TFT_PURPLE, TFT_DARKCYAN,
      TFT_DARKCYAN, TFT_DARKGREEN, TFT_DARKCYAN, TFT_DARKCYAN,
      TFT_DARKGREEN, TFT_BLUE};
  for (uint8_t index = 0; index < 10; ++index) {
    const uint8_t row = index / 2;
    const uint8_t column = index % 2;
    drawMenuButton(5 + column * 117, 30 + row * 44, 113, 40,
                   LABELS[index], COLORS[index]);
  }
  drawMenuButton(5, 257, 230, 42, "POWER OFF", TFT_BLACK, TFT_WHITE);
}

static void drawPowerOffConfirmMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.drawRect(5, 5, SCREEN_WIDTH - 10, SCREEN_HEIGHT - 10, TFT_WHITE);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString("POWER OFF", SCREEN_WIDTH / 2, 35, 2);
  tft.drawCentreString("Enter deep sleep?", SCREEN_WIDTH / 2, 92, 2);
  tft.drawCentreString("Press BOOT to wake the board.",
                       SCREEN_WIDTH / 2, 125, 1);
  tft.drawCentreString("RESET also restarts it.",
                       SCREEN_WIDTH / 2, 143, 1);
  drawMenuButton(20, 196, 90, 40, "CANCEL", TFT_BLACK, TFT_WHITE);
  drawMenuButton(130, 196, 90, 40, "SLEEP", TFT_BLACK, TFT_WHITE);
}

static void drawPasscodeScreen() {
  tft.fillScreen(TFT_BLACK);
  tft.drawRect(5, 5, SCREEN_WIDTH - 10, SCREEN_HEIGHT - 10, TFT_WHITE);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString("DEVICE LOCK", SCREEN_WIDTH / 2, 20, 2);
  tft.drawFastHLine(20, 44, SCREEN_WIDTH - 40, TFT_WHITE);
  tft.drawCentreString("ENTER 5-DIGIT PASSCODE",
                       SCREEN_WIDTH / 2, 52, 1);

  const int16_t boxWidth = 28;
  const int16_t boxGap = 9;
  const int16_t boxesWidth =
      STARTUP_PASSCODE_LENGTH * boxWidth +
      (STARTUP_PASSCODE_LENGTH - 1) * boxGap;
  const int16_t firstBoxX = (SCREEN_WIDTH - boxesWidth) / 2;
  for (uint8_t i = 0; i < STARTUP_PASSCODE_LENGTH; ++i) {
    const int16_t x = firstBoxX + i * (boxWidth + boxGap);
    tft.drawRect(x, 72, boxWidth, 26, TFT_WHITE);
    if (i < passcodeLength) {
      tft.fillCircle(x + boxWidth / 2, 85, 3, TFT_WHITE);
    }
  }
  tft.drawCentreString(passcodeStatus, SCREEN_WIDTH / 2, 101, 1);

  static constexpr int16_t KEY_X[] = {20, 90, 160};
  static constexpr int16_t KEY_Y[] = {122, 161, 200, 239};
  static constexpr const char *KEY_LABELS[4][3] = {
      {"1", "2", "3"},
      {"4", "5", "6"},
      {"7", "8", "9"},
      {"CLEAR", "0", "ENTER"}};
  for (uint8_t row = 0; row < 4; ++row) {
    for (uint8_t column = 0; column < 3; ++column) {
      drawMenuButton(KEY_X[column], KEY_Y[row], 60, 34,
                     KEY_LABELS[row][column], TFT_BLACK, TFT_WHITE);
    }
  }
}

static void drawSensorMenu() {
  drawHeader("SENSOR TESTS");
  for (uint8_t row = 0; row < STATUS_ROW_COUNT; ++row) {
    drawStatusRow(row);
  }

  drawMenuButton(5, 211, 112, 33, "SD TEST", TFT_DARKGREEN);
  drawMenuButton(123, 211, 112, 33, "BATTERY TEST", TFT_DARKCYAN);
  drawMenuButton(5, 289, 230, 26, "BACK TO MENU", TFT_DARKGREY);
}

static void drawLedMenu() {
  drawHeader("LED AND RGB TESTS");
  char ledText[48];
  snprintf(ledText, sizeof(ledText), "Color: %s",
           LED_COLORS[selectedLedColor].label);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(ledText, SCREEN_WIDTH / 2, 31, 2);

  for (uint8_t i = 0; i < sizeof(LED_COLORS) / sizeof(LED_COLORS[0]); ++i) {
    const int16_t x = 6 + (i % 3) * 78;
    const int16_t y = 55 + (i / 3) * 39;
    tft.fillRoundRect(x, y, 72, 34, 3, LED_COLORS[i].displayColor);
    tft.drawRoundRect(x, y, 72, 34, 3,
                      i == selectedLedColor ? TFT_YELLOW : TFT_DARKGREY);
    tft.setTextColor(LED_COLORS[i].textColor, LED_COLORS[i].displayColor);
    tft.drawCentreString(LED_COLORS[i].label, x + 36, y + 9, 2);
  }

  drawMenuButton(15, 176, 54, 29, "-", TFT_DARKGREY);
  drawMenuButton(171, 176, 54, 29, "+", TFT_DARKGREY);
  char brightnessText[32];
  snprintf(brightnessText, sizeof(brightnessText), "Level %u/255",
           static_cast<unsigned>(ledBrightness));
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(brightnessText, SCREEN_WIDTH / 2, 183, 2);
  drawMenuButton(5, 218, 112, 31, "RGB LED TEST", TFT_OLIVE);
  drawMenuButton(123, 218, 112, 31, "SCREEN RGB", TFT_BLUE);
  drawMenuButton(5, 282, 230, 32, "BACK TO MENU", TFT_DARKGREY);
}

static uint16_t wifiChannelFrequency(uint8_t channel) {
  return channel == 14 ? 2484 : 2407 + channel * 5;
}

static void storeWifiNetwork(const String &ssid, const String &bssid,
                             uint16_t frequencyMHz, int16_t rssi) {
  WifiNetworkInfo network = {};
  ssid.toCharArray(network.ssid, sizeof(network.ssid));
  if (network.ssid[0] == '\0') {
    snprintf(network.ssid, sizeof(network.ssid), "(hidden)");
  }
  bssid.toCharArray(network.bssid, sizeof(network.bssid));
  network.frequencyMHz = frequencyMHz;
  network.rssi = rssi;

  uint8_t insertAt = 0;
  while (insertAt < wifiNetworkCount) {
    const WifiNetworkInfo &current = wifiNetworks[insertAt];
    if (network.frequencyMHz < current.frequencyMHz ||
        (network.frequencyMHz == current.frequencyMHz &&
         network.rssi > current.rssi)) {
      break;
    }
    ++insertAt;
  }
  if (insertAt >= WIFI_NETWORK_LIMIT) {
    return;
  }

  uint8_t newCount = wifiNetworkCount;
  if (newCount < WIFI_NETWORK_LIMIT) {
    ++newCount;
  }
  for (int16_t i = newCount - 1; i > insertAt; --i) {
    wifiNetworks[i] = wifiNetworks[i - 1];
  }
  wifiNetworks[insertAt] = network;
  wifiNetworkCount = newCount;
}

static uint8_t wifiNetworkPageCount() {
  return (wifiNetworkCount + WIFI_NETWORKS_PER_PAGE - 1) /
         WIFI_NETWORKS_PER_PAGE;
}

static void drawRadioMenu() {
  drawHeader("RADIO FREQUENCY SCAN");

  char wifiText[48];
  if (wifiScanning) {
    snprintf(wifiText, sizeof(wifiText), "WLAN: scanning channels...");
  } else if (!wifiScanDone) {
    snprintf(wifiText, sizeof(wifiText), "WLAN %s: not scanned",
             wifiEnabled ? "ON" : "OFF");
  } else if (wifiScanFailed) {
    snprintf(wifiText, sizeof(wifiText), "WLAN scan failed");
  } else {
    snprintf(wifiText, sizeof(wifiText), "WLAN %s: %u APs",
             wifiEnabled ? "ON" : "OFF",
             static_cast<unsigned>(wifiTotalCount));
  }
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(wifiText, 7, 31, 1);
  for (uint8_t channel = 1; channel <= WIFI_CHANNEL_MAX; ++channel) {
    const uint8_t index = channel - 1;
    const int16_t x = index < 7 ? 7 : 124;
    const int16_t y = 48 + (index % 7) * 18;
    char text[28];
    if (!wifiScanDone || wifiScanFailed) {
      snprintf(text, sizeof(text), "CH%u %u MHz: --", channel,
               wifiChannelFrequency(channel));
    } else if (wifiChannelCounts[channel] == 0) {
      snprintf(text, sizeof(text), "CH%u %u MHz: --", channel,
               wifiChannelFrequency(channel));
    } else {
      snprintf(text, sizeof(text), "C%u %uM: %u/%d", channel,
               wifiChannelFrequency(channel), wifiChannelCounts[channel],
               wifiStrongestRssi[channel]);
    }
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(text, x, y, 1);
  }

  char bleText[48];
  if (bleScanning) {
    snprintf(bleText, sizeof(bleText), "BLE: scanning advertising channels...");
  } else if (!bleScanDone) {
    snprintf(bleText, sizeof(bleText), "BLE %s: not scanned",
             bluetoothEnabled ? "ON" : "OFF");
  } else if (bleScanFailed) {
    snprintf(bleText, sizeof(bleText), "BLE scan failed");
  } else if (bleStoredDeviceCount == 0) {
    snprintf(bleText, sizeof(bleText), "BLE: no advertisers found");
  } else {
    snprintf(bleText, sizeof(bleText), "BLE %s: %u devices, peak %d dBm",
             bluetoothEnabled ? "ON" : "OFF",
             static_cast<unsigned>(bleStoredDeviceCount), bleStrongestRssi);
  }
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString(bleText, 7, 178, 1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString("BLE 37/38/39 = 2402/2426/2480 MHz",
                 7, 194, 1);
  const bool scanBusy = wifiScanning || bleScanning || scanBleAfterWifi;
  const uint16_t wifiScanColor =
      scanBusy ? TFT_DARKGREY : TFT_DARKCYAN;
  const uint16_t bleScanColor = scanBusy ? TFT_DARKGREY : TFT_PURPLE;
  const uint16_t scanAllColor = scanBusy ? TFT_DARKGREY : TFT_OLIVE;
  drawMenuButton(5, 216, 112, 32, "SCAN WLAN", wifiScanColor);
  drawMenuButton(123, 216, 112, 32, "SCAN BLE", bleScanColor);
  drawMenuButton(5, 253, 72, 32, "SCAN ALL", scanAllColor);
  drawMenuButton(84, 253, 72, 32, "WLAN LIST", TFT_DARKCYAN);
  drawMenuButton(163, 253, 72, 32, "BLE LIST", TFT_PURPLE);
  drawMenuButton(5, 290, 230, 25, "BACK", TFT_DARKGREY);
}

static void drawWirelessMenu() {
  drawHeader("WIRELESS POWER");
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Tap to toggle each radio", SCREEN_WIDTH / 2, 45, 1);

  drawMenuButton(15, 82, 210, 48, wifiEnabled ? "WIFI: ON" : "WIFI: OFF",
                 wifiEnabled ? TFT_DARKGREEN : TFT_DARKGREY);
  drawMenuButton(15, 148, 210, 48,
                 bluetoothEnabled ? "BLUETOOTH: ON" : "BLUETOOTH: OFF",
                 bluetoothEnabled ? TFT_PURPLE : TFT_DARKGREY);

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Radio scans turn the required radio on.",
                       SCREEN_WIDTH / 2, 223, 1);
  drawMenuButton(5, 278, 230, 34, "BACK TO MENU", TFT_DARKGREY);
}

static uint8_t bleDevicePageCount() {
  return (bleStoredDeviceCount + BLE_DEVICES_PER_PAGE - 1) /
         BLE_DEVICES_PER_PAGE;
}

static void drawBleDeviceList() {
  drawHeader("BLUETOOTH DEVICE LIST");
  char summary[40];
  snprintf(summary, sizeof(summary), "%u unique devices; %lu adverts",
           static_cast<unsigned>(bleStoredDeviceCount),
           static_cast<unsigned long>(bleDeviceCount));
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(summary, 7, 31, 1);

  if (!bleScanDone) {
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("Run a BLE scan first.", 7, 52, 1);
  } else if (bleScanFailed) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("BLE scan failed.", 7, 52, 1);
  } else if (bleStoredDeviceCount == 0) {
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("No advertising devices found.", 7, 52, 1);
  } else {
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("NAME / MAC", 7, 48, 1);
    tft.drawRightString("RSSI", 232, 48, 1);
    tft.drawFastHLine(5, 59, SCREEN_WIDTH - 10, TFT_DARKGREY);

    const uint8_t pageCount = bleDevicePageCount();
    const uint16_t firstIndex =
        static_cast<uint16_t>(blePageIndex) * BLE_DEVICES_PER_PAGE;
    for (uint8_t row = 0; row < BLE_DEVICES_PER_PAGE; ++row) {
      const uint16_t index = firstIndex + row;
      if (index >= bleStoredDeviceCount) {
        break;
      }
      const int16_t y = 63 + row * 37;
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.drawString(bleDevices[index].name, 7, y, 1);
      tft.drawString(bleDevices[index].address, 7, y + 11, 1);
      char rssiText[16];
      snprintf(rssiText, sizeof(rssiText), "%d dBm", bleDevices[index].rssi);
      tft.drawRightString(rssiText, 232, y + 11, 1);
      tft.drawFastHLine(5, y + 30, SCREEN_WIDTH - 10, TFT_DARKGREY);
    }

    char pageText[24];
    snprintf(pageText, sizeof(pageText), "Page %u/%u",
             static_cast<unsigned>(blePageIndex + 1),
             static_cast<unsigned>(pageCount));
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawCentreString(pageText, SCREEN_WIDTH / 2, 253, 1);
  }

  const bool hasPages = bleDevicePageCount() > 1;
  drawMenuButton(5, 278, 72, 34, "PREV",
                 hasPages && blePageIndex > 0 ? TFT_PURPLE : TFT_DARKGREY);
  drawMenuButton(84, 278, 72, 34, "BACK", TFT_DARKGREY);
  drawMenuButton(163, 278, 72, 34, "NEXT",
                 hasPages && blePageIndex + 1 < bleDevicePageCount()
                     ? TFT_PURPLE
                     : TFT_DARKGREY);
}

static void drawWifiNetworkList() {
  drawHeader("WLAN NETWORK LIST");

  if (wifiScanning) {
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("WLAN scan is running...", 7, 40, 1);
  } else if (!wifiScanDone) {
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("Run a WLAN scan first.", 7, 40, 1);
  } else if (wifiScanFailed) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("WLAN scan failed.", 7, 40, 1);
  } else {
    char summary[40];
    snprintf(summary, sizeof(summary), "%u APs; showing %u",
             static_cast<unsigned>(wifiTotalCount),
             static_cast<unsigned>(wifiNetworkCount));
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawString(summary, 7, 31, 1);

    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("SSID / BSSID", 7, 48, 1);
    tft.drawString("FREQ", 137, 48, 1);
    tft.drawString("RSSI", 190, 48, 1);
    tft.drawFastHLine(5, 61, SCREEN_WIDTH - 10, TFT_DARKGREY);

    if (wifiNetworkCount == 0) {
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      tft.drawString("No access points found.", 7, 72, 1);
    } else {
      const uint8_t pageCount = wifiNetworkPageCount();
      const uint16_t firstIndex =
          static_cast<uint16_t>(wifiPageIndex) * WIFI_NETWORKS_PER_PAGE;
      for (uint8_t row = 0; row < WIFI_NETWORKS_PER_PAGE; ++row) {
        const uint16_t index = firstIndex + row;
        if (index >= wifiNetworkCount) {
          break;
        }
        const int16_t y = 66 + row * 37;
        char frequencyText[12];
        char rssiText[12];
        snprintf(frequencyText, sizeof(frequencyText), "%uMHz",
                 static_cast<unsigned>(wifiNetworks[index].frequencyMHz));
        snprintf(rssiText, sizeof(rssiText), "%ddBm",
                 wifiNetworks[index].rssi);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.drawString(wifiNetworks[index].ssid, 7, y, 1);
        tft.drawString(wifiNetworks[index].bssid, 7, y + 11, 1);
        tft.drawString(frequencyText, 137, y + 11, 1);
        tft.drawString(rssiText, 190, y + 11, 1);
        tft.drawFastHLine(5, y + 30, SCREEN_WIDTH - 10, TFT_DARKGREY);
      }

      char pageText[24];
      snprintf(pageText, sizeof(pageText), "Page %u/%u",
               static_cast<unsigned>(wifiPageIndex + 1),
               static_cast<unsigned>(pageCount));
      tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
      tft.drawCentreString(pageText, SCREEN_WIDTH / 2, 253, 1);
    }
  }

  const bool hasPages = wifiNetworkPageCount() > 1;
  drawMenuButton(5, 278, 72, 34, "PREV",
                 hasPages && wifiPageIndex > 0 ? TFT_DARKCYAN : TFT_DARKGREY);
  drawMenuButton(84, 278, 72, 34, "BACK", TFT_DARKGREY);
  drawMenuButton(163, 278, 72, 34, "NEXT",
                 hasPages && wifiPageIndex + 1 < wifiNetworkPageCount()
                     ? TFT_DARKCYAN
                     : TFT_DARKGREY);
}

static uint16_t audioPageCount() {
  return (audioRecordingCount + AUDIO_FILES_PER_PAGE - 1) /
         AUDIO_FILES_PER_PAGE;
}

static void formatAudioDuration(uint32_t fileSize, char *text,
                                size_t textSize) {
  const uint32_t dataBytes =
      fileSize > WAV_HEADER_SIZE ? fileSize - WAV_HEADER_SIZE : 0;
  const uint32_t seconds = dataBytes / (AUDIO_SAMPLE_RATE_HZ * 2);
  snprintf(text, textSize, "%lu:%02lu",
           static_cast<unsigned long>(seconds / 60),
           static_cast<unsigned long>(seconds % 60));
}

static void drawAudioDeleteConfirmation() {
  drawHeader("DELETE RECORDING?");
  if (audioRecordingCount > 0 &&
      selectedAudioRecording < audioRecordingCount) {
    const AudioRecordingInfo &selected =
        audioRecordings[selectedAudioRecording];
    char filename[20];
    char duration[16];
    snprintf(filename, sizeof(filename), "VOICE%03u.WAV",
             static_cast<unsigned>(selected.number));
    formatAudioDuration(selected.fileSize, duration, sizeof(duration));
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawCentreString(filename, SCREEN_WIDTH / 2, 83, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawCentreString(duration, SCREEN_WIDTH / 2, 117, 2);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawCentreString("This file will be permanently removed.",
                         SCREEN_WIDTH / 2, 157, 1);
  }
  drawMenuButton(5, 210, 108, 36, "CANCEL", TFT_DARKGREY);
  drawMenuButton(127, 210, 108, 36, "DELETE", TFT_RED);
}

static void drawAudioMenu() {
  if (deleteConfirmation) {
    drawAudioDeleteConfirmation();
    return;
  }

  drawHeader("AUDIO RECORDER");
  drawAudioStatusLine();

  drawMenuButton(5, 53, 72, 33, audioRecording ? "STOP REC" : "REC",
                 audioRecording ? TFT_RED : TFT_DARKGREEN);
  drawMenuButton(84, 53, 72, 33, audioPlaying ? "STOP PLAY" : "PLAY",
                 audioPlaying ? TFT_RED : TFT_PURPLE);
  drawMenuButton(163, 53, 72, 33, "DELETE", TFT_RED);
  drawMenuButton(4, 91, 47, 28, "VOL -", TFT_DARKCYAN);
  drawMenuButton(53, 91, 75, 28,
                 audioPaused ? "RESUME" : "PAUSE", TFT_DARKCYAN);
  drawMenuButton(131, 91, 53, 28, "FFT", TFT_DARKCYAN);
  drawMenuButton(187, 91, 49, 28, "VOL +", TFT_DARKCYAN);

  char heading[32];
  if (sdMounted) {
    const uint64_t totalBytes = SD_MMC.totalBytes();
    const uint64_t usedBytes = SD_MMC.usedBytes();
    const uint64_t freeMegabytes =
        totalBytes > usedBytes ? (totalBytes - usedBytes) / (1024 * 1024) : 0;
    snprintf(heading, sizeof(heading), "FILES %u | FREE %lluMB",
             static_cast<unsigned>(audioRecordingCount),
             static_cast<unsigned long long>(freeMegabytes));
  } else {
    snprintf(heading, sizeof(heading), "SD CARD NOT MOUNTED");
  }
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(heading, 7, 124, 1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString("FILENAME", 8, 137, 1);
  tft.drawString("LENGTH", 177, 137, 1);

  if (audioRecordingCount == 0) {
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("No voice recordings on SD card.", 8, 157, 1);
  } else {
    const uint16_t firstIndex = audioPageIndex * AUDIO_FILES_PER_PAGE;
    for (uint8_t row = 0; row < AUDIO_FILES_PER_PAGE; ++row) {
      const uint16_t index = firstIndex + row;
      if (index >= audioRecordingCount) {
        break;
      }

      const int16_t y = 150 + row * 22;
      const bool selected = index == selectedAudioRecording;
      tft.fillRect(5, y, SCREEN_WIDTH - 10, 20,
                       selected ? TFT_DARKCYAN : TFT_BLACK);
      char filename[16];
      char durationText[16];
      snprintf(filename, sizeof(filename), "VOICE%03u.WAV",
               static_cast<unsigned>(audioRecordings[index].number));
      formatAudioDuration(audioRecordings[index].fileSize, durationText,
                          sizeof(durationText));
      tft.setTextColor(selected ? TFT_YELLOW : TFT_WHITE,
                           selected ? TFT_DARKCYAN : TFT_BLACK);
      tft.drawString(filename, 8, y + 5, 1);
      tft.drawString(durationText, 177, y + 5, 1);
      tft.drawFastHLine(5, y + 21, SCREEN_WIDTH - 10, TFT_DARKGREY);
    }

    char pageText[24];
    snprintf(pageText, sizeof(pageText), "Page %u/%u",
             static_cast<unsigned>(audioPageIndex + 1),
             static_cast<unsigned>(audioPageCount()));
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawCentreString(pageText, SCREEN_WIDTH / 2, 262, 1);
  }

  const bool hasPages = audioPageCount() > 1;
  drawMenuButton(5, 278, 72, 34, "PREV",
                 hasPages && audioPageIndex > 0 ? TFT_DARKCYAN : TFT_DARKGREY);
  drawMenuButton(84, 278, 72, 34, "BACK", TFT_DARKGREY);
  drawMenuButton(163, 278, 72, 34, "NEXT",
                 hasPages && audioPageIndex + 1 < audioPageCount()
                     ? TFT_DARKCYAN
                     : TFT_DARKGREY);
}

static void advanceNoteLine(
    char lines[NOTE_VISIBLE_LINES][NOTE_LINE_BUFFER_SIZE],
    uint8_t &lineCount) {
  if (lineCount < NOTE_VISIBLE_LINES) {
    ++lineCount;
    return;
  }
  memmove(lines[0], lines[1],
          (NOTE_VISIBLE_LINES - 1) * NOTE_LINE_BUFFER_SIZE);
  memset(lines[NOTE_VISIBLE_LINES - 1], 0, NOTE_LINE_BUFFER_SIZE);
}

static void drawNoteText() {
  char lines[NOTE_VISIBLE_LINES][NOTE_LINE_BUFFER_SIZE] = {};
  uint8_t lineCount = 1;
  uint8_t column = 0;
  for (size_t i = 0; noteBuffer[i] != '\0'; ++i) {
    if (noteBuffer[i] == '\n') {
      advanceNoteLine(lines, lineCount);
      column = 0;
      continue;
    }
    if (column == NOTE_LINE_LENGTH) {
      advanceNoteLine(lines, lineCount);
      column = 0;
    }
    lines[lineCount - 1][column++] = noteBuffer[i];
  }

  tft.fillRect(4, 29, SCREEN_WIDTH - 8, 66, TFT_BLACK);
  tft.drawRect(4, 29, SCREEN_WIDTH - 8, 66, TFT_DARKGREY);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  for (uint8_t i = 0; i < lineCount; ++i) {
    tft.drawString(lines[i], 8, 31 + i * 8, 1);
  }
}

static void drawNotesMenu() {
  drawHeader("NOTES");
  drawNoteText();

  static constexpr const char *KEY_LABELS[4][3] = {
      {"1", "2", "3"},
      {"4", "5", "6"},
      {"7", "8", "9"},
      {"BKSP", "0", "ENTER"}};
  for (uint8_t row = 0; row < 4; ++row) {
    const int16_t keyY = NOTE_KEY_TOP + row * NOTE_KEY_ROW_SPACING;
    for (uint8_t column = 0; column < 3; ++column) {
      drawMenuButton(20 + column * 70, keyY, NOTE_KEY_WIDTH,
                     NOTE_KEY_ROW_HEIGHT, KEY_LABELS[row][column],
                     TFT_BLACK, TFT_WHITE);
    }
  }

  drawMenuButton(3, 244, 54, 30, "NEW", TFT_DARKCYAN);
  drawMenuButton(60, 244, 54, 30, "FILES", TFT_DARKCYAN);
  drawMenuButton(117, 244, 54, 30, "SAVE", TFT_DARKGREEN);
  drawMenuButton(174, 244, 63, 30, "BACK", TFT_DARKGREY);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString(noteStatus, SCREEN_WIDTH / 2, 282, 1);
}

static char noteLowercase(char character) {
  return character >= 'A' && character <= 'Z'
             ? character + ('a' - 'A')
             : character;
}

static bool parseNoteNumber(const char *path, uint32_t &number) {
  if (path == nullptr) {
    return false;
  }
  const char *filename = strrchr(path, '/');
  filename = filename == nullptr ? path : filename + 1;
  const size_t filenameLength = strlen(filename);
  if (filenameLength < 8) {
    return false;
  }
  if (noteLowercase(filename[0]) != 'n' ||
      noteLowercase(filename[1]) != 'o' ||
      noteLowercase(filename[2]) != 't' ||
      noteLowercase(filename[3]) != 'e' ||
      noteLowercase(filename[filenameLength - 4]) != '.' ||
      noteLowercase(filename[filenameLength - 3]) != 't' ||
      noteLowercase(filename[filenameLength - 2]) != 'x' ||
      noteLowercase(filename[filenameLength - 1]) != 't') {
    return false;
  }

  if (filenameLength == 8) {
    number = 0;
    return true;
  }

  uint32_t parsedNumber = 0;
  for (size_t i = 4; i < filenameLength - 4; ++i) {
    const char digit = filename[i];
    if (digit < '0' || digit > '9') {
      return false;
    }
    const uint8_t value = digit - '0';
    if (parsedNumber > (0xFFFFFFFFUL - value) / 10) {
      return false;
    }
    parsedNumber = parsedNumber * 10 + value;
  }
  if (parsedNumber == 0) {
    return false;
  }
  number = parsedNumber;
  return true;
}

static void insertNoteNumber(uint32_t number) {
  uint16_t insertAt = 0;
  while (insertAt < noteFileCount &&
         noteFileNumbers[insertAt] < number) {
    ++insertAt;
  }
  if (insertAt < noteFileCount &&
      noteFileNumbers[insertAt] == number) {
    return;
  }
  if (noteFileCount == NOTE_FILE_LIMIT) {
    noteFileListTruncated = true;
    if (insertAt >= NOTE_FILE_LIMIT) {
      return;
    }
  } else {
    ++noteFileCount;
  }
  for (uint16_t i = noteFileCount - 1; i > insertAt; --i) {
    noteFileNumbers[i] = noteFileNumbers[i - 1];
  }
  noteFileNumbers[insertAt] = number;
}

static bool refreshNoteFiles() {
  noteFileCount = 0;
  noteFileListTruncated = false;
  if (!sdMounted && !runSdTest()) {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "SD card unavailable");
    return false;
  }

  File root = SD_MMC.open("/");
  if (!root || !root.isDirectory()) {
    if (root) {
      root.close();
    }
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "Cannot read SD root");
    return false;
  }

  for (File entry = root.openNextFile(); entry;
       entry = root.openNextFile()) {
    uint32_t number = 0;
    if (!entry.isDirectory() && parseNoteNumber(entry.path(), number)) {
      insertNoteNumber(number);
    }
    entry.close();
  }
  root.close();

  selectedNoteFile = 0;
  noteFilePageIndex = 0;
  if (noteFileCount == 0) {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "No saved notes");
  } else if (noteFileListTruncated) {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "Showing first %u notes",
             static_cast<unsigned>(NOTE_FILE_LIMIT));
  } else {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "%u saved notes", static_cast<unsigned>(noteFileCount));
  }
  return true;
}

static uint16_t noteFilePageCount() {
  return (noteFileCount + NOTE_FILES_PER_PAGE - 1) /
         NOTE_FILES_PER_PAGE;
}

static void noteFilePath(uint32_t number, char *path, size_t pathSize) {
  if (number == 0) {
    snprintf(path, pathSize, "/NOTE.TXT");
  } else {
    snprintf(path, pathSize, "/note%lu.txt",
             static_cast<unsigned long>(number));
  }
}

static bool findNextNoteNumber(uint32_t &nextNumber) {
  File root = SD_MMC.open("/");
  if (!root || !root.isDirectory()) {
    if (root) {
      root.close();
    }
    return false;
  }

  uint32_t highestNumber = 0;
  for (File entry = root.openNextFile(); entry;
       entry = root.openNextFile()) {
    uint32_t number = 0;
    if (!entry.isDirectory() &&
        parseNoteNumber(entry.path(), number) &&
        number > highestNumber) {
      highestNumber = number;
    }
    entry.close();
  }
  root.close();
  if (highestNumber == 0xFFFFFFFFUL) {
    return false;
  }
  nextNumber = highestNumber + 1;
  return true;
}

static void drawNotesListMenu() {
  drawHeader("SAVED NOTES");
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString(noteFileListStatus, SCREEN_WIDTH / 2, 29, 1);

  const uint16_t pageCount = noteFilePageCount();
  const uint16_t firstIndex =
      noteFilePageIndex * NOTE_FILES_PER_PAGE;
  for (uint8_t row = 0; row < NOTE_FILES_PER_PAGE; ++row) {
    const uint16_t index = firstIndex + row;
    if (index >= noteFileCount) {
      break;
    }
    char filename[24];
    if (noteFileNumbers[index] == 0) {
      snprintf(filename, sizeof(filename), "NOTE.TXT");
    } else {
      snprintf(filename, sizeof(filename), "note%lu.txt",
               static_cast<unsigned long>(noteFileNumbers[index]));
    }
    drawMenuButton(10, 43 + row * 29, 220, 25, filename,
                   index == selectedNoteFile ? TFT_DARKCYAN : TFT_BLACK,
                   TFT_WHITE);
  }

  if (pageCount > 0) {
    char pageText[28];
    snprintf(pageText, sizeof(pageText), "Page %u/%u",
             static_cast<unsigned>(noteFilePageIndex + 1),
             static_cast<unsigned>(pageCount));
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawCentreString(pageText, SCREEN_WIDTH / 2, 220, 1);
  }
  drawMenuButton(5, 238, 110, 28, "PREV",
                 noteFilePageIndex > 0 ? TFT_DARKCYAN : TFT_DARKGREY);
  drawMenuButton(125, 238, 110, 28, "NEXT",
                 noteFilePageIndex + 1 < pageCount
                     ? TFT_DARKCYAN
                     : TFT_DARKGREY);
  drawMenuButton(5, 278, 110, 34, "READ",
                 noteFileCount > 0 ? TFT_DARKGREEN : TFT_DARKGREY);
  drawMenuButton(125, 278, 110, 34, "BACK", TFT_DARKGREY);
}

static void appendNoteCharacter(char character) {
  const size_t length = strlen(noteBuffer);
  if (length >= sizeof(noteBuffer) - 1) {
    snprintf(noteStatus, sizeof(noteStatus), "Note is full");
    drawNotesMenu();
    return;
  }
  noteBuffer[length] = character;
  noteBuffer[length + 1] = '\0';
  noteDirty = true;
  snprintf(noteStatus, sizeof(noteStatus), "Unsaved changes");
  drawNotesMenu();
}

static bool saveNote() {
  if (!sdMounted && !runSdTest()) {
    snprintf(noteStatus, sizeof(noteStatus), "SD card unavailable");
    drawNotesMenu();
    return false;
  }

  uint32_t number;
  if (!findNextNoteNumber(number)) {
    snprintf(noteStatus, sizeof(noteStatus), "Cannot name note file");
    drawNotesMenu();
    return false;
  }
  char path[24];
  noteFilePath(number, path, sizeof(path));
  File noteFile = SD_MMC.open(path, FILE_WRITE);
  if (!noteFile) {
    snprintf(noteStatus, sizeof(noteStatus), "Could not create note");
    drawNotesMenu();
    return false;
  }

  const size_t noteLength = strlen(noteBuffer);
  const size_t bytesWritten = noteFile.write(
      reinterpret_cast<const uint8_t *>(noteBuffer), noteLength);
  noteFile.flush();
  noteFile.close();
  if (bytesWritten == noteLength) {
    noteDirty = false;
    snprintf(noteStatus, sizeof(noteStatus), "Saved note%lu.txt",
             static_cast<unsigned long>(number));
  } else {
    snprintf(noteStatus, sizeof(noteStatus), "Save failed");
  }
  drawNotesMenu();
  return bytesWritten == noteLength;
}

static void startNewNote() {
  if (noteDirty && noteBuffer[0] != '\0' && !saveNote()) {
    return;
  }
  noteBuffer[0] = '\0';
  noteDirty = false;
  snprintf(noteStatus, sizeof(noteStatus), "New note");
  drawNotesMenu();
}

static void readSelectedNote() {
  if (selectedNoteFile >= noteFileCount) {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "Select a note first");
    drawNotesListMenu();
    return;
  }

  char path[24];
  noteFilePath(noteFileNumbers[selectedNoteFile], path, sizeof(path));
  File noteFile = SD_MMC.open(path, FILE_READ);
  if (!noteFile) {
    refreshNoteFiles();
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "Could not open selected note");
    drawNotesListMenu();
    return;
  }

  char loadedNote[NOTE_BUFFER_SIZE] = {};
  const size_t fileSize = noteFile.size();
  const size_t bytesToRead =
      fileSize < sizeof(loadedNote) - 1 ? fileSize : sizeof(loadedNote) - 1;
  const size_t bytesRead = noteFile.readBytes(loadedNote, bytesToRead);
  noteFile.close();
  if (bytesRead != bytesToRead) {
    snprintf(noteFileListStatus, sizeof(noteFileListStatus),
             "Note read incomplete");
    drawNotesListMenu();
    return;
  } else if (fileSize > bytesToRead) {
    snprintf(noteStatus, sizeof(noteStatus), "Loaded first 511 chars");
  } else {
    const uint32_t number = noteFileNumbers[selectedNoteFile];
    if (number == 0) {
      snprintf(noteStatus, sizeof(noteStatus), "Loaded NOTE.TXT");
    } else {
      snprintf(noteStatus, sizeof(noteStatus), "Loaded note%lu.txt",
               static_cast<unsigned long>(number));
    }
  }
  loadedNote[bytesRead] = '\0';
  memcpy(noteBuffer, loadedNote, bytesRead + 1);
  noteDirty = false;
  currentPage = NOTES_MENU;
  drawNotesMenu();
}

static void drawAudioAnalyzerStatus() {
  tft.fillRect(5, 29, SCREEN_WIDTH - 10, 18, TFT_BLACK);
  tft.setTextSize(1);
  if (audioAnalyzing && audioSignalDetected) {
    char text[48];
    snprintf(text, sizeof(text), "Dominant frequency: %.1f Hz",
             measuredAudioFrequency);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(8, 33);
    tft.print(text);
  } else {
    tft.setTextColor(audioAnalyzing ? TFT_YELLOW : TFT_WHITE, TFT_BLACK);
    tft.setCursor(8, 33);
    tft.print(audioAnalyzing ? "Listening for audio..." : audioAnalyzerStatus);
  }
}

static void drawAudioAnalyzerGraph() {
  static constexpr int16_t GRAPH_LEFT = 8;
  static constexpr int16_t GRAPH_TOP = 68;
  static constexpr int16_t GRAPH_WIDTH = 224;
  static constexpr int16_t GRAPH_HEIGHT = 150;
  static constexpr int16_t GRAPH_BOTTOM = GRAPH_TOP + GRAPH_HEIGHT - 4;
  static constexpr int16_t BAR_HEIGHT = 122;

  tft.fillRect(GRAPH_LEFT, GRAPH_TOP, GRAPH_WIDTH, GRAPH_HEIGHT, TFT_BLACK);
  tft.drawRect(GRAPH_LEFT, GRAPH_TOP, GRAPH_WIDTH, GRAPH_HEIGHT, TFT_DARKGREY);
  for (uint8_t grid = 1; grid <= 3; ++grid) {
    const int16_t y = GRAPH_BOTTOM - (BAR_HEIGHT * grid) / 4;
    tft.drawFastHLine(GRAPH_LEFT + 1, y, GRAPH_WIDTH - 2, TFT_DARKGREY);
  }
  for (uint8_t tick = 1; tick <= 3; ++tick) {
    const int16_t x = GRAPH_LEFT + tick * (GRAPH_WIDTH / 4);
    tft.drawFastVLine(x, GRAPH_TOP + 1, GRAPH_HEIGHT - 6, TFT_DARKGREY);
  }

  for (uint8_t bar = 0; bar < AUDIO_SPECTRUM_BAR_COUNT; ++bar) {
    const uint8_t barHeight = audioSpectrumBars[bar];
    if (barHeight == 0) {
      continue;
    }
    const int16_t x = GRAPH_LEFT + 2 +
                      bar * (GRAPH_WIDTH - 4) /
                          AUDIO_SPECTRUM_BAR_COUNT;
    const uint16_t color = audioSignalDetected && bar == audioPeakBar
                                   ? TFT_RED
                                   : TFT_CYAN;
    tft.fillRect(x, GRAPH_BOTTOM - barHeight, 5, barHeight, color);
  }

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString("0", GRAPH_LEFT + 1, 224, 1);
  tft.drawCentreString("5k", GRAPH_LEFT + GRAPH_WIDTH / 4, 224, 1);
  tft.drawCentreString("10k", GRAPH_LEFT + GRAPH_WIDTH / 2, 224, 1);
  tft.drawCentreString("15k", GRAPH_LEFT + GRAPH_WIDTH * 3 / 4, 224, 1);
  tft.drawRightString("20kHz", GRAPH_LEFT + GRAPH_WIDTH - 1, 224, 1);
}

static void drawAudioAnalyzerMenu() {
  drawHeader("LIVE AUDIO FREQUENCY");
  drawAudioAnalyzerStatus();
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawCentreString("Spectrum 0-20 kHz", SCREEN_WIDTH / 2, 51, 1);
  drawAudioAnalyzerGraph();
  drawMenuButton(5, 278, 112, 34,
                     audioAnalyzing ? "STOP LIVE" : "START LIVE",
                     audioAnalyzing ? TFT_RED : TFT_DARKGREEN);
  drawMenuButton(123, 278, 112, 34, "BACK", TFT_DARKGREY);
}

static void calculateAudioSpectrum() {
  float sum = 0.0f;
  float sumSquares = 0.0f;
  for (uint16_t i = 0; i < AUDIO_FFT_SIZE; ++i) {
    sum += audioFftReal[i];
    sumSquares += audioFftReal[i] * audioFftReal[i];
  }
  const float mean = sum / AUDIO_FFT_SIZE;
  const float rms =
      sqrtf(fmaxf(0.0f, sumSquares / AUDIO_FFT_SIZE - mean * mean));

  for (uint16_t i = 0; i < AUDIO_FFT_SIZE; ++i) {
    const float window =
        0.5f - 0.5f * cosf(6.28318530718f * i / (AUDIO_FFT_SIZE - 1));
    audioFftReal[i] = (audioFftReal[i] - mean) * window;
    audioFftImag[i] = 0.0f;
  }

  uint16_t reversed = 0;
  for (uint16_t i = 1; i < AUDIO_FFT_SIZE; ++i) {
    uint16_t bit = AUDIO_FFT_SIZE >> 1;
    while (reversed & bit) {
      reversed ^= bit;
      bit >>= 1;
    }
    reversed ^= bit;
    if (i < reversed) {
      const float real = audioFftReal[i];
      audioFftReal[i] = audioFftReal[reversed];
      audioFftReal[reversed] = real;
    }
  }

  for (uint16_t length = 2; length <= AUDIO_FFT_SIZE; length <<= 1) {
    const float angle = -6.28318530718f / length;
    const float stepReal = cosf(angle);
    const float stepImag = sinf(angle);
    for (uint16_t start = 0; start < AUDIO_FFT_SIZE; start += length) {
      float weightReal = 1.0f;
      float weightImag = 0.0f;
      for (uint16_t offset = 0; offset < length / 2; ++offset) {
        const uint16_t even = start + offset;
        const uint16_t odd = even + length / 2;
        const float oddReal =
            audioFftReal[odd] * weightReal - audioFftImag[odd] * weightImag;
        const float oddImag =
            audioFftReal[odd] * weightImag + audioFftImag[odd] * weightReal;
        const float evenReal = audioFftReal[even];
        const float evenImag = audioFftImag[even];
        audioFftReal[even] = evenReal + oddReal;
        audioFftImag[even] = evenImag + oddImag;
        audioFftReal[odd] = evenReal - oddReal;
        audioFftImag[odd] = evenImag - oddImag;

        const float nextWeightReal =
            weightReal * stepReal - weightImag * stepImag;
        weightImag = weightReal * stepImag + weightImag * stepReal;
        weightReal = nextWeightReal;
      }
    }
  }

  memset(audioFftMagnitude, 0, sizeof(audioFftMagnitude));
  uint16_t peakBin = 0;
  float peakMagnitude = 0.0f;
  for (uint16_t bin = 1; bin <= AUDIO_ANALYSIS_MAX_BIN + 1; ++bin) {
    audioFftMagnitude[bin] =
        sqrtf(audioFftReal[bin] * audioFftReal[bin] +
              audioFftImag[bin] * audioFftImag[bin]);
    if (bin <= AUDIO_ANALYSIS_MAX_BIN &&
        audioFftMagnitude[bin] > peakMagnitude) {
      peakMagnitude = audioFftMagnitude[bin];
      peakBin = bin;
    }
  }

  audioSignalDetected = rms >= 30.0f && peakBin > 0;
  memset(audioSpectrumBars, 0, sizeof(audioSpectrumBars));
  measuredAudioFrequency = 0.0f;
  audioPeakBar = 0;
  if (!audioSignalDetected || peakMagnitude <= 0.0f) {
    return;
  }

  const float previous = audioFftMagnitude[peakBin - 1];
  const float next = audioFftMagnitude[peakBin + 1];
  const float denominator = previous - 2.0f * peakMagnitude + next;
  float offset = 0.0f;
  if (fabsf(denominator) > 0.0001f) {
    offset = 0.5f * (previous - next) / denominator;
    offset = fmaxf(-0.5f, fminf(0.5f, offset));
  }
  measuredAudioFrequency =
      (peakBin + offset) * AUDIO_ANALYSIS_SAMPLE_RATE_HZ / AUDIO_FFT_SIZE;
  measuredAudioFrequency = fminf(measuredAudioFrequency, 20000.0f);
  audioPeakBar =
      (peakBin * AUDIO_SPECTRUM_BAR_COUNT) / (AUDIO_ANALYSIS_MAX_BIN + 1);
  if (audioPeakBar >= AUDIO_SPECTRUM_BAR_COUNT) {
    audioPeakBar = AUDIO_SPECTRUM_BAR_COUNT - 1;
  }

  for (uint8_t bar = 0; bar < AUDIO_SPECTRUM_BAR_COUNT; ++bar) {
    const uint16_t firstBin =
        1 + (static_cast<uint32_t>(bar) * AUDIO_ANALYSIS_MAX_BIN) /
                AUDIO_SPECTRUM_BAR_COUNT;
    const uint16_t lastBin =
        (static_cast<uint32_t>(bar + 1) * AUDIO_ANALYSIS_MAX_BIN) /
        AUDIO_SPECTRUM_BAR_COUNT;
    float barMagnitude = 0.0f;
    for (uint16_t bin = firstBin; bin <= lastBin; ++bin) {
      if (audioFftMagnitude[bin] > barMagnitude) {
        barMagnitude = audioFftMagnitude[bin];
      }
    }
    const float relative = barMagnitude / peakMagnitude;
    audioSpectrumBars[bar] =
        static_cast<uint8_t>(sqrtf(relative) * 122.0f);
  }
}

static void drawCurrentPage() {
  if (!passcodeUnlocked) {
    drawPasscodeScreen();
    return;
  }

  switch (currentPage) {
    case MAIN_MENU:
      drawMainMenu();
      break;
    case SENSOR_MENU:
      drawSensorMenu();
      break;
    case LED_MENU:
      drawLedMenu();
      break;
    case RADIO_MENU:
      drawRadioMenu();
      break;
    case WIRELESS_MENU:
      drawWirelessMenu();
      break;
    case AUDIO_ANALYZER_MENU:
      drawAudioAnalyzerMenu();
      break;
    case AUDIO_MENU:
      drawAudioMenu();
      break;
    case NOTES_MENU:
      drawNotesMenu();
      break;
    case NOTES_LIST_MENU:
      drawNotesListMenu();
      break;
    case BATTERY_MENU:
      drawBatteryMenu();
      break;
    case GPS_MENU:
      drawGpsMenu();
      break;
    case GPS_COORDINATES_MENU:
      drawGpsCoordinatesMenu();
      break;
    case GPS_COORDINATE_VIEW_MENU:
      drawGpsCoordinateViewMenu();
      break;
    case RTC_MENU:
      drawRtcMenu();
      break;
    case RTC_SET_MENU:
      drawRtcSetMenu();
      break;
    case INFO_MENU:
      drawInfoMenu();
      break;
    case WLAN_RESULTS_MENU:
      drawWifiNetworkList();
      break;
    case BLE_RESULTS_MENU:
      drawBleDeviceList();
      break;
    case POWER_OFF_CONFIRM_MENU:
      drawPowerOffConfirmMenu();
      break;
  }
}

static void setVerticalScroll(uint16_t topFixed, uint16_t bottomFixed) {
  const uint16_t scrollArea = SCREEN_HEIGHT - topFixed - bottomFixed;
  tft.writecommand(ILI9341_VSCRDEF);
  tft.writedata(topFixed >> 8);
  tft.writedata(topFixed);
  tft.writedata(scrollArea >> 8);
  tft.writedata(scrollArea);
  tft.writedata(bottomFixed >> 8);
  tft.writedata(bottomFixed);
}

static void resetDisplay() {
  tft.init();
  tft.setRotation(0);
  setVerticalScroll(0, 0);
  tft.writecommand(ILI9341_VSCRSADD);
  tft.writedata(0);
  tft.writedata(0);
  tft.fillScreen(TFT_BLACK);
}

static void runScreenTest() {
  setStatus(DISPLAY_ROW, TFT_YELLOW, "Display: testing red/green/blue");
  tft.fillScreen(TFT_RED);
  delay(150);
  tft.fillScreen(TFT_GREEN);
  delay(150);
  tft.fillScreen(TFT_BLUE);
  delay(150);
  tft.fillScreen(TFT_BLACK);
  drawCurrentPage();
  setStatus(DISPLAY_ROW, TFT_GREEN, "Display: PASS (RGB fill)");
}

static void setLed(uint8_t red, uint8_t green, uint8_t blue) {
  statusLed.setBrightness(ledBrightness);
  statusLed.setLedColorData(0, red, green, blue);
  statusLed.show();
}

static void runRgbTest() {
  setStatus(RGB_ROW, TFT_YELLOW, "RGB LED: testing red/green/blue");
  setLed(255, 0, 0);
  delay(200);
  setLed(0, 255, 0);
  delay(200);
  setLed(0, 0, 255);
  delay(200);
  setLed(LED_COLORS[selectedLedColor].red,
         LED_COLORS[selectedLedColor].green,
         LED_COLORS[selectedLedColor].blue);
  setStatus(RGB_ROW, TFT_GREEN, "RGB LED: PASS (test complete)");
  if (currentPage == LED_MENU) {
    drawLedMenu();
  }
}

static uint16_t voiceRecordingIndex(const char *path) {
  if (path == nullptr) {
    return 0;
  }
  const char *name = strrchr(path, '/');
  name = name == nullptr ? path : name + 1;
  if (strlen(name) != 12 || strncmp(name, "VOICE", 5) != 0 ||
      strncmp(name + 8, ".WAV", 4) != 0) {
    return 0;
  }
  for (uint8_t i = 5; i < 8; ++i) {
    if (name[i] < '0' || name[i] > '9') {
      return 0;
    }
  }
  return static_cast<uint16_t>((name[5] - '0') * 100 +
                               (name[6] - '0') * 10 +
                               (name[7] - '0'));
}

static void insertAudioRecording(uint16_t number, uint32_t fileSize) {
  if (number == 0 || number > AUDIO_RECORDING_LIMIT) {
    return;
  }

  uint16_t insertAt = 0;
  while (insertAt < audioRecordingCount &&
         audioRecordings[insertAt].number < number) {
    ++insertAt;
  }
  if (insertAt < audioRecordingCount &&
      audioRecordings[insertAt].number == number) {
    audioRecordings[insertAt].fileSize = fileSize;
    return;
  }
  if (audioRecordingCount >= AUDIO_RECORDING_LIMIT) {
    return;
  }

  for (uint16_t i = audioRecordingCount; i > insertAt; --i) {
    audioRecordings[i] = audioRecordings[i - 1];
  }
  audioRecordings[insertAt] = {number, fileSize};
  ++audioRecordingCount;
}

static void makeWavHeader(uint8_t *header, uint32_t dataBytes) {
  memset(header, 0, WAV_HEADER_SIZE);
  memcpy(header, "RIFF", 4);
  header[4] = static_cast<uint8_t>(36 + dataBytes);
  header[5] = static_cast<uint8_t>((36 + dataBytes) >> 8);
  header[6] = static_cast<uint8_t>((36 + dataBytes) >> 16);
  header[7] = static_cast<uint8_t>((36 + dataBytes) >> 24);
  memcpy(header + 8, "WAVEfmt ", 8);
  header[16] = 16;
  header[20] = 1;
  header[22] = 1;
  header[24] = static_cast<uint8_t>(AUDIO_SAMPLE_RATE_HZ);
  header[25] = static_cast<uint8_t>(AUDIO_SAMPLE_RATE_HZ >> 8);
  header[26] = static_cast<uint8_t>(AUDIO_SAMPLE_RATE_HZ >> 16);
  header[27] = static_cast<uint8_t>(AUDIO_SAMPLE_RATE_HZ >> 24);
  const uint32_t byteRate =
      AUDIO_SAMPLE_RATE_HZ * AUDIO_BITS_PER_SAMPLE / 8;
  header[28] = static_cast<uint8_t>(byteRate);
  header[29] = static_cast<uint8_t>(byteRate >> 8);
  header[30] = static_cast<uint8_t>(byteRate >> 16);
  header[31] = static_cast<uint8_t>(byteRate >> 24);
  header[32] = AUDIO_BITS_PER_SAMPLE / 8;
  header[34] = AUDIO_BITS_PER_SAMPLE;
  memcpy(header + 36, "data", 4);
  header[40] = static_cast<uint8_t>(dataBytes);
  header[41] = static_cast<uint8_t>(dataBytes >> 8);
  header[42] = static_cast<uint8_t>(dataBytes >> 16);
  header[43] = static_cast<uint8_t>(dataBytes >> 24);
}

static uint16_t readWavU16(const uint8_t *bytes) {
  return static_cast<uint16_t>(bytes[0]) |
         (static_cast<uint16_t>(bytes[1]) << 8);
}

static uint32_t readWavU32(const uint8_t *bytes) {
  return static_cast<uint32_t>(bytes[0]) |
         (static_cast<uint32_t>(bytes[1]) << 8) |
         (static_cast<uint32_t>(bytes[2]) << 16) |
         (static_cast<uint32_t>(bytes[3]) << 24);
}

static bool runSdTest() {
  if (sdMounted) {
    SD_MMC.end();
  }
  sdMounted = false;
  audioRecordingCount = 0;
  selectedAudioRecording = 0;
  audioPageIndex = 0;
  setStatus(SD_ROW, TFT_YELLOW, "SD card: mounting...");

  if (!SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0, SD_D1, SD_D2, SD_D3) ||
      !SD_MMC.begin()) {
    setStatus(SD_ROW, TFT_RED, "SD card: FAIL (mount/check card)");
    return false;
  }
  sdMounted = true;

  File root = SD_MMC.open("/");
  if (!root || !root.isDirectory()) {
    setStatus(SD_ROW, TFT_RED, "SD card: mounted, root read failed");
    if (root) {
      root.close();
    }
    sdMounted = false;
    SD_MMC.end();
    return false;
  }

  audioRecordingCount = 0;
  uint16_t highestRecording = 0;
  for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
    if (!entry.isDirectory()) {
      const uint16_t index = voiceRecordingIndex(entry.path());
      if (index > highestRecording) {
        highestRecording = index;
      }
      if (index != 0) {
        insertAudioRecording(index, static_cast<uint32_t>(entry.size()));
      }
    }
    entry.close();
  }
  root.close();

  nextVoiceRecordingNumber = highestRecording + 1;
  selectedAudioRecording =
      audioRecordingCount == 0 ? 0 : audioRecordingCount - 1;
  audioPageIndex =
      selectedAudioRecording / AUDIO_FILES_PER_PAGE;
  if (audioRecordingCount == 0) {
    audioPageIndex = 0;
  }
  setStatus(SD_ROW, TFT_GREEN, "SD card: PASS (mounted, root readable)");
  return true;
}

static bool writeEs8311Register(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ES8311_I2C_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static uint8_t audioVolumeRegisterValue(uint8_t volumePercent) {
  if (volumePercent == 0) {
    return 0;
  }
  return static_cast<uint8_t>(
      (static_cast<uint16_t>(volumePercent) * 256U) / 100U - 1U);
}

static bool setAudioVolume(uint8_t volumePercent) {
  if (!writeEs8311Register(0x32,
                           audioVolumeRegisterValue(volumePercent))) {
    return false;
  }
  audioVolumePercent = volumePercent;
  audioVolumeWriteFailed = false;
  return true;
}

static bool readEs8311Register(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(ES8311_I2C_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(ES8311_I2C_ADDRESS, static_cast<uint8_t>(1)) != 1) {
    return false;
  }
  value = Wire.read();
  return true;
}

// Configure the ES8311 for the board's 16 kHz, 16-bit mono I2S stream.
static bool initializeEs8311Codec() {
  if (!writeEs8311Register(0x00, 0x1F)) {
    return false;
  }
  delay(20);
  if (!writeEs8311Register(0x00, 0x00) ||
      !writeEs8311Register(0x00, 0x80) ||
      !writeEs8311Register(0x01, 0x3F)) {
    return false;
  }

  uint8_t value;
  if (!readEs8311Register(0x06, value) ||
      !writeEs8311Register(0x06, value & ~0x20)) {
    return false;
  }
  if (!readEs8311Register(0x02, value) ||
      !writeEs8311Register(0x02, value & 0x07) ||
      !writeEs8311Register(0x03, 0x10) ||
      !writeEs8311Register(0x04, 0x10) ||
      !writeEs8311Register(0x05, 0x00) ||
      !readEs8311Register(0x06, value) ||
      !writeEs8311Register(0x06, (value & 0xE0) | 0x03) ||
      !readEs8311Register(0x07, value) ||
      !writeEs8311Register(0x07, value & 0xC0) ||
      !writeEs8311Register(0x08, 0xFF)) {
    return false;
  }

  if (!readEs8311Register(0x00, value) ||
      !writeEs8311Register(0x00, value & 0xBF) ||
      !writeEs8311Register(0x09, 0x0C) ||
      !writeEs8311Register(0x0A, 0x0C) ||
      !writeEs8311Register(0x0D, 0x01) ||
      !writeEs8311Register(0x0E, 0x02) ||
      !writeEs8311Register(0x12, 0x00) ||
      !writeEs8311Register(0x13, 0x10) ||
      !writeEs8311Register(0x1C, 0x6A) ||
      !writeEs8311Register(0x37, 0x08) ||
      !writeEs8311Register(0x32,
                           audioVolumeRegisterValue(audioVolumePercent)) ||
      !writeEs8311Register(0x17, 0xC8) ||
      !writeEs8311Register(0x14, 0x1A)) {
    return false;
  }
  return true;
}

static bool initializeAudio() {
  pinMode(AMP_ENABLE, OUTPUT);
  digitalWrite(AMP_ENABLE, LOW);

  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  // The RTC library calls Wire.begin() without pins; start this bus first.
  rtcDs3231.begin();
  Wire.setTimeOut(50);
  codecI2S.setPins(I2S_BCK, I2S_WS, I2S_DOUT, I2S_DIN, I2S_MCK);
  if (!codecI2S.begin(I2S_MODE_STD, AUDIO_SAMPLE_RATE_HZ,
                      I2S_DATA_BIT_WIDTH_16BIT,
                      I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    return false;
  }
  codecI2S.setTimeout(250);
  if (!initializeEs8311Codec()) {
    return false;
  }

  return true;
}

static bool configureAudioSampleRate(uint32_t sampleRate) {
  if (!codecI2S.configureTX(sampleRate, I2S_DATA_BIT_WIDTH_16BIT,
                            I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT) ||
      !codecI2S.configureRX(sampleRate, I2S_DATA_BIT_WIDTH_16BIT,
                            I2S_SLOT_MODE_MONO)) {
    return false;
  }
  return initializeEs8311Codec();
}

static bool setWifiEnabled(bool enabled) {
  if (!WiFi.mode(enabled ? WIFI_STA : WIFI_OFF)) {
    return false;
  }
  wifiEnabled = enabled;
  if (!enabled) {
    scanBleAfterWifi = false;
  }
  return true;
}

static bool setBluetoothEnabled(bool enabled) {
  if (enabled) {
    if (!bleInitialized) {
      BLEDevice::init("");
      bleScanner = BLEDevice::getScan();
      if (bleScanner == nullptr) {
        BLEDevice::deinit(true);
        return false;
      }
      bleScanner->setAdvertisedDeviceCallbacks(&bleScanCallbacks, false);
      bleScanner->setInterval(100);
      bleScanner->setWindow(90);
      bleInitialized = true;
    }
    bluetoothEnabled = true;
    return true;
  }

  if (bleInitialized) {
    if (bleScanner != nullptr) {
      bleScanner->stop();
      bleScanner->clearResults();
    }
    BLEDevice::deinit(true);
    bleScanner = nullptr;
    bleInitialized = false;
  }
  if (bleScanning) {
    bleScanning = false;
    bleScanDone = true;
    bleScanFailed = true;
  }
  bleScanFinished = false;
  bluetoothEnabled = false;
  return true;
}

static bool configureBootWakeup() {
  return rtc_gpio_init(GPIO_NUM_0) == ESP_OK &&
         rtc_gpio_set_direction(GPIO_NUM_0, RTC_GPIO_MODE_INPUT_ONLY) ==
             ESP_OK &&
         rtc_gpio_pullup_en(GPIO_NUM_0) == ESP_OK &&
         rtc_gpio_pulldown_dis(GPIO_NUM_0) == ESP_OK &&
         esp_sleep_enable_ext0_wakeup(GPIO_NUM_0, 0) == ESP_OK;
}

static void enterDeepSleep() {
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString("Release BOOT to power off",
                       SCREEN_WIDTH / 2, 250, 1);
  while (digitalRead(KEY_PIN) == LOW) {
    delay(10);
  }

  if (!configureBootWakeup()) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawCentreString("BOOT wake setup failed",
                         SCREEN_WIDTH / 2, 250, 1);
    return;
  }

  setLed(0, 0, 0);
  digitalWrite(AMP_ENABLE, LOW);
  setWifiEnabled(false);
  setBluetoothEnabled(false);
  if (sdMounted) {
    SD_MMC.end();
    sdMounted = false;
  }
  codecI2S.end();

  tft.writecommand(ILI9341_DISPOFF);
  tft.writecommand(ILI9341_SLPIN);
  delay(120);
  digitalWrite(DISPLAY_BACKLIGHT_PIN, LOW);
  esp_deep_sleep_start();
}

static void runWifiFrequencyScan(bool scanBleWhenDone) {
  if (wifiScanning || bleScanning) {
    return;
  }
  scanBleAfterWifi = scanBleWhenDone;
  wifiScanning = true;
  wifiScanDone = false;
  wifiScanFailed = false;
  wifiTotalCount = 0;
  wifiNetworkCount = 0;
  wifiPageIndex = 0;
  for (uint8_t channel = 0; channel <= WIFI_CHANNEL_MAX; ++channel) {
    wifiChannelCounts[channel] = 0;
    wifiStrongestRssi[channel] = -127;
  }
  wifiScanStartedAt = millis();
  drawRadioMenu();

  if (!setWifiEnabled(true)) {
    wifiScanFailed = true;
    wifiScanning = false;
    wifiScanDone = true;
    drawRadioMenu();
    return;
  }
  WiFi.scanNetworks(true, false, true, 120);
}

static void runBleFrequencyScan() {
  if (wifiScanning || bleScanning) {
    return;
  }
  bleScanning = true;
  bleScanDone = false;
  bleScanFailed = false;
  bleDeviceCount = 0;
  bleStoredDeviceCount = 0;
  blePageIndex = 0;
  bleStrongestRssi = -127;
  drawRadioMenu();

  if (!setBluetoothEnabled(true) || bleScanner == nullptr) {
    bleScanning = false;
    bleScanDone = true;
    bleScanFailed = true;
    drawRadioMenu();
    return;
  }

  bleScanner->setActiveScan(true);
  bleScanFinished = false;
  if (!bleScanner->start(BLE_SCAN_SECONDS, onBleScanComplete, false)) {
    bleScanFailed = true;
    bleScanning = false;
    bleScanDone = true;
    bleScanner->clearResults();
    drawRadioMenu();
    return;
  }
  bleScanStartedAt = millis();
  drawRadioMenu();
}

static void serviceWirelessScans() {
  bool redrawRadioMenu = false;
  if (wifiScanning) {
    const int16_t found = WiFi.scanComplete();
    const bool wifiScanTimedOut =
        millis() - wifiScanStartedAt >= WIFI_SCAN_TIMEOUT_MS;
    if (found != WIFI_SCAN_RUNNING || wifiScanTimedOut) {
      if (found < 0 || wifiScanTimedOut) {
        wifiScanFailed = true;
      } else {
        for (int16_t i = 0; i < found; ++i) {
          const uint8_t channel = WiFi.channel(i);
          if (channel == 0 || channel > WIFI_CHANNEL_MAX) {
            continue;
          }

          ++wifiChannelCounts[channel];
          ++wifiTotalCount;
          const int16_t rssi = WiFi.RSSI(i);
          if (rssi > wifiStrongestRssi[channel]) {
            wifiStrongestRssi[channel] = rssi;
          }
          storeWifiNetwork(WiFi.SSID(i), WiFi.BSSIDstr(i),
                           wifiChannelFrequency(channel), rssi);
        }
      }
      WiFi.scanDelete();
      wifiScanning = false;
      wifiScanDone = true;
      redrawRadioMenu = true;
    }
  }

  if (!wifiScanning && scanBleAfterWifi) {
    scanBleAfterWifi = false;
    runBleFrequencyScan();
    redrawRadioMenu = false;
  }

  if (bleScanning &&
      (bleScanFinished ||
       millis() - bleScanStartedAt >= (BLE_SCAN_SECONDS + 2) * 1000)) {
    if (!bleScanFinished) {
      if (bleScanner != nullptr) {
        bleScanner->stop();
      }
      bleScanFailed = true;
    }
    if (bleScanner != nullptr) {
      bleScanner->clearResults();
    }
    bleScanFinished = false;
    bleScanning = false;
    bleScanDone = true;
    redrawRadioMenu = true;
  }

  if (redrawRadioMenu && currentPage == RADIO_MENU) {
    drawRadioMenu();
  }
}

static void stopAudioRecording(const char *endMessage = nullptr) {
  if (!audioRecording) {
    return;
  }

  audioRecording = false;
  audioPaused = false;
  const size_t pendingBytes =
      audioRecordingPendingBytes - (audioRecordingPendingBytes % 2);
  if (pendingBytes > 0) {
    const size_t bytesWritten =
        activeRecordingFile.write(audioIoBuffer, pendingBytes);
    audioDataBytes += bytesWritten;
    if (bytesWritten != pendingBytes) {
      endMessage = "SD write failed; partial saved";
    }
  }
  audioRecordingPendingBytes = 0;
  bool saved = false;
  if (audioDataBytes > 0 && (audioDataBytes & 1) == 0 &&
      audioDataBytes <= MAX_WAV_DATA_BYTES) {
    uint8_t header[WAV_HEADER_SIZE];
    makeWavHeader(header, audioDataBytes);
    if (activeRecordingFile.seek(0) &&
        activeRecordingFile.write(header, sizeof(header)) == sizeof(header)) {
      activeRecordingFile.flush();
      saved = true;
    }
  }
  activeRecordingFile.close();

  if (!saved) {
    if (activeAudioPath[0] != '\0') {
      SD_MMC.remove(activeAudioPath);
    }
    activeAudioPath[0] = '\0';
    const bool hadAudioData = audioDataBytes > 0;
    audioDataBytes = 0;
    setAudioStatus(TFT_RED,
                   hadAudioData
                       ? "WAV finalization failed; file discarded"
                       : endMessage != nullptr ? endMessage
                                                : "No audio captured; file discarded");
    drawAudioMenu();
    return;
  }

  insertAudioRecording(activeRecordingNumber,
                      audioDataBytes + WAV_HEADER_SIZE);
  ++nextVoiceRecordingNumber;
  for (uint16_t i = 0; i < audioRecordingCount; ++i) {
    if (audioRecordings[i].number == activeRecordingNumber) {
      selectedAudioRecording = i;
      break;
    }
  }
  audioPageIndex = selectedAudioRecording / AUDIO_FILES_PER_PAGE;

  char status[48];
  if (endMessage != nullptr) {
    snprintf(status, sizeof(status), "%s", endMessage);
    setAudioStatus(TFT_YELLOW, status);
  } else {
    snprintf(status, sizeof(status), "Saved %s", activeAudioPath);
    setAudioStatus(TFT_GREEN, status);
  }
  activeAudioPath[0] = '\0';
  audioDataBytes = 0;
  drawAudioMenu();
}

static void startAudioRecording(bool continueSession = false) {
  if (!codecReady) {
    setAudioStatus(TFT_RED, "Audio hardware is not ready");
    return;
  }
  if (audioAnalyzing) {
    setAudioStatus(TFT_YELLOW, "Stop live analysis before recording");
    return;
  }
  if (audioPlaying) {
    setAudioStatus(TFT_YELLOW, "Stop playback before recording");
    return;
  }
  if (!sdMounted && !runSdTest()) {
    setAudioStatus(TFT_RED, "Recording failed: SD unavailable");
    return;
  }
  if (nextVoiceRecordingNumber > AUDIO_RECORDING_LIMIT) {
    setAudioStatus(TFT_RED, "Recording file limit reached");
    return;
  }

  char path[16];
  snprintf(path, sizeof(path), "/VOICE%03u.WAV",
           static_cast<unsigned>(nextVoiceRecordingNumber));
  while (SD_MMC.exists(path) &&
         nextVoiceRecordingNumber < AUDIO_RECORDING_LIMIT) {
    ++nextVoiceRecordingNumber;
    snprintf(path, sizeof(path), "/VOICE%03u.WAV",
             static_cast<unsigned>(nextVoiceRecordingNumber));
  }
  if (SD_MMC.exists(path)) {
    setAudioStatus(TFT_RED, "Recording file limit reached");
    return;
  }

  activeRecordingFile = SD_MMC.open(path, FILE_WRITE);
  if (!activeRecordingFile) {
    setAudioStatus(TFT_RED, "Could not create WAV file");
    return;
  }
  uint8_t header[WAV_HEADER_SIZE];
  makeWavHeader(header, 0);
  if (activeRecordingFile.write(header, sizeof(header)) != sizeof(header)) {
    activeRecordingFile.close();
    SD_MMC.remove(path);
    setAudioStatus(TFT_RED, "Could not write WAV header");
    return;
  }

  snprintf(activeAudioPath, sizeof(activeAudioPath), "%s", path);
  activeRecordingNumber = nextVoiceRecordingNumber;
  audioDataBytes = 0;
  audioRecordingPendingBytes = 0;
  if (!continueSession) {
    audioRecordingStartedAt = millis();
    audioPauseStartedAt = 0;
    audioPausedDuration = 0;
    lastAudioStatusRefresh = 0;
  }
  lastAudioInputProgressAt = millis();
  audioRecording = true;
  setAudioStatus(TFT_YELLOW,
                 continueSession ? "New WAV segment; recording continues"
                                 : "Recording to SD; stop to save");
  drawAudioMenu();
}

static void finishAudioPlayback(uint16_t color, const char *message) {
  if (!audioPlaying) {
    return;
  }
  audioPlaying = false;
  audioPaused = false;
  activePlaybackFile.close();
  activeAudioPath[0] = '\0';
  playbackBytesRemaining = 0;
  playbackDataBytesTotal = 0;
  setAudioStatus(color, message);
  drawAudioMenu();
}

static void startAudioPlayback() {
  if (!codecReady) {
    setAudioStatus(TFT_RED, "Audio hardware is not ready");
    return;
  }
  if (audioAnalyzing) {
    setAudioStatus(TFT_YELLOW, "Stop live analysis before playback");
    return;
  }
  if (audioRecording) {
    setAudioStatus(TFT_YELLOW, "Stop recording before playback");
    return;
  }
  if (!sdMounted && !runSdTest()) {
    setAudioStatus(TFT_RED, "Playback failed: SD unavailable");
    return;
  }
  if (audioRecordingCount == 0) {
    setAudioStatus(TFT_YELLOW, "No voice recordings on SD");
    return;
  }

  if (selectedAudioRecording >= audioRecordingCount) {
    selectedAudioRecording = audioRecordingCount - 1;
  }
  const AudioRecordingInfo &selected =
      audioRecordings[selectedAudioRecording];
  char path[16];
  snprintf(path, sizeof(path), "/VOICE%03u.WAV",
           static_cast<unsigned>(selected.number));
  File playback = SD_MMC.open(path, FILE_READ);
  if (!playback) {
    setAudioStatus(TFT_RED, "Could not open selected WAV");
    return;
  }

  uint8_t header[WAV_HEADER_SIZE];
  const size_t bytesRead = playback.read(header, sizeof(header));
  const size_t fileSize = playback.size();
  if (bytesRead != sizeof(header) || fileSize < sizeof(header) ||
      memcmp(header, "RIFF", 4) != 0 ||
      memcmp(header + 8, "WAVEfmt ", 8) != 0 ||
      memcmp(header + 36, "data", 4) != 0 ||
      readWavU16(header + 20) != 1 ||
      readWavU16(header + 22) != 1 ||
      readWavU32(header + 24) != AUDIO_SAMPLE_RATE_HZ ||
      readWavU16(header + 32) != AUDIO_BITS_PER_SAMPLE / 8 ||
      readWavU16(header + 34) != AUDIO_BITS_PER_SAMPLE) {
    playback.close();
    setAudioStatus(TFT_RED, "Selected file is not supported PCM WAV");
    return;
  }

  playbackBytesRemaining = readWavU32(header + 40);
  if (playbackBytesRemaining == 0 ||
      (playbackBytesRemaining & 1) != 0 ||
      playbackBytesRemaining > fileSize - sizeof(header)) {
    playback.close();
    setAudioStatus(TFT_RED, "Selected WAV has invalid data size");
    return;
  }
  playbackDataBytesTotal = playbackBytesRemaining;
  if (!codecI2S.configureTX(AUDIO_SAMPLE_RATE_HZ,
                            I2S_DATA_BIT_WIDTH_16BIT,
                            I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT) ||
      !playback.seek(WAV_HEADER_SIZE)) {
    playback.close();
    setAudioStatus(TFT_RED, "Could not start WAV playback");
    return;
  }

  activePlaybackFile = playback;
  snprintf(activeAudioPath, sizeof(activeAudioPath), "%s", path);
  audioPlaying = true;
  audioPaused = false;
  setAudioStatus(TFT_YELLOW, "Playing selected WAV");
  drawAudioMenu();
}

static void stopAudioPlayback() {
  finishAudioPlayback(TFT_WHITE, "Playback stopped");
}

static void toggleAudioPause() {
  if (!audioRecording && !audioPlaying) {
    setAudioStatus(TFT_YELLOW, "Nothing is recording or playing");
    return;
  }

  const uint32_t now = millis();
  if (!audioPaused) {
    audioPaused = true;
    audioPauseStartedAt = now;
    setAudioStatus(TFT_YELLOW,
                   audioRecording ? "Recording paused" : "Playback paused");
  } else {
    if (audioRecording) {
      audioPausedDuration += now - audioPauseStartedAt;
      lastAudioInputProgressAt = now;
    }
    audioPaused = false;
    setAudioStatus(TFT_GREEN,
                   audioRecording ? "Recording resumed" : "Playback resumed");
  }
  drawAudioMenu();
}

static void stopAudioAnalyzer(const char *message) {
  audioAnalyzing = false;
  audioAnalysisSampleCount = 0;
  audioAnalysisPendingBytes = 0;
  snprintf(audioAnalyzerStatus, sizeof(audioAnalyzerStatus), "%s", message);
  if (!configureAudioSampleRate(AUDIO_SAMPLE_RATE_HZ)) {
    codecReady = false;
    snprintf(audioAnalyzerStatus, sizeof(audioAnalyzerStatus),
             "Audio rate restore failed");
  }
}

static void startAudioAnalyzer() {
  if (!codecReady) {
    if (currentPage == AUDIO_ANALYZER_MENU) {
      snprintf(audioAnalyzerStatus, sizeof(audioAnalyzerStatus),
               "Audio hardware is not ready");
      drawAudioAnalyzerMenu();
    } else {
      setAudioStatus(TFT_RED, "Audio hardware is not ready");
    }
    return;
  }
  if (audioRecording || audioPlaying) {
    setAudioStatus(TFT_YELLOW, "Stop recording or playback first");
    return;
  }
  if (!configureAudioSampleRate(AUDIO_ANALYSIS_SAMPLE_RATE_HZ)) {
    const bool restored = configureAudioSampleRate(AUDIO_SAMPLE_RATE_HZ);
    codecReady = restored;
    const char *message = restored ? "Could not set 48 kHz analyzer"
                                   : "Audio I2S recovery failed";
    if (currentPage == AUDIO_ANALYZER_MENU) {
      snprintf(audioAnalyzerStatus, sizeof(audioAnalyzerStatus), "%s", message);
      drawAudioAnalyzerMenu();
    } else {
      setAudioStatus(TFT_RED, message);
    }
    return;
  }
  audioAnalyzing = true;
  audioAnalysisSampleCount = 0;
  audioAnalysisPendingBytes = 0;
  lastAnalyzerInputProgressAt = millis();
  measuredAudioFrequency = 0.0f;
  audioSignalDetected = false;
  memset(audioSpectrumBars, 0, sizeof(audioSpectrumBars));
  snprintf(audioAnalyzerStatus, sizeof(audioAnalyzerStatus), "Analysis paused");
  lastAudioGraphRefresh = 0;
  currentPage = AUDIO_ANALYZER_MENU;
  drawAudioAnalyzerMenu();
}

static void deleteSelectedAudioRecording() {
  if (audioRecording || audioPlaying || audioAnalyzing) {
    deleteConfirmation = false;
    setAudioStatus(TFT_YELLOW, "Stop audio before deleting a file");
    drawAudioMenu();
    return;
  }
  if (!sdMounted || selectedAudioRecording >= audioRecordingCount) {
    deleteConfirmation = false;
    setAudioStatus(TFT_RED, "No selected file or SD card");
    drawAudioMenu();
    return;
  }

  const AudioRecordingInfo deleted =
      audioRecordings[selectedAudioRecording];
  char path[16];
  snprintf(path, sizeof(path), "/VOICE%03u.WAV",
           static_cast<unsigned>(deleted.number));
  if (!SD_MMC.remove(path)) {
    deleteConfirmation = false;
    setAudioStatus(TFT_RED, "Could not delete selected WAV");
    drawAudioMenu();
    return;
  }

  for (uint16_t i = selectedAudioRecording; i + 1 < audioRecordingCount; ++i) {
    audioRecordings[i] = audioRecordings[i + 1];
  }
  --audioRecordingCount;
  if (audioRecordingCount == 0) {
    selectedAudioRecording = 0;
    audioPageIndex = 0;
  } else {
    if (selectedAudioRecording >= audioRecordingCount) {
      selectedAudioRecording = audioRecordingCount - 1;
    }
    audioPageIndex = selectedAudioRecording / AUDIO_FILES_PER_PAGE;
  }
  if (deleted.number < nextVoiceRecordingNumber) {
    nextVoiceRecordingNumber = deleted.number;
  }

  char message[48];
  snprintf(message, sizeof(message), "Deleted VOICE%03u.WAV",
           static_cast<unsigned>(deleted.number));
  deleteConfirmation = false;
  setAudioStatus(TFT_GREEN, message);
  drawAudioMenu();
}

static void serviceLiveAudioAnalysis() {
  if (!audioAnalyzing) {
    return;
  }
  const size_t requestedBytes =
      sizeof(audioIoBuffer) - audioAnalysisPendingBytes;
  const size_t bytesRead =
      codecI2S.readBytes(
          reinterpret_cast<char *>(audioIoBuffer + audioAnalysisPendingBytes),
          requestedBytes);
  if (bytesRead > 0) {
    audioAnalysisPendingBytes += bytesRead;
    lastAnalyzerInputProgressAt = millis();
  }
  if (audioAnalysisPendingBytes < sizeof(audioIoBuffer)) {
    if (millis() - lastAnalyzerInputProgressAt >= AUDIO_INPUT_STALL_MS) {
      stopAudioAnalyzer("Mic input stalled; analysis stopped");
      if (currentPage == AUDIO_ANALYZER_MENU) {
        drawAudioAnalyzerMenu();
      }
    }
    return;
  }
  if ((audioAnalysisPendingBytes & 1) != 0) {
    stopAudioAnalyzer("Invalid mic data; analysis stopped");
    if (currentPage == AUDIO_ANALYZER_MENU) {
      drawAudioAnalyzerMenu();
    }
    return;
  }

  for (size_t byteIndex = 0; byteIndex < audioAnalysisPendingBytes;
       byteIndex += 2) {
    const uint16_t sample =
        static_cast<uint16_t>(audioIoBuffer[byteIndex]) |
        (static_cast<uint16_t>(audioIoBuffer[byteIndex + 1]) << 8);
    audioFftReal[audioAnalysisSampleCount++] =
        static_cast<int16_t>(sample);
    if (audioAnalysisSampleCount == AUDIO_FFT_SIZE) {
      calculateAudioSpectrum();
      audioAnalysisSampleCount = 0;
      if (currentPage == AUDIO_ANALYZER_MENU &&
          millis() - lastAudioGraphRefresh >= 100) {
        lastAudioGraphRefresh = millis();
        drawAudioAnalyzerStatus();
        drawAudioAnalyzerGraph();
      }
    }
  }
  audioAnalysisPendingBytes = 0;
}

static void serviceAudioStreaming() {
  const uint32_t now = millis();
  if ((audioRecording || audioPlaying) &&
      currentPage == AUDIO_MENU &&
      now - lastAudioStatusRefresh >= 500) {
    lastAudioStatusRefresh = now;
    drawAudioStatusLine();
  }

  if (audioRecording) {
    if (audioPaused) {
      return;
    }
    if (audioDataBytes >= MAX_WAV_DATA_BYTES) {
      stopAudioRecording("WAV segment full; continuing");
      startAudioRecording(true);
      return;
    }

    const size_t requestedBytes =
        sizeof(audioIoBuffer) - audioRecordingPendingBytes;
    const size_t bytesRead =
        codecI2S.readBytes(
            reinterpret_cast<char *>(audioIoBuffer +
                                     audioRecordingPendingBytes),
            requestedBytes);
    if (bytesRead > 0) {
      audioRecordingPendingBytes += bytesRead;
      lastAudioInputProgressAt = millis();
    }
    if (audioRecordingPendingBytes < sizeof(audioIoBuffer)) {
      if (millis() - lastAudioInputProgressAt >= AUDIO_INPUT_STALL_MS) {
        stopAudioRecording(audioDataBytes > 0
                               ? "Mic input stalled; partial saved"
                               : "Mic input stalled; no data saved");
      }
      return;
    }
    const uint32_t remainingDataBytes =
        MAX_WAV_DATA_BYTES - audioDataBytes;
    size_t bytesToWrite =
        sizeof(audioIoBuffer) < remainingDataBytes
            ? sizeof(audioIoBuffer)
            : remainingDataBytes;
    bytesToWrite &= ~static_cast<size_t>(1);
    if (bytesToWrite == 0) {
      stopAudioRecording("WAV segment full; continuing");
      startAudioRecording(true);
      return;
    }

    const size_t bytesWritten =
        activeRecordingFile.write(audioIoBuffer, bytesToWrite);
    audioDataBytes += bytesWritten;
    audioRecordingPendingBytes = 0;
    if (bytesWritten != bytesToWrite) {
      stopAudioRecording(audioDataBytes > 0
                             ? "SD full/write failed; partial saved"
                             : "SD write failed; no data saved");
      return;
    }
    if (bytesToWrite < sizeof(audioIoBuffer)) {
      stopAudioRecording("WAV segment full; continuing");
      startAudioRecording(true);
      return;
    }
    return;
  }

  if (audioPlaying) {
    if (audioPaused) {
      return;
    }
    const size_t bytesToRead =
        playbackBytesRemaining < sizeof(audioIoBuffer)
            ? playbackBytesRemaining
            : sizeof(audioIoBuffer);
    const size_t bytesRead =
        activePlaybackFile.read(audioIoBuffer, bytesToRead);
    if (bytesRead != bytesToRead) {
      finishAudioPlayback(TFT_RED, "WAV read failed");
      return;
    }
    const size_t bytesWritten = codecI2S.write(audioIoBuffer, bytesRead);
    if (bytesWritten != bytesRead) {
      finishAudioPlayback(TFT_RED, "I2S playback failed");
      return;
    }
    playbackBytesRemaining -= bytesWritten;
    if (playbackBytesRemaining == 0) {
      finishAudioPlayback(TFT_GREEN, "Playback complete");
    }
    return;
  }

  if (audioAnalyzing) {
    serviceLiveAudioAnalysis();
  }
}

static bool pointInRect(uint16_t x, uint16_t y, int16_t left, int16_t top,
                        int16_t width, int16_t height) {
  return x >= left && x < left + width && y >= top && y < top + height;
}

static void handleNoteTouch(uint16_t x, uint16_t y) {
  if (pointInRect(x, y, 3, 244, 54, 30)) {
    startNewNote();
    return;
  }
  if (pointInRect(x, y, 60, 244, 54, 30)) {
    refreshNoteFiles();
    currentPage = NOTES_LIST_MENU;
    drawCurrentPage();
    return;
  }
  if (pointInRect(x, y, 117, 244, 54, 30)) {
    saveNote();
    return;
  }
  if (pointInRect(x, y, 174, 244, 63, 30)) {
    currentPage = MAIN_MENU;
    drawCurrentPage();
    return;
  }

  for (uint8_t row = 0; row < 4; ++row) {
    const int16_t keyY = NOTE_KEY_TOP + row * NOTE_KEY_ROW_SPACING;
    for (uint8_t column = 0; column < 3; ++column) {
      if (!pointInRect(x, y, 20 + column * 70, keyY, NOTE_KEY_WIDTH,
                       NOTE_KEY_ROW_HEIGHT)) {
        continue;
      }
      if (row < 3) {
        appendNoteCharacter('1' + row * 3 + column);
      } else if (column == 0) {
        const size_t length = strlen(noteBuffer);
        if (length > 0) {
          noteBuffer[length - 1] = '\0';
          noteDirty = true;
          snprintf(noteStatus, sizeof(noteStatus), "Unsaved changes");
          drawNotesMenu();
        }
      } else if (column == 1) {
        appendNoteCharacter('0');
      } else {
        appendNoteCharacter('\n');
      }
      return;
    }
  }
}

static void handleNoteListTouch(uint16_t x, uint16_t y) {
  const uint16_t firstIndex =
      noteFilePageIndex * NOTE_FILES_PER_PAGE;
  for (uint8_t row = 0; row < NOTE_FILES_PER_PAGE; ++row) {
    const uint16_t index = firstIndex + row;
    if (index < noteFileCount &&
        pointInRect(x, y, 10, 43 + row * 29, 220, 25)) {
      selectedNoteFile = index;
      drawNotesListMenu();
      return;
    }
  }

  if (pointInRect(x, y, 5, 238, 110, 28)) {
    if (noteFilePageIndex > 0) {
      --noteFilePageIndex;
      selectedNoteFile = noteFilePageIndex * NOTE_FILES_PER_PAGE;
      drawNotesListMenu();
    }
  } else if (pointInRect(x, y, 125, 238, 110, 28)) {
    if (noteFilePageIndex + 1 < noteFilePageCount()) {
      ++noteFilePageIndex;
      selectedNoteFile = noteFilePageIndex * NOTE_FILES_PER_PAGE;
      drawNotesListMenu();
    }
  } else if (pointInRect(x, y, 5, 278, 110, 34)) {
    readSelectedNote();
  } else if (pointInRect(x, y, 125, 278, 110, 34)) {
    currentPage = NOTES_MENU;
    drawCurrentPage();
  }
}

static void handlePasscodeTouch(uint16_t x, uint16_t y) {
  static constexpr int16_t KEY_X[] = {20, 90, 160};
  static constexpr int16_t KEY_Y[] = {122, 161, 200, 239};
  for (uint8_t row = 0; row < 4; ++row) {
    for (uint8_t column = 0; column < 3; ++column) {
      if (!pointInRect(x, y, KEY_X[column], KEY_Y[row], 60, 34)) {
        continue;
      }

      if (row < 3 || column == 1) {
        if (passcodeLength < STARTUP_PASSCODE_LENGTH) {
          passcodeInput[passcodeLength++] =
              row < 3 ? '1' + row * 3 + column : '0';
          passcodeInput[passcodeLength] = '\0';
          snprintf(passcodeStatus, sizeof(passcodeStatus), "%u of 5 digits",
                   static_cast<unsigned>(passcodeLength));
        }
      } else if (column == 0) {
        passcodeLength = 0;
        passcodeInput[0] = '\0';
        snprintf(passcodeStatus, sizeof(passcodeStatus), "Enter the 5-digit code");
      } else if (passcodeLength == STARTUP_PASSCODE_LENGTH &&
                 strcmp(passcodeInput, STARTUP_PASSCODE) == 0) {
        passcodeUnlocked = true;
        passcodeInput[0] = '\0';
        passcodeLength = 0;
        currentPage = MAIN_MENU;
        drawCurrentPage();
        return;
      } else {
        passcodeLength = 0;
        passcodeInput[0] = '\0';
        snprintf(passcodeStatus, sizeof(passcodeStatus), "Incorrect code");
      }
      drawPasscodeScreen();
      return;
    }
  }
}

static void selectLedColor(uint8_t index) {
  selectedLedColor = index;
  const LedColorChoice &color = LED_COLORS[selectedLedColor];
  setLed(color.red, color.green, color.blue);
  drawLedMenu();
}

static void adjustLedBrightness(bool increase) {
  if (increase) {
    ledBrightness = ledBrightness > 255 - LED_BRIGHTNESS_STEP
                        ? 255
                        : ledBrightness + LED_BRIGHTNESS_STEP;
  } else {
    ledBrightness = ledBrightness < LED_BRIGHTNESS_STEP
                        ? 0
                        : ledBrightness - LED_BRIGHTNESS_STEP;
  }
  const LedColorChoice &color = LED_COLORS[selectedLedColor];
  setLed(color.red, color.green, color.blue);
  drawLedMenu();
}

static void adjustAudioVolume(bool increase) {
  if (!codecReady) {
    audioVolumeWriteFailed = true;
    drawAudioStatusLine();
    return;
  }

  uint8_t newVolume = audioVolumePercent;
  if (increase) {
    newVolume = newVolume > 100 - AUDIO_VOLUME_STEP
                    ? 100
                    : newVolume + AUDIO_VOLUME_STEP;
  } else {
    newVolume = newVolume < AUDIO_VOLUME_STEP
                    ? 0
                    : newVolume - AUDIO_VOLUME_STEP;
  }

  if (newVolume != audioVolumePercent && !setAudioVolume(newVolume)) {
    audioVolumeWriteFailed = true;
  }
  drawAudioStatusLine();
}

static void handleTouch(uint16_t x, uint16_t y) {
  if (!passcodeUnlocked) {
    handlePasscodeTouch(x, y);
    return;
  }

  if (currentPage == MAIN_MENU) {
    if (pointInRect(x, y, 5, 257, 230, 42)) {
      currentPage = POWER_OFF_CONFIRM_MENU;
      drawCurrentPage();
      return;
    }

    if (y >= 30 && y < 246 && (x >= 5 && x < 118 || x >= 122 && x < 235)) {
      const uint8_t row = (y - 30) / 44;
      if ((y - 30) % 44 >= 40) {
        return;
      }
      const uint8_t index = row * 2 + (x >= 122 ? 1 : 0);
      switch (index) {
        case 0:
          currentPage = SENSOR_MENU;
          break;
        case 1:
          currentPage = LED_MENU;
          break;
        case 2:
          currentPage = AUDIO_MENU;
          audioPageIndex =
              audioRecordingCount == 0 ? 0
                                       : selectedAudioRecording /
                                             AUDIO_FILES_PER_PAGE;
          break;
        case 3:
          currentPage = NOTES_MENU;
          break;
        case 4:
          sampleBattery();
          currentPage = BATTERY_MENU;
          break;
        case 5:
          currentPage = GPS_MENU;
          lastGpsDisplayAt = 0;
          break;
        case 6:
          currentPage = RADIO_MENU;
          break;
        case 7:
          currentPage = WIRELESS_MENU;
          break;
        case 8:
          currentPage = RTC_MENU;
          break;
        case 9:
          currentPage = INFO_MENU;
          break;
        default:
          return;
      }
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == POWER_OFF_CONFIRM_MENU) {
    if (pointInRect(x, y, 20, 196, 90, 40)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 130, 196, 90, 40)) {
      enterDeepSleep();
    }
    return;
  }

  if (currentPage == NOTES_MENU) {
    handleNoteTouch(x, y);
    return;
  }

  if (currentPage == NOTES_LIST_MENU) {
    handleNoteListTouch(x, y);
    return;
  }

  if (currentPage == WIRELESS_MENU) {
    if (pointInRect(x, y, 15, 82, 210, 48)) {
      if (!setWifiEnabled(!wifiEnabled)) {
        drawWirelessMenu();
        tft.setTextColor(TFT_RED, TFT_BLACK);
        tft.drawCentreString("WiFi toggle failed", SCREEN_WIDTH / 2, 267, 1);
      } else {
        drawWirelessMenu();
      }
    } else if (pointInRect(x, y, 15, 148, 210, 48)) {
      if (!setBluetoothEnabled(!bluetoothEnabled)) {
        drawWirelessMenu();
        tft.setTextColor(TFT_RED, TFT_BLACK);
        tft.drawCentreString("Bluetooth toggle failed",
                             SCREEN_WIDTH / 2, 267, 1);
      } else {
        drawWirelessMenu();
      }
    } else if (pointInRect(x, y, 5, 278, 230, 34)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == SENSOR_MENU) {
    if (pointInRect(x, y, 5, 211, 112, 33)) {
      runSdTest();
    } else if (pointInRect(x, y, 123, 211, 112, 33)) {
      sampleBattery();
    } else if (pointInRect(x, y, 5, 289, 230, 26)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == BATTERY_MENU) {
    if (pointInRect(x, y, 5, 278, 230, 34)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == GPS_MENU) {
    if (pointInRect(x, y, 5, 224, 110, 34)) {
      saveGpsCoordinates();
    } else if (pointInRect(x, y, 125, 224, 110, 34)) {
      refreshGpsCoordinateFiles();
      currentPage = GPS_COORDINATES_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 5, 278, 230, 34)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == GPS_COORDINATES_MENU) {
    const uint16_t firstIndex =
        gpsCoordinatePageIndex * GPS_COORDINATES_PER_PAGE;
    for (uint8_t row = 0; row < GPS_COORDINATES_PER_PAGE; ++row) {
      const uint16_t index = firstIndex + row;
      if (index < gpsCoordinateFileCount &&
          pointInRect(x, y, 10, 43 + row * 29, 220, 25)) {
        selectedGpsCoordinateFile = index;
        drawGpsCoordinatesMenu();
        return;
      }
    }

    if (pointInRect(x, y, 5, 238, 110, 28)) {
      if (gpsCoordinatePageIndex > 0) {
        --gpsCoordinatePageIndex;
        selectedGpsCoordinateFile =
            gpsCoordinatePageIndex * GPS_COORDINATES_PER_PAGE;
        drawGpsCoordinatesMenu();
      }
    } else if (pointInRect(x, y, 125, 238, 110, 28)) {
      if (gpsCoordinatePageIndex + 1 < gpsCoordinatePageCount()) {
        ++gpsCoordinatePageIndex;
        selectedGpsCoordinateFile =
            gpsCoordinatePageIndex * GPS_COORDINATES_PER_PAGE;
        drawGpsCoordinatesMenu();
      }
    } else if (pointInRect(x, y, 5, 278, 110, 34)) {
      readSelectedGpsCoordinate();
    } else if (pointInRect(x, y, 125, 278, 110, 34)) {
      currentPage = GPS_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == GPS_COORDINATE_VIEW_MENU) {
    if (pointInRect(x, y, 5, 278, 230, 34)) {
      currentPage = GPS_COORDINATES_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == RTC_MENU) {
    if (pointInRect(x, y, 5, 190, 112, 42)) {
      startRtcSetMenu();
    } else if (pointInRect(x, y, 123, 190, 112, 42)) {
      scanRtcI2cBus();
      refreshRtcDisplay();
    } else if (pointInRect(x, y, 5, 278, 230, 34)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == RTC_SET_MENU) {
    handleRtcSetTouch(x, y);
    return;
  }

  if (currentPage == INFO_MENU) {
    if (pointInRect(x, y, 5, 284, 230, 30)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == AUDIO_MENU) {
    if (deleteConfirmation) {
      if (pointInRect(x, y, 5, 210, 108, 36)) {
        deleteConfirmation = false;
        drawAudioMenu();
      } else if (pointInRect(x, y, 127, 210, 108, 36)) {
        deleteSelectedAudioRecording();
      }
      return;
    }

    if (pointInRect(x, y, 5, 53, 72, 33)) {
      if (audioRecording) {
        stopAudioRecording();
      } else {
        startAudioRecording();
      }
    } else if (pointInRect(x, y, 84, 53, 72, 33)) {
      if (audioPlaying) {
        stopAudioPlayback();
      } else {
        startAudioPlayback();
      }
    } else if (pointInRect(x, y, 163, 53, 72, 33)) {
      if (audioRecording || audioPlaying || audioAnalyzing) {
        setAudioStatus(TFT_YELLOW, "Stop audio before deleting a file");
      } else if (selectedAudioRecording < audioRecordingCount) {
        deleteConfirmation = true;
        drawAudioMenu();
      } else {
        setAudioStatus(TFT_YELLOW, "Select a recording to delete");
      }
    } else if (pointInRect(x, y, 4, 91, 47, 28)) {
      adjustAudioVolume(false);
    } else if (pointInRect(x, y, 53, 91, 75, 28)) {
      toggleAudioPause();
    } else if (pointInRect(x, y, 131, 91, 53, 28)) {
      startAudioAnalyzer();
    } else if (pointInRect(x, y, 187, 91, 49, 28)) {
      adjustAudioVolume(true);
    } else if (pointInRect(x, y, 5, 150, SCREEN_WIDTH - 10,
                           AUDIO_FILES_PER_PAGE * 22)) {
      const uint16_t row = (y - 150) / 22;
      const uint16_t index =
          audioPageIndex * AUDIO_FILES_PER_PAGE + row;
      if (index < audioRecordingCount) {
        selectedAudioRecording = index;
        drawAudioMenu();
      }
    } else if (pointInRect(x, y, 5, 278, 72, 34)) {
      if (audioPageIndex > 0) {
        --audioPageIndex;
        drawAudioMenu();
      }
    } else if (pointInRect(x, y, 84, 278, 72, 34)) {
      if (audioRecording) {
        stopAudioRecording();
      }
      if (audioPlaying) {
        stopAudioPlayback();
      }
      currentPage = MAIN_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 163, 278, 72, 34)) {
      if (audioPageIndex + 1 < audioPageCount()) {
        ++audioPageIndex;
        drawAudioMenu();
      }
    }
    return;
  }

  if (currentPage == WLAN_RESULTS_MENU) {
    if (pointInRect(x, y, 5, 278, 72, 34)) {
      if (wifiPageIndex > 0) {
        --wifiPageIndex;
        drawWifiNetworkList();
      }
    } else if (pointInRect(x, y, 84, 278, 72, 34)) {
      currentPage = RADIO_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 163, 278, 72, 34)) {
      if (wifiPageIndex + 1 < wifiNetworkPageCount()) {
        ++wifiPageIndex;
        drawWifiNetworkList();
      }
    }
    return;
  }

  if (currentPage == BLE_RESULTS_MENU) {
    if (pointInRect(x, y, 5, 278, 72, 34)) {
      if (blePageIndex > 0) {
        --blePageIndex;
        drawBleDeviceList();
      }
    } else if (pointInRect(x, y, 84, 278, 72, 34)) {
      currentPage = RADIO_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 163, 278, 72, 34)) {
      if (blePageIndex + 1 < bleDevicePageCount()) {
        ++blePageIndex;
        drawBleDeviceList();
      }
    }
    return;
  }

  if (currentPage == RADIO_MENU) {
    if (pointInRect(x, y, 5, 216, 112, 32)) {
      runWifiFrequencyScan(false);
    } else if (pointInRect(x, y, 123, 216, 112, 32)) {
      runBleFrequencyScan();
    } else if (pointInRect(x, y, 5, 253, 72, 32)) {
      runWifiFrequencyScan(true);
    } else if (pointInRect(x, y, 84, 253, 72, 32)) {
      wifiPageIndex = 0;
      currentPage = WLAN_RESULTS_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 163, 253, 72, 32)) {
      blePageIndex = 0;
      currentPage = BLE_RESULTS_MENU;
      drawCurrentPage();
    } else if (pointInRect(x, y, 5, 290, 230, 25)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
    }
    return;
  }

  if (currentPage == LED_MENU) {
    if (pointInRect(x, y, 5, 282, 230, 32)) {
      currentPage = MAIN_MENU;
      drawCurrentPage();
      return;
    }
    for (uint8_t i = 0; i < sizeof(LED_COLORS) / sizeof(LED_COLORS[0]); ++i) {
      const int16_t left = 6 + (i % 3) * 78;
      const int16_t top = 55 + (i / 3) * 39;
      if (pointInRect(x, y, left, top, 72, 34)) {
        selectLedColor(i);
        return;
      }
    }
    if (pointInRect(x, y, 15, 176, 54, 29)) {
      adjustLedBrightness(false);
    } else if (pointInRect(x, y, 171, 176, 54, 29)) {
      adjustLedBrightness(true);
    } else if (pointInRect(x, y, 5, 218, 112, 31)) {
      runRgbTest();
    } else if (pointInRect(x, y, 123, 218, 112, 31)) {
      runScreenTest();
    }
    return;
  }

  if (currentPage == AUDIO_ANALYZER_MENU) {
    if (pointInRect(x, y, 5, 278, 112, 34)) {
      if (audioAnalyzing) {
        stopAudioAnalyzer("Analysis stopped");
      } else {
        startAudioAnalyzer();
      }
      drawAudioAnalyzerMenu();
    } else if (pointInRect(x, y, 123, 278, 112, 34)) {
      if (audioAnalyzing) {
        stopAudioAnalyzer("Analysis stopped");
      }
      currentPage = AUDIO_MENU;
      if (!codecReady) {
        setAudioStatus(TFT_RED, "Audio I2S restore failed");
      }
      drawAudioMenu();
    }
  }
}

static bool readTouchRegisters(uint8_t startRegister, uint8_t *registers,
                               size_t registerCount) {
  Wire.beginTransmission(FT6336U_I2C_ADDRESS);
  Wire.write(startRegister);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(FT6336U_I2C_ADDRESS, registerCount, true) !=
          registerCount) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }
  for (size_t i = 0; i < registerCount; ++i) {
    registers[i] = Wire.read();
  }
  return true;
}

static bool scanTouchController(FT6336U_TouchPointType &points) {
  uint8_t registers[13];
  if (!readTouchRegisters(0x02, registers, sizeof(registers))) {
    return false;
  }

  points.touch_count = registers[0] & 0x0F;
  points.tp[0].status = release;
  points.tp[1].status = release;
  if (points.touch_count == 0) {
    return true;
  }
  if (points.touch_count > 2) {
    return false;
  }

  const uint8_t firstId = (registers[3] >> 4) & 0x0F;
  if (firstId > 1) {
    return false;
  }
  TouchPointType &first = points.tp[firstId];
  first.status = touch;
  first.x = ((registers[1] & 0x0F) << 8) | registers[2];
  first.y = ((registers[3] & 0x0F) << 8) | registers[4];

  if (points.touch_count == 2) {
    const uint8_t secondId = (registers[9] >> 4) & 0x0F;
    if (secondId > 1 || secondId == firstId) {
      return false;
    }
    TouchPointType &second = points.tp[secondId];
    second.status = touch;
    second.x = ((registers[7] & 0x0F) << 8) | registers[8];
    second.y = ((registers[9] & 0x0F) << 8) | registers[10];
  }
  return true;
}

static void updateTouch() {
  const uint32_t now = millis();
  if (now - lastTouchRead < TOUCH_INTERVAL_MS) {
    return;
  }
  lastTouchRead = now;
  if (!scanTouchController(touchPoints)) {
    if (!touchReadFailed) {
      setStatus(TOUCH_ROW, TFT_RED, "Touch: I2C read failed");
    }
    touchReadFailed = true;
    return;
  }
  if (touchReadFailed) {
    setStatus(TOUCH_ROW, TFT_GREEN, "Touch: I2C recovered");
    touchReadFailed = false;
  }

  const int8_t activePoint =
      touchPoints.tp[0].status != release
          ? 0
          : touchPoints.tp[1].status != release ? 1 : -1;
  const bool pressed = touchPoints.touch_count != 0 && activePoint >= 0;
  const bool justPressed = pressed && !touchActive;
  const bool justReleased = !pressed && touchActive;
  touchActive = pressed;

  if (pressed && touchActive &&
      (justPressed || now - lastTouchStatusUpdate >= 120)) {
    const TouchPointType &point = touchPoints.tp[activePoint];
    char text[48];
    snprintf(text, sizeof(text), "Touch: x=%u y=%u (%u point%s)",
             static_cast<unsigned>(point.x),
             static_cast<unsigned>(point.y),
             static_cast<unsigned>(touchPoints.touch_count),
             touchPoints.touch_count == 1 ? "" : "s");
    setStatus(TOUCH_ROW, TFT_GREEN, text);
    lastTouchStatusUpdate = now;
  } else if (justReleased) {
    setStatus(TOUCH_ROW, TFT_WHITE, "Touch: ready");
  }

  if (justPressed) {
    const TouchPointType &point = touchPoints.tp[activePoint];
    handleTouch(point.x, point.y);
  }
}

static void updateSensors() {
  const uint32_t now = millis();
  if (now - lastBatteryRead >= SENSOR_INTERVAL_MS) {
    lastBatteryRead = now;
    sampleBattery();
    if (currentPage == BATTERY_MENU) {
      drawBatteryMenu();
    }
  }

  if (now - lastButtonRead >= 10) {
    lastButtonRead = now;
    const bool sample = digitalRead(KEY_PIN);
    if (sample != buttonCandidate) {
      buttonCandidate = sample;
      buttonChangedAt = now;
    } else if (buttonState != buttonCandidate &&
               now - buttonChangedAt >= BUTTON_DEBOUNCE_MS) {
      buttonState = buttonCandidate;
      setStatus(BOOT_ROW, buttonState == LOW ? TFT_GREEN : TFT_WHITE,
                buttonState == LOW ? "BOOT button: PRESSED"
                                   : "BOOT button: released");
    }
  }
}

void setup() {
  WiFi.mode(WIFI_OFF);
  wifiEnabled = false;
  analogReadResolution(12);
  pinMode(BAT_ADC_PIN, INPUT);
  pinMode(KEY_PIN, INPUT_PULLUP);
  buttonState = digitalRead(KEY_PIN);
  buttonCandidate = buttonState;

  statusLed.begin();
  statusLed.setBrightness(10);
  resetDisplay();
  drawCurrentPage();

  setStatus(BOOT_ROW, TFT_WHITE,
            buttonState == LOW ? "BOOT button: PRESSED"
                               : "BOOT button: released");

  touchController.begin();
  setStatus(TOUCH_ROW, TFT_GREEN, "Touch: FT6336U ready");
  gpsUart.begin(GPS_UART_BAUD, SERIAL_8N1, GPS_UART_RX_PIN,
                GPS_UART_TX_PIN);
  setLed(0, 0, 0);
  setStatus(RGB_ROW, TFT_WHITE, "RGB LED: ready (off)");
  runSdTest();

  setStatus(AUDIO_ROW, TFT_YELLOW, "Audio: initializing codec/I2S");
  codecReady = initializeAudio();
  if (codecReady) {
    setStatus(AUDIO_ROW, TFT_GREEN, "Audio: ES8311/I2S ready");
    setStatus(MIC_ROW, TFT_WHITE, "Use AUDIO RECORDER menu");
    setAudioStatus(TFT_WHITE, "Ready; select or record WAV");
  } else {
    setStatus(AUDIO_ROW, TFT_RED, "Audio: FAIL (check codec/I2S)");
    setStatus(MIC_ROW, TFT_RED, "Mic/speaker: unavailable");
    setAudioStatus(TFT_RED, "Audio hardware is not ready");
  }
}

void loop() {
  serviceGps();
  serviceWirelessScans();
  updateTouch();
  updateSensors();
  serviceRtcClock();
  serviceAudioStreaming();
  delay(1);  // Yield to FreeRTOS and reduce idle-loop CPU use.
}