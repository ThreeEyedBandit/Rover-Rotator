#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <esp_now.h>
#include "esp_arduino_version.h"
#include "FT6336U.h"
#include "Free_Fonts.h"
#include "data_package.h"
#include "peers.h"

#define txPacketInterval 10
#define rxTimeoutInterval 200
#define displayUpdateInterval 50
#define buttonPressInterval 20
#define touchReleaseHoldMs 80

// WT32-SC01 touch controller. It is read over I2C only; its reset and
// interrupt lines are not used, so no GPIO is given for them (255 = none).
#define I2C_SDA 18
#define I2C_SCL 19
#define TOUCH_PIN_NONE 255

// Palette slots for the 4-bit screen buffer.
#define COL_BLACK 0
#define COL_WHITE 1
#define COL_GREEN 2
#define COL_RED   3
#define COL_SPEED 4

TFT_eSPI display = TFT_eSPI();
TFT_eSprite tempSprite = TFT_eSprite(&display);
FT6336U ft6336u(I2C_SDA, I2C_SCL, TOUCH_PIN_NONE, TOUCH_PIN_NONE);
TinyGPSPlus gps;
esp_now_peer_info_t peerInfo;

dataPackage localData;
dataPackage remoteData;

// Written by the Wi-Fi task, read by loop(). The mux keeps loop() from
// reading a packet that is only half copied.
static dataPackage rxPacket;
static volatile unsigned long rxPacketMs = 0;
static volatile bool rxPacketNew = false;
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

bool blnConnected = false;
bool blnTouched = false;
bool blnTouchReleasing = false;

unsigned long rxTimeoutStart = 0;
unsigned long buttonPressStart = 0;
unsigned long txPacketStart = 0;
unsigned long displayUpdateStart = 0;
unsigned long touchReleaseStart = 0;

String currentGrid = "******";

void updateDisplay();
void checkGPSInfo();
String toGrid(double lat, double lon);

// The receive callback signature changed in Arduino-ESP32 3.
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len)
#else
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len)
#endif
{
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  const uint8_t *mac = info->src_addr;
#endif
  // Other ESP-NOW devices nearby broadcast too. Only take a full packet
  // from the BaseDriver, or stray bytes show up as link and turn state.
  if(len != (int)sizeof(dataPackage)) return;
  if(memcmp(mac, BASEDRIVER_MAC, sizeof(BASEDRIVER_MAC)) != 0) return;

  portENTER_CRITICAL(&rxMux);
  memcpy(&rxPacket, incomingData, sizeof(rxPacket));
  rxPacketMs = millis();
  rxPacketNew = true;
  portEXIT_CRITICAL(&rxMux);
}

// Copy the newest packet into remoteData in one piece.
void takeRxPacket()
{
  bool fresh = false;
  portENTER_CRITICAL(&rxMux);
  if(rxPacketNew)
  {
    remoteData = rxPacket;
    rxTimeoutStart = rxPacketMs;
    rxPacketNew = false;
    fresh = true;
  }
  portEXIT_CRITICAL(&rxMux);

  if(fresh)
  {
    localData.currentAz = remoteData.currentAz;
    localData.currentEl = remoteData.currentEl;
  }
}

// One full-screen 4-bit buffer (77 KB), made once and reused every frame.
// Making and freeing it 20 times a second fragments the heap over time.
bool ensureSprite()
{
  if(tempSprite.created()) return true;

  uint16_t cmap[16] = {TFT_BLACK, TFT_WHITE, TFT_GREEN, TFT_RED, TFT_BLACK};
  tempSprite.setColorDepth(4);
  if(!tempSprite.createSprite(320, 480)) return false;
  tempSprite.createPalette(cmap);
  return true;
}

void setup()
{
  WiFi.mode(WIFI_MODE_STA);
  esp_now_init();
  memcpy(peerInfo.peer_addr, BASEDRIVER_MAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
  esp_now_register_recv_cb(OnDataRecv);

  // GPS is receive-only. GPIO14 is the WT32-SC01's TFT SPI clock, so no TX pin.
  Serial2.begin(115200, SERIAL_8N1, 33, -1);

  display.init();
  display.setRotation(0);
  display.fillScreen(TFT_BLACK);
  ft6336u.begin();
  ensureSprite();
  updateDisplay();
}

void loop()
{
  if(millis() - buttonPressStart >= buttonPressInterval)
  {
    buttonPressStart = millis();

    if(ft6336u.read_touch1_event() == 0x02)
    {
      uint16_t touchX = ft6336u.read_touch1_x();
      localData.left = (touchX < 160);
      localData.right = (touchX > 160);
      blnTouched = true;
      blnTouchReleasing = false;
    }
    else if(blnTouched)
    {
      if(!blnTouchReleasing)
      {
        blnTouchReleasing = true;
        touchReleaseStart = millis();
      }
      else if(millis() - touchReleaseStart >= touchReleaseHoldMs)
      {
        blnTouched = false;
        blnTouchReleasing = false;
        localData.left = false;
        localData.right = false;
      }
    }
  }

  while(Serial2.available() > 0)
  {
    if(gps.encode(Serial2.read()))
      checkGPSInfo();
  }

  takeRxPacket();
  blnConnected = (millis() - rxTimeoutStart < rxTimeoutInterval);

  if(millis() - txPacketStart >= txPacketInterval)
  {
    esp_now_send(BASEDRIVER_MAC, (const uint8_t *)&localData, sizeof(localData));
    txPacketStart = millis();
  }

  if(millis() - displayUpdateStart >= displayUpdateInterval)
  {
    updateDisplay();
    displayUpdateStart = millis();
  }
}

void updateDisplay()
{
  // If the buffer could not be made (heap too low), try again next frame.
  if(!ensureSprite()) return;

  String tempDate;
  String tempTime;
  String tempAlt;

  tempSprite.setPaletteColor(COL_SPEED, tempSprite.color565(0, remoteData.azSpeed, 0));
  tempSprite.fillSprite(COL_BLACK);

  tempSprite.setTextSize(2);
  tempSprite.setFreeFont(FS24);
  tempSprite.setTextDatum(TC_DATUM);
  tempSprite.setTextColor(COL_WHITE, COL_BLACK);
  tempSprite.drawNumber(remoteData.currentAz, 160, 53);
  tempSprite.drawNumber(remoteData.currentEl, 160, 146);

  tempSprite.setFreeFont(FS18);
  tempSprite.setTextDatum(BC_DATUM);
  tempSprite.drawString(currentGrid, 160, 420, GFXFF);

  tempSprite.setTextSize(1);
  tempSprite.setFreeFont(FS18);
  tempSprite.setTextDatum(TL_DATUM);

  if(localData.dateMonth < 10) tempDate += "0";
  tempDate += String(localData.dateMonth) + "/";
  if(localData.dateDay < 10) tempDate += "0";
  tempDate += String(localData.dateDay) + "/";
  if(localData.dateYear < 10) tempDate += "0";
  tempDate += String(localData.dateYear);

  if(localData.timeHour < 10) tempTime += "0";
  tempTime += String(localData.timeHour) + ":";
  if(localData.timeMinute < 10) tempTime += "0";
  tempTime += String(localData.timeMinute) + ":";
  if(localData.timeSecond < 10) tempTime += "0";
  tempTime += String(localData.timeSecond) + "z";

  tempSprite.drawString(tempTime, 0, 0, GFXFF);
  tempSprite.drawString(tempDate, 320 - tempSprite.textWidth(tempDate), 0, GFXFF);

  // BL/BR datum is the bottom of the font's descender space. Digits sit about
  // 9 px above it, so y=484 puts their bottom edge just inside the screen.
  tempSprite.setTextDatum(BL_DATUM);
  tempAlt = String(localData.currentAltitude) + "'";
  tempSprite.drawString(tempAlt, 0, 450, GFXFF);
  tempSprite.drawFloat(localData.latitude, 4, 0, 484, GFXFF);

  tempSprite.setTextDatum(BR_DATUM);
  tempSprite.drawFloat(localData.longitude, 4, 320, 484, GFXFF);

  tempSprite.fillCircle(156, 466, 12, blnConnected ? COL_GREEN : COL_RED);
  tempSprite.fillTriangle(0, 89, 45, 110, 45, 68,
    (remoteData.left && blnConnected && remoteData.azSpeed) ? COL_SPEED : COL_RED);
  tempSprite.fillTriangle(320, 89, 275, 110, 275, 68,
    (remoteData.right && blnConnected && remoteData.azSpeed) ? COL_SPEED : COL_RED);

  tempSprite.pushSprite(0, 0);
}

void checkGPSInfo()
{
  if(gps.date.isUpdated())
  {
    localData.dateMonth = gps.date.month();
    localData.dateDay = gps.date.day();
    localData.dateYear = gps.date.year() - 2000;
  }
  if(gps.time.isUpdated())
  {
    localData.timeHour = gps.time.hour();
    localData.timeMinute = gps.time.minute();
    localData.timeSecond = gps.time.second();
  }
  if(gps.altitude.isUpdated())
    localData.currentAltitude = gps.altitude.feet();
  if(gps.location.isUpdated())
  {
    localData.latitude = gps.location.lat();
    localData.longitude = gps.location.lng();
    currentGrid = toGrid(gps.location.lat(), gps.location.lng());
  }
}

// 6-character Maidenhead locator. Works in 1/100000 degree steps so the
// whole calculation stays in integers.
String toGrid(double lat, double lon)
{
  long tmpLon = (long)((lon + 180.0) * 100000.0);
  long tmpLat = (long)((lat + 90.0) * 100000.0);

  // Exactly 180 E or 90 N would roll over into a field that does not exist.
  if(tmpLon < 0) tmpLon = 0;
  if(tmpLon > 35999999) tmpLon = 35999999;
  if(tmpLat < 0) tmpLat = 0;
  if(tmpLat > 17999999) tmpLat = 17999999;

  char GS[7] = {'A', 'A', '0', '0', 'a', 'a', '\0'};
  GS[0] += tmpLon / 2000000;                  // field: 20 degrees of longitude
  GS[1] += tmpLat / 1000000;                  // field: 10 degrees of latitude
  GS[2] += (tmpLon % 2000000) / 200000;       // square: 2 degrees
  GS[3] += (tmpLat % 1000000) / 100000;       // square: 1 degree
  GS[4] += (tmpLon % 200000) * 24 / 200000;   // subsquare: 1/12 degree, a..x
  GS[5] += (tmpLat % 100000) * 24 / 100000;   // subsquare: 1/24 degree, a..x
  return String(GS);
}
