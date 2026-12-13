#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <esp_now.h>
#include "esp_arduino_version.h"
#include "FT6336U.h"
#include "Free_Fonts.h"
#include <BluetoothSerial.h>
#include <esp_bt.h>
#include "data_package.h"
#include "peers.h"
#include "gs232b.h"
#include "ble_uart.h"

#define txPacketInterval 10
#define rxTimeoutInterval 200
#define displayUpdateInterval 50
#define buttonPressInterval 20
#define touchReleaseHoldMs 80

// --- GS-232B control -------------------------------------------------------
// Bluetooth Classic SPP device name. Pair with it from a PC (it becomes a COM
// port for rotator software) or from the rover radio head's ESP32 module.
#define GS232_BT_NAME "Rover-Rotator"
// PIN for devices that use legacy PIN pairing (HC-05 style). Newer devices
// pair without one.
#define GS232_BT_PIN "1234"
// GS-232B is also answered on the USB serial port at the controller's
// default 9600 baud. Opening the port with DTR/RTS raised resets the board
// (its auto-program circuit), so turn those off in the rotator software.
#define GS232_ON_USB 1
#define GS232_USB_BAUD 9600
// GS-232B is also answered over Bluetooth Low Energy, as a Nordic UART
// Service serial port (same name), for phone terminal apps. See ble_uart.h.
#define GS232_ON_BLE 1
// Without BLE, start the radio Classic-only and hand the RAM reserved for
// BLE back to the heap. BLE needs that RAM, so this is off when BLE is on.
#define GS232_BT_RELEASE_BLE (!GS232_ON_BLE)

// Go-to-heading (M / W commands).
// Stop when within this many degrees of the target. The motor coasts a
// little after the outputs switch off.
#define GOTO_TOLERANCE_DEG 2
// Give up if the heading has not moved toward the target for this long
// (motor stalled, at a stop, or the sensor is not updating).
#define GOTO_STALL_MS 8000
// Rotator travel from the counterclockwise stop to the clockwise stop.
// Once the CCW stop is known (GS-232B "O" sent with the rotator fully CCW, or
// "F" at fully CW), a go-to takes the shorter way that stays inside this
// travel. Until then it simply takes the shorter way round.
#define AZ_TRAVEL_DEG 450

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
#define COL_BLUE  5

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

// Touch: which half of the screen is held (after the release debounce).
bool touchLeft = false;
bool touchRight = false;

// GS-232B motion requests. Touch always wins and cancels them.
int8_t gsManualDir = 0;          // -1 CCW (L), +1 CW (R), 0 none
bool gotoActive = false;
int gotoTarget = 0;              // bearing, for the display
long gotoTargetPos = 0;          // in azTurned degrees
int8_t gotoDir = 0;
long gotoLastRemaining = 0;
unsigned long gotoProgressMs = 0;

// Rotation tracking. The sensor gives a bearing 0..359; azTurned follows it
// across north (359 -> 0 adds 1, not -359), so it counts total rotation.
bool azTracked = false;
int azLastBearing = 0;
long azTurned = 0;
// azTurned value at the CCW stop, once "O" or "F" has told us.
bool homeKnown = false;
long homePos = 0;

BluetoothSerial serialBt;
bool btClient = false;
#if GS232_ON_BLE
BleUartStream bleUart;
bool bleClient = false;
#endif

int gsAzimuth() { return remoteData.currentAz; }
int gsElevation() { return remoteData.currentEl; }
void gsStop() { gsManualDir = 0; gotoActive = false; }
void gsTurnCw() { gotoActive = false; gsManualDir = 1; }
void gsTurnCcw() { gotoActive = false; gsManualDir = -1; }
void gsGoto(int azimuth);

// GPS diagnostic log. "GPSLOG" on a serial link sends that link each GGA
// sentence as received plus, once a second, what TinyGPS made of it and the
// parser's error counts. "GPSLOG0" (or the link closing) turns it off.
Stream *gpsLogPort = nullptr;
char gpsLine[100];
int gpsLineLen = 0;
unsigned long gpsLogMs = 0;
int gpsRxPeak = 0;

bool gsExtra(const char *cmd, Stream &io)
{
  if(strcmp(cmd, "GPSLOG") == 0)
  {
    gpsLogPort = &io;
    gpsRxPeak = 0;
    io.print("GPS log on\r\n");
    return true;
  }
  // Diagnostic: turn Bluetooth off until the next reset, to see whether its
  // radio noise costs the GPS satellites.
  if(strcmp(cmd, "BTOFF") == 0)
  {
    // Only from USB: it would cut off the Bluetooth link the command came in on.
    if(&io != &Serial) return false;
    io.print("Bluetooth (Classic and BLE) off until reset\r\n");
    serialBt.end();
    btClient = false;
    return true;
  }
  if(strcmp(cmd, "GPSLOG0") == 0)
  {
    gpsLogPort = nullptr;
    io.print("GPS log off\r\n");
    return true;
  }
  return false;
}

// Called for every byte from the GPS while the log is on.
void gpsLogByte(char c)
{
  if(c == '$') gpsLineLen = 0;
  if(gpsLineLen < (int)sizeof(gpsLine) - 1) gpsLine[gpsLineLen++] = c;
  if(c == '\n')
  {
    gpsLine[gpsLineLen] = 0;
    // GGA carries the altitude ($GPGGA, $GNGGA, ...).
    if(gpsLineLen > 6 && strncmp(gpsLine + 3, "GGA", 3) == 0)
      gpsLogPort->print(gpsLine);
    gpsLineLen = 0;
  }
}

void gpsLogSummary()
{
  if(!gpsLogPort || millis() - gpsLogMs < 1000) return;
  gpsLogMs = millis();
  gpsLogPort->printf("[gps] alt %.1f m = %.0f ft (shown %d), valid %d, age %lu ms, sats %lu, hdop %.1f\r\n",
    gps.altitude.meters(), gps.altitude.feet(), localData.currentAltitude,
    gps.altitude.isValid(), gps.altitude.age(), gps.satellites.value(), gps.hdop.hdop());
  gpsLogPort->printf("[gps] chars %lu, good %lu, bad checksum %lu, rx peak %d bytes\r\n",
    gps.charsProcessed(), gps.passedChecksum(), gps.failedChecksum(), gpsRxPeak);
  gpsRxPeak = 0;
}

void gsSetCcwStop();
void gsSetCwStop();
const Gs232bRotator gsRotator = {gsAzimuth, gsElevation, gsTurnCw, gsTurnCcw, gsStop, gsGoto,
                                  gsSetCcwStop, gsSetCwStop, gsExtra};
Gs232bPort gsBtPort(serialBt, gsRotator);
#if GS232_ON_BLE
Gs232bPort gsBlePort(bleUart, gsRotator);
#endif
#if GS232_ON_USB
Gs232bPort gsUsbPort(Serial, gsRotator);
#endif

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
int mod360(long a)
{
  long r = a % 360;
  if(r < 0) r += 360;
  return (int)r;
}

// Follow the bearing across north. Between two packets (100 ms) the rotator
// moves a few degrees, so the shorter of the two ways is the real one.
void trackAzimuth(int bearing)
{
  if(!azTracked)
  {
    azTracked = true;
    azTurned = bearing;
  }
  else
  {
    int step = mod360(bearing - azLastBearing);
    if(step > 180) step -= 360;
    azTurned += step;
  }
  azLastBearing = bearing;
}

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
    trackAzimuth(remoteData.currentAz);
  }
}

// One full-screen 4-bit buffer (77 KB), made once and reused every frame.
// Making and freeing it 20 times a second fragments the heap over time.
bool ensureSprite()
{
  if(tempSprite.created()) return true;

  uint16_t cmap[16] = {TFT_BLACK, TFT_WHITE, TFT_GREEN, TFT_RED, TFT_BLACK, TFT_BLUE};
  tempSprite.setColorDepth(4);
  if(!tempSprite.createSprite(320, 480)) return false;
  tempSprite.createPalette(cmap);
  return true;
}

// Degrees still to travel toward the target in direction dir (0..359).
// GS-232B "O": the rotator is at its counterclockwise stop now.
void gsSetCcwStop()
{
  if(!azTracked) return;
  homePos = azTurned;
  homeKnown = true;
}

// GS-232B "F": the rotator is at its clockwise stop now.
void gsSetCwStop()
{
  if(!azTracked) return;
  homePos = azTurned - AZ_TRAVEL_DEG;
  homeKnown = true;
}

void gsGoto(int azimuth)
{
  gsManualDir = 0;
  gotoActive = false;
  if(!azTracked) return;            // no heading from BaseDriver yet
  gotoTarget = azimuth;

  long cur = azTurned;
  long target;
  if(homeKnown)
  {
    // Every position in the travel where the antenna points at this bearing:
    // the first one past the CCW stop, and one turn further if it fits.
    // Take whichever is closer; the path to it never crosses a stop.
    long first = homePos + mod360(azimuth - homePos);
    long second = first + 360;
    target = first;
    if(second <= homePos + AZ_TRAVEL_DEG && labs(second - cur) < labs(first - cur))
      target = second;
  }
  else
  {
    // Stops unknown: the shorter way round.
    int diff = mod360(azimuth - mod360(cur));
    if(diff > 180) diff -= 360;
    target = cur + diff;
  }

  gotoTargetPos = target;
  gotoDir = (target >= cur) ? 1 : -1;
  gotoLastRemaining = labs(target - cur);
  gotoProgressMs = millis();
  gotoActive = (gotoLastRemaining > GOTO_TOLERANCE_DEG);
}

// Called every loop while a go-to is running. Decides when to stop.
void serviceGoto()
{
  if(!gotoActive) return;

  // Degrees still to go in the direction of travel; negative once past it.
  long remaining = (gotoTargetPos - azTurned) * gotoDir;

  if(remaining <= GOTO_TOLERANCE_DEG)
  {
    gotoActive = false;
    return;
  }

  if(remaining < gotoLastRemaining)
  {
    gotoLastRemaining = remaining;
    gotoProgressMs = millis();
  }
  else if(millis() - gotoProgressMs >= GOTO_STALL_MS)
  {
    gotoActive = false;   // stalled, or at a limit switch
  }
}

// Read and answer GS-232B commands on each link.
void serviceGs232()
{
  bool client = serialBt.hasClient();
  if(client != btClient)
  {
    btClient = client;
    gsBtPort.reset();
    if(gpsLogPort == &serialBt) gpsLogPort = nullptr;
    // The Bluetooth client went away: do not leave the rotator turning on a
    // command nobody can cancel any more.
    if(!client) gsStop();
  }
  gsBtPort.poll();

#if GS232_ON_BLE
  client = bleUart.connected();
  if(client != bleClient)
  {
    bleClient = client;
    gsBlePort.reset();
    if(gpsLogPort == &bleUart) gpsLogPort = nullptr;
    if(!client) gsStop();
  }
  gsBlePort.poll();
#endif

#if GS232_ON_USB
  gsUsbPort.poll();
#endif
}

// Start the Bluetooth controller for Classic (SPP) only and give the BLE
// memory back first. BluetoothSerial::begin() sees the controller already
// running and skips starting it in dual mode.
bool startBtClassicOnly()
{
#if GS232_BT_RELEASE_BLE
  if(esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) return true;

  esp_bt_controller_mem_release(ESP_BT_MODE_BLE);

  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  cfg.mode = ESP_BT_MODE_CLASSIC_BT;
  if(esp_bt_controller_init(&cfg) != ESP_OK) return false;
  if(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT) != ESP_OK) return false;
#endif
  return true;
}

// One-time memory report on the USB port at boot, so we can see how much
// room is left with Bluetooth running. Rotator software discards input it
// did not ask for, so these lines do not upset it.
void reportMemory(bool spriteOk, bool btOk, bool bleOk)
{
  Serial.printf("\r\n[mem] PSRAM: %u bytes (%u free)\r\n",
                ESP.getPsramSize(), ESP.getFreePsram());
  Serial.printf("[mem] screen buffer: %s\r\n", spriteOk ? "ok" : "FAILED");
  Serial.printf("[mem] Bluetooth: %s%s\r\n", btOk ? "ok" : "FAILED",
                GS232_BT_RELEASE_BLE ? " (Classic only, BLE memory released)" : "");
#if GS232_ON_BLE
  Serial.printf("[mem] BLE serial: %s\r\n", bleOk ? "ok" : "FAILED");
#endif
  Serial.printf("[mem] heap free %u, largest block %u, lowest %u\r\n",
                ESP.getFreeHeap(), ESP.getMaxAllocHeap(), ESP.getMinFreeHeap());
}

void setup()
{
#if GS232_ON_USB
  Serial.begin(GS232_USB_BAUD);
#endif
  WiFi.mode(WIFI_MODE_STA);
  esp_now_init();
  memcpy(peerInfo.peer_addr, BASEDRIVER_MAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
  esp_now_register_recv_cb(OnDataRecv);

  // GPS is receive-only. GPIO14 is the WT32-SC01's TFT SPI clock, so no TX pin.
  // The GPS sends about 450 bytes a second and nothing is read while the
  // screen is pushed (~90 ms+), which nearly fills the default 256-byte buffer
  // and drops sentences. 1 KB covers a whole second.
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, 33, -1);

  display.init();
  display.setRotation(0);
  display.fillScreen(TFT_BLACK);
  ft6336u.begin();
  // Take the 77 KB screen buffer before Bluetooth starts and fragments the
  // heap. (With PSRAM the buffer goes there instead.)
  bool spriteOk = ensureSprite();
  updateDisplay();

  // setPin() must come before the radio starts: once the controller is up it
  // assumes begin() has run and waits on an event group that is not made yet.
  serialBt.setPin(GS232_BT_PIN);
  bool controllerOk = startBtClassicOnly();
  bool btOk = controllerOk && serialBt.begin(GS232_BT_NAME);
  bool bleOk = false;
#if GS232_ON_BLE
  if(btOk) bleOk = bleUart.begin(GS232_BT_NAME);
#endif

#if GS232_ON_USB
  reportMemory(spriteOk, btOk, bleOk);
#endif
}

void loop()
{
  if(millis() - buttonPressStart >= buttonPressInterval)
  {
    buttonPressStart = millis();

    if(ft6336u.read_touch1_event() == 0x02)
    {
      uint16_t touchX = ft6336u.read_touch1_x();
      touchLeft = (touchX < 160);
      touchRight = (touchX > 160);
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
        touchLeft = false;
        touchRight = false;
      }
    }
  }

  int waiting = Serial2.available();
  if(waiting > gpsRxPeak) gpsRxPeak = waiting;
  while(Serial2.available() > 0)
  {
    char c = Serial2.read();
    if(gpsLogPort) gpsLogByte(c);
    if(gps.encode(c))
      checkGPSInfo();
  }
  gpsLogSummary();

  takeRxPacket();
  blnConnected = (millis() - rxTimeoutStart < rxTimeoutInterval);

  serviceGs232();

  // Who turns the rotator: touch first, then GS-232B R/L, then a go-to.
  // Touching the screen cancels any GS-232B motion. Losing the BaseDriver
  // link cancels it too: the heading is no longer known.
  if(blnTouched || !blnConnected) gsStop();
  serviceGoto();

  int8_t dir = 0;
  if(blnTouched)
    dir = touchLeft ? -1 : (touchRight ? 1 : 0);
  else if(gsManualDir != 0)
    dir = gsManualDir;
  else if(gotoActive)
    dir = gotoDir;
  localData.left = (dir < 0);
  localData.right = (dir > 0);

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

  // Heading a GS-232B go-to is turning toward.
  if(gotoActive)
  {
    tempSprite.setTextDatum(MC_DATUM);
    tempSprite.drawString(String("to ") + String(gotoTarget), 160, 300, GFXFF);
  }

  // Once the stops are known: how far the rotator is from its CCW stop
  // (0..450). Lets you see where in the travel it is.
  if(homeKnown)
  {
    tempSprite.setTextDatum(MC_DATUM);
    tempSprite.drawString(String("rot ") + String(azTurned - homePos), 160, 345, GFXFF);
  }

  // Bluetooth: blue dot at the top centre while a GS-232B client is connected.
#if GS232_ON_BLE
  if(btClient || bleClient) tempSprite.fillCircle(160, 14, 8, COL_BLUE);
#else
  if(btClient) tempSprite.fillCircle(160, 14, 8, COL_BLUE);
#endif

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
