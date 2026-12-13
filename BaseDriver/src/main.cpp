#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <JY901.h>
#include <Adafruit_NeoPixel.h>
#include "data_package.h"
#include "peers.h"

#define txPacketInterval 100
// The Display sends every 10 ms, but nothing goes out while it pushes a full
// screen (about 90 ms), so normal gaps approach 100 ms. The motor stops this
// long after the link drops.
#define rxTimeoutInterval 300
// Outputs stay off this long before the motor may run the other way.
#define reverseDwellMs 300

#define az_left_pin 7
#define az_right_pin 6

#define AZ_DIR_NONE  0
#define AZ_DIR_LEFT  1
#define AZ_DIR_RIGHT 2

dataPackage localData;
dataPackage remoteData;

// Written by the Wi-Fi task, read by loop(). The mux keeps loop() from
// reading a packet that is only half copied.
static dataPackage rxPacket;
static volatile unsigned long rxPacketMs = 0;
static volatile bool rxPacketNew = false;
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;

bool blnConnected = false;
uint8_t azActiveDir = AZ_DIR_NONE;

unsigned long rxTimeoutStart = 0;
unsigned long txPacketStart = 0;

Adafruit_NeoPixel statusLED(1, PIN_NEOPIXEL);
esp_now_peer_info_t peerInfo;

void setAzOutputs(uint8_t dir)
{
  digitalWrite(az_left_pin, dir == AZ_DIR_LEFT ? HIGH : LOW);
  digitalWrite(az_right_pin, dir == AZ_DIR_RIGHT ? HIGH : LOW);
}

void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len)
{
  // Other ESP-NOW devices nearby broadcast too. Only take a full packet from
  // the Display: stray bytes landing in left/right would run the motor.
  if(len != (int)sizeof(dataPackage)) return;
  if(memcmp(mac, DISPLAY_MAC, sizeof(DISPLAY_MAC)) != 0) return;

  portENTER_CRITICAL(&rxMux);
  memcpy(&rxPacket, incomingData, sizeof(rxPacket));
  rxPacketMs = millis();
  rxPacketNew = true;
  portEXIT_CRITICAL(&rxMux);
}

// Copy the newest packet into remoteData in one piece.
void takeRxPacket()
{
  portENTER_CRITICAL(&rxMux);
  if(rxPacketNew)
  {
    remoteData = rxPacket;
    rxTimeoutStart = rxPacketMs;
    rxPacketNew = false;
  }
  portEXIT_CRITICAL(&rxMux);
}

void checkAZEL()
{
  int tempAz = ((float)JY901.stcAngle.Angle[2] / 32768 * 180);
  int tempEl = ((float)JY901.stcAngle.Angle[0] / 32768 * 180);

  // The sensor's yaw runs the opposite way to compass bearing. Mirror it so
  // 0 stays 0 and 90 becomes 270.
  tempAz = (360 - tempAz) % 360;
  if(tempAz < 0) tempAz += 360;

  if(tempEl > 90) tempEl = 90;
  else if(tempEl < 0) tempEl = 0;

  localData.currentAz = tempAz;
  localData.currentEl = tempEl;
}

void azStuff()
{
  static uint8_t lastRunDir = AZ_DIR_NONE;
  static unsigned long stoppedAt = 0;

  uint8_t wantDir = AZ_DIR_NONE;
  if(blnConnected)
  {
    if(remoteData.left && !remoteData.right) wantDir = AZ_DIR_LEFT;
    else if(remoteData.right && !remoteData.left) wantDir = AZ_DIR_RIGHT;
  }

  // Running and asked for anything else: stop now and start the dwell.
  if(azActiveDir != AZ_DIR_NONE && wantDir != azActiveDir)
  {
    lastRunDir = azActiveDir;
    stoppedAt = millis();
    azActiveDir = AZ_DIR_NONE;
  }
  // Stopped: the same direction may restart at once. The other direction
  // waits until the motor has had reverseDwellMs to spin down.
  else if(azActiveDir == AZ_DIR_NONE && wantDir != AZ_DIR_NONE)
  {
    if(wantDir == lastRunDir || lastRunDir == AZ_DIR_NONE || millis() - stoppedAt >= reverseDwellMs)
      azActiveDir = wantDir;
  }

  setAzOutputs(azActiveDir);
  localData.left = (azActiveDir == AZ_DIR_LEFT);
  localData.right = (azActiveDir == AZ_DIR_RIGHT);
  localData.azSpeed = (azActiveDir == AZ_DIR_NONE) ? 0 : 255;
}

void setup()
{
  Serial1.begin(19200);

  WiFi.mode(WIFI_MODE_STA);
  esp_now_init();
  memcpy(peerInfo.peer_addr, DISPLAY_MAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
  esp_now_register_recv_cb(OnDataRecv);

  pinMode(az_left_pin, OUTPUT);
  pinMode(az_right_pin, OUTPUT);
  setAzOutputs(AZ_DIR_NONE);

  statusLED.begin();
  statusLED.setBrightness(25);
  statusLED.setPixelColor(0, statusLED.Color(255, 0, 0));
  statusLED.show();
}

void loop()
{
  while(Serial1.available() > 0)
    JY901.CopeSerialData(Serial1.read());

  takeRxPacket();

  bool connected = (millis() - rxTimeoutStart < rxTimeoutInterval);
  if(connected != blnConnected)
  {
    blnConnected = connected;
    statusLED.setPixelColor(0, statusLED.Color(connected ? 0 : 255, connected ? 255 : 0, 0));
    statusLED.show();
  }

  azStuff();
  checkAZEL();

  if(millis() - txPacketStart >= txPacketInterval)
  {
    esp_now_send(DISPLAY_MAC, (const uint8_t *)&localData, sizeof(localData));
    txPacketStart = millis();
  }
}
