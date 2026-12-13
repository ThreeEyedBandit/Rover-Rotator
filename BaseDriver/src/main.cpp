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

// Motor speed ramps (PWM on the H-bridge input for the running direction;
// the other input stays low).
// Time to ramp from stopped to full speed, and from full speed to stopped.
#define ACCEL_MS 1000
#define DECEL_MS 500
// Duty (0..255) the motor starts at and is cut off below. Below roughly this
// the motor hums without turning; raise it if it stalls at the start.
#define MIN_DUTY 60
#define MAX_DUTY 255
// PWM frequency. 20 kHz is above hearing. Lower it (e.g. 1000) if the
// H-bridge is a slow type such as an L298 and runs hot or weak.
#define PWM_FREQ_HZ 20000
#define PWM_BITS 8
#define PWM_CH_LEFT 0
#define PWM_CH_RIGHT 1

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

// Drive the H-bridge: PWM duty on the input for dir, the other input low.
void setAzOutputs(uint8_t dir, uint8_t duty)
{
  ledcWrite(PWM_CH_LEFT, dir == AZ_DIR_LEFT ? duty : 0);
  ledcWrite(PWM_CH_RIGHT, dir == AZ_DIR_RIGHT ? duty : 0);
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

// Run the motor toward what the Display asks for, with speed ramps:
//   - same direction: ramp up to full speed over ACCEL_MS;
//   - stop, or the other direction: ramp down over DECEL_MS, then cut off;
//     the other direction then waits reverseDwellMs before ramping up;
//   - link lost: cut off at once, no ramp.
void azStuff()
{
  static uint8_t lastRunDir = AZ_DIR_NONE;
  static unsigned long stoppedAt = 0;
  static float duty = 0;
  static unsigned long lastMs = millis();

  unsigned long now = millis();
  float dt = (float)(now - lastMs);
  lastMs = now;

  uint8_t wantDir = AZ_DIR_NONE;
  if(blnConnected)
  {
    if(remoteData.left && !remoteData.right) wantDir = AZ_DIR_LEFT;
    else if(remoteData.right && !remoteData.left) wantDir = AZ_DIR_RIGHT;
  }

  if(azActiveDir != AZ_DIR_NONE)
  {
    if(!blnConnected)
    {
      duty = 0;                                         // emergency stop
    }
    else if(wantDir == azActiveDir)
    {
      duty += dt * (MAX_DUTY - MIN_DUTY) / ACCEL_MS;    // speed up
      if(duty > MAX_DUTY) duty = MAX_DUTY;
    }
    else
    {
      duty -= dt * (MAX_DUTY - MIN_DUTY) / DECEL_MS;    // slow down
    }

    if(duty < MIN_DUTY)
    {
      duty = 0;
      lastRunDir = azActiveDir;
      stoppedAt = now;
      azActiveDir = AZ_DIR_NONE;
    }
  }
  // Stopped: the same direction may restart at once. The other direction
  // waits until the motor has had reverseDwellMs to spin down.
  else if(wantDir != AZ_DIR_NONE)
  {
    if(wantDir == lastRunDir || lastRunDir == AZ_DIR_NONE || now - stoppedAt >= reverseDwellMs)
    {
      azActiveDir = wantDir;
      duty = MIN_DUTY;
    }
  }

  uint8_t out = (azActiveDir == AZ_DIR_NONE) ? 0 : (uint8_t)duty;
  setAzOutputs(azActiveDir, out);
  localData.left = (azActiveDir == AZ_DIR_LEFT);
  localData.right = (azActiveDir == AZ_DIR_RIGHT);
  localData.azSpeed = out;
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

  // Both H-bridge inputs low first, then hand the pins to the PWM unit.
  pinMode(az_left_pin, OUTPUT);
  pinMode(az_right_pin, OUTPUT);
  digitalWrite(az_left_pin, LOW);
  digitalWrite(az_right_pin, LOW);
  ledcSetup(PWM_CH_LEFT, PWM_FREQ_HZ, PWM_BITS);
  ledcSetup(PWM_CH_RIGHT, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(az_left_pin, PWM_CH_LEFT);
  ledcAttachPin(az_right_pin, PWM_CH_RIGHT);
  setAzOutputs(AZ_DIR_NONE, 0);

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
