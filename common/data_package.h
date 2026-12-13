#pragma once

#include <stdint.h>

// ESP-NOW payload shared by Display and BaseDriver. Both boards include this
// one definition, so the layout cannot drift apart. Receivers drop any packet
// whose length is not exactly sizeof(dataPackage).

typedef struct dataPackage
{
  float latitude = -99.9999f;
  float longitude = -999.9999f;

  int dateYear = 0;
  int currentAltitude = 0;
  int currentAz = 0;
  int currentEl = 0;

  uint8_t dateMonth = 0;
  uint8_t dateDay = 0;
  uint8_t timeHour = 0;
  uint8_t timeMinute = 0;
  uint8_t timeSecond = 0;
  uint8_t azSpeed = 0;

  bool left = false;
  bool right = false;
}
dataPackage;
