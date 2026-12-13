#pragma once

// Yaesu GS-232B rotator-controller emulation.
//
// The Display answers GS-232B commands the way the Yaesu controller does, so
// any GS-232B software or device can drive the rotator: Hamlib/rotctld,
// PstRotator, N1MM, the rover radio head's Bluetooth module, and so on.
//
// Framing (as the GS-232B controller):
//   - A command is ASCII, ended by CR. LF is ignored. Upper or lower case.
//   - A command that returns data gets the data plus CR LF.
//   - Any other accepted command gets a single CR.
//   - An unknown or out-of-range command gets "?>" CR LF.
//
// Commands handled:
//   C        azimuth                    -> AZ=aaa
//   C2       azimuth and elevation      -> AZ=aaa  EL=eee
//   B        elevation                  -> EL=eee
//   R / L    turn clockwise / counterclockwise until stopped
//   A        stop azimuth
//   S        stop everything
//   Maaa     turn to azimuth aaa
//   Waaa eee turn to azimuth aaa (elevation accepted, not driven)
//   U D E    elevation up / down / stop: accepted, this rotator has no
//            elevation drive
//   X1..X4   speed: accepted, the motor has one speed
//   P36 P45  360 or 450 degree mode
//   O        offset calibration: the rotator is at its CCW stop now
//   F        full-scale calibration: the rotator is at its CW stop now
//            (either one lets a go-to keep inside the travel)
//   O2 F2 Z  elevation calibration and display options: accepted, no effect
//   H H2 H3  help text
//   GPSLOG / GPSLOG0  (not GS-232B) GPS diagnostic log on / off, see main.cpp
// Angles are 3 digits, compass degrees (0 = north).

#include <Arduino.h>

// What the command handler needs from the rest of the firmware.
struct Gs232bRotator
{
  int (*azimuth)();             // 0..359
  int (*elevation)();           // 0..90
  void (*turnCw)();
  void (*turnCcw)();
  void (*stopAz)();
  void (*gotoAz)(int azimuth);  // 0..359
  void (*atCcwStop)();          // "O": the rotator is fully counterclockwise
  void (*atCwStop)();           // "F": the rotator is fully clockwise
  // Optional: commands outside GS-232B (diagnostics). Return true if the
  // command was handled; otherwise it gets the usual "?>".
  bool (*extra)(const char *cmd, Stream &io);   // may be nullptr
};

// One serial link (Bluetooth SPP, USB serial, ...). Each link keeps its own
// line buffer, so two clients cannot mix up each other's commands.
class Gs232bPort
{
public:
  Gs232bPort(Stream &io, const Gs232bRotator &rotator) : _io(io), _rot(rotator) {}

  // Read whatever has arrived and answer each complete command.
  void poll();

  // Drop a half-received command, e.g. after the client disconnects.
  void reset() { _len = 0; _overflow = false; }

  // Shared by all ports: P36 / P45 change it.
  static int maxAzimuth;        // 360 or 450

private:
  void handle(const char *cmd);
  void replyData(const char *text);
  void replyOk();
  void replyError();

  Stream &_io;
  const Gs232bRotator &_rot;
  char _buf[40];
  int _len = 0;
  bool _overflow = false;
};
