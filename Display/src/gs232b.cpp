#include "gs232b.h"

int Gs232bPort::maxAzimuth = 450;

static bool isDigit3(const char *s)
{
  return isdigit((unsigned char)s[0]) && isdigit((unsigned char)s[1]) && isdigit((unsigned char)s[2]);
}

static int value3(const char *s)
{
  return (s[0] - '0') * 100 + (s[1] - '0') * 10 + (s[2] - '0');
}

static const char *skipSpaces(const char *s)
{
  while(*s == ' ') s++;
  return s;
}

// The sensor reads 0..359. In 450 mode, 360..450 is the same heading as
// 0..90 one turn on, so fold it back.
static int foldAzimuth(int az)
{
  while(az >= 360) az -= 360;
  return az;
}

void Gs232bPort::poll()
{
  while(_io.available() > 0)
  {
    int c = _io.read();
    if(c < 0) break;

    // CR ends a command. LF does too, for terminals that send only LF; after
    // a CR the LF of a CR LF pair finds the buffer empty and does nothing.
    if(c == '\r' || c == '\n')
    {
      if(!_overflow && _len > 0)
      {
        _buf[_len] = 0;
        handle(_buf);
      }
      else if(_overflow)
        replyError();
      // A bare CR gets no answer, which keeps "CR LF" senders quiet.
      _len = 0;
      _overflow = false;
      continue;
    }

    if(c < 32 || c > 126) continue;      // ignore other control bytes

    if(_len >= (int)sizeof(_buf) - 1)
    {
      _overflow = true;
      continue;
    }
    _buf[_len++] = (char)toupper(c);
  }
}

void Gs232bPort::replyData(const char *text)
{
  _io.print(text);
  _io.print("\r\n");
}

void Gs232bPort::replyOk()
{
  _io.print("\r");
}

void Gs232bPort::replyError()
{
  _io.print("?>\r\n");
}

void Gs232bPort::handle(const char *raw)
{
  const char *cmd = skipSpaces(raw);
  // Trim trailing spaces.
  char tmp[sizeof(_buf)];
  strncpy(tmp, cmd, sizeof(tmp) - 1);
  tmp[sizeof(tmp) - 1] = 0;
  int n = strlen(tmp);
  while(n > 0 && tmp[n - 1] == ' ') tmp[--n] = 0;
  cmd = tmp;
  if(n == 0) return;

  char text[32];

  // Position reports.
  if(strcmp(cmd, "C") == 0)
  {
    snprintf(text, sizeof(text), "AZ=%03d", _rot.azimuth());
    replyData(text);
    return;
  }
  if(strcmp(cmd, "C2") == 0)
  {
    snprintf(text, sizeof(text), "AZ=%03d  EL=%03d", _rot.azimuth(), _rot.elevation());
    replyData(text);
    return;
  }
  if(strcmp(cmd, "B") == 0)
  {
    snprintf(text, sizeof(text), "EL=%03d", _rot.elevation());
    replyData(text);
    return;
  }

  // Manual turning and stopping.
  if(strcmp(cmd, "R") == 0) { _rot.turnCw(); replyOk(); return; }
  if(strcmp(cmd, "L") == 0) { _rot.turnCcw(); replyOk(); return; }
  if(strcmp(cmd, "A") == 0) { _rot.stopAz(); replyOk(); return; }
  if(strcmp(cmd, "S") == 0) { _rot.stopAz(); replyOk(); return; }

  // Turn to a heading: Maaa, or Waaa eee (elevation is not driven).
  if(cmd[0] == 'M' || cmd[0] == 'W')
  {
    const char *p = skipSpaces(cmd + 1);
    if(!isDigit3(p)) { replyError(); return; }
    int az = value3(p);
    p = skipSpaces(p + 3);

    if(cmd[0] == 'W')
    {
      if(!isDigit3(p) || value3(p) > 180) { replyError(); return; }
      p = skipSpaces(p + 3);
    }
    // A trailing time or a list of headings (timed memory mode) is not
    // supported.
    if(*p != 0) { replyError(); return; }
    if(az > maxAzimuth) { replyError(); return; }

    _rot.gotoAz(foldAzimuth(az));
    replyOk();
    return;
  }

  // Elevation: no drive on this rotator, but accept so software carries on.
  if(strcmp(cmd, "U") == 0 || strcmp(cmd, "D") == 0 || strcmp(cmd, "E") == 0)
  {
    replyOk();
    return;
  }

  // Speed X1..X4: the motor runs at one speed.
  if(cmd[0] == 'X' && cmd[1] >= '1' && cmd[1] <= '4' && cmd[2] == 0)
  {
    replyOk();
    return;
  }

  // 360 / 450 degree mode.
  if(strcmp(cmd, "P36") == 0) { maxAzimuth = 360; replyOk(); return; }
  if(strcmp(cmd, "P45") == 0) { maxAzimuth = 450; replyOk(); return; }

  // Calibration. O and F mark the azimuth stops; the rest have nothing to
  // adjust here.
  if(strcmp(cmd, "O") == 0) { _rot.atCcwStop(); replyOk(); return; }
  if(strcmp(cmd, "F") == 0) { _rot.atCwStop(); replyOk(); return; }
  if(strcmp(cmd, "O2") == 0 || strcmp(cmd, "F2") == 0 || strcmp(cmd, "Z") == 0)
  {
    replyOk();
    return;
  }

  if(cmd[0] == 'H' && (cmd[1] == 0 || ((cmd[1] == '2' || cmd[1] == '3') && cmd[2] == 0)))
  {
    _io.print("Rover-Rotator GS-232B\r\n");
    _io.print("C C2 B      read azimuth / both / elevation\r\n");
    _io.print("R L A S     turn CW / CCW / stop / stop all\r\n");
    _io.print("Maaa        turn to azimuth\r\n");
    _io.print("Waaa eee    turn to azimuth (no elevation drive)\r\n");
    _io.print("P36 P45     360 / 450 degree mode\r\n");
    _io.print("O / F       rotator is at its CCW / CW stop now\r\n");
    return;
  }

  if(_rot.extra && _rot.extra(cmd, _io)) return;

  replyError();
}
