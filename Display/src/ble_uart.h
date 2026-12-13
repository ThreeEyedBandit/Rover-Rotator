#pragma once

// A serial port over Bluetooth Low Energy, using the Nordic UART Service
// (NUS). Phone apps such as "Serial Bluetooth Terminal", nRF Connect,
// LightBlue and Bluefruit Connect talk to it, which makes it handy for
// testing GS-232B commands from a phone.
//
//   Service  6E400001-B5A3-F393-E0A9-E50E24DCCA9E
//   RX       6E400002-...  the client writes commands here
//   TX       6E400003-...  replies are sent as notifications
//
// Behaves like any Arduino Stream, so Gs232bPort can use it directly.

#include <Arduino.h>

class BleUartStream : public Stream
{
public:
  // Start BLE, the UART service and advertising under this name.
  bool begin(const char *name);

  // A client is connected (and advertising has stopped).
  bool connected() const { return _connected; }

  int available() override;
  int read() override;
  int peek() override;
  void flush() override {}
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *buf, size_t len) override;
  using Print::write;

  // Called from the BLE stack's task.
  void onConnect();
  void onDisconnect();
  void onReceive(const uint8_t *data, size_t len);

private:
  volatile bool _connected = false;
  void *_rxQueue = nullptr;       // FreeRTOS queue of bytes
  void *_server = nullptr;        // BLEServer*
  void *_tx = nullptr;            // BLECharacteristic*
};
