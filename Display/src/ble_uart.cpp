#include "ble_uart.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// Bytes received but not yet read. Commands are a few bytes, so this is
// plenty even if loop() stalls for a screen refresh.
#define RX_QUEUE_LEN 256

namespace
{
class ServerCallbacks : public BLEServerCallbacks
{
public:
  explicit ServerCallbacks(BleUartStream &s) : _s(s) {}
  void onConnect(BLEServer *) override { _s.onConnect(); }
  void onDisconnect(BLEServer *) override { _s.onDisconnect(); }
private:
  BleUartStream &_s;
};

class RxCallbacks : public BLECharacteristicCallbacks
{
public:
  explicit RxCallbacks(BleUartStream &s) : _s(s) {}
  void onWrite(BLECharacteristic *c) override
  {
    std::string v = c->getValue();
    _s.onReceive((const uint8_t *)v.data(), v.size());
  }
private:
  BleUartStream &_s;
};
}

bool BleUartStream::begin(const char *name)
{
  _rxQueue = xQueueCreate(RX_QUEUE_LEN, 1);
  if(!_rxQueue) return false;

  BLEDevice::init(name);
  BLEServer *server = BLEDevice::createServer();
  if(!server) return false;
  server->setCallbacks(new ServerCallbacks(*this));

  BLEService *service = server->createService(NUS_SERVICE_UUID);

  BLECharacteristic *tx = service->createCharacteristic(
    NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  tx->addDescriptor(new BLE2902());

  BLECharacteristic *rx = service->createCharacteristic(
    NUS_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks(*this));

  service->start();

  // An advertisement holds 31 bytes: flags plus the 128-bit service UUID
  // nearly fill it, so the name goes in the scan response. Without this
  // scanners show the device unnamed.
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  BLEAdvertisementData advData;
  advData.setFlags(ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT);
  advData.setCompleteServices(BLEUUID(NUS_SERVICE_UUID));
  adv->setAdvertisementData(advData);
  BLEAdvertisementData scanData;
  scanData.setName(name);
  adv->setScanResponseData(scanData);
  BLEDevice::startAdvertising();

  _server = server;
  _tx = tx;
  return true;
}

void BleUartStream::onConnect()
{
  if(_rxQueue) xQueueReset((QueueHandle_t)_rxQueue);
  _connected = true;
}

void BleUartStream::onDisconnect()
{
  _connected = false;
  // Advertising stops when a client connects; start it again so the next
  // client can find us.
  BLEDevice::startAdvertising();
}

void BleUartStream::onReceive(const uint8_t *data, size_t len)
{
  for(size_t i = 0; i < len; i++)
    xQueueSend((QueueHandle_t)_rxQueue, &data[i], 0);   // drop if full
}

int BleUartStream::available()
{
  if(!_rxQueue) return 0;
  return uxQueueMessagesWaiting((QueueHandle_t)_rxQueue);
}

int BleUartStream::read()
{
  uint8_t c;
  if(!_rxQueue || xQueueReceive((QueueHandle_t)_rxQueue, &c, 0) != pdTRUE) return -1;
  return c;
}

int BleUartStream::peek()
{
  uint8_t c;
  if(!_rxQueue || xQueuePeek((QueueHandle_t)_rxQueue, &c, 0) != pdTRUE) return -1;
  return c;
}

size_t BleUartStream::write(const uint8_t *buf, size_t len)
{
  if(!_connected || !_tx) return len;   // nobody listening: discard

  BLECharacteristic *tx = (BLECharacteristic *)_tx;
  BLEServer *server = (BLEServer *)_server;

  // One notification carries at most MTU - 3 bytes (20 with the default MTU).
  size_t chunk = 20;
  uint16_t mtu = server->getPeerMTU(server->getConnId());
  if(mtu > 23) chunk = mtu - 3;

  for(size_t off = 0; off < len; off += chunk)
  {
    size_t n = (len - off < chunk) ? (len - off) : chunk;
    tx->setValue((uint8_t *)buf + off, n);
    tx->notify();
  }
  return len;
}
