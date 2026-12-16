#include "ble_link.h"
#include <NimBLEDevice.h>
#include <string>

// Servizio e caratteristiche (UUID a 128 bit propri del progetto)
static const char* UUID_SVC = "5a2d0001-7b1c-4c55-9a51-53515541f001";
static const char* UUID_ANG = "5a2d0002-7b1c-4c55-9a51-53515541f001";
static const char* UUID_CMD = "5a2d0003-7b1c-4c55-9a51-53515541f001";

static BleCommands cmds;
static NimBLEServer* server = nullptr;
static NimBLECharacteristic* chAng = nullptr;
static bool started = false;

class CmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    std::string v = c->getValue();
    if (v.empty()) return;
    const uint8_t* b = (const uint8_t*)v.data();
    switch (b[0]) {
      case 0x01:
        if (v.size() >= 5) {
          cmds.epoch = b[1] | (b[2] << 8) | (b[3] << 16) | ((uint32_t)b[4] << 24);
          cmds.hasTime = true;
        }
        break;
      case 0x02:
        if (v.size() >= 5) {
          cmds.thV10 = (int16_t)(b[1] | (b[2] << 8));
          cmds.thH10 = (int16_t)(b[3] | (b[4] << 8));
          cmds.hasTarget = true;
        }
        break;
      case 0x03: cmds.captureRef = true; break;
      case 0x04: cmds.locate = true; break;
    }
  }
};

namespace ble {

void begin(const char* name) {
  if (started) return;
  NimBLEDevice::init(name);
  NimBLEDevice::setPower(ESP_PWR_LVL_N0);  // 0 dBm: basta per qualche metro, consuma meno
  server = NimBLEDevice::createServer();
  NimBLEService* svc = server->createService(UUID_SVC);
  chAng = svc->createCharacteristic(UUID_ANG, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* chCmd = svc->createCharacteristic(UUID_CMD, NIMBLE_PROPERTY::WRITE);
  chCmd->setCallbacks(new CmdCallbacks());
  svc->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(UUID_SVC);
  adv->setScanResponse(true);
  adv->setMinInterval(1600);  // 1 s (unità 0,625 ms)
  adv->setMaxInterval(1760);
  adv->start();
  started = true;
}

void end() {
  if (!started) return;
  NimBLEDevice::deinit(true);
  server = nullptr;
  chAng = nullptr;
  started = false;
}

bool connected() { return started && server && server->getConnectedCount() > 0; }

void sendAngles(const AnglePacket& p) {
  if (!connected() || !chAng) return;
  chAng->setValue((const uint8_t*)&p, sizeof(p));
  chAng->notify();
}

BleCommands& commands() { return cmds; }

}  // namespace ble
