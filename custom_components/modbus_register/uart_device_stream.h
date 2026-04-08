#pragma once
#include <Arduino.h>
#include "esphome/components/uart/uart.h"

// Adapter: macht aus ESPHome UARTDevice ein Arduino Stream
class UARTDeviceStream : public Stream {
 public:
  explicit UARTDeviceStream(esphome::uart::UARTDevice *dev) : dev_(dev) {}

  // Stream API
  int available() override { return dev_ ? (int) dev_->available() : 0; }      // [3](https://developers.esphome.io/architecture/components/uart/)
  int read() override { return dev_ ? dev_->read() : -1; }                      // [3](https://developers.esphome.io/architecture/components/uart/)
  int peek() override { return dev_ ? dev_->peek() : -1; }                      // [3](https://developers.esphome.io/architecture/components/uart/)
  // UARTDevice::flush() liefert FlushResult; wir ignorieren Ergebnis und flushen "best-effort"
  void flush() override { if (dev_) (void) dev_->flush(); }                     // [3](https://developers.esphome.io/architecture/components/uart/)

  size_t write(uint8_t b) override { return dev_ ? dev_->write(b) : 0; }        // [3](https://developers.esphome.io/architecture/components/uart/)
  size_t write(const uint8_t *buffer, size_t size) override {
    if (!dev_) return 0;
    dev_->write_array(buffer, size);                                            // [3](https://developers.esphome.io/architecture/components/uart/)
    return size;
  }

 private:
  esphome::uart::UARTDevice *dev_{nullptr};
};