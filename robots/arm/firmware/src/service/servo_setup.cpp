#include "service/servo_setup.h"

#include "driver/sts_ids.h"
#include "service/servo_bus_wiring.h"

ServoSetup::ServoSetup() : bus_(servoSerial()) {}

void ServoSetup::begin() { bus_.begin(kServoBaud, kServoRxPin, kServoTxPin); }

bool ServoSetup::scan() { return sts::scanIds(bus_) > 0; }

bool ServoSetup::changeId(uint32_t from, uint32_t to) { return sts::changeId(bus_, from, to); }
