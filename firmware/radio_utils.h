#pragma once

#include <Arduino.h>

#include "cat_setting_codec.h"

String hzToMHzString3(uint64_t hz);
uint8_t smRawToS(int32_t raw);
