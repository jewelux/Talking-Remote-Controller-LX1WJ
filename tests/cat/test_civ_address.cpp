// Tests for the CI-V radio address rule (firmware/civ_frame.h).
#include "civ_frame.h"
#include "test_runner.h"

TEST(civ_address_reserved_values) {
  CHECK(!civIsRadioAddress(0x00));
  CHECK(!civIsRadioAddress(0xE0));
  CHECK(!civIsRadioAddress(0xFC));
  CHECK(!civIsRadioAddress(0xFD));
  CHECK(!civIsRadioAddress(0xFE));
  CHECK(!civIsRadioAddress(0xFF));
}

TEST(civ_address_range_edges) {
  CHECK(civIsRadioAddress(0x01));
  CHECK(civIsRadioAddress(0xDF));
  CHECK(civIsRadioAddress(0xE1));
  CHECK(civIsRadioAddress(0xFB));
}
