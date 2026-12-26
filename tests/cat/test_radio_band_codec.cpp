// Tests for the band names and band commands (firmware/radio_band_codec.cpp).
#include <string>

#include "radio_band_codec.h"
#include "test_runner.h"

namespace {

using E = RadioBandEncoding;

std::string command(E encoding, uint8_t band) {
  char out[8] = "";
  return bandSelectCommand(encoding, band, out, sizeof(out)) ? out : "";
}

int stackCode(E encoding, uint64_t hz) {
  uint8_t code = 0;
  return civBandStackCode(encoding, hz, code) ? code : -1;
}

}  // namespace

TEST(band_of_a_frequency) {
  CHECK(bandAt(1840000) == 160);
  CHECK(bandAt(5351500) == 60);
  CHECK(bandAt(14074000) == 20);
  CHECK(bandAt(50313000) == 6);
  CHECK(bandAt(70200000) == 4);
  CHECK(bandAt(145500000) == 2);
  CHECK(bandAt(433500000) == 70);
  CHECK(bandAt(11500000) == 0);
}

TEST(band_steps_go_by_frequency) {
  CHECK(bandNext(E::YaesuFtdx10, 7074000, 1) == 30);
  CHECK(bandNext(E::YaesuFtdx10, 7074000, -1) == 60);
  CHECK(bandNext(E::YaesuFt891, 7074000, -1) == 80);
  // From between two bands to either of them.
  CHECK(bandNext(E::YaesuFtdx10, 11500000, 1) == 20);
  CHECK(bandNext(E::YaesuFtdx10, 11500000, -1) == 30);
  // From a band the radio cannot be sent to.
  CHECK(bandNext(E::CivStackHf, 5351500, 1) == 40);
  CHECK(bandNext(E::CivStackHf, 5351500, -1) == 80);
  CHECK(bandNext(E::CivStackHf, 50313000, 1) == 0);
  CHECK(bandNext(E::CivStackVhf, 50313000, 1) == 2);
  CHECK(bandNext(E::CivStackVhf, 145500000, 1) == 70);
  CHECK(bandNext(E::CivStackVhf, 1840000, -1) == 0);
}

TEST(band_select_commands) {
  CHECK(command(E::YaesuFtdx10, 160) == "BS00;");
  CHECK(command(E::YaesuFtdx10, 60) == "BS02;");
  CHECK(command(E::YaesuFtdx10, 6) == "BS10;");
  CHECK(command(E::YaesuFtdx10, 4) == "");
  CHECK(command(E::YaesuFtdx101, 4) == "BS17;");
  CHECK(command(E::YaesuFt891, 60) == "");
  CHECK(command(E::YaesuFt891, 20) == "BS05;");
  CHECK(command(E::ElecraftKx2, 40) == "BN03;");
  CHECK(command(E::ElecraftKx2, 160) == "");
  CHECK(command(E::ElecraftKx2, 6) == "");
  CHECK(command(E::CivStackHf, 20) == "");
  CHECK(command(E::KenwoodHf, 20) == "");
  CHECK(command(E::None, 20) == "");
  char small[5];
  CHECK(!bandSelectCommand(E::YaesuFtdx10, 20, small, sizeof(small)));
}

TEST(kenwood_bands) {
  CHECK(bandSelectable(E::KenwoodHf, 6));
  CHECK(!bandSelectable(E::KenwoodHf, 2));
  CHECK(bandSelectable(E::KenwoodVhf, 2));
  CHECK(bandSelectable(E::KenwoodVhf, 70));
  CHECK(!bandSelectable(E::KenwoodVhf, 60));
}

// The codes are BCD: 50 MHz is 10h, not 0Ah.
TEST(icom_band_stack_codes) {
  CHECK(stackCode(E::CivStackHf, 1840000) == 0x01);
  CHECK(stackCode(E::CivStackHf, 28500000) == 0x09);
  CHECK(stackCode(E::CivStackHf, 50313000) == 0x10);
  CHECK(stackCode(E::CivStackHf, 5351500) == 0x11);
  CHECK(stackCode(E::CivStackHf, 145500000) == 0x11);
  CHECK(stackCode(E::CivStackVhf, 50313000) == 0x10);
  CHECK(stackCode(E::CivStackVhf, 98000000) == 0x11);
  CHECK(stackCode(E::CivStackVhf, 121500000) == 0x12);
  CHECK(stackCode(E::CivStackVhf, 145500000) == 0x13);
  CHECK(stackCode(E::CivStackVhf, 433500000) == 0x14);
  CHECK(stackCode(E::CivStackVhf, 5351500) == 0x15);
  CHECK(stackCode(E::YaesuFtdx10, 14074000) == -1);
  CHECK(std::string(civBandStackLabel(E::CivStackHf, 0x10)) == "50");
  CHECK(std::string(civBandStackLabel(E::CivStackHf, 0x11)) == "GENE");
  CHECK(std::string(civBandStackLabel(E::CivStackVhf, 0x11)) == "WFM");
  CHECK(std::string(civBandStackLabel(E::CivStackVhf, 0x15)) == "GENE");
  CHECK(std::string(civBandStackLabel(E::CivStackHf, 0x13)) == "?");
}

// The IC-7300 and IC-7760 share the byte with the tone type.
TEST(icom_band_stack_data_mode) {
  CHECK(civBandStackDataMode(E::CivStackHf, 0x00) == 0);
  CHECK(civBandStackDataMode(E::CivStackHf, 0x02) == 0);
  CHECK(civBandStackDataMode(E::CivStackHf, 0x10) == 1);
  CHECK(civBandStackDataMode(E::CivStackHf, 0x31) == 3);
  CHECK(civBandStackDataMode(E::CivStackVhf, 0x00) == 0);
  CHECK(civBandStackDataMode(E::CivStackVhf, 0x01) == 1);
}
