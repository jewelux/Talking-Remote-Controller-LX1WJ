// The Kenwood IF and AC replies (firmware/kenwood_codec.cpp).
#include "kenwood_codec.h"

#include <string>

#include "test_runner.h"

namespace {

// An IF reply from its parts: the frequency, what stands between it and the RIT flag (the step and
// the offset, 10 characters), the RIT and XIT flags, RX or TX, and split.
std::string ifReply(const std::string& stepAndOffset, char rit, char xit, char tx, char split) {
  return std::string("IF") + "00014250000" + stepAndOffset + rit + xit + "000" + tx + "2" + "0" + "0" + split +
         "0" + "08" + "0;";
}

}  // namespace

TEST(kenwood_status_fields) {
  KenwoodStatus status;
  CHECK_EQ(ifReply("     +0000", '0', '0', '0', '0').size(), 38u);
  CHECK(kenwoodStatusDecode(ifReply("     +0000", '0', '0', '0', '0').c_str(), status));
  CHECK(!status.ritOn && !status.xitOn && !status.tx && !status.split);
  CHECK_EQ(status.ritHz, 0);
  CHECK(kenwoodStatusDecode(ifReply("     +0000", '1', '0', '0', '0').c_str(), status));
  CHECK(status.ritOn && !status.xitOn && !status.tx && !status.split);
  CHECK(kenwoodStatusDecode(ifReply("     +0000", '0', '1', '0', '0').c_str(), status));
  CHECK(!status.ritOn && status.xitOn && !status.tx && !status.split);
  CHECK(kenwoodStatusDecode(ifReply("     +0000", '0', '0', '1', '0').c_str(), status));
  CHECK(!status.ritOn && !status.xitOn && status.tx && !status.split);
  CHECK(kenwoodStatusDecode(ifReply("     +0000", '0', '0', '0', '1').c_str(), status));
  CHECK(!status.ritOn && !status.xitOn && !status.tx && status.split);
}

// TS-480: five blanks, the sign and four digits. TS-2000: a four digit step, the sign and five.
TEST(kenwood_status_rit_offset) {
  KenwoodStatus status;
  CHECK(kenwoodStatusDecode(ifReply("     +1230", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, 1230);
  CHECK(kenwoodStatusDecode(ifReply("     -9990", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, -9990);
  CHECK(kenwoodStatusDecode(ifReply("0010+01230", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, 1230);
  CHECK(kenwoodStatusDecode(ifReply("0010-19990", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, -19990);
  // No sign is plus.
  CHECK(kenwoodStatusDecode(ifReply("      0000", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, 0);
  CHECK(kenwoodStatusDecode(ifReply("0010 00050", '1', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, 50);
}

TEST(kenwood_status_rejects) {
  KenwoodStatus status;
  status.ritHz = 77;
  const std::string good = ifReply("     +0000", '0', '0', '0', '0');
  CHECK(!kenwoodStatusDecode(nullptr, status));
  CHECK(!kenwoodStatusDecode("", status));
  CHECK(!kenwoodStatusDecode("IF;", status));
  CHECK(!kenwoodStatusDecode(good.substr(0, 37).c_str(), status));
  CHECK(!kenwoodStatusDecode((good + ";").c_str(), status));
  CHECK(!kenwoodStatusDecode(("OI" + good.substr(2)).c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +0000", '2', '0', '0', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +0000", '0', ' ', '0', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +0000", '0', '0', 'x', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +0000", '0', '0', '0', '3').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("          ", '0', '0', '0', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("         +", '0', '0', '0', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +-100", '0', '0', '0', '0').c_str(), status));
  CHECK(!kenwoodStatusDecode(ifReply("     +1 00", '0', '0', '0', '0').c_str(), status));
  CHECK_EQ(status.ritHz, 77);
}

// The transmit path is the middle digit.
TEST(kenwood_tuner) {
  bool on = false;
  CHECK(kenwoodTunerDecode("110;", on) && on);
  CHECK(kenwoodTunerDecode("010;", on) && on);
  CHECK(kenwoodTunerDecode("111;", on) && on);
  CHECK(kenwoodTunerDecode("112;", on) && on);
  CHECK(kenwoodTunerDecode("100;", on) && !on);
  CHECK(kenwoodTunerDecode("000;", on) && !on);
  CHECK(!kenwoodTunerDecode(nullptr, on));
  CHECK(!kenwoodTunerDecode("", on));
  CHECK(!kenwoodTunerDecode("11;", on));
  CHECK(!kenwoodTunerDecode("1100;", on));
  CHECK(!kenwoodTunerDecode("120;", on));
  CHECK(!kenwoodTunerDecode("x10;", on));
}

TEST(kenwood_satellite) {
  KenwoodSatellite satellite;
  CHECK(kenwoodSatelliteDecode("1010100AO-91   ;", satellite));
  CHECK(satellite.on && satellite.uplinkOnSub && !satellite.controlOnSub && satellite.trace && !satellite.traceReverse);
  CHECK(kenwoodSatelliteDecode("1901011        ;", satellite));
  CHECK(satellite.on && !satellite.uplinkOnSub && satellite.controlOnSub && !satellite.trace && satellite.traceReverse);
  // Off, the rest does not count, blank or not.
  CHECK(kenwoodSatelliteDecode("0      ;", satellite));
  CHECK(!satellite.on && !satellite.controlOnSub);
  CHECK(!kenwoodSatelliteDecode("", satellite));
  CHECK(!kenwoodSatelliteDecode("1010;", satellite));
  CHECK(!kenwoodSatelliteDecode("2010100        ;", satellite));
  CHECK(!kenwoodSatelliteDecode("10x0100        ;", satellite));
}

TEST(kenwood_bands) {
  KenwoodBands bands;
  CHECK(kenwoodBandsDecode("01;", bands) && !bands.txOnSub && bands.controlOnSub);
  CHECK(kenwoodBandsDecode("10;", bands) && bands.txOnSub && !bands.controlOnSub);
  CHECK(!kenwoodBandsDecode("0;", bands));
  CHECK(!kenwoodBandsDecode("02;", bands));
  CHECK(!kenwoodBandsDecode("000;", bands));
}
