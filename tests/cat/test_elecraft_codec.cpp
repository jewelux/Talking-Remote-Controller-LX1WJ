// Tests for the Elecraft display, text and passband answers (firmware/elecraft_codec.cpp).
#include "elecraft_codec.h"
#include "test_runner.h"

namespace {

// The 8 characters of the VFO A line; a '.' in text sets bit 7 of the character after it.
struct VfoALine {
  uint8_t chars[kElecraftDisplayChars] = {};
  explicit VfoALine(const char* text) {
    size_t n = 0;
    bool point = false;
    for (; *text; ++text) {
      if (*text == '.') {
        point = true;
        continue;
      }
      CHECK(n < kElecraftDisplayChars);
      if (n == kElecraftDisplayChars) return;
      chars[n++] = (uint8_t)*text | (point ? 0x80 : 0);
      point = false;
    }
    CHECK_EQ(n, kElecraftDisplayChars);
  }
};

const char* vfoA(const char* line, bool eqMenu = false) {
  static char out[kElecraftDisplayTextSize];
  return elecraftVfoADisplayDecode(VfoALine(line).chars, eqMenu, out, sizeof(out)) ? out : "(failed)";
}

const char* vfoB(const char* reply) {
  static char out[48];
  return elecraftVfoBDisplayDecode(reply, out, sizeof(out)) ? out : "(failed)";
}

}  // namespace

TEST(vfo_a_line_has_its_decimal_points) {
  CHECK_EQ(vfoA("@14.060.00"), "14.060.00");
  CHECK_EQ(vfoA("@@7.030.50"), "7.030.50");
}

TEST(vfo_a_line_converts_its_placeholders) {
  CHECK_EQ(vfoA("@@@@@>10"), "-10");
  CHECK_EQ(vfoA("@MQR@@@@"), "NOR");
  CHECK_EQ(vfoA("VWK<XZ[@"), "UIHlccr");
  CHECK_EQ(vfoA("\\\\\\\\\\\\\\\\"), "lambdalambdalambdalambdalambdalambdalambdalambda");
}

TEST(vfo_a_line_gives_the_eq_levels_in_an_eq_menu_only) {
  CHECK_EQ(vfoA("_=>]^>>>", true), "-2 -1 0 +1 +2 0 0 0");
  CHECK_EQ(vfoA("@@@@@@>1"), "-1");
  CHECK(elecraftMenuIsEq(8) && elecraftMenuIsEq(9));
  CHECK(!elecraftMenuIsEq(10) && !elecraftMenuIsEq(255));
}

TEST(vfo_a_line_that_is_garbled_or_does_not_fit_is_refused) {
  char out[4];
  CHECK(!elecraftVfoADisplayDecode(VfoALine("@14.060.00").chars, false, out, sizeof(out)));
  VfoALine line("@@@@@@@@");
  line.chars[3] = 0x05;
  char text[kElecraftDisplayTextSize];
  CHECK(!elecraftVfoADisplayDecode(line.chars, false, text, sizeof(text)));
}

TEST(vfo_b_line_converts_its_symbols) {
  CHECK_EQ(vfoB(" 14.055.00;"), "14.055.00");
  CHECK_EQ(vfoB("RX EQ"), "RX EQ");
  CHECK_EQ(vfoB("Aa1 d"), "Aant1 d");
  CHECK_EQ(vfoB("12:30;"), "12:30");
  CHECK_EQ(vfoB(";"), "");
}

TEST(text_count) {
  size_t n = 99;
  CHECK(elecraftTextCountDecode((const uint8_t*)"000", n));
  CHECK_EQ(n, (size_t)0);
  CHECK(elecraftTextCountDecode((const uint8_t*)"940", n));
  CHECK_EQ(n, (size_t)40);
  CHECK(!elecraftTextCountDecode((const uint8_t*)"041", n));
  CHECK(!elecraftTextCountDecode((const uint8_t*)"0 1", n));
  CHECK_EQ(n, (size_t)40);
}

TEST(if_center) {
  uint16_t hz = 0;
  CHECK(elecraftIfCenterDecode(" 1500;", hz));
  CHECK_EQ(hz, 1500);
  CHECK(elecraftIfCenterDecode(" 0600", hz));
  CHECK_EQ(hz, 600);
  CHECK(!elecraftIfCenterDecode("1500;", hz));
  CHECK(!elecraftIfCenterDecode(" 150;", hz));
  CHECK(!elecraftIfCenterDecode(" 15000;", hz));
  CHECK_EQ(hz, 600);
}
