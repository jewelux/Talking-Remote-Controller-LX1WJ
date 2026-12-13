// Tests for the packed BCD helpers (firmware/bcd_codec.h).
#include "bcd_codec.h"
#include "test_runner.h"

TEST(bcd_byte_round_trip) {
  for (uint32_t value = 0; value <= 99; ++value) {
    const uint8_t b = bcdByteEncode(value);
    CHECK(bcdByteValid(b));
    CHECK_EQ(bcdByteDecode(b), value);
  }
  CHECK_EQ(bcdByteEncode(42), 0x42);
  CHECK_EQ(bcdByteEncode(142), 0x42);
}

TEST(bcd_byte_valid_rejects_hex_nibbles) {
  CHECK(!bcdByteValid(0x0A));
  CHECK(!bcdByteValid(0xA0));
  CHECK(!bcdByteValid(0xFF));
  CHECK(bcdByteValid(0x99));
}

// CI-V sends a frequency least significant byte first: 14.074 MHz = 00 40 07 14 00.
TEST(bcd_lsb_first_frequency) {
  uint8_t out[5] = {};
  bcdEncodeLsbFirst(14074000ULL, out, 5);
  const uint8_t expected[5] = {0x00, 0x40, 0x07, 0x14, 0x00};
  for (int i = 0; i < 5; ++i) CHECK_EQ(out[i], expected[i]);
  CHECK_EQ(bcdDecodeLsbFirst(out, 5), 14074000ULL);
}

// Yaesu CAT sends it most significant byte first, in 10 Hz units: 14.074 MHz = 01 40 74 00.
TEST(bcd_msb_first_frequency) {
  uint8_t out[4] = {};
  bcdEncodeMsbFirst(1407400ULL, out, 4);
  const uint8_t expected[4] = {0x01, 0x40, 0x74, 0x00};
  for (int i = 0; i < 4; ++i) CHECK_EQ(out[i], expected[i]);
  CHECK_EQ(bcdDecodeMsbFirst(out, 4), 1407400ULL);
}

// A CI-V level is two bytes most significant first: 0255 = 02 55.
TEST(bcd_msb_first_level) {
  uint8_t out[2] = {};
  bcdEncodeMsbFirst(255, out, 2);
  CHECK_EQ(out[0], 0x02);
  CHECK_EQ(out[1], 0x55);
  CHECK_EQ(bcdDecodeMsbFirst(out, 2), 255u);
}

TEST(bcd_encode_keeps_the_last_digits) {
  uint8_t out[2] = {};
  bcdEncodeMsbFirst(123456, out, 2);
  CHECK_EQ(out[0], 0x34);
  CHECK_EQ(out[1], 0x56);
}

TEST(bcd_bytes_valid) {
  const uint8_t good[3] = {0x12, 0x34, 0x99};
  const uint8_t bad[3] = {0x12, 0x3A, 0x99};
  CHECK(bcdBytesValid(good, 3));
  CHECK(!bcdBytesValid(bad, 3));
  CHECK(bcdBytesValid(bad, 1));
}
