// Tests for the fixed-buffer ASCII CAT reply line (firmware/ascii_reply.h).
#include "ascii_reply.h"
#include "test_runner.h"

namespace {

AsciiReply replyOf(const char* text) {
  AsciiReply reply;
  reply.clear();
  for (const char* c = text; *c; ++c) reply.append(*c);
  return reply;
}

}  // namespace

TEST(ascii_reply_field_stops_at_semicolon) {
  const AsciiReply reply = replyOf("FA00014074000;");
  char value[16];
  CHECK(reply.startsWith("FA"));
  CHECK(!reply.startsWith("FB"));
  CHECK(reply.field(2, value, sizeof(value)));
  CHECK(strcmp(value, "00014074000") == 0);
}

TEST(ascii_reply_field_trims_and_takes_a_line_without_semicolon) {
  const AsciiReply reply = replyOf("MD0 2 ");
  char value[8];
  CHECK(reply.field(3, value, sizeof(value)));
  CHECK(strcmp(value, "2") == 0);
}

TEST(ascii_reply_field_too_long_for_out) {
  const AsciiReply reply = replyOf("ID0123456;");
  char value[4];
  CHECK(!reply.field(2, value, sizeof(value)));
}

TEST(ascii_reply_empty_field) {
  const AsciiReply reply = replyOf("NR;");
  char value[4];
  CHECK(reply.field(2, value, sizeof(value)));
  CHECK_EQ(value[0], '\0');
  CHECK(reply.field(10, value, sizeof(value)));
  CHECK_EQ(value[0], '\0');
}

TEST(ascii_reply_trim_and_drop_front) {
  AsciiReply reply = replyOf("  SH0 12;  ");
  reply.trim();
  CHECK(strcmp(reply.c_str(), "SH0 12;") == 0);
  reply.dropFront(3);
  CHECK(strcmp(reply.c_str(), " 12;") == 0);
  CHECK_EQ(reply[1], '1');
  CHECK_EQ(reply[10], '\0');
  reply.dropFront(100);
  CHECK_EQ(reply.length(), 0u);
}

TEST(ascii_reply_overflow_is_marked) {
  AsciiReply reply;
  reply.clear();
  for (size_t i = 0; i < AsciiReply::kCapacity; ++i) reply.append('A');
  CHECK(!reply.overflowed());
  CHECK_EQ(reply.length(), AsciiReply::kCapacity);
  reply.append('B');
  CHECK(reply.overflowed());
  CHECK_EQ(reply.length(), AsciiReply::kCapacity);
  reply.clear();
  CHECK(!reply.overflowed());
}
