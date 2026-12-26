// Tests for the Yaesu EX menu items (firmware/yaesu_menu_codec.cpp).
#include <initializer_list>

#include "test_runner.h"
#include "yaesu_menu_codec.h"

namespace {

const char* encoded(const char* current, int32_t value) {
  static char out[kYaesuMenuValueMaxChars + 1];
  return yaesuMenuValueEncode(current, value, out, sizeof(out)) ? out : "(refused)";
}

}  // namespace

TEST(menu_items_are_read_and_set) {
  CHECK(yaesuMenuAccess(YaesuMenu::Ftdx10, "010107") == YaesuMenuAccess::ReadWrite);
  CHECK(yaesuMenuAccess(YaesuMenu::Ftdx101, "040101") == YaesuMenuAccess::ReadWrite);
  CHECK(yaesuMenuAccess(YaesuMenu::Ft891, "0101") == YaesuMenuAccess::ReadWrite);
  CHECK(yaesuMenuAccess(YaesuMenu::Ft891, "1619") == YaesuMenuAccess::ReadWrite);
}

// Formatting the SD card, updating the firmware and the resets have no value: a read could run them.
TEST(menu_actions_are_never_sent) {
  char item[7];
  for (int p2 = 0; p2 <= 99; ++p2) {
    for (int p3 = 0; p3 <= 99; ++p3) {
      snprintf(item, sizeof(item), "05%02d%02d", p2, p3);
      CHECK(yaesuMenuAccess(YaesuMenu::Ftdx10, item) == YaesuMenuAccess::Blocked);
      CHECK(yaesuMenuAccess(YaesuMenu::Ftdx101, item) == YaesuMenuAccess::Blocked);
    }
  }
  CHECK(yaesuMenuAccess(YaesuMenu::Ft891, "1701") == YaesuMenuAccess::Blocked);
}

TEST(menu_items_of_the_cat_link_are_read_only) {
  for (const char* item : {"030106", "030108", "030110"}) {
    CHECK(yaesuMenuAccess(YaesuMenu::Ftdx10, item) == YaesuMenuAccess::ReadOnly);
  }
  for (const char* item : {"030108", "030109", "030111", "030113"}) {
    CHECK(yaesuMenuAccess(YaesuMenu::Ftdx101, item) == YaesuMenuAccess::ReadOnly);
  }
  for (const char* item : {"0506", "0508", "1801"}) {
    CHECK(yaesuMenuAccess(YaesuMenu::Ft891, item) == YaesuMenuAccess::ReadOnly);
  }
}

TEST(menu_item_numbers_of_another_length_or_group_are_invalid) {
  for (const char* item : {"", "0101", "01010", "0101077", "01010A", "000101", "060101", "990101"}) {
    CHECK(yaesuMenuAccess(YaesuMenu::Ftdx10, item) == YaesuMenuAccess::Invalid);
  }
  for (const char* item : {"", "101", "010107", "0001", "1901", "2001"}) {
    CHECK(yaesuMenuAccess(YaesuMenu::Ft891, item) == YaesuMenuAccess::Invalid);
  }
  CHECK(yaesuMenuAccess(YaesuMenu::None, "0101") == YaesuMenuAccess::Invalid);
}

TEST(menu_value_is_written_as_the_radio_writes_it) {
  CHECK_EQ(encoded("1", 0), "0");
  CHECK_EQ(encoded("050", 7), "007");
  CHECK_EQ(encoded("+00", -10), "-10");
  CHECK_EQ(encoded("-10", 5), "+05");
  CHECK_EQ(encoded("-3000", 0), "+0000");
  CHECK_EQ(encoded("+0000", -250), "-0250");
}

TEST(menu_value_that_does_not_fit_is_refused) {
  CHECK_EQ(encoded("1", 10), "(refused)");
  CHECK_EQ(encoded("050", -1), "(refused)");
  CHECK_EQ(encoded("+00", 100), "(refused)");
  CHECK_EQ(encoded("OK1ABC", 1), "(refused)");
  CHECK_EQ(encoded("", 1), "(refused)");
  CHECK_EQ(encoded("-", 1), "(refused)");
}
