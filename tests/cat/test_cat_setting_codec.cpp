// Tests for the CAT setting value encodings (firmware/cat_setting_codec.*).
#include "cat_setting_codec.h"
#include "test_runner.h"

// ---- CI-V levels ----

TEST(civ_level_percent_ends_and_middle) {
  CHECK_EQ(levelRawToPercent(0), 0);
  CHECK_EQ(levelRawToPercent(128), 50);
  CHECK_EQ(levelRawToPercent(255), 100);
  CHECK_EQ(levelRawToPercent(300), 100);
  CHECK_EQ(levelPercentToRaw(0), 0);
  CHECK_EQ(levelPercentToRaw(50), 128);
  CHECK_EQ(levelPercentToRaw(100), 255);
}

TEST(civ_level_percent_clamps) {
  CHECK_EQ(levelPercentToRaw(-5), 0);
  CHECK_EQ(levelPercentToRaw(150), 255);
}

TEST(civ_level_percent_round_trip) {
  for (int percent = 0; percent <= 100; ++percent) {
    CHECK_EQ(levelRawToPercent(levelPercentToRaw(percent)), percent);
  }
}

// levelRawToPercent and levelPercentToRaw go through LevelScale now; they must give what their
// own formulas gave before.
TEST(civ_level_matches_the_old_formulas) {
  for (int raw = 0; raw <= 300; ++raw) {
    const int old = raw >= 255 ? 100 : (raw * 100 + 127) / 255;
    CHECK_EQ(levelRawToPercent((uint16_t)raw), old);
  }
  for (int percent = -5; percent <= 105; ++percent) {
    const int p = percent < 0 ? 0 : percent > 100 ? 100 : percent;
    CHECK_EQ(levelPercentToRaw(percent), (p * 255 + 50) / 100);
  }
}

// ---- Level scales (RF gain) ----

TEST(level_scale_ends_and_clamps) {
  const LevelScale kx2{190, 250};
  CHECK_EQ(levelScaleToPercent(kx2, 190), 0);
  CHECK_EQ(levelScaleToPercent(kx2, 250), 100);
  CHECK_EQ(levelScaleToPercent(kx2, 220), 50);
  CHECK_EQ(levelScaleToPercent(kx2, 0), 0);  // below the range
  CHECK_EQ(levelScaleToPercent(kx2, 255), 100);
  CHECK_EQ(levelScaleFromPercent(kx2, 0), 190);
  CHECK_EQ(levelScaleFromPercent(kx2, 50), 220);
  CHECK_EQ(levelScaleFromPercent(kx2, 100), 250);
  CHECK_EQ(levelScaleFromPercent(kx2, -1), 190);
  CHECK_EQ(levelScaleFromPercent(kx2, 101), 250);
  const LevelScale ft891{0, 30};
  CHECK_EQ(levelScaleFromPercent(ft891, 50), 15);
  CHECK_EQ(levelScaleFromPercent(ft891, 51), 15);
  CHECK_EQ(levelScaleToPercent(ft891, 15), 50);
  CHECK_EQ(levelScaleToPercent(ft891, 1), 3);
}

// Every raw value of a scale of up to 100 steps comes back from its own percent.
TEST(level_scale_raw_round_trip_on_fine_percent) {
  const LevelScale scales[] = {{0, 30}, {0, 100}, {190, 250}};
  for (const LevelScale& s : scales) {
    for (uint16_t raw = s.rawMin; raw <= s.rawMax; ++raw) {
      CHECK_EQ(levelScaleFromPercent(s, levelScaleToPercent(s, raw)), raw);
    }
  }
}

// A step moves in its direction from every raw value, never sticks, and stops at the ends.
TEST(level_scale_step_moves_and_stops_at_the_ends) {
  const LevelScale scales[] = {{0, 30}, {0, 100}, {0, 255}, {190, 250}};
  const int deltas[] = {1, 5, 25, 100};
  for (const LevelScale& s : scales) {
    for (uint16_t raw = s.rawMin; raw <= s.rawMax; ++raw) {
      for (int d : deltas) {
        const uint16_t up = levelScaleStep(s, raw, d);
        const uint16_t down = levelScaleStep(s, raw, -d);
        CHECK(raw == s.rawMax ? up == raw : up > raw);
        CHECK(raw == s.rawMin ? down == raw : down < raw);
        CHECK(up <= s.rawMax && down >= s.rawMin);
      }
      CHECK_EQ(levelScaleStep(s, raw, 0), raw);
    }
  }
  // FT-891: 5 % from 3 % (raw 1) would round back to raw 1; it goes to raw 2.
  CHECK_EQ(levelScaleStep(LevelScale{0, 30}, 1, 5), 2);
  CHECK_EQ(levelScaleStep(LevelScale{0, 255}, 128, 5), 140);
  CHECK_EQ(levelScaleStep(LevelScale{0, 255}, 250, 25), 255);
  // No step sends nothing new, though 0..255 raw 2 is 1 %, which is raw 3.
  CHECK_EQ(levelScaleStep(LevelScale{0, 255}, 2, 0), 2);
  // A raw value outside the scale is taken as its nearest end first.
  CHECK_EQ(levelScaleStep(LevelScale{190, 250}, 100, -5), 190);
}

TEST(rf_gain_scales) {
  LevelScale s{};
  CHECK(rfGainScaleFor(RfGainEncoding::Civ, s) && s.rawMin == 0 && s.rawMax == 255);
  CHECK(rfGainScaleFor(RfGainEncoding::YaesuRg0, s) && s.rawMin == 0 && s.rawMax == 255);
  CHECK(rfGainScaleFor(RfGainEncoding::YaesuRg0Ft891, s) && s.rawMin == 0 && s.rawMax == 30);
  CHECK(rfGainScaleFor(RfGainEncoding::KenwoodRg, s) && s.rawMin == 0 && s.rawMax == 100);
  CHECK(rfGainScaleFor(RfGainEncoding::KenwoodRg255, s) && s.rawMin == 0 && s.rawMax == 255);
  CHECK(rfGainScaleFor(RfGainEncoding::ElecraftRg, s) && s.rawMin == 190 && s.rawMax == 250);
  CHECK(!rfGainScaleFor(RfGainEncoding::None, s));
}

TEST(rf_gain_ascii_commands) {
  CHECK_EQ(rfGainReadCommand(RfGainEncoding::YaesuRg0), "RG0;");
  CHECK_EQ(rfGainReadCommand(RfGainEncoding::YaesuRg0Ft891), "RG0;");
  CHECK_EQ(rfGainReadCommand(RfGainEncoding::KenwoodRg), "RG;");
  CHECK_EQ(rfGainReadCommand(RfGainEncoding::ElecraftRg), "RG;");
  CHECK(rfGainReadCommand(RfGainEncoding::Civ) == nullptr);
  CHECK(rfGainReadCommand(RfGainEncoding::None) == nullptr);
  CHECK_EQ(rfGainReplyPrefix(RfGainEncoding::YaesuRg0), "RG0");
  CHECK_EQ(rfGainReplyPrefix(RfGainEncoding::KenwoodRg), "RG");
  CHECK(rfGainReplyPrefix(RfGainEncoding::Civ) == nullptr);
}

TEST(rf_gain_decode) {
  uint16_t raw = 0;
  CHECK(rfGainDecode(RfGainEncoding::YaesuRg0, "128;", raw) && raw == 128);
  CHECK(rfGainDecode(RfGainEncoding::YaesuRg0, "255", raw) && raw == 255);
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0, "256;", raw));
  CHECK(rfGainDecode(RfGainEncoding::YaesuRg0Ft891, "030;", raw) && raw == 30);
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0Ft891, "031;", raw));
  CHECK(rfGainDecode(RfGainEncoding::KenwoodRg, "100;", raw) && raw == 100);
  CHECK(!rfGainDecode(RfGainEncoding::KenwoodRg, "101;", raw));
  CHECK(rfGainDecode(RfGainEncoding::KenwoodRg255, "255;", raw) && raw == 255);
  CHECK(!rfGainDecode(RfGainEncoding::KenwoodRg255, "256;", raw));
  CHECK(rfGainDecode(RfGainEncoding::ElecraftRg, "250;", raw) && raw == 250);
  CHECK(rfGainDecode(RfGainEncoding::ElecraftRg, "190;", raw) && raw == 190);
  CHECK(!rfGainDecode(RfGainEncoding::ElecraftRg, "189;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::ElecraftRg, "000;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::ElecraftRg, "251;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0, "12;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0, "1234;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0, "1a3;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::YaesuRg0, nullptr, raw));
  CHECK(!rfGainDecode(RfGainEncoding::Civ, "128;", raw));
  CHECK(!rfGainDecode(RfGainEncoding::None, "128;", raw));
}

TEST(rf_gain_encode) {
  char out[16];
  CHECK(rfGainEncode(RfGainEncoding::YaesuRg0, 128, out, sizeof(out)));
  CHECK_EQ(out, "RG0128;");
  CHECK(rfGainEncode(RfGainEncoding::YaesuRg0, 0, out, sizeof(out)));
  CHECK_EQ(out, "RG0000;");
  CHECK(!rfGainEncode(RfGainEncoding::YaesuRg0, 256, out, sizeof(out)));
  CHECK(rfGainEncode(RfGainEncoding::YaesuRg0Ft891, 15, out, sizeof(out)));
  CHECK_EQ(out, "RG0015;");
  CHECK(!rfGainEncode(RfGainEncoding::YaesuRg0Ft891, 31, out, sizeof(out)));
  CHECK(rfGainEncode(RfGainEncoding::KenwoodRg, 50, out, sizeof(out)));
  CHECK_EQ(out, "RG050;");
  CHECK(rfGainEncode(RfGainEncoding::KenwoodRg255, 200, out, sizeof(out)));
  CHECK_EQ(out, "RG200;");
  CHECK_EQ(rfGainReadCommand(RfGainEncoding::KenwoodRg255), "RG;");
  CHECK(rfGainEncode(RfGainEncoding::ElecraftRg, 190, out, sizeof(out)));
  CHECK_EQ(out, "RG190;");
  CHECK(!rfGainEncode(RfGainEncoding::ElecraftRg, 189, out, sizeof(out)));
  CHECK(!rfGainEncode(RfGainEncoding::Civ, 128, out, sizeof(out)));
  CHECK(!rfGainEncode(RfGainEncoding::YaesuRg0, 128, out, 7));  // no room for the '\0'
}

// ---- RF power ----

TEST(rf_power_scales_to_the_radio_maximum) {
  CHECK_EQ(rfPowerRawToTenths(255, 100), 1000);
  CHECK_EQ(rfPowerRawToTenths(0, 100), 0);
  CHECK_EQ(rfPowerRawToTenths(255, 10), 100);
  CHECK_EQ(rfPowerRawToTenths(128, 10), 50);
  CHECK_EQ(rfPowerRawToTenths(255, 200), 2000);
  CHECK_EQ(rfPowerWattsToRaw(10, 10), 255);
  CHECK_EQ(rfPowerWattsToRaw(5, 10), 128);
}

TEST(rf_power_zero_maximum_counts_as_100_watts) {
  CHECK_EQ(rfPowerRawToTenths(255, 0), 1000);
  CHECK_EQ(rfPowerWattsToRaw(100, 0), 255);
}

TEST(rf_power_watts_clamp_to_the_maximum) {
  CHECK_EQ(rfPowerWattsToRaw(-1, 10), 0);
  CHECK_EQ(rfPowerWattsToRaw(50, 10), 255);
}

TEST(rf_power_watts_round_trip) {
  const uint16_t maxima[] = {10, 100, 200};
  for (uint16_t maxWatts : maxima) {
    for (int watts = 0; watts <= maxWatts; ++watts) {
      // One raw step is up to 0.8 W on a 200 W radio: the round trip holds to the watt.
      CHECK_EQ((rfPowerRawToTenths(rfPowerWattsToRaw(watts, maxWatts), maxWatts) + 5) / 10, watts);
    }
  }
}

TEST(rf_power_keeps_tenths_on_a_qrp_radio) {
  // The IC-705: 0.5 W is not rounded to a whole watt.
  CHECK_EQ(rfPowerRawToTenths(13, 10), 5);
  CHECK_EQ(rfPowerRawToTenths(3, 10), 1);
}

// ---- Yaesu ASCII VOX delay ----

TEST(yaesu_ascii_vox_delay_steps) {
  CHECK_EQ(yaesuAsciiVoxDelayStepMs(0), 30);
  CHECK_EQ(yaesuAsciiVoxDelayStepMs(5), 250);
  CHECK_EQ(yaesuAsciiVoxDelayStepMs(6), 300);
  CHECK_EQ(yaesuAsciiVoxDelayStepMs(33), 3000);
  CHECK_EQ(yaesuAsciiVoxDelayStepMs(40), 3000);
}

TEST(yaesu_ascii_vox_delay_nearest_step) {
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(0), 0);
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(30), 0);
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(75), 1);  // tie between 50 and 100: the lower
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(260), 5);
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(1000), 13);
  CHECK_EQ(yaesuAsciiVoxDelayNearestStep(9999), 33);
}

TEST(yaesu_ascii_vox_delay_step_by) {
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(250, 1), 300);
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(300, -1), 250);
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(30, -1), 30);
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(3000, 1), 3000);
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(30, 1000), 3000);
  CHECK_EQ(yaesuAsciiVoxDelayStepBy(3000, -1000), 30);
}

// ---- ASCII VOX delay in ms ----

TEST(vox_delay_ms_rounds_to_the_radio_step) {
  // TS-480: 0..3000 in 150 ms steps.
  CHECK_EQ(asciiVoxDelayMsRound(0, 0, 3000, 150), 0);
  CHECK_EQ(asciiVoxDelayMsRound(500, 0, 3000, 150), 450);
  CHECK_EQ(asciiVoxDelayMsRound(525, 0, 3000, 150), 600);
  CHECK_EQ(asciiVoxDelayMsRound(3100, 0, 3000, 150), 3000);
  // FT-891: 30..3000 in 10 ms steps.
  CHECK_EQ(asciiVoxDelayMsRound(0, 30, 3000, 10), 30);
  CHECK_EQ(asciiVoxDelayMsRound(505, 30, 3000, 10), 510);
  CHECK_EQ(asciiVoxDelayMsRound(9999, 30, 3000, 10), 3000);
}

TEST(vox_delay_ms_steps_by_at_least_100_ms) {
  CHECK_EQ(asciiVoxDelayMsStepBy(450, 1, 0, 3000, 150), 600);
  CHECK_EQ(asciiVoxDelayMsStepBy(450, -4, 0, 3000, 150), 0);
  CHECK_EQ(asciiVoxDelayMsStepBy(500, 1, 30, 3000, 10), 600);
  CHECK_EQ(asciiVoxDelayMsStepBy(30, -1, 30, 3000, 10), 30);
  CHECK_EQ(asciiVoxDelayMsStepBy(2950, 1, 30, 3000, 10), 3000);
  CHECK_EQ(asciiVoxDelayMsStepBy(100, 1000, 30, 3000, 10), 3000);
}

// ---- TS-480 processor levels ----

TEST(kenwood_proc_levels_decode) {
  uint8_t in = 0;
  uint8_t out = 0;
  CHECK(kenwoodProcLevelsDecode("050080;", in, out));
  CHECK_EQ(in, 50);
  CHECK_EQ(out, 80);
  CHECK(kenwoodProcLevelsDecode("100000", in, out));
  CHECK_EQ(in, 100);
  CHECK_EQ(out, 0);
  CHECK(!kenwoodProcLevelsDecode("101000;", in, out));
  CHECK(!kenwoodProcLevelsDecode("05008;", in, out));
  CHECK(!kenwoodProcLevelsDecode("0500800;", in, out));
  CHECK(!kenwoodProcLevelsDecode("05a080;", in, out));
}

// ---- AGC ----

TEST(ft8x7_agc_maps_both_ways_and_has_no_mid) {
  const YaesuAgc all[] = {YaesuAgc::Off, YaesuAgc::Fast, YaesuAgc::Slow, YaesuAgc::Auto};
  for (YaesuAgc agc : all) {
    YaesuAgc back = YaesuAgc::Off;
    CHECK(ft8x7AgcFromMode(ft8x7AgcToMode(agc), back));
    CHECK(back == agc);
  }
  CHECK(ft8x7AgcToMode(YaesuAgc::Auto) == AgcMode::Auto);
  YaesuAgc unused = YaesuAgc::Off;
  CHECK(!ft8x7AgcFromMode(AgcMode::Mid, unused));
}

TEST(civ_agc_is_fast_mid_slow) {
  AgcMode mode = AgcMode::Off;
  CHECK(civAgcDecode(0x01, mode) && mode == AgcMode::Fast);
  CHECK(civAgcDecode(0x02, mode) && mode == AgcMode::Mid);
  CHECK(civAgcDecode(0x03, mode) && mode == AgcMode::Slow);
  CHECK(!civAgcDecode(0x00, mode));
  CHECK(!civAgcDecode(0x04, mode));
  uint8_t raw = 0;
  CHECK(civAgcEncode(AgcMode::Mid, raw) && raw == 0x02);
  CHECK(!civAgcEncode(AgcMode::Off, raw));
  CHECK(!civAgcEncode(AgcMode::Auto, raw));
}

TEST(yaesu_agc_gt0) {
  CHECK_EQ(asciiAgcReadCommand(AgcEncoding::YaesuGt0), "GT0;");
  char cmd[8];
  CHECK(asciiAgcEncode(AgcEncoding::YaesuGt0, AgcMode::Off, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT00;");
  CHECK(asciiAgcEncode(AgcEncoding::YaesuGt0, AgcMode::Mid, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT02;");
  CHECK(asciiAgcEncode(AgcEncoding::YaesuGt0, AgcMode::Auto, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT04;");
  AgcMode mode = AgcMode::Off;
  CHECK(asciiAgcDecode(AgcEncoding::YaesuGt0, "03;", mode) && mode == AgcMode::Slow);
  // Auto answers 4, 5 or 6: auto-fast, auto-mid, auto-slow.
  CHECK(asciiAgcDecode(AgcEncoding::YaesuGt0, "05;", mode) && mode == AgcMode::Auto);
  CHECK(asciiAgcDecode(AgcEncoding::YaesuGt0, "06", mode) && mode == AgcMode::Auto);
  CHECK(!asciiAgcDecode(AgcEncoding::YaesuGt0, "07;", mode));
  CHECK(!asciiAgcDecode(AgcEncoding::YaesuGt0, "13;", mode));
  CHECK(!asciiAgcDecode(AgcEncoding::YaesuGt0, "0;", mode));
}

TEST(kenwood_agc_gt) {
  CHECK_EQ(asciiAgcReadCommand(AgcEncoding::KenwoodGt), "GT;");
  char cmd[8];
  CHECK(asciiAgcEncode(AgcEncoding::KenwoodGt, AgcMode::Slow, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT002;");
  CHECK(!asciiAgcEncode(AgcEncoding::KenwoodGt, AgcMode::Mid, cmd, sizeof(cmd)));
  CHECK(!asciiAgcEncode(AgcEncoding::KenwoodGt, AgcMode::Auto, cmd, sizeof(cmd)));
  AgcMode mode = AgcMode::Slow;
  CHECK(asciiAgcDecode(AgcEncoding::KenwoodGt, "000;", mode) && mode == AgcMode::Off);
  CHECK(asciiAgcDecode(AgcEncoding::KenwoodGt, "001;", mode) && mode == AgcMode::Fast);
  CHECK(!asciiAgcDecode(AgcEncoding::KenwoodGt, "003;", mode));
  // In FM the TS-480 answers three spaces.
  CHECK(!asciiAgcDecode(AgcEncoding::KenwoodGt, "   ;", mode));
}

// TS-2000: GT is a time constant, 000 off, 001..020.
TEST(ascii_agc_kenwood_time) {
  constexpr AgcEncoding kEncoding = AgcEncoding::KenwoodGtTime;
  char cmd[8];
  CHECK_EQ(asciiAgcReadCommand(kEncoding), "GT;");
  CHECK(asciiAgcEncode(kEncoding, AgcMode::Off, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT000;");
  CHECK(asciiAgcEncode(kEncoding, AgcMode::Fast, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT005;");
  CHECK(asciiAgcEncode(kEncoding, AgcMode::Mid, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT010;");
  CHECK(asciiAgcEncode(kEncoding, AgcMode::Slow, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT020;");
  CHECK(!asciiAgcEncode(kEncoding, AgcMode::Auto, cmd, sizeof(cmd)));
  AgcMode mode = AgcMode::Auto;
  CHECK(asciiAgcDecode(kEncoding, "000;", mode) && mode == AgcMode::Off);
  CHECK(asciiAgcDecode(kEncoding, "001;", mode) && mode == AgcMode::Fast);
  CHECK(asciiAgcDecode(kEncoding, "005;", mode) && mode == AgcMode::Fast);
  CHECK(asciiAgcDecode(kEncoding, "006;", mode) && mode == AgcMode::Mid);
  CHECK(asciiAgcDecode(kEncoding, "010;", mode) && mode == AgcMode::Mid);
  CHECK(asciiAgcDecode(kEncoding, "011;", mode) && mode == AgcMode::Slow);
  CHECK(asciiAgcDecode(kEncoding, "020;", mode) && mode == AgcMode::Slow);
  CHECK(!asciiAgcDecode(kEncoding, "021;", mode));
  // In FM it answers three spaces.
  CHECK(!asciiAgcDecode(kEncoding, "   ;", mode));
}

TEST(elecraft_agc_gt) {
  char cmd[8];
  CHECK(asciiAgcEncode(AgcEncoding::ElecraftGt, AgcMode::Fast, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT002;");
  CHECK(asciiAgcEncode(AgcEncoding::ElecraftGt, AgcMode::Slow, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "GT004;");
  CHECK(!asciiAgcEncode(AgcEncoding::ElecraftGt, AgcMode::Off, cmd, sizeof(cmd)));
  AgcMode mode = AgcMode::Off;
  CHECK(asciiAgcDecode(AgcEncoding::ElecraftGt, "004;", mode) && mode == AgcMode::Slow);
  CHECK(!asciiAgcDecode(AgcEncoding::ElecraftGt, "000;", mode));
}

TEST(no_agc_encoding_does_nothing) {
  char cmd[8];
  AgcMode mode = AgcMode::Off;
  CHECK(asciiAgcReadCommand(AgcEncoding::None) == nullptr);
  CHECK(!asciiAgcEncode(AgcEncoding::None, AgcMode::Fast, cmd, sizeof(cmd)));
  CHECK(!asciiAgcDecode(AgcEncoding::None, "001;", mode));
}

// ---- Preamp and attenuator ----

TEST(civ_preamp_levels) {
  uint8_t level = 9;
  CHECK(civPreampDecode(0x00, 2, level) && level == 0);
  CHECK(civPreampDecode(0x02, 2, level) && level == 2);
  CHECK(!civPreampDecode(0x03, 2, level));
  CHECK(!civPreampDecode(0x00, 0, level));
}

TEST(civ_att_is_bcd_db) {
  uint8_t db = 0;
  CHECK(civAttDecode(0x20, db) && db == 20);
  CHECK(civAttDecode(0x00, db) && db == 0);
  CHECK(civAttDecode(0x45, db) && db == 45);
  CHECK(!civAttDecode(0x0A, db));
  CHECK(!civAttDecode(0xA0, db));
  CHECK_EQ(civAttEncode(20), 0x20);
  CHECK_EQ(civAttEncode(6), 0x06);
  CHECK_EQ(civAttEncode(18), 0x18);
}

TEST(yaesu_pa0_ra0) {
  CHECK_EQ(asciiPreampReadCommand(FrontEndEncoding::Yaesu), "PA0;");
  CHECK_EQ(asciiAttReadCommand(FrontEndEncoding::Yaesu), "RA0;");
  char cmd[8];
  CHECK(asciiPreampEncode(FrontEndEncoding::Yaesu, 2, 2, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "PA02;");
  CHECK(asciiPreampEncode(FrontEndEncoding::Yaesu, 2, 0, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "PA00;");
  CHECK(!asciiPreampEncode(FrontEndEncoding::Yaesu, 1, 2, cmd, sizeof(cmd)));
  CHECK(asciiAttEncode(FrontEndEncoding::Yaesu, 3, 3, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "RA03;");
  uint8_t value = 9;
  CHECK(asciiPreampDecode(FrontEndEncoding::Yaesu, 2, "01;", value) && value == 1);
  CHECK(!asciiPreampDecode(FrontEndEncoding::Yaesu, 1, "02;", value));
  CHECK(!asciiPreampDecode(FrontEndEncoding::Yaesu, 2, "11;", value));
  CHECK(asciiAttDecode(FrontEndEncoding::Yaesu, 3, "03", value) && value == 3);
  CHECK(!asciiAttDecode(FrontEndEncoding::Yaesu, 3, "04;", value));
  CHECK(!asciiAttDecode(FrontEndEncoding::Yaesu, 3, "0;", value));
}

TEST(kenwood_pa_ra) {
  CHECK_EQ(asciiPreampReadCommand(FrontEndEncoding::Kenwood), "PA;");
  CHECK_EQ(asciiAttReadCommand(FrontEndEncoding::Kenwood), "RA;");
  char cmd[8];
  CHECK(asciiPreampEncode(FrontEndEncoding::Kenwood, 1, 1, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "PA1;");
  CHECK(asciiAttEncode(FrontEndEncoding::Kenwood, 1, 1, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "RA01;");
  CHECK(asciiAttEncode(FrontEndEncoding::Kenwood, 1, 0, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "RA00;");
  uint8_t value = 9;
  // KX2: PAn, RAnn. TS-480: PAn0, RAnn00. TS-2000: PA and RA with the sub receiver's value second.
  CHECK(asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "1;", value) && value == 1);
  CHECK(asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "10;", value) && value == 1);
  CHECK(asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "00;", value) && value == 0);
  CHECK(asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "01;", value) && value == 0);
  CHECK(asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "11;", value) && value == 1);
  CHECK(!asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "20;", value));
  CHECK(!asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "100;", value));
  CHECK(!asciiPreampDecode(FrontEndEncoding::Kenwood, 1, "2;", value));
  CHECK(asciiAttDecode(FrontEndEncoding::Kenwood, 1, "01;", value) && value == 1);
  CHECK(asciiAttDecode(FrontEndEncoding::Kenwood, 1, "0100;", value) && value == 1);
  CHECK(asciiAttDecode(FrontEndEncoding::Kenwood, 1, "0000", value) && value == 0);
  CHECK(asciiAttDecode(FrontEndEncoding::Kenwood, 1, "0001;", value) && value == 0);
  CHECK(asciiAttDecode(FrontEndEncoding::Kenwood, 1, "0101;", value) && value == 1);
  CHECK(!asciiAttDecode(FrontEndEncoding::Kenwood, 1, "0200;", value));
  CHECK(!asciiAttDecode(FrontEndEncoding::Kenwood, 1, "010;", value));
  CHECK(!asciiAttDecode(FrontEndEncoding::Kenwood, 1, "1;", value));
  CHECK(!asciiAttDecode(FrontEndEncoding::None, 1, "01;", value));
  CHECK(asciiPreampReadCommand(FrontEndEncoding::None) == nullptr);
}

TEST(att_steps_cycle_through_off) {
  const uint8_t three[] = {6, 12, 18};
  CHECK_EQ(attNextStep(three, 3, false, 0), 1);
  CHECK_EQ(attNextStep(three, 3, true, 6), 2);
  CHECK_EQ(attNextStep(three, 3, true, 18), 0);
  // An IC-7760 set to 9 dB on its own panel goes to 12 dB, and 21 dB to off.
  CHECK_EQ(attNextStep(three, 3, true, 9), 2);
  CHECK_EQ(attNextStep(three, 3, true, 21), 0);
  // One step whose dB is not known.
  const uint8_t one[] = {0};
  CHECK_EQ(attNextStep(one, 1, false, 0), 1);
  CHECK_EQ(attNextStep(one, 1, true, 0), 0);
  CHECK_EQ(attNextStep(three, 0, false, 0), 0);
  CHECK_EQ(attStepOfDb(three, 3, 12), 2);
  CHECK_EQ(attStepOfDb(three, 3, 9), 0);
}

// ---- RF power ----

TEST(ascii_pc_in_watts) {
  char cmd[8];
  CHECK(asciiRfPowerEncode(5, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "PC005;");
  CHECK(asciiRfPowerEncode(100, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "PC100;");
  CHECK(!asciiRfPowerEncode(1000, cmd, sizeof(cmd)));
  uint16_t tenths = 0;
  CHECK(asciiRfPowerDecode("050;", tenths) && tenths == 500);
  CHECK(asciiRfPowerDecode("100", tenths) && tenths == 1000);
  // Elecraft K22: PCnnnx, x 0 for tenths, 1 for watts.
  CHECK(asciiRfPowerDecode("0050;", tenths) && tenths == 5);
  CHECK(asciiRfPowerDecode("0101;", tenths) && tenths == 100);
  CHECK(!asciiRfPowerDecode("0102;", tenths));
  CHECK(!asciiRfPowerDecode("05;", tenths));
  CHECK(!asciiRfPowerDecode("05A;", tenths));
}

// ---- Break-in and keyer ----

TEST(civ_break_in_off_semi_full) {
  BreakInMode mode = BreakInMode::On;
  CHECK(civBreakInDecode(0x00, mode) && mode == BreakInMode::Off);
  CHECK(civBreakInDecode(0x01, mode) && mode == BreakInMode::Semi);
  CHECK(civBreakInDecode(0x02, mode) && mode == BreakInMode::Full);
  CHECK(!civBreakInDecode(0x03, mode));
  uint8_t raw = 9;
  CHECK(civBreakInEncode(BreakInMode::Full, raw) && raw == 0x02);
  CHECK(civBreakInEncode(BreakInMode::Off, raw) && raw == 0x00);
  CHECK(!civBreakInEncode(BreakInMode::On, raw));
}

// BI, KR and BC0 answer one digit after their letters.
TEST(yaesu_bi_kr_digit) {
  bool on = false;
  CHECK(asciiOnOffDigitDecode("1;", on) && on);
  CHECK(asciiOnOffDigitDecode("0", on) && !on);
  CHECK(!asciiOnOffDigitDecode("2;", on));
  CHECK(!asciiOnOffDigitDecode("10;", on));
  CHECK(!asciiOnOffDigitDecode(";", on));
}

// ---- CW levels ----

TEST(civ_cw_pitch_is_linear_300_to_900) {
  CHECK_EQ(civCwPitchRawToHz(0), 300);
  CHECK_EQ(civCwPitchRawToHz(128), 600);
  CHECK_EQ(civCwPitchRawToHz(255), 900);
  CHECK_EQ(civCwPitchHzToRaw(300), 0);
  CHECK_EQ(civCwPitchHzToRaw(600), 128);
  CHECK_EQ(civCwPitchHzToRaw(900), 255);
  CHECK_EQ(civCwPitchHzToRaw(1000), 255);
  // Every 5 Hz step reads back as itself.
  for (uint16_t hz = 300; hz <= 900; hz += 5) CHECK_EQ(civCwPitchRawToHz(civCwPitchHzToRaw(hz)), hz);
}

TEST(civ_cw_speed_is_linear_6_to_48) {
  CHECK_EQ(civCwSpeedRawToWpm(0), 6);
  CHECK_EQ(civCwSpeedRawToWpm(255), 48);
  CHECK_EQ(civCwSpeedRawToWpm(300), 48);
  CHECK_EQ(civCwSpeedWpmToRaw(6), 0);
  CHECK_EQ(civCwSpeedWpmToRaw(20), 85);
  CHECK_EQ(civCwSpeedWpmToRaw(48), 255);
  CHECK_EQ(civCwSpeedWpmToRaw(5), 0);
  CHECK_EQ(civCwSpeedWpmToRaw(60), 255);
  for (uint16_t wpm = 6; wpm <= 48; ++wpm) CHECK_EQ(civCwSpeedRawToWpm(civCwSpeedWpmToRaw(wpm)), wpm);
}

// The raw value where each speed starts, 6..48 WPM: Hamlib's cw_lookup (icom.c).
TEST(civ_cw_speed_matches_hamlib) {
  const uint16_t kStart[] = {0,   7,   12,  19,  25,  31,  37,  43,  49,  55,  61,  67,  73,  79,  84,
                             91,  97,  103, 108, 114, 121, 128, 134, 140, 144, 151, 156, 164, 169, 175,
                             182, 188, 192, 199, 203, 211, 215, 224, 229, 234, 239, 244, 250};
  constexpr size_t kCount = sizeof(kStart) / sizeof(kStart[0]);
  CHECK_EQ(kCount, 43u);
  for (size_t i = 0; i < kCount; ++i) {
    const uint16_t wpm = (uint16_t)(6 + i);
    CHECK_EQ(civCwSpeedRawToWpm(kStart[i]), wpm);
    // What HamTRC sends lies within the speed's own range.
    const uint16_t raw = civCwSpeedWpmToRaw(wpm);
    CHECK(raw >= kStart[i]);
    if (i + 1 < kCount) CHECK(raw < kStart[i + 1]);
  }
}

TEST(yaesu_kp_pitch) {
  uint16_t hz = 0;
  CHECK(yaesuKpDecode("00;", hz) && hz == 300);
  CHECK(yaesuKpDecode("40", hz) && hz == 700);
  CHECK(yaesuKpDecode("75;", hz) && hz == 1050);
  CHECK(!yaesuKpDecode("76;", hz));
  CHECK(!yaesuKpDecode("7;", hz));
  char cmd[8];
  CHECK(yaesuKpEncode(700, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "KP40;");
  CHECK(yaesuKpEncode(1050, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "KP75;");
}

// IC-7760 16 32: 00 off, 01 wide, 02 mid, 03 narrow.
TEST(civ_apf_width) {
  ApfWidth w = ApfWidth::Mid;
  CHECK(civApfWidthDecode(0x00, w) && w == ApfWidth::Off);
  CHECK(civApfWidthDecode(0x01, w) && w == ApfWidth::Wide);
  CHECK(civApfWidthDecode(0x02, w) && w == ApfWidth::Mid);
  CHECK(civApfWidthDecode(0x03, w) && w == ApfWidth::Narrow);
  CHECK(!civApfWidthDecode(0x04, w));
}

// Icom 14 0F: 0..255 = 2.0..13.0 dots; every tenth reads back as itself.
TEST(civ_break_in_delay) {
  CHECK_EQ(civBreakInDelayRawToTenths(0), 20);
  CHECK_EQ(civBreakInDelayRawToTenths(255), 130);
  CHECK_EQ(civBreakInDelayRawToTenths(999), 130);
  CHECK_EQ(civBreakInDelayTenthsToRaw(20), 0);
  CHECK_EQ(civBreakInDelayTenthsToRaw(130), 255);
  CHECK_EQ(civBreakInDelayTenthsToRaw(0), 0);
  CHECK_EQ(civBreakInDelayTenthsToRaw(200), 255);
  for (uint16_t t = kCivBreakInDelayMinTenths; t <= kCivBreakInDelayMaxTenths; ++t) {
    CHECK_EQ(civBreakInDelayRawToTenths(civBreakInDelayTenthsToRaw(t)), t);
  }
}

// TS-480 menu 34: 00..12 = 400..1000 Hz; one or two digits read, the set as the radio answered.
TEST(ts480_cw_pitch_menu) {
  uint16_t hz = 0;
  uint8_t digits = 0;
  CHECK(ts480CwPitchDecode("00;", hz, digits) && hz == 400 && digits == 2);
  CHECK(ts480CwPitchDecode("12;", hz, digits) && hz == 1000 && digits == 2);
  CHECK(ts480CwPitchDecode("4;", hz, digits) && hz == 600 && digits == 1);
  CHECK(ts480CwPitchDecode("4", hz, digits) && hz == 600 && digits == 1);
  CHECK(!ts480CwPitchDecode("13;", hz, digits));
  CHECK(!ts480CwPitchDecode("123;", hz, digits));
  CHECK(!ts480CwPitchDecode(";", hz, digits));
  char cmd[16];
  CHECK(ts480CwPitchEncode(600, 2, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "EX034000004;");
  CHECK(ts480CwPitchEncode(600, 1, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "EX03400004;");
  // One digit does not hold 10..12: two are sent.
  CHECK(ts480CwPitchEncode(1000, 1, cmd, sizeof(cmd)));
  CHECK_EQ(cmd, "EX034000012;");
  CHECK(!ts480CwPitchEncode(625, 2, cmd, sizeof(cmd)));
  CHECK(!ts480CwPitchEncode(350, 2, cmd, sizeof(cmd)));
  CHECK(!ts480CwPitchEncode(1050, 2, cmd, sizeof(cmd)));
  CHECK(!ts480CwPitchEncode(600, 2, cmd, 12));  // no room for the ';' and the end
}

TEST(ascii_digits) {
  uint16_t v = 0;
  CHECK(asciiDigitsDecode("020;", 3, v) && v == 20);
  CHECK(asciiDigitsDecode("0250", 4, v) && v == 250);
  CHECK(!asciiDigitsDecode("20;", 3, v));
  CHECK(!asciiDigitsDecode("0200;", 3, v));
}

// ---- ALC ----

TEST(yaesu_rm_meter_and_percent) {
  uint16_t raw = 0;
  CHECK(yaesuMeterDecode("128;", raw) && raw == 128);
  // FTDX10 RM4nnn000, FTDX101 RM4nnnmmm.
  CHECK(yaesuMeterDecode("200000;", raw) && raw == 200);
  CHECK(yaesuMeterDecode("064255", raw) && raw == 64);
  CHECK(!yaesuMeterDecode("300;", raw));
  CHECK(!yaesuMeterDecode("12;", raw));
  CHECK_EQ(meterPercent(60, 120), 50);
  CHECK_EQ(meterPercent(120, 120), 100);
  CHECK_EQ(meterPercent(200, 120), 100);
  CHECK_EQ(meterPercent(255, 255), 100);
  CHECK_EQ(meterPercent(0, 255), 0);
  CHECK_EQ(meterPercent(10, 0), 0);
  // PO and SWR on the FTDX10: RM5nnn000 and RM6nnn000, as the ALC meter.
  CHECK(yaesuMeterDecode("128000;", raw) && raw == 128);
  CHECK(yaesuMeterDecode("000000;", raw) && raw == 0);
  CHECK(yaesuMeterDecode("255000", raw) && raw == 255);
}

// ---- RX/TX and read-only modes on the Yaesu newcat radios ----

// TX; answers TX0 receive, TX1 CAT TX on, TX2 radio TX on (the FTDX10 CAT manual).
TEST(yaesu_tx_state) {
  bool tx = true;
  CHECK(yaesuTxStateDecode("0;", tx) && !tx);
  CHECK(yaesuTxStateDecode("1;", tx) && tx);
  tx = false;
  CHECK(yaesuTxStateDecode("2", tx) && tx);
  CHECK(!yaesuTxStateDecode("3;", tx));
  CHECK(!yaesuTxStateDecode("01;", tx));
  CHECK(!yaesuTxStateDecode(";", tx));
  CHECK(!yaesuTxStateDecode("", tx));
}

// MD0 codes HamTRC reads but never sets (the FTDX10 CAT manual's mode table).
TEST(yaesu_newcat_read_only_modes) {
  uint8_t mode = 0xFF;
  CHECK(yaesuNewcatReadOnlyMode("B", mode) && mode == 0x05);  // FM-N as FM
  CHECK(yaesuNewcatReadOnlyMode("D", mode) && mode == 0x02);  // AM-N as AM
  CHECK(yaesuNewcatReadOnlyMode("C", mode) && mode == 0x11);  // DATA-U as DIGI
  CHECK(yaesuNewcatReadOnlyMode("A", mode) && mode == 0x11);  // DATA-FM
  CHECK(yaesuNewcatReadOnlyMode("E", mode) && mode == 0x11);  // PSK
  CHECK(yaesuNewcatReadOnlyMode("F", mode) && mode == 0x11);  // DATA-FM-N
  CHECK(yaesuNewcatReadOnlyMode("c", mode) && mode == 0x11);
  CHECK(!yaesuNewcatReadOnlyMode("2", mode));  // USB is in the mode table
  CHECK(!yaesuNewcatReadOnlyMode("G", mode));
  CHECK(!yaesuNewcatReadOnlyMode("CC", mode));
  CHECK(!yaesuNewcatReadOnlyMode("", mode));
}

// ---- Tone ----

TEST(civ_tone_is_three_bcd_bytes) {
  uint8_t bcd[3] = {};
  civToneEncode(885, bcd);
  CHECK_EQ(bcd[0], 0x00);
  CHECK_EQ(bcd[1], 0x08);
  CHECK_EQ(bcd[2], 0x85);
  civToneEncode(2541, bcd);
  CHECK_EQ(bcd[1], 0x25);
  CHECK_EQ(bcd[2], 0x41);
  uint16_t tenths = 0;
  const uint8_t tone[3] = {0x00, 0x16, 0x22};
  CHECK(civToneDecode(tone, tenths) && tenths == 1622);
  const uint8_t bad[3] = {0x00, 0x1A, 0x22};
  CHECK(!civToneDecode(bad, tenths));
  // A first byte other than 00 would not fit the tenths.
  const uint8_t tooHigh[3] = {0x01, 0x23, 0x45};
  CHECK(!civToneDecode(tooHigh, tenths));
}

// ---- RF/SQL knob ----

TEST(rf_sql_knob_codes_per_maker) {
  RfSqlKnob knob = RfSqlKnob::RfGain;
  uint8_t code = 9;
  CHECK_EQ(rfSqlKnobCount(true), 3);
  CHECK(rfSqlKnobAt(true, 0, knob) && knob == RfSqlKnob::Auto);
  CHECK(rfSqlKnobAt(true, 1, knob) && knob == RfSqlKnob::Squelch);
  CHECK(rfSqlKnobAt(true, 2, knob) && knob == RfSqlKnob::Both);
  CHECK(!rfSqlKnobAt(true, 3, knob));
  CHECK_EQ(rfSqlKnobCount(false), 2);
  CHECK(rfSqlKnobAt(false, 0, knob) && knob == RfSqlKnob::RfGain);
  CHECK(rfSqlKnobAt(false, 1, knob) && knob == RfSqlKnob::Squelch);
  CHECK(!rfSqlKnobAt(false, 2, knob));
  CHECK(rfSqlKnobCode(true, RfSqlKnob::Both, code) && code == 2);
  CHECK(rfSqlKnobCode(false, RfSqlKnob::Squelch, code) && code == 1);
  // An Icom has no RF gain alone, a Yaesu no Auto.
  CHECK(!rfSqlKnobCode(true, RfSqlKnob::RfGain, code));
  CHECK(!rfSqlKnobCode(false, RfSqlKnob::Auto, code));
}

// ---- ASCII lock ----

TEST(lock_decodes_with_the_profile_off_digits) {
  bool on = false;
  CHECK(asciiLockDecode("1;", "0", on) && on);
  CHECK(asciiLockDecode("0;", "0", on) && !on);
  // FTDX101: LK7 locks main and sub; 0 and 4 are unlocked.
  CHECK(asciiLockDecode("7;", "04", on) && on);
  CHECK(asciiLockDecode("4;", "04", on) && !on);
  CHECK(asciiLockDecode("0;", "04", on) && !on);
  // The Kenwoods answer two digits for two locks.
  CHECK(asciiLockDecode("00;", "0", on) && !on);
  CHECK(asciiLockDecode("10;", "0", on) && on);
  CHECK(asciiLockDecode("01;", "0", on) && on);
  CHECK(asciiLockDecode("20", "0", on) && on);
  CHECK(!asciiLockDecode(nullptr, "0", on));
  CHECK(!asciiLockDecode("", "0", on));
  CHECK(!asciiLockDecode(";", "0", on));
  CHECK(!asciiLockDecode("1x;", "0", on));
}

// Kenwood TN and CN. TS-2000: the 38 EIA tones, 01 = 67.0 ... 08 = 88.5 ... 38 = 250.3 Hz (Hamlib
// ts2000_ctcss_list), no 69.3 or 254.1. TS-480: 42 tones from 00, 01 = 69.3, 08 = 88.5, 33 = 206.5,
// 41 = 254.1 (its instruction manual; Hamlib kenwood42_ctcss_list). The 1750 Hz burst is no CTCSS tone.
TEST(kenwood_ctcss_tones) {
  constexpr KenwoodToneTable ts2000 = KenwoodToneTable::Ts2000;
  constexpr KenwoodToneTable ts480 = KenwoodToneTable::Ts480;
  uint8_t number = 0;
  CHECK(kenwoodCtcssToneNumber(ts2000, 670, number) && number == 1);
  CHECK(kenwoodCtcssToneNumber(ts2000, 719, number) && number == 2);
  CHECK(kenwoodCtcssToneNumber(ts2000, 885, number) && number == 8);
  CHECK(kenwoodCtcssToneNumber(ts2000, 1000, number) && number == 12);
  CHECK(kenwoodCtcssToneNumber(ts2000, 2418, number) && number == 37);
  CHECK(kenwoodCtcssToneNumber(ts2000, 2503, number) && number == 38);
  CHECK(!kenwoodCtcssToneNumber(ts2000, 693, number));
  CHECK(!kenwoodCtcssToneNumber(ts2000, 2541, number));
  CHECK(!kenwoodCtcssToneNumber(ts2000, 17500, number));
  CHECK(kenwoodCtcssToneNumber(ts480, 670, number) && number == 0);
  CHECK(kenwoodCtcssToneNumber(ts480, 693, number) && number == 1);
  CHECK(kenwoodCtcssToneNumber(ts480, 885, number) && number == 8);
  CHECK(kenwoodCtcssToneNumber(ts480, 2065, number) && number == 33);
  CHECK(kenwoodCtcssToneNumber(ts480, 2291, number) && number == 37);
  CHECK(kenwoodCtcssToneNumber(ts480, 2541, number) && number == 41);
  CHECK(!kenwoodCtcssToneNumber(ts480, 1598, number));  // in Yaesu's 50, not the TS-480's 42
  CHECK(!kenwoodCtcssToneNumber(KenwoodToneTable::None, 885, number));
  uint16_t tenths = 0;
  CHECK(kenwoodCtcssToneAt(ts2000, 8, tenths) && tenths == 885);
  CHECK(kenwoodCtcssToneAt(ts2000, 38, tenths) && tenths == 2503);
  CHECK(!kenwoodCtcssToneAt(ts2000, 0, tenths));
  CHECK(!kenwoodCtcssToneAt(ts2000, 39, tenths));
  CHECK(kenwoodCtcssToneAt(ts480, 0, tenths) && tenths == 670);
  CHECK(kenwoodCtcssToneAt(ts480, 40, tenths) && tenths == 2503);
  CHECK(kenwoodCtcssToneAt(ts480, 41, tenths) && tenths == 2541);
  CHECK(!kenwoodCtcssToneAt(ts480, 42, tenths));  // TN 42 is 1750 Hz
  CHECK(!kenwoodCtcssToneAt(KenwoodToneTable::None, 1, tenths));
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 670, 1), 719);  // skips 69.3
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 693, 1), 719);  // from a tone it lacks
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 719, -1), 670);
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 670, -1), 670);  // kept at the ends
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 2503, 1), 2503);
  CHECK_EQ(kenwoodCtcssToneStep(ts2000, 1000, 0), 1000);
  CHECK_EQ(kenwoodCtcssToneStep(ts480, 670, 1), 693);
  CHECK_EQ(kenwoodCtcssToneStep(ts480, 1567, 1), 1622);  // skips 159.8
  CHECK_EQ(kenwoodCtcssToneStep(ts480, 2503, 1), 2541);
  CHECK_EQ(kenwoodCtcssToneStep(KenwoodToneTable::None, 885, 1), 885);
}

TEST(yaesu_clarifier) {
  YaesuClarifier clar;
  CHECK(yaesuClarifierDecode("IF001014074000+012010200000;", clar) && clar.hz == 120 && clar.rxOn);
  CHECK(yaesuClarifierDecode("IF001014074000-999001200000;", clar) && clar.hz == -9990 && !clar.rxOn);
  CHECK(yaesuClarifierDecode("IF001014074000+000000200000", clar) && clar.hz == 0 && !clar.rxOn);
  clar.hz = 5;
  CHECK(!yaesuClarifierDecode("IF001014074000 012010200000;", clar));
  CHECK(!yaesuClarifierDecode("IF001014074000+01A010200000;", clar));
  CHECK(!yaesuClarifierDecode("IF001014074000+012050200000;", clar));
  CHECK(!yaesuClarifierDecode("IF00101407400+012010200000;", clar));
  CHECK(!yaesuClarifierDecode("FA014074000;", clar));
  CHECK_EQ(clar.hz, 5);
}

TEST(elecraft_rit_offset) {
  int16_t hz = 0;
  CHECK(elecraftRitOffsetDecode("+0120;", hz) && hz == 120);
  CHECK(elecraftRitOffsetDecode(" 0120;", hz) && hz == 120);
  CHECK(elecraftRitOffsetDecode("-9990", hz) && hz == -9990);
  CHECK(!elecraftRitOffsetDecode("0120;", hz));
  CHECK(!elecraftRitOffsetDecode("+012;", hz));
  CHECK(!elecraftRitOffsetDecode("+01200;", hz));
}

TEST(yaesu_processor_digit) {
  bool on = false;
  CHECK(yaesuProcDecode(true, '2', on) && on);
  CHECK(yaesuProcDecode(true, '1', on) && !on);
  CHECK(!yaesuProcDecode(true, '0', on));
  CHECK(yaesuProcDecode(false, '1', on) && on);
  CHECK(yaesuProcDecode(false, '0', on) && !on);
  CHECK(yaesuProcDecode(false, '2', on) && on);
  CHECK(!yaesuProcDecode(false, ';', on));
}
