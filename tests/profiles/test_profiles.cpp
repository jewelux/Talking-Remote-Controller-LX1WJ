// Tests for the built-in radio profile table (firmware/radio_profile_table.cpp).
#include "radio_profile_table.h"
#include "test_runner.h"

namespace {

const RadioProfile& slot(uint8_t number) {
  static const RadioProfile kMissing{};
  const RadioProfile* p = profileForSlot(number);
  CHECK(p != nullptr);
  return p ? *p : kMissing;
}

}  // namespace

// ---- The table as a whole ----

TEST(slots_are_unique_and_ascending) {
  for (size_t i = 1; i < profileCount(); ++i) {
    CHECK(profileAt(i).slot > profileAt(i - 1).slot);
  }
  CHECK(profileAt(0).slot > 0);
}

TEST(every_radio_offers_its_default_baud) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    CHECK(p.link.bauds.count > 0);
    CHECK(p.link.bauds.contains(p.link.baud));
  }
}

TEST(every_radio_has_a_name_and_voice_digits) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    CHECK(p.name[0] != '\0');
    CHECK(p.voiceDigits[0] != '\0');
    for (const char* c = p.voiceDigits; *c; ++c) CHECK(*c >= '0' && *c <= '9');
  }
}

TEST(civ_radios_have_an_address) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.protocol == PROTO_CIV) CHECK(p.link.civAddr != 0);
  }
}

TEST(ascii_radios_have_freq_and_mode_commands) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (!isAsciiProtocol(p.protocol)) continue;
    CHECK(p.commands->freqGet[0] != '\0');
    CHECK(p.commands->freqSetFormat[0] != '\0');
    CHECK(p.commands->modeGet[0] != '\0');
    CHECK(p.commands->modeSetFormat[0] != '\0');
  }
}

// A mode set over ASCII CAT is read back to check it, so each code has to name one mode only.
TEST(ascii_mode_codes_are_distinct) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (!isAsciiProtocol(p.protocol)) continue;
    const char* codes[] = {p.modes->lsb, p.modes->usb,  p.modes->am,   p.modes->cw,  p.modes->rtty, p.modes->fm,
                           p.modes->cwr, p.modes->rttyR, p.modes->digi, p.modes->pkt, p.modes->wfm};
    for (size_t a = 0; a < sizeof(codes) / sizeof(codes[0]); ++a) {
      for (size_t b = a + 1; b < sizeof(codes) / sizeof(codes[0]); ++b) {
        if (codes[a][0] && codes[b][0]) CHECK(strcmp(codes[a], codes[b]) != 0);
      }
    }
  }
}

TEST(non_civ_radios_have_mode_codes) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.protocol == PROTO_CIV) continue;
    CHECK(p.modes->lsb[0] != '\0');
    CHECK(p.modes->usb[0] != '\0');
  }
}

TEST(ft8x7_radios_have_an_ft8x7_model_and_its_bauds) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.protocol != PROTO_YAESU_FT8X7) continue;
    CHECK(p.model == RadioModel::Ft817 || p.model == RadioModel::Ft818 || p.model == RadioModel::Ft857);
    CHECK_EQ(p.link.bauds.count, 3);
    CHECK(p.link.bauds.contains(4800) && p.link.bauds.contains(9600) && p.link.bauds.contains(38400));
    CHECK(!p.link.bauds.contains(19200));
  }
}

// ---- Lookup ----

// Each Icom gets the CI-V commands its own sources confirm (protocol_ops_civ.cpp checks them).
TEST(icom_caps_per_model) {
  const RadioProfile& ic7300 = slot(1);
  CHECK(ic7300.caps.getDialLock && ic7300.caps.getFilterShape && ic7300.caps.getNotchWidth);
  CHECK(ic7300.caps.getTransceive && ic7300.caps.getBandStack && ic7300.caps.getTuner);

  const RadioProfile& ic705 = slot(17);
  CHECK_EQ(ic705.rfPowerMaxWatts, 10);
  CHECK(ic705.caps.getRfPower && ic705.caps.getNrLevel && ic705.caps.getDialLock);
  CHECK(ic705.caps.getVfo && ic705.caps.getSplit && ic705.caps.getRit && ic705.caps.getRxTx);
  CHECK(ic705.caps.getTuner && ic705.caps.getTransceive && ic705.caps.getBandStack);
  CHECK(ic705.caps.getFilterShape && ic705.caps.getNotchWidth);

  const RadioProfile& ic7760 = slot(18);
  CHECK(ic7760.caps.getTuner && ic7760.caps.getDialLock && ic7760.caps.getBandStack);
  CHECK(ic7760.caps.getFilterShape && ic7760.caps.getNotchWidth);
  CHECK(!ic7760.caps.getTransceive && !ic7760.caps.setTransceive);

  // The IC-7100's CI-V table has no 21, 25, 26 or 1C 03.
  const RadioProfile& ic7100 = slot(25);
  CHECK(ic7100.caps.getSmeter && ic7100.caps.getPower && ic7100.caps.getSwr && ic7100.caps.getRxTx);
  CHECK(ic7100.caps.getSplit && ic7100.caps.getDialLock && ic7100.caps.getTuner && ic7100.caps.getRptShift);
  CHECK(ic7100.caps.getFilterShape && ic7100.caps.getNotchWidth && ic7100.caps.getTransceive);
  CHECK(!ic7100.caps.getRit && !ic7100.caps.setRit && !ic7100.caps.getTxFreq);
  CHECK(!ic7100.caps.getVfo && !ic7100.caps.setVfo && !ic7100.caps.getVfoMode && !ic7100.caps.setVfoMode);
  CHECK(!ic7100.caps.getBandStack);

  // The IC-7110's guide has 21, 25, 26 and 1C 03, and the IC-705's band codes; its 07 B0 swaps main and
  // sub, not VFO A and B.
  const RadioProfile& ic7110 = slot(27);
  CHECK(ic7110.caps.getRit && ic7110.caps.setRit && ic7110.caps.getTxFreq);
  CHECK(ic7110.caps.getVfo && ic7110.caps.setVfo && ic7110.caps.getVfoMode && ic7110.caps.setVfoMode);
  CHECK(ic7110.caps.getRptShift && ic7110.caps.getTuner && ic7110.caps.getTransceive);
  CHECK(ic7110.caps.getBandStack && ic7110.settings.band == RadioBandEncoding::CivStackVhf);
  CHECK(ic7110.caps.copyVfo && !ic7110.caps.swapVfo);
  CHECK(ic7300.settings.band == RadioBandEncoding::CivStackHf && ic7760.settings.band == RadioBandEncoding::CivStackHf);
  CHECK(ic705.settings.band == RadioBandEncoding::CivStackVhf);
  CHECK(ic705.caps.copyVfo && ic705.caps.swapVfo && ic7760.caps.copyVfo && ic7760.caps.swapVfo);
  CHECK(!ic7100.caps.copyVfo && !ic7100.caps.swapVfo);

  const uint8_t ic706[] = {2, 4};
  for (uint8_t s : ic706) {
    CHECK(slot(s).caps.getSmeter);
    CHECK(!slot(s).caps.getPower && !slot(s).caps.getSwr && !slot(s).caps.getDialLock);
  }
}

// Only the radios whose manuals give the command.
TEST(panel_lock_and_rf_sql_knob_per_radio) {
  for (uint8_t i = 1; i <= 27; ++i) {
    const RadioProfile* p = profileForSlot(i);
    if (!p) continue;
    const bool panel = i == 1 || i == 3 || i == 17 || i == 18 || i == 19 || i == 25 || i == 27;
    const bool knob = i == 1 || i == 3 || i == 18 || i == 25 || i == 27 || i == 11 || i == 12 || i == 13 || i == 15;
    CHECK_EQ(p->caps.getPanelLock, panel);
    CHECK_EQ(p->caps.setPanelLock, panel);
    CHECK_EQ(p->caps.getRfSqlKnob, knob);
    CHECK_EQ(p->caps.setRfSqlKnob, knob);
  }
  CHECK_EQ(slot(11).commands->rfSqlKnobMenu, "EX030104");
  CHECK_EQ(slot(12).commands->rfSqlKnobMenu, "EX030107");
  CHECK_EQ(slot(13).commands->rfSqlKnobMenu, "EX030107");
  CHECK_EQ(slot(15).commands->rfSqlKnobMenu, "EX0505");
}

TEST(profile_for_slot_finds_used_slots_only) {
  CHECK_EQ(slot(1).name, "Icom IC-7300");
  CHECK_EQ(slot(11).name, "Yaesu FTDX-10");
  CHECK_EQ(slot(18).name, "Icom IC-7760");
  CHECK(profileForSlot(0) == nullptr);
  CHECK_EQ(slot(16).name, "Yaesu FT-847");
  CHECK_EQ(slot(19).name, "Kenwood TS-2000");
  CHECK(profileForSlot(20) == nullptr);
  CHECK_EQ(slot(25).name, "Icom IC-7100");
  CHECK(profileForSlot(24) == nullptr);
  CHECK(profileForSlot(26) == nullptr);
  CHECK_EQ(slot(27).name, "Icom IC-7110");
  CHECK(profileForSlot(28) == nullptr);
  CHECK(profileForSlot(255) == nullptr);
}

TEST(default_slot_is_used) {
  CHECK(profileForSlot(kDefaultProfileSlot) != nullptr);
}

// Slots 1-19 are all in use since the TS-2000 took 19; 20-24 and 26 are free, 25 is the IC-7100, 27 the IC-7110.
TEST(adjacent_slot_skips_free_slots) {
  CHECK_EQ(adjacentProfileSlot(15, 1), 16);
  CHECK_EQ(adjacentProfileSlot(16, 1), 17);
  CHECK_EQ(adjacentProfileSlot(17, -1), 16);
  CHECK_EQ(adjacentProfileSlot(18, 1), 19);
  CHECK_EQ(adjacentProfileSlot(19, -1), 18);
  CHECK_EQ(adjacentProfileSlot(19, 1), 25);
  CHECK_EQ(adjacentProfileSlot(25, -1), 19);
  CHECK_EQ(adjacentProfileSlot(25, 1), 27);
  CHECK_EQ(adjacentProfileSlot(27, -1), 25);
}

TEST(adjacent_slot_wraps_around) {
  CHECK_EQ(adjacentProfileSlot(27, 1), 1);
  CHECK_EQ(adjacentProfileSlot(1, -1), 27);
}

TEST(adjacent_slot_without_direction_stays) {
  CHECK_EQ(adjacentProfileSlot(7, 0), 7);
}

// ---- Radios whose profile carries something easy to lose ----

TEST(ic7300_and_ic7760_link) {
  CHECK(slot(1).link.port == RadioPort::CivJack);
  CHECK_EQ(slot(1).link.civAddr, 0x94);
  CHECK(slot(3).link.port == RadioPort::Rs232);
  CHECK_EQ(slot(18).link.civAddr, 0xB2);
  CHECK_EQ(slot(18).link.baud, 19200u);
  CHECK_EQ(slot(18).rfPowerMaxWatts, 200);
  CHECK(slot(18).model == RadioModel::Ic7760);
}

TEST(ic7100_link) {
  CHECK(slot(25).link.port == RadioPort::CivJack);
  CHECK_EQ(slot(25).link.civAddr, 0x88);
  CHECK_EQ(slot(25).link.baud, 9600u);
  CHECK_EQ(slot(25).rfPowerMaxWatts, 100);
  CHECK(slot(27).link.port == RadioPort::CivJack);
  CHECK_EQ(slot(27).link.civAddr, 0xBA);
  CHECK_EQ(slot(27).link.baud, 9600u);
}

// The model picks the CI-V menu addresses, e.g. the VOX delay.
TEST(icom_models) {
  CHECK(slot(1).model == RadioModel::Ic7300);
  CHECK(slot(3).model == RadioModel::Ic7300);
  CHECK(slot(17).model == RadioModel::Ic705);
  CHECK(slot(25).model == RadioModel::Ic7100);
  CHECK(slot(27).model == RadioModel::Ic7110);
  CHECK(slot(2).model == RadioModel::Generic);  // IC-706
  CHECK(slot(5).model == RadioModel::Generic);  // Xiegu G106
}

// PROC?, MICGAIN? and VOX? say "not available" where the cap is off, instead of waiting for a
// radio that has no such command.
TEST(transmit_setting_caps) {
  const uint8_t on[] = {1, 3, 17, 18, 25, 27, 8, 9, 10, 14, 11, 12, 13, 15, 7, 19};
  for (uint8_t s : on) {
    CHECK(slot(s).caps.getMicGain);
    CHECK(slot(s).caps.getVox);
  }
  const uint8_t proc[] = {1, 3, 17, 18, 25, 27, 9, 10, 11, 12, 13, 15, 7, 19};
  for (uint8_t s : proc) CHECK(slot(s).caps.getProc);
  const uint8_t off[] = {2, 4, 5, 16};
  for (uint8_t s : off) {
    CHECK(!slot(s).caps.getProc);
    CHECK(!slot(s).caps.getMicGain);
    CHECK(!slot(s).caps.getVox);
  }
  // The KX2: the mic gain 0..60, the compression 0..40 without a switch, and VOX read only, without its gain
  // and delay.
  CHECK(slot(6).caps.setMicGain && slot(6).caps.getVox && !slot(6).caps.setVox && slot(6).caps.setProc);
  CHECK(!slot(6).settings.procSwitch && slot(1).settings.procSwitch);
  CHECK_EQ(slot(6).settings.procLevelMax, 40);
  CHECK_EQ(slot(1).settings.procLevelMax, 100);
  CHECK_EQ(slot(6).settings.micGainMax, 60);
  CHECK_EQ(slot(6).settings.voxGainMax, 0);
  CHECK(slot(6).settings.voxDelay == VoxDelayEncoding::None);
  CHECK_EQ(slot(1).settings.micGainMax, 100);
  CHECK(!slot(8).caps.getProc);   // FT-817
  CHECK(!slot(14).caps.getProc);  // FT-818
  // PR0: 1 off and 2 on on the FTDX10 and FTDX101, 0 off and 1 on on the FT-891.
  CHECK(slot(11).settings.procOneIsOff && slot(12).settings.procOneIsOff && slot(13).settings.procOneIsOff);
  CHECK(!slot(15).settings.procOneIsOff);
}

TEST(data_mode_roofing_and_antenna) {
  CHECK_EQ(slot(1).settings.dataModes, 1);
  CHECK_EQ(slot(17).settings.dataModes, 1);
  CHECK_EQ(slot(27).settings.dataModes, 1);
  CHECK_EQ(slot(18).settings.dataModes, 3);
  CHECK_EQ(slot(25).settings.dataModes, 0);
  CHECK_EQ(slot(11).settings.roofingHz[3], 500);
  CHECK_EQ(slot(11).settings.roofingHz[2], 0);
  CHECK_EQ(slot(12).settings.roofingHz[3], 600);
  CHECK_EQ(slot(13).settings.roofingHz[2], 1200);
  CHECK_EQ(slot(15).settings.roofingHz[0], 0);
  CHECK_EQ(slot(11).settings.antennas, 0);
  CHECK_EQ(slot(12).settings.antennas, 3);
}

// The VFO copy and swap, the clarifier and the band change of the ASCII radios.
TEST(ascii_vfo_rit_and_band) {
  const uint8_t yaesu[] = {11, 12, 13, 15};
  for (uint8_t s : yaesu) {
    const RadioProfile& p = slot(s);
    CHECK(p.caps.copyVfo && p.caps.swapVfo && p.caps.getRit && p.caps.setRit);
    CHECK_EQ(p.commands->vfoCopyCmd, "AB;");
    CHECK_EQ(p.commands->vfoSwapCmd, "SV;");
  }
  CHECK_EQ(slot(11).commands->ritOnCmd, "RT1;");
  CHECK_EQ(slot(15).commands->ritOnCmd, "CF010;");
  CHECK(slot(11).settings.band == RadioBandEncoding::YaesuFtdx10);
  CHECK(slot(12).settings.band == RadioBandEncoding::YaesuFtdx101);
  CHECK(slot(13).settings.band == RadioBandEncoding::YaesuFtdx101);
  CHECK(slot(15).settings.band == RadioBandEncoding::YaesuFt891);
  // The KX2 has no copy or swap here, and picks no VFO.
  const RadioProfile& kx2 = slot(6);
  CHECK(kx2.caps.getSplit && kx2.caps.getRit && kx2.caps.getDialLock && kx2.caps.getRxTx && kx2.caps.getTxFreq);
  CHECK(!kx2.caps.copyVfo && !kx2.caps.swapVfo && !kx2.caps.getVfo && !kx2.caps.setVfo);
  CHECK(kx2.settings.band == RadioBandEncoding::ElecraftKx2);
  CHECK(slot(7).settings.band == RadioBandEncoding::KenwoodHf);
  CHECK(slot(19).settings.band == RadioBandEncoding::KenwoodVhf);
  const uint8_t kenwood[] = {7, 19};
  for (uint8_t s : kenwood) {
    CHECK(slot(s).caps.copyVfo && !slot(s).caps.swapVfo);
    CHECK_EQ(slot(s).commands->vfoCopyCmd, "VV;");
  }
}

// The FT-891 cannot be told which VFO to use, nor say which one it uses.
TEST(yaesu_vfo_select) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.protocol != PROTO_YAESU_FTDX_ASCII) continue;
    const bool selects = p.settings.band != RadioBandEncoding::YaesuFt891;
    CHECK(p.caps.setVfo == selects);
    CHECK((p.commands->vfoGet[0] != 0) == selects);
    CHECK((p.commands->vfoACmd[0] != 0) == selects);
    CHECK((p.commands->vfoBCmd[0] != 0) == selects);
  }
}

// An ASCII radio's copy, swap and Yaesu clarifier caps come with their commands, and the Icom band
// stack with its codes.
TEST(every_vfo_and_band_cap_has_its_command) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.caps.getBandStack) CHECK(p.settings.band != RadioBandEncoding::None);
    if (!isAsciiProtocol(p.protocol)) continue;
    if (p.caps.copyVfo) CHECK(p.commands->vfoCopyCmd[0] != 0);
    if (p.caps.swapVfo) CHECK(p.commands->vfoSwapCmd[0] != 0);
    if (p.caps.setRit && p.protocol == PROTO_YAESU_FTDX_ASCII) {
      CHECK(p.commands->ritOnCmd[0] != 0 && p.commands->ritOffCmd[0] != 0);
    }
  }
}

// VD per radio: the step table on the FTDX10 and FTDX101, ms on the FT-891 and TS-480.
TEST(ascii_vox_delay_and_gain_encodings) {
  CHECK(slot(11).settings.voxDelay == VoxDelayEncoding::YaesuSteps);
  CHECK(slot(12).settings.voxDelay == VoxDelayEncoding::YaesuSteps);
  CHECK(slot(13).settings.voxDelay == VoxDelayEncoding::YaesuSteps);
  const SettingEncodings& ft891 = slot(15).settings;
  CHECK(ft891.voxDelay == VoxDelayEncoding::Ms4);
  CHECK_EQ(ft891.voxDelayMinMs, 30);
  CHECK_EQ(ft891.voxDelayMaxMs, 3000);
  CHECK_EQ(ft891.voxDelayStepMs, 10);
  CHECK_EQ(ft891.voxGainMax, 100);
  const SettingEncodings& ts480 = slot(7).settings;
  CHECK(ts480.voxDelay == VoxDelayEncoding::Ms4);
  CHECK_EQ(ts480.voxDelayMinMs, 0);
  CHECK_EQ(ts480.voxDelayMaxMs, 3000);
  CHECK_EQ(ts480.voxDelayStepMs, 150);
  CHECK_EQ(ts480.voxGainMax, 9);
}

// A VD the ops can encode: a range, and a step for the ms encoding.
TEST(every_vox_delay_encoding_is_complete) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const SettingEncodings& s = profileAt(i).settings;
    if (s.voxDelay == VoxDelayEncoding::None) continue;
    CHECK(isAsciiProtocol(profileAt(i).protocol));
    CHECK(profileAt(i).caps.getVox);
    CHECK(s.voxDelayMaxMs > s.voxDelayMinMs);
    if (s.voxDelay == VoxDelayEncoding::Ms4) CHECK(s.voxDelayStepMs > 0);
  }
}

// AGC: Icom 16 12, the ASCII radios by their GT encoding, the FT-8x7 from its EEPROM (set only
// with EXPERIMENTAL on).
TEST(agc_caps_and_encodings) {
  const uint8_t settable[] = {1, 3, 17, 18, 25, 27, 6, 7, 11, 12, 13, 15, 19};
  for (uint8_t s : settable) CHECK(slot(s).caps.getAgc && slot(s).caps.setAgc);
  const uint8_t icom[] = {1, 3, 17, 18, 25, 27};
  for (uint8_t s : icom) CHECK(slot(s).settings.agc == AgcEncoding::None);
  const uint8_t yaesu[] = {11, 12, 13, 15};
  for (uint8_t s : yaesu) CHECK(slot(s).settings.agc == AgcEncoding::YaesuGt0);
  CHECK(slot(7).settings.agc == AgcEncoding::KenwoodGt);
  CHECK(slot(19).settings.agc == AgcEncoding::KenwoodGtTime);
  CHECK(slot(6).settings.agc == AgcEncoding::ElecraftGt);
  const uint8_t ft8x7[] = {8, 9, 10, 14};
  for (uint8_t s : ft8x7) CHECK(slot(s).caps.getAgc && !slot(s).caps.setAgc);
  const uint8_t none[] = {2, 4, 5, 16};
  for (uint8_t s : none) CHECK(!slot(s).caps.getAgc && !slot(s).caps.setAgc);
}

// An ASCII radio reads AGC only through its GT encoding, and only ASCII radios have one.
TEST(every_ascii_agc_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (isAsciiProtocol(p.protocol) && p.caps.getAgc) CHECK(p.settings.agc != AgcEncoding::None);
    if (p.settings.agc != AgcEncoding::None) CHECK(isAsciiProtocol(p.protocol));
  }
}

// Preamp and attenuator: the Icoms by 16 02 and 11, the ASCII radios by PA and RA, the FT-857/897
// ATT from its EEPROM, read only.
TEST(preamp_and_att_caps_and_encodings) {
  const uint8_t settable[] = {1, 3, 17, 18, 25, 27, 6, 7, 11, 12, 13, 15};
  for (uint8_t s : settable) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getPreamp && c.setPreamp && c.getAtt && c.setAtt);
    CHECK(slot(s).settings.preampLevels >= 1 && slot(s).settings.preampLevels <= 2);
    CHECK(slot(s).settings.attLevels >= 1 && slot(s).settings.attLevels <= 3);
  }
  const uint8_t icom7300[] = {1, 3, 17, 27};
  for (uint8_t s : icom7300) {
    CHECK_EQ(slot(s).settings.preampLevels, 2);
    CHECK_EQ(slot(s).settings.attLevels, 1);
    CHECK_EQ(slot(s).settings.attDb[0], 20);
  }
  CHECK_EQ(slot(18).settings.attLevels, 3);
  CHECK_EQ(slot(18).settings.attDb[2], 18);
  CHECK_EQ(slot(25).settings.preampLevels, 2);  // IC-7100: 11 12, its CI-V table
  CHECK_EQ(slot(25).settings.attLevels, 1);
  CHECK_EQ(slot(25).settings.attDb[0], 12);
  const uint8_t ftdx[] = {11, 12, 13};
  for (uint8_t s : ftdx) {
    CHECK(slot(s).settings.frontEnd == FrontEndEncoding::Yaesu);
    CHECK_EQ(slot(s).settings.preampLevels, 2);
    CHECK_EQ(slot(s).settings.attDb[0], 6);
  }
  CHECK(slot(15).settings.frontEnd == FrontEndEncoding::Yaesu);
  CHECK_EQ(slot(15).settings.attDb[0], 0);
  CHECK(slot(7).settings.frontEnd == FrontEndEncoding::Kenwood);
  CHECK(slot(6).settings.frontEnd == FrontEndEncoding::Kenwood);
  CHECK_EQ(slot(6).settings.attDb[0], 10);
  const uint8_t ft857[] = {9, 10};
  for (uint8_t s : ft857) CHECK(slot(s).caps.getAtt && !slot(s).caps.setAtt && !slot(s).caps.getPreamp);
  const uint8_t none[] = {2, 4, 5, 8, 14, 16};
  for (uint8_t s : none) CHECK(!slot(s).caps.getPreamp && !slot(s).caps.getAtt);
}

// The steps a profile gives are ascending, and an ASCII radio's caps come with its PA/RA encoding.
TEST(every_preamp_and_att_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const SettingEncodings& s = p.settings;
    CHECK(s.attLevels <= 3);
    for (uint8_t k = 1; k < s.attLevels; ++k) CHECK(s.attDb[k] > s.attDb[k - 1]);
    if (p.caps.getPreamp) CHECK(s.preampLevels > 0);
    if (p.caps.getAtt && p.protocol != PROTO_YAESU_FT8X7) CHECK(s.attLevels > 0);
    if (isAsciiProtocol(p.protocol) && (p.caps.getPreamp || p.caps.getAtt)) CHECK(s.frontEnd != FrontEndEncoding::None);
    if (s.frontEnd != FrontEndEncoding::None) CHECK(isAsciiProtocol(p.protocol));
  }
}

// RF power: Icom 14 0A, the ASCII radios' PC in watts; not on the FTDX101MP, whose manual and
// Hamlib disagree on the scale.
TEST(rf_power_caps_and_ranges) {
  const uint8_t settable[] = {1, 3, 17, 18, 6, 7, 11, 12, 15};
  for (uint8_t s : settable) CHECK(slot(s).caps.getRfPower && slot(s).caps.setRfPower);
  const uint8_t pc[] = {6, 7, 11, 12, 15};
  for (uint8_t s : pc) CHECK(slot(s).settings.rfPower == RfPowerEncoding::PcWatts);
  CHECK(!slot(13).caps.getRfPower && !slot(13).caps.setRfPower);
  CHECK_EQ(slot(6).rfPowerMaxWatts, 15);
  CHECK_EQ(slot(6).settings.rfPowerMinWatts, 0);
  const uint8_t five[] = {7, 11, 12, 15};
  for (uint8_t s : five) {
    CHECK_EQ(slot(s).settings.rfPowerMinWatts, 5);
    CHECK_EQ(slot(s).rfPowerMaxWatts, 100);
  }
  CHECK_EQ(slot(17).rfPowerMaxWatts, 10);
}

// An ASCII radio reads the RF power only through its PC encoding, and only ASCII radios have one.
TEST(every_ascii_rf_power_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (isAsciiProtocol(p.protocol) && p.caps.getRfPower) CHECK(p.settings.rfPower != RfPowerEncoding::None);
    if (p.settings.rfPower != RfPowerEncoding::None) CHECK(isAsciiProtocol(p.protocol));
    CHECK(p.settings.rfPowerMinWatts < p.rfPowerMaxWatts);
  }
}

// Break-in: Icom 16 47, Yaesu BI; keyer: Yaesu KR; the FT-8x7 from its EEPROM (set only with
// EXPERIMENTAL on).
TEST(break_in_and_keyer_caps) {
  const uint8_t icom[] = {1, 3, 17, 18};
  for (uint8_t s : icom) {
    CHECK(slot(s).caps.getBreakIn && slot(s).caps.setBreakIn);
    CHECK(!slot(s).caps.getKeyer);
  }
  const uint8_t yaesu[] = {11, 12, 13, 15};
  for (uint8_t s : yaesu) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getBreakIn && c.setBreakIn && c.getKeyer && c.setKeyer);
  }
  const uint8_t ft8x7[] = {8, 9, 10, 14};
  for (uint8_t s : ft8x7) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getBreakIn && !c.setBreakIn && c.getKeyer && !c.setKeyer);
  }
  const uint8_t none[] = {2, 4, 5, 6, 7, 16};
  for (uint8_t s : none) CHECK(!slot(s).caps.getBreakIn && !slot(s).caps.getKeyer);
}

// CW speed, pitch and delay where the sources agree.
TEST(cw_level_caps_and_ranges) {
  const uint8_t icom[] = {1, 3, 17, 18, 25, 27};
  for (uint8_t s : icom) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getCwSpeed && c.setCwSpeed && c.getCwPitch && c.setCwPitch && c.getCwDelay && c.setCwDelay);
  }
  const uint8_t all[] = {11, 15};
  for (uint8_t s : all) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getCwSpeed && c.setCwSpeed && c.getCwPitch && c.setCwPitch && c.getCwDelay && c.setCwDelay);
    CHECK(slot(s).settings.cwPitch == CwPitchEncoding::YaesuKp);
    CHECK_EQ(slot(s).settings.cwSpeedMinWpm, 4);
    CHECK_EQ(slot(s).settings.cwSpeedMaxWpm, 60);
  }
  CHECK(slot(11).settings.cwDelay == VoxDelayEncoding::YaesuSteps);
  CHECK(slot(15).settings.cwDelay == VoxDelayEncoding::Ms4);
  const uint8_t ftdx101[] = {12, 13};
  for (uint8_t s : ftdx101) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getCwSpeed && c.getCwPitch && c.getCwDelay && c.setCwDelay);
    // Its SD is in ms, its VD the FTDX10's steps.
    CHECK(slot(s).settings.cwDelay == VoxDelayEncoding::Ms4);
    CHECK_EQ(slot(s).settings.cwDelayMinMs, 30);
    CHECK_EQ(slot(s).settings.cwDelayMaxMs, 3000);
  }
  CHECK(slot(7).caps.getCwSpeed && slot(7).caps.getCwDelay && slot(7).caps.getCwPitch && slot(7).caps.setCwPitch);
  CHECK(slot(7).settings.cwPitch == CwPitchEncoding::Ts480Menu34);
  // The TS-2000's pitch menu is in Hamlib only.
  CHECK(!slot(19).caps.getCwPitch && !slot(19).caps.setCwPitch);
  CHECK(slot(19).settings.cwPitch == CwPitchEncoding::None);
  CHECK_EQ(slot(7).settings.cwDelayMaxMs, 1000);
  CHECK_EQ(slot(7).settings.cwDelayStepMs, 50);
  CHECK(slot(6).caps.getCwSpeed && !slot(6).caps.getCwPitch && !slot(6).caps.getCwDelay);
  CHECK_EQ(slot(6).settings.cwSpeedMaxWpm, 50);
  const uint8_t ft8x7[] = {8, 9, 10, 14};
  for (uint8_t s : ft8x7) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getCwSpeed && c.getCwPitch && c.getCwDelay && !c.setCwSpeed && !c.setCwPitch && !c.setCwDelay);
  }
}

// An ASCII radio's CW caps come with their encodings.
TEST(every_cw_level_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const SettingEncodings& s = p.settings;
    if (!isAsciiProtocol(p.protocol)) continue;
    if (p.caps.getCwSpeed) CHECK(s.cwSpeedMaxWpm > s.cwSpeedMinWpm);
    if (p.caps.getCwPitch) {
      CHECK((s.cwPitch == CwPitchEncoding::YaesuKp && p.protocol == PROTO_YAESU_FTDX_ASCII) ||
            (s.cwPitch == CwPitchEncoding::Ts480Menu34 && p.protocol == PROTO_KENWOOD_ASCII));
    }
    if (p.caps.getCwDelay) {
      CHECK(s.cwDelay != VoxDelayEncoding::None);
      CHECK(s.cwDelayMaxMs > s.cwDelayMinMs);
      if (s.cwDelay == VoxDelayEncoding::Ms4) CHECK(s.cwDelayStepMs > 0);
    }
  }
}

// ALC: Icom 15 13 and Yaesu RM4; the FT-8x7 reads its own TX meter, not through this cap.
TEST(alc_caps) {
  const uint8_t alc[] = {1, 3, 17, 18, 11, 12, 13, 15};
  for (uint8_t s : alc) CHECK(slot(s).caps.getAlc);
  const uint8_t none[] = {2, 4, 5, 6, 7, 8, 9, 10, 14, 16};
  for (uint8_t s : none) CHECK(!slot(s).caps.getAlc);
}

// Auto notch: Icom 16 41, Yaesu BC0, TS-480 BC, TS-2000 NT.
TEST(auto_notch_caps) {
  const uint8_t yes[] = {1, 3, 17, 18, 11, 12, 13, 15, 7, 19};
  for (uint8_t s : yes) CHECK(slot(s).caps.getAutoNotch && slot(s).caps.setAutoNotch);
  const uint8_t no[] = {2, 4, 5, 6, 8, 9, 10, 14, 16};
  for (uint8_t s : no) CHECK(!slot(s).caps.getAutoNotch);
}

TEST(auto_notch_commands) {
  struct {
    uint8_t slot;
    const char* get;
    const char* on;
    const char* on2;  // the TS-480's BC2 alone; on the TS-2000 BC2 is a manual notch
    const char* off;
    const char* prefix;
  } const kExpected[] = {
      {7, "BC;", "BC1;", "BC2;", "BC0;", "BC"},  {19, "NT;", "NT1;", "", "NT0;", "NT"},
      {11, "BC0;", "BC01;", "", "BC00;", "BC0"}, {12, "BC0;", "BC01;", "", "BC00;", "BC0"},
      {13, "BC0;", "BC01;", "", "BC00;", "BC0"}, {15, "BC0;", "BC01;", "", "BC00;", "BC0"},
  };
  for (const auto& e : kExpected) {
    const AsciiCommandSet& c = *slot(e.slot).commands;
    CHECK_EQ(c.autoNotchGet, e.get);
    CHECK_EQ(c.autoNotchOnCmd, e.on);
    CHECK_EQ(c.autoNotchOn2Cmd, e.on2);
    CHECK_EQ(c.autoNotchOffCmd, e.off);
    CHECK_EQ(c.autoNotchReplyPrefix, e.prefix);
  }
}

TEST(every_ascii_auto_notch_cap_has_its_commands) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (!isAsciiProtocol(p.protocol)) continue;
    const AsciiCommandSet& c = *p.commands;
    const bool has = c.autoNotchGet[0] && c.autoNotchOnCmd[0] && c.autoNotchOffCmd[0] && c.autoNotchReplyPrefix[0];
    CHECK_EQ(p.caps.getAutoNotch, has);
  }
}

// The TS-2000 has a manual notch (BC2, BP) and an auto beat cancel (BC1); the TS-480's BC is its auto
// notch, and it has neither.
TEST(ts2000_beat_cancel_caps) {
  const RadioCapabilities& ts2000 = slot(19).caps;
  CHECK(ts2000.getNotch && ts2000.setNotch && ts2000.getNotchFreq && ts2000.setNotchFreq);
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const bool expected = p.model == RadioModel::Ts2000;
    CHECK(p.caps.getAutoBeatCancel == expected && p.caps.setAutoBeatCancel == expected);
  }
  const RadioCapabilities& ts480 = slot(7).caps;
  CHECK(!ts480.getNotch && !ts480.setNotch && !ts480.getNotchFreq);
}

// The TX monitor and its level: Icom 16 45 and 14 15, Yaesu ML0 and ML1, Kenwood ML.
TEST(monitor_caps) {
  const uint8_t yes[] = {1, 3, 17, 18, 25, 27, 11, 12, 13, 15, 7, 19};
  for (uint8_t s : yes) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getMonitor && c.setMonitor && c.getMonitorLevel && c.setMonitorLevel);
  }
  const uint8_t no[] = {2, 4, 5, 8, 9, 10, 14, 16};
  for (uint8_t s : no) CHECK(!slot(s).caps.getMonitor && !slot(s).caps.getMonitorLevel);
  // The KX2 has the level (ML) alone.
  CHECK(!slot(6).caps.getMonitor && slot(6).caps.getMonitorLevel && slot(6).caps.setMonitorLevel);
}

// NR and NB on and off, and RX or TX, are the same commands on every newcat radio.
TEST(newcat_nr_nb_and_tx_state) {
  const uint8_t newcat[] = {11, 12, 13, 15};
  for (uint8_t s : newcat) {
    const RadioCapabilities& caps = slot(s).caps;
    const AsciiCommandSet& c = *slot(s).commands;
    CHECK(caps.getNr && caps.setNr && caps.getNb && caps.setNb && caps.getRxTx);
    CHECK_EQ(c.nrGet, "NR0;");
    CHECK_EQ(c.nrOnCmd, "NR01;");
    CHECK_EQ(c.nrOffCmd, "NR00;");
    CHECK_EQ(c.nrReplyPrefix, "NR0");
    CHECK_EQ(c.nbGet, "NB0;");
    CHECK_EQ(c.nbOnCmd, "NB01;");
    CHECK_EQ(c.nbOffCmd, "NB00;");
    CHECK_EQ(c.nbReplyPrefix, "NB0");
  }
}

// NR and NB levels: CI-V 14 06 and 14 12 (IC-7300 family), Yaesu RL0 and NL0, Kenwood RL and NL.
TEST(nr_nb_level_caps) {
  const uint8_t yes[] = {1, 3, 17, 18, 7, 11, 12, 13, 15, 19};
  for (uint8_t s : yes) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getNrLevel && c.setNrLevel && c.getNbLevel && c.setNbLevel);
  }
  const uint8_t no[] = {2, 4, 5, 8, 14, 16};
  for (uint8_t s : no) CHECK(!slot(s).caps.getNrLevel && !slot(s).caps.getNbLevel);
  // The KX2 has no noise reduction over CAT.
  CHECK(!slot(6).caps.getNrLevel && slot(6).caps.getNbLevel && slot(6).caps.setNbLevel);
}

// Tone squelch and its CTCSS tone: the Icoms (16 42/43, 1B 00) and the Yaesu ASCII radios (CT0,
// CN00) and the TS-480 and TS-2000 (TO, CT, TN, CN); the repeater shift on the IC-705 (0F), these
// Yaesus (OS0) and the TS-2000 (OS). The FT-8x7 has its own.
TEST(tone_and_repeater_caps) {
  const uint8_t tone[] = {1, 3, 17, 18, 11, 12, 13, 15, 7, 19};
  for (uint8_t s : tone) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(c.getTone && c.setTone && c.getCtcss && c.setCtcss);
  }
  const uint8_t rpt[] = {17, 11, 12, 13, 15, 19};
  for (uint8_t s : rpt) CHECK(slot(s).caps.getRptShift && slot(s).caps.setRptShift);
  const uint8_t noRpt[] = {1, 3, 18, 7};
  for (uint8_t s : noRpt) CHECK(!slot(s).caps.getRptShift);
  // DCS over CAT: the TS-2000 alone (DQ, QC).
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    CHECK_EQ(p.caps.getDcs, p.slot == 19);
    CHECK_EQ(p.caps.setDcs, p.slot == 19);
  }
  const uint8_t none[] = {2, 4, 5, 6, 8, 9, 10, 14, 16};
  for (uint8_t s : none) CHECK(!slot(s).caps.getTone && !slot(s).caps.getCtcss && !slot(s).caps.getRptShift);
}

// Tone decode only: none yet. The FT-897 takes it over CAT but does not squelch on it.
TEST(no_profile_has_tone_decode_only) {
  for (uint8_t s = 1; s <= 18; ++s) CHECK(!slot(s).caps.setToneDecodeOnly);
}

TEST(g106_is_ttl_civ_with_freq_and_mode_only) {
  const RadioProfile& g106 = slot(5);
  CHECK(g106.protocol == PROTO_CIV);
  CHECK(g106.link.port == RadioPort::CatTtl);
  CHECK(g106.caps.setMode);
  CHECK(!g106.caps.getSmeter);
  CHECK(!g106.caps.getSwr);
}

TEST(ft847_is_its_own_protocol_on_rs232) {
  const RadioProfile& ft847 = slot(16);
  CHECK(ft847.protocol == PROTO_YAESU_FT847);
  CHECK(ft847.model == RadioModel::Generic);
  CHECK(ft847.link.port == RadioPort::Rs232);
  CHECK_EQ(ft847.link.baud, 4800u);
  CHECK(ft847.link.bauds.contains(9600) && ft847.link.bauds.contains(57600));
  CHECK(!ft847.link.bauds.contains(38400));
  CHECK(ft847.caps.setFreq && ft847.caps.setMode && ft847.caps.getSmeter && ft847.caps.getRxTx);
  CHECK(ft847.caps.getPower);
  CHECK(!ft847.caps.getSwr);
  // Nothing the first FT-847 step cannot do yet.
  CHECK(!ft847.caps.getDialLock && !ft847.caps.setDialLock);
  CHECK(!ft847.caps.getSplit && !ft847.caps.setSplit);
  CHECK(!ft847.caps.getVfo && !ft847.caps.setVfo);
  CHECK_EQ(ft847.modes->usb, "01");
  CHECK_EQ(ft847.modes->am, "04");
  // No FM: a frequency/mode read keys this FT-847 in FM (protocol_ft847.h).
  CHECK_EQ(ft847.modes->fm, "");
  CHECK_EQ(ft847.modes->rtty, "");
  CHECK_EQ(ft847.modes->digi, "");
}

TEST(kx2_has_nb_and_no_rtty_code) {
  CHECK(slot(6).caps.setNb);
  CHECK_EQ(slot(6).modes->rtty, "");
  CHECK_EQ(slot(6).modes->rttyR, "9");
}

// What only some radios have, console only.
TEST(xit_status_and_menu_item_caps) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const RadioCapabilities& caps = p.caps;
    const bool kx2 = p.slot == 6;
    const bool kenwood = p.slot == 7 || p.slot == 19;
    CHECK_EQ(caps.getXit, kx2 || kenwood);
    CHECK_EQ(caps.setXit, caps.getXit);
    CHECK_EQ(caps.getDisplay, kx2);
    CHECK_EQ(caps.getDecodedText, kx2);
    CHECK_EQ(caps.setIfCenter, kx2);
    CHECK_EQ(caps.setFineTuning, kenwood);
    CHECK_EQ(caps.getTuningLock, p.slot == 7);
    CHECK_EQ(caps.getSatellite, p.slot == 19);
    // The IC-7300, IC-705, IC-7760 and IC-7110; not in the IC-7100's command table.
    const bool icom = p.slot == 1 || p.slot == 3 || p.slot == 17 || p.slot == 18 || p.slot == 27;
    CHECK_EQ(caps.getComp, icom);
    CHECK_EQ(caps.setTxBandwidth, icom);
    CHECK_EQ(p.settings.menu != YaesuMenu::None, p.protocol == PROTO_YAESU_FTDX_ASCII);
    // The SWR watch asks first whether the radio transmits.
    if (caps.getSwr) CHECK(caps.getRxTx);
  }
  CHECK(slot(11).settings.menu == YaesuMenu::Ftdx10);
  CHECK(slot(12).settings.menu == YaesuMenu::Ftdx101 && slot(13).settings.menu == YaesuMenu::Ftdx101);
  CHECK(slot(15).settings.menu == YaesuMenu::Ft891);
}

TEST(ts480_model_and_nr) {
  CHECK(slot(7).model == RadioModel::Ts480);
  CHECK(slot(7).caps.setNr);
  CHECK_EQ(slot(7).commands->nrGet, "NR;");
}

// Both Kenwoods: VFO, split, RIT, the tuner, the lock, the TX monitor and the DSP levels.
TEST(kenwood_operating_commands) {
  const uint8_t kenwoods[] = {7, 19};
  for (uint8_t s : kenwoods) {
    const RadioCapabilities& caps = slot(s).caps;
    const AsciiCommandSet& commands = *slot(s).commands;
    CHECK(caps.getVfo && caps.setVfo && caps.getSplit && caps.setSplit && caps.getTxFreq && caps.getRxTx);
    CHECK(caps.getRit && caps.setRit && caps.getTuner && caps.setTuner && caps.startTune);
    CHECK(caps.getDialLock && caps.setDialLock && caps.getMonitor && caps.setMonitor);
    CHECK(caps.getMonitorLevel && caps.setMonitorLevel);
    CHECK(caps.getNrLevel && caps.setNrLevel && caps.getNbLevel && caps.setNbLevel);
    // MD is the mode of the VFO in use, and the sources disagree on the scale of the ALC meter.
    CHECK(!caps.getVfoMode && !caps.setVfoMode && !caps.getAlc);
    CHECK_EQ(commands.vfoBGet, "FB;");
    CHECK_EQ(commands.vfoBSetFormat, "FB%011llu;");
    CHECK_EQ(commands.lockOnCmd, "LK11;");
    CHECK_EQ(commands.lockOffCmd, "LK00;");
    CHECK_EQ(commands.lockOffDigits, "0");
    CHECK_EQ(commands.tunerOnCmd, "AC110;");
    CHECK_EQ(commands.tunerOffCmd, "AC100;");
    CHECK_EQ(commands.tuneStartCmd, "AC111;");
  }
}

// The TS-2000: the TS-480's commands and settings, except what its command table gives otherwise.
TEST(ts2000_profile) {
  const RadioProfile& ts2000 = slot(19);
  CHECK(ts2000.vendor == VoiceVendor::Kenwood);
  CHECK_EQ(ts2000.voiceDigits, "2000");
  CHECK(ts2000.model == RadioModel::Ts2000);
  CHECK(ts2000.protocol == PROTO_KENWOOD_ASCII);
  CHECK(ts2000.link.port == RadioPort::Rs232);
  CHECK_EQ(ts2000.link.baud, 9600u);
  CHECK(ts2000.link.bauds.contains(57600));
  CHECK(!ts2000.link.bauds.contains(115200));
  CHECK(ts2000.caps.getFreq && ts2000.caps.setFreq && ts2000.caps.getMode && ts2000.caps.setMode);
  CHECK(ts2000.caps.getSmeter && ts2000.caps.getSwr && ts2000.caps.setRfPower);
  CHECK(ts2000.caps.setNr && ts2000.caps.setNb && ts2000.caps.setPreamp && ts2000.caps.setAtt);
  CHECK(ts2000.caps.setRfGain && ts2000.caps.setCwSpeed && ts2000.caps.setRxCut);
  // GT is a time constant 000..020 on the TS-2000, not the TS-480's fast and slow.
  CHECK(ts2000.settings.agc == AgcEncoding::KenwoodGtTime);
  CHECK(ts2000.caps.getAutoNotch && ts2000.caps.setAutoNotch);
  // Tone (TO, TN), CTCSS (CT, CN) on its own tone table, and the shift (OS), which the TS-480 lacks.
  CHECK(ts2000.caps.getTone && ts2000.caps.setTone && ts2000.caps.getCtcss && ts2000.caps.setCtcss);
  CHECK(ts2000.caps.getRptShift && ts2000.caps.setRptShift && !ts2000.caps.setToneDecodeOnly);
  CHECK(ts2000.settings.kenwoodTone == KenwoodToneTable::Ts2000);
  CHECK(slot(7).caps.getTone && slot(7).caps.setCtcss && !slot(7).caps.getRptShift);
  CHECK(slot(7).settings.kenwoodTone == KenwoodToneTable::Ts480);
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    if (p.protocol != PROTO_KENWOOD_ASCII) CHECK(p.settings.kenwoodTone == KenwoodToneTable::None);
  }
  CHECK(ts2000.settings.rfGain == RfGainEncoding::KenwoodRg255);
  CHECK(ts2000.settings.rxFilter == RxFilterEncoding::KenwoodTs2000);
  CHECK(ts2000.settings.frontEnd == FrontEndEncoding::Kenwood);
  CHECK_EQ(ts2000.settings.rfPowerMinWatts, 5);
  CHECK_EQ(ts2000.rfPowerMaxWatts, 100);
  CHECK_EQ(ts2000.commands->smeterGet, "SM0;");
  CHECK_EQ(ts2000.commands->swrGet, "RM1;RM;");
  CHECK_EQ(ts2000.commands->swrReplyPrefix, "RM1");
  CHECK_EQ(ts2000.commands->nrGet, "NR;");
  CHECK_EQ(ts2000.modes->rttyR, "9");
  CHECK_EQ(ts2000.modes->digi, "");
}

TEST(ft857_and_ft897_cannot_pick_the_vfo) {
  CHECK(!slot(9).caps.setVfo);
  CHECK(!slot(10).caps.setVfo);
  CHECK(slot(8).caps.setVfo);
  CHECK(slot(14).caps.setVfo);
}

TEST(ftdx10_is_its_own_model_and_reads_mode_of_main) {
  CHECK(slot(11).model == RadioModel::Ftdx10);
  CHECK_EQ(slot(11).commands->modeGet, "MD0;");
  CHECK(slot(11).caps.getVfoMode);
  CHECK(slot(12).model == RadioModel::Generic);
  CHECK(!slot(12).caps.getVfoMode);
}

TEST(ft891_keeps_the_ftdx_lock_tuner_and_split) {
  const RadioProfile& ft891 = slot(15);
  CHECK(ft891.caps.setDialLock);
  CHECK(ft891.caps.startTune);
  CHECK(ft891.caps.setSplit);
  CHECK_EQ(ft891.commands->lockGet, "LK;");
  CHECK_EQ(ft891.link.baud, 4800u);
}

// Hamlib newcat sends MD0 on every newcat radio, and the FTDX101 locks with LK7 / LK4.
TEST(newcat_mode_and_lock_commands) {
  const uint8_t newcat[] = {11, 12, 13, 15};
  for (uint8_t s : newcat) {
    CHECK_EQ(slot(s).commands->modeGet, "MD0;");
    CHECK_EQ(slot(s).commands->modeSetFormat, "MD0%s;");
    CHECK_EQ(slot(s).commands->modeReplyPrefix, "MD0");
  }
  CHECK_EQ(slot(11).commands->lockOnCmd, "LK1;");
  CHECK_EQ(slot(11).commands->lockOffDigits, "0");
  const uint8_t ftdx101[] = {12, 13};
  for (uint8_t s : ftdx101) {
    CHECK_EQ(slot(s).commands->lockOnCmd, "LK7;");
    CHECK_EQ(slot(s).commands->lockOffCmd, "LK4;");
    CHECK_EQ(slot(s).commands->lockOffDigits, "04");
  }
}

// Manual notch: "BP P1 P2 P3P3P3;" with P1 0 and P2 0 for on/off and three digits (the FTDX10,
// FTDX101 and FT-891 CAT manuals, Hamlib "BP00%03d", flrig).
TEST(newcat_notch_read) {
  const uint8_t yaesu[] = {11, 12, 13, 15};
  for (uint8_t s : yaesu) {
    CHECK(slot(s).caps.getNotch && slot(s).caps.setNotch);
    CHECK_EQ(slot(s).commands->notchGet, "BP00;");
    CHECK_EQ(slot(s).commands->notchReplyPrefix, "BP00");
    CHECK_EQ(slot(s).commands->notchOnCmd, "BP00001;");
    CHECK_EQ(slot(s).commands->notchOffCmd, "BP00000;");
  }
}

// The receive filter: each radio's caps and how it sends them (rx_filter_codec.h).
// The APF of three widths is the IC-7760's alone; the Yaesus have the on/off APF.
TEST(apf_width_only_on_the_ic7760) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const bool ic7760 = p.slot == 18;
    CHECK_EQ(p.caps.getApfWidth, ic7760);
    CHECK_EQ(p.caps.setApfWidth, ic7760);
    if (ic7760) CHECK(!p.caps.getApf);
  }
}

TEST(rx_filter_caps_and_encodings) {
  struct Expect {
    uint8_t slot;
    RxFilterEncoding encoding;
    bool ifShift, width, narrow, notchFreq, contour, apf, cut;
  };
  const Expect expect[] = {
      {1, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {3, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {17, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {18, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {25, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {27, RxFilterEncoding::Icom, false, true, false, false, false, false, true},
      {6, RxFilterEncoding::ElecraftBw, false, true, false, false, false, false, false},
      {7, RxFilterEncoding::KenwoodTs480, false, true, false, false, false, false, true},
      {19, RxFilterEncoding::KenwoodTs2000, false, true, false, true, false, false, true},
      {11, RxFilterEncoding::YaesuFtdx10, true, true, true, true, true, true, true},
      {12, RxFilterEncoding::YaesuFtdx101, true, true, true, true, true, true, true},
      {13, RxFilterEncoding::YaesuFtdx101, true, true, true, true, true, true, true},
      {15, RxFilterEncoding::YaesuFt891, true, false, true, true, true, true, true},
  };
  for (const Expect& e : expect) {
    const RadioProfile& p = slot(e.slot);
    const RadioCapabilities& c = p.caps;
    CHECK(p.settings.rxFilter == e.encoding);
    CHECK(c.getIfShift == e.ifShift && c.setIfShift == e.ifShift);
    CHECK(c.getRxWidth == e.width && c.setRxWidth == e.width);
    CHECK(c.getNarrow == e.narrow && c.setNarrow == e.narrow);
    CHECK(c.getNotchFreq == e.notchFreq && c.setNotchFreq == e.notchFreq);
    CHECK(c.getContour == e.contour && c.setContour == e.contour);
    CHECK(c.getApf == e.apf && c.setApf == e.apf);
    CHECK(c.getRxCut == e.cut && c.setRxCut == e.cut);
  }
  // The rest have none; the FT-857/897 keeps its cuts and NAR in its EEPROM (Ft8x7Setting).
  const uint8_t none[] = {2, 4, 5, 8, 9, 10, 14, 16};
  for (uint8_t s : none) {
    const RadioCapabilities& c = slot(s).caps;
    CHECK(slot(s).settings.rxFilter == RxFilterEncoding::None);
    CHECK(!c.getIfShift && !c.getRxWidth && !c.getNarrow && !c.getNotchFreq && !c.getContour && !c.getApf &&
          !c.getRxCut);
  }
}

// A receive filter cap is only on where the profile says how to send it.
TEST(every_rx_filter_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    const RadioCapabilities& c = p.caps;
    const bool any = c.getIfShift || c.getRxWidth || c.getNarrow || c.getNotchFreq || c.getContour || c.getApf ||
                     c.getRxCut;
    CHECK(!any || p.settings.rxFilter != RxFilterEncoding::None);
  }
}

// RF gain: 14 02 on the Icoms, RG0 on the Yaesu newcat radios (the FT-891 on 0..30), RG on the
// TS-480 (0..100) and the KX2 (190..250).
TEST(rf_gain_caps_and_encodings) {
  struct Expect {
    uint8_t slot;
    RfGainEncoding encoding;
  };
  const Expect expect[] = {
      {1, RfGainEncoding::Civ},        {3, RfGainEncoding::Civ},        {17, RfGainEncoding::Civ},
      {18, RfGainEncoding::Civ},       {6, RfGainEncoding::ElecraftRg}, {7, RfGainEncoding::KenwoodRg},
      {11, RfGainEncoding::YaesuRg0},  {12, RfGainEncoding::YaesuRg0},  {13, RfGainEncoding::YaesuRg0},
      {15, RfGainEncoding::YaesuRg0Ft891},
  };
  for (const Expect& e : expect) {
    const RadioProfile& p = slot(e.slot);
    CHECK(p.settings.rfGain == e.encoding);
    CHECK(p.caps.getRfGain && p.caps.setRfGain);
  }
  // No RF gain over CAT: the IC-706 (no 14 command), the G106, the FT-8x7 and the FT-847.
  const uint8_t none[] = {2, 4, 5, 8, 9, 10, 14, 16};
  for (uint8_t s : none) {
    CHECK(slot(s).settings.rfGain == RfGainEncoding::None);
    CHECK(!slot(s).caps.getRfGain && !slot(s).caps.setRfGain);
  }
}

// An RF gain cap is only on where the profile says how to send it.
TEST(every_rf_gain_cap_has_an_encoding) {
  for (size_t i = 0; i < profileCount(); ++i) {
    const RadioProfile& p = profileAt(i);
    CHECK(!(p.caps.getRfGain || p.caps.setRfGain) || p.settings.rfGain != RfGainEncoding::None);
  }
}

// TS-480: RM; answers all three meters, SWR first; 9 is FSK-R and there is no DIGI.
TEST(ts480_swr_and_mode_codes) {
  const RadioProfile& ts480 = slot(7);
  CHECK_EQ(ts480.commands->swrGet, "RM;");
  CHECK_EQ(ts480.commands->swrReplyPrefix, "RM1");
  CHECK_EQ(ts480.modes->rttyR, "9");
  CHECK_EQ(ts480.modes->digi, "");
}

TEST(model_names_are_set) {
  CHECK_EQ(radioModelName(RadioModel::Generic), "generic");
  CHECK_EQ(radioModelName(RadioModel::Ic7300), "IC-7300");
  CHECK_EQ(radioModelName(RadioModel::Ic705), "IC-705");
  CHECK_EQ(radioModelName(RadioModel::Ft857), "FT-857/897");
  CHECK_EQ(radioModelName(RadioModel::Ftdx10), "FTDX10");
  CHECK_EQ(radioModelName(RadioModel::Ts2000), "TS-2000");
}
