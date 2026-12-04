/*
  Talking Remote Controller LX1WJ - ESP32-S3 + Keypad + Speech + Multi-Radio Profiles
  File: TalkingRemoteControllerLX1WJ_V3_5_8.ino
  Version: V3.5.8
  Bugfixes vs V3.5:
    - FT-817: yaesuCatSelectVfoA/B() waren Stubs (return false) -> VFO-Ops schlugen lautlos fehl
    - FT-817: Split-Status las Bit2 (ALC) statt Bit5 (Split) aus dem TX-Status-Byte
    - FT8x7: yaesuCatMemoryWrite() verwendete Opcode 0x0A (= CTCSS/DCS-Mode-Off) - kein Memory-Write
    - FT8x7: yaesuCatQueryAlcRaw() (0xBB=EEPROM-Read) las nur 1 von 2 Response-Bytes ->
             verursachte Buffer-Corruption bei nachfolgenden Frequenzabfragen
*/

#include "radio_globals.h"
#include "radio_catalog.h"
#include "radio_monitor.h"
#include "radio_prefs.h"
#include "radio_profile.h"
#include "radio_protocol.h"
#include "radio_runtime.h"
#include "transport_serial.h"
#include "transport_usb_host.h"
#include "nanovna_client.h"
#include "engine_civ.h"
#include "engine_kenwood.h"
#include "ui_console.h"
#include "ui_keypad.h"
#include "ui_speech.h"
#include "debug_log.h"
#include "firmware_version.h"

// The console runs on the UART socket ("PC", USB-serial chip on UART0) only. The native USB
// socket ("TRX") is left to the radio's USB host. Build with USB CDC On Boot: Disabled.
#if ARDUINO_USB_CDC_ON_BOOT
#error "Set USB CDC On Boot to Disabled (FQBN CDCOnBoot=default): the console runs on the UART socket"
#endif

static bool g_bootSpeakPending = false;
static uint32_t g_bootSpeakAtMs = 0;
// A crash restart while the USB host was starting or running may have come from the USB host. Its
// profile then comes up without it, so the keypad can still pick another radio.
static void holdUsbHostIfCrashed(uint8_t slot) {
  const RadioProfile* profile = profileForSlot(slot);
  if (!profile || profile->link.port != RadioPort::UsbHost) return;
  switch (esp_reset_reason()) {
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      usbHostHoldAfterCrash();
      break;
    default:
      break;
  }
}


void setup() {
  serialTransportDriveTxIdle(RS232_TX_PIN, false);

  Serial.begin(PC_BAUD);

  initSpeech();
  applyVolumeLevel(loadVolumeFromNvs(DEFAULT_VOLUME_LEVEL));
  applySpeechSpeed((SpeechSpeed)loadSpeechSpeedFromNvs((uint8_t)SpeechSpeed::Normal));

  g_profileId = loadProfileFromNvs(g_profileId);
  g_tuningSpeakEnabled = loadTuningSpeakFromNvs(true);
  g_verboseSpeech = loadVerboseFromNvs(true);
  holdUsbHostIfCrashed(g_profileId);
  g_toneDir = loadToneDirFromNvs(ToneDir::Both);
  applyProfile(g_profileId, false);

  DBG_PRINT("Talking Remote Controller LX1WJ (");
  DBG_PRINT(HAMTRC_FIRMWARE_VERSION);
  DBG_PRINT(") - Selected radio: ");
  DBG_PRINT(currentProfile().name);
  DBG_PRINT("  CI-V addr=0x");
  if (debugLogEnabled()) Serial.println(g_civRadioAddr, HEX);

  g_bootSpeakPending = true;
  g_bootSpeakAtMs = millis() + 900;

  initKeypadUi();
  initNanoVna();
  // Serial.begin() resets the UART and can cut off the end of the boot messages, newline
  // included: start the startup line on a fresh line.
  Serial.println();
  Serial.print("HamTRC ");
  Serial.print(HAMTRC_FIRMWARE_VERSION);
  Serial.print(", ");
  Serial.print(currentProfile().name);
  Serial.println(". Type HELP for commands.");

  // A USB radio is read when its serial port opens (pollRadioLinkEvents).
  if (currentProtocolType() != PROTO_YAESU_FT8X7 && currentConnectionProfile().port != RadioPort::UsbHost) {
    (void)refreshLiveFrequency();
    (void)refreshLiveMode();
  }
}

void loop() {
  pollKeypadUi();

  if (g_bootSpeakPending && (int32_t)(millis() - g_bootSpeakAtMs) >= 0) {
    g_bootSpeakPending = false;
    speakBootProfile();
  }
  // After the boot announcement, so "usb on" follows the radio's name.
  if (!g_bootSpeakPending) pollRadioLinkEvents();

  pumpIncoming(CIV_PUMP_BUDGET_MS);
  pollFrequencyIfDue();
  speakPendingFreqIfIdle();
  pollSMeterIfDue();
  pollNanoVna();
  pollKeypadUi();

  String line = readLine();
  if (line.length()) processCommand(line);
}
