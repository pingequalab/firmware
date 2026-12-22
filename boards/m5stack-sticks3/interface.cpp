#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "core/utils.h"
#include "modules/rf/rf_utils.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include <M5Unified.h>
#include <interface.h>

#ifndef CC1101_IOCFG1
#define CC1101_IOCFG1 0x01
#endif
#ifndef CC1101_PARTNUM
#define CC1101_PARTNUM 0x30
#endif
#ifndef CC1101_VERSION
#define CC1101_VERSION 0x31
#endif

#define SEL_BTN 11

#define BTN_ACT LOW
#define DW_BTN 12

/***************************************************************************************
** Function name: _setup_gpio()
** Location: main.cpp
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    // bclk,ws,dout,mclk
    bruceConfigPins.speaker_bus = {(gpio_num_t)17, (gpio_num_t)15, (gpio_num_t)14, (gpio_num_t)18};
    // clk,data,ws,type
    bruceConfigPins.mic_bus = {(gpio_num_t)17, (gpio_num_t)16, (gpio_num_t)15, MIC_TYPE_I2S_MSB};
    bruceConfigPins.i2c_bus = {(gpio_num_t)9, (gpio_num_t)10};  // sda, scl (Grove)
    bruceConfigPins.sys_i2c = {(gpio_num_t)47, (gpio_num_t)48}; // sda, scl
    bruceConfigPins.rfTx = 9;
    bruceConfigPins.rfRx = 10;
    bruceConfigPins.irTx = 46;
    bruceConfigPins.irRx = 42;
    bruceConfigPins.rotation = 3;
    bruceConfigPins.uart_bus = {(gpio_num_t)44, (gpio_num_t)43};  // rx, tx
    bruceConfigPins.gps_bus = {(gpio_num_t)10, (gpio_num_t)9};    // rx, tx
    bruceConfigPins.badusb_bus = {(gpio_num_t)10, (gpio_num_t)9}; // rx, tx (Grove SCL/SDA fallback)
    // Board's default/generic SPI bus (used by drivers without their own bus, e.g. RC522-SPI)
    bruceConfigPins.outer_bus = {(gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, (gpio_num_t)43};
    bruceConfigPins.PN532_bus = {(gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, (gpio_num_t)43};
    // CC1101/NRF24/SDCARD/W5500/LoRa share the main SPI bus (sck=5, miso=4, mosi=6)
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, (gpio_num_t)2, (gpio_num_t)3, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, (gpio_num_t)8, (gpio_num_t)1
    }; // sck,miso,mosi,cs(ss),ce
    bruceConfigPins.SDCARD_bus = {(gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, (gpio_num_t)7
    }; // sck,miso,mosi,cs
    {
        auto onStickS3NrfEnter = +[]() {
            pinMode(2, OUTPUT);
            digitalWrite(2, HIGH);
            pinMode(7, OUTPUT);
            digitalWrite(7, HIGH);
        };
        auto onStickS3NrfExit = +[]() {
            pinMode(8, OUTPUT);
            digitalWrite(8, HIGH);
            pinMode(1, OUTPUT);
            digitalWrite(1, LOW);
        };
        auto makeStickS3Preset = [&](const char *name,
                                     const char *variantLabel,
                                     float freq,
                                     int scanRange) {
            BruceConfigPins::SPIPinPreset p;
            p.label = name;
            p.pins = bruceConfigPins.CC1101_bus;
            p.wiringQrUrl = "https://wiki.pingequa.com/rf-pack";
            p.hasCompanionPins = true;
            p.companionPins = bruceConfigPins.NRF24_bus;
            p.shortLabel = name;
            p.defaultFreq = freq;
            p.defaultScanRange = scanRange;
            p.onNrf24Enter = onStickS3NrfEnter;
            p.onNrf24Exit = onStickS3NrfExit;
            p.groupLabel = "PINGEQUA RF Pack";
            p.variantLabel = variantLabel;
            return p;
        };
        bruceConfigPins.CC1101_presets = {
            makeStickS3Preset("PINGEQUA RF 424", "424 (433.92 MHz)", 433.92f, 1),
            makeStickS3Preset("PINGEQUA RF 824", "824 (868.35 MHz)", 868.35f, 2),
            makeStickS3Preset("PINGEQUA RF 924", "924 (915.00 MHz)", 915.00f, 2),
        };
    }
#if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        (gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,int,rst
    bruceConfigPins.LoRa_bus = {
        (gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,rst,dio0
#endif

    M5.begin();
    Wire1.begin(47, 48);
    setSysI2CBus(&Wire1);

    // SEL_BTN -> Next (click) / Sel (double click or hold)
    // DW_BTN  -> Prev (click) / Esc (double click or hold)
    hal_buttons_init_2(DeviceButtons{SEL_BTN, DW_BTN}, 600);

    M5.Power.setExtOutput(false); // It buzzes it ext power is turned on

    /*
| Device  | SCK   | MISO  | MOSI  | CS    | GDO0/CE   |
| ---     | :---: | :---: | :---: | :---: | :---:     |
| SD Card | 5     | 4     | 6     | 7     | ---       |
| CC1101  | 5     | 4     | 6     | 2     | 3         |
| NRF24   | 5     | 4     | 6     | 8     | 1         |
| PN532   | 5     | 4     | 6     | 43    | --        |
| WS500   | 5     | 4     | 6     | **    | **        |
| LoRa    | 5     | 4     | 6     | **    | **        |
    */
    pinMode(7, OUTPUT);
    digitalWrite(7, HIGH); // SD Card CS
    pinMode(2, OUTPUT);
    digitalWrite(2, HIGH); // CC1101 CS
    pinMode(8, OUTPUT);
    digitalWrite(8, HIGH); // nRF24L01 CS
    pinMode(1, OUTPUT);
    digitalWrite(1, LOW); // nRF24L01 CE deterministic low on boot
    pinMode(43, OUTPUT);
    digitalWrite(43, HIGH); // PN532 CS
    pinMode(9, OUTPUT);
    digitalWrite(9, LOW); // M5RF433 avoid Jamming
    pinMode(46, OUTPUT);
    digitalWrite(46, LOW); // Infrared LED Off

    bruceConfig.colorInverted = 0;
}
/***************************************************************************************
** Function name: _post_setup_gpio()
** Location: main.cpp
** Description:   second stage gpio setup to make a few functions work
***************************************************************************************/
static bool s_stickS3PackPresent = false;
static bool s_stickS3DiyVerified = false;
static bool s_stickS3HasProbedOnce = false;

static bool stickS3SpiPinsEq(const BruceConfigPins::SPIPins &a, const BruceConfigPins::SPIPins &b) {
    return a.sck == b.sck && a.miso == b.miso && a.mosi == b.mosi && a.cs == b.cs && a.io0 == b.io0 &&
           a.io2 == b.io2;
}

static bool stickS3IsSafeDiyCc1101Bus(const BruceConfigPins::SPIPins &bus) {
    const int sck = (int)bus.sck;
    const int miso = (int)bus.miso;
    const int mosi = (int)bus.mosi;
    const int cs = (int)bus.cs;
    const int io0 = (int)bus.io0;
    const int io2 = (int)bus.io2;
    if (sck < 0 || miso < 0 || mosi < 0 || cs < 0) return false;
    if (sck == miso || sck == mosi || sck == cs || miso == mosi || miso == cs || mosi == cs) {
        return false;
    }
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0) ? (int)bruceConfigPins.SDCARD_bus.cs : 7;
    auto isForbidden = [&](int p) {
        if (p == 1 || p == SEL_BTN || p == DW_BTN || p == 47 || p == 48 || p == sdCs) return true;
        if (bruceConfigPins.sys_i2c.sda >= 0 && p == (int)bruceConfigPins.sys_i2c.sda) return true;
        if (bruceConfigPins.sys_i2c.scl >= 0 && p == (int)bruceConfigPins.sys_i2c.scl) return true;
        return false;
    };
    const int allPins[6] = {sck, miso, mosi, cs, io0, io2};
    for (int p : allPins) {
        if (p >= GPIO_PIN_COUNT) return false;
        if (p >= 0 && isForbidden(p)) return false;
    }
    return true;
}

static bool stickS3UartConflictsPackPins() {
    if (!isUartSerialRedirected()) return false;
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0) ? (int)bruceConfigPins.SDCARD_bus.cs : 7;
    const bool checkCustomCc = bruceConfigPins.hasCustomNonPresetRfWiring();
    auto hit = [&](int p) {
        if (p < 0) return false;
        if ((p >= 1 && p <= 8) || p == 43 || p == sdCs) return true;
        if (checkCustomCc) {
            const auto &b = bruceConfigPins.CC1101_bus;
            if (p == (int)b.sck || p == (int)b.miso || p == (int)b.mosi || p == (int)b.cs ||
                p == (int)b.io0 || p == (int)b.io2) {
                return true;
            }
        }
        return false;
    };
    return hit((int)bruceConfigPins.uart_bus.rx) || hit((int)bruceConfigPins.uart_bus.tx);
}

static bool stickS3ProbeCustomDiyCc1101(bool fastOnly) {
    const auto &bus = bruceConfigPins.CC1101_bus;
    if (!stickS3IsSafeDiyCc1101Bus(bus)) return false;
    const int sck = (int)bus.sck;
    const int miso = (int)bus.miso;
    const int mosi = (int)bus.mosi;
    const int cs = (int)bus.cs;
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0) ? (int)bruceConfigPins.SDCARD_bus.cs : 7;

    if (isUartSerialRedirected()) {
        const int urx = (int)bruceConfigPins.uart_bus.rx;
        const int utx = (int)bruceConfigPins.uart_bus.tx;
        auto matchBus = [&](int u) {
            return u >= 0 && (u == sck || u == miso || u == mosi || u == cs ||
                              u == (int)bus.io0 || u == (int)bus.io2);
        };
        if (matchBus(urx) || matchBus(utx)) return true;
    }

    SPIClass *ccSpi = acquireSPIBus(bus.sck, bus.miso, bus.mosi);
    if (ccSpi == nullptr) return true;

    pinMode(sdCs, OUTPUT);
    digitalWrite(sdCs, HIGH);
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);

    ELECHOUSE_cc1101.setBeginEndLogic(false);
    ELECHOUSE_cc1101.setSPIinstance(ccSpi);
    ELECHOUSE_cc1101.setSpiPin(sck, miso, mosi, cs);

    if (!fastOnly) {
        ELECHOUSE_cc1101.setSres();
        delay(2);
    }
    const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const uint8_t p2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t v2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool ok = (p1 == 0x00 && p2 == 0x00 && v1 == v2 && v1 > 0x00 && v1 < 0xFF);
    if (ok) {
        if (!fastOnly) {
            ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
            ELECHOUSE_cc1101.setSidle();
        }
        digitalWrite(cs, HIGH);
        initCC1101once(ccSpi);
        return true;
    }
    digitalWrite(cs, HIGH);
    pinMode(cs, INPUT);
    return false;
}

static void stickS3RunRfPackEngine(bool isMenuRefresh, BoardRadioMenu menu) {
    if (!isMenuRefresh) {
        s_stickS3PackPresent = false;
        s_stickS3DiyVerified = false;
    }
    if (isMenuRefresh && menu == BoardRadioMenu::LORA) return;
    if (stickS3UartConflictsPackPins()) return;
    const bool useFastRefresh = isMenuRefresh && s_stickS3HasProbedOnce;
    s_stickS3HasProbedOnce = true;

    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        bool rawOk = stickS3ProbeCustomDiyCc1101(true);
        if (!rawOk) rawOk = stickS3ProbeCustomDiyCc1101(false);
        if (rawOk) {
            if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
                s_stickS3DiyVerified = true;
                s_stickS3PackPresent = false;
            }
            return;
        }
        bruceConfigPins.setManualRfOverride(false);
        s_stickS3PackPresent = false;
        s_stickS3DiyVerified = false;
    }

    bool hasManualEmptySnapshot = false;
    BruceConfigPins savedManual;
    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == M5_RF_MODULE && !s_stickS3PackPresent) {
        if (s_stickS3DiyVerified) {
            bool diyStill = stickS3ProbeCustomDiyCc1101(true);
            if (!diyStill) diyStill = stickS3ProbeCustomDiyCc1101(false);
            if (diyStill) return;
            s_stickS3DiyVerified = false;
            bruceConfigPins.setManualRfOverride(false);
        }
        savedManual = bruceConfigPins;
        hasManualEmptySnapshot = true;
    }

    bool hasUnpluggedDiySnapshot = false;
    BruceConfigPins savedDiy;
    if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
        const bool fastDiy = useFastRefresh && s_stickS3DiyVerified;
        bool diyPresent = stickS3ProbeCustomDiyCc1101(fastDiy);
        if (!diyPresent && fastDiy) {
            diyPresent = stickS3ProbeCustomDiyCc1101(false);
        }
        if (diyPresent) {
            s_stickS3DiyVerified = true;
            s_stickS3PackPresent = false;
            return;
        }
        s_stickS3DiyVerified = false;
        savedDiy = bruceConfigPins;
        hasUnpluggedDiySnapshot = true;
    }

    const int prevModule = bruceConfigPins.rfModule;
    const String prevLabel = bruceConfigPins.rfPresetLabel;
    const float prevFreq = bruceConfigPins.rfFreq;
    const int prevRange = bruceConfigPins.rfScanRange;
    const auto prevCcBus = bruceConfigPins.CC1101_bus;
    const auto prevNrfBus = bruceConfigPins.NRF24_bus;

    auto persistStickS3IfChanged = [&]() {
        if (bruceConfigPins.rfModule != prevModule || bruceConfigPins.rfPresetLabel != prevLabel ||
            fabsf(bruceConfigPins.rfFreq - prevFreq) > 0.001f || bruceConfigPins.rfScanRange != prevRange ||
            !stickS3SpiPinsEq(bruceConfigPins.CC1101_bus, prevCcBus) ||
            !stickS3SpiPinsEq(bruceConfigPins.NRF24_bus, prevNrfBus)) {
            bruceConfigPins.saveFile();
        }
    };

    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0) ? (int)bruceConfigPins.SDCARD_bus.cs : 7;
    pinMode(sdCs, OUTPUT);
    digitalWrite(sdCs, HIGH);
    pinMode(8, OUTPUT);
    digitalWrite(8, HIGH);
    pinMode(43, OUTPUT);
    digitalWrite(43, HIGH);
    pinMode(1, OUTPUT);
    digitalWrite(1, LOW);
    pinMode(2, OUTPUT);
    digitalWrite(2, HIGH);
    pinMode(3, INPUT);

    SPIClass *ccSpi = acquireSPIBus((gpio_num_t)5, (gpio_num_t)4, (gpio_num_t)6);
    const bool canFastVerify =
        useFastRefresh && !hasUnpluggedDiySnapshot && !hasManualEmptySnapshot &&
        (s_stickS3PackPresent ||
         (!bruceConfigPins.hasManualRfOverride() && bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
          bruceConfigPins.CC1101_bus.cs == (gpio_num_t)2));

    if (canFastVerify) {
        if (ccSpi == nullptr) return;
        ELECHOUSE_cc1101.setBeginEndLogic(false);
        ELECHOUSE_cc1101.setSPIinstance(ccSpi);
        ELECHOUSE_cc1101.setSpiPin(5, 4, 6, 2);
        ELECHOUSE_cc1101.setGDO0(3);
        const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
        const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
        const uint8_t p2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
        const uint8_t v2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
        const bool present = (p1 == 0x00 && p2 == 0x00 && v1 == v2 && v1 > 0x00 && v1 < 0xFF);
        digitalWrite(2, HIGH);
        if (present) {
            s_stickS3PackPresent = true;
            return;
        }
        // Fall through to full setSres() + delay(2) verification before declaring unplug.
    }

    bool detected = false;
    if (ccSpi != nullptr) {
        ELECHOUSE_cc1101.setBeginEndLogic(false);
        ELECHOUSE_cc1101.setSPIinstance(ccSpi);
        ELECHOUSE_cc1101.setSpiPin(5, 4, 6, 2);
        ELECHOUSE_cc1101.setGDO0(3);
        ELECHOUSE_cc1101.setSres();
        delay(2);

        const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
        const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
        const uint8_t p2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
        const uint8_t v2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
        detected = (p1 == 0x00 && p2 == 0x00 && v1 == v2 && v1 > 0x00 && v1 < 0xFF);
        if (detected) {
            ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
            ELECHOUSE_cc1101.setSidle();
        }
        digitalWrite(2, HIGH);
    }

    if (detected && !bruceConfigPins.CC1101_presets.empty()) {
        if (canFastVerify && s_stickS3PackPresent && bruceConfigPins.hasManualRfOverride()) {
            return;
        }
        const bool preserveDiyNrf =
            (prevNrfBus.cs >= 0 && (int)prevNrfBus.cs < GPIO_PIN_COUNT &&
             !stickS3SpiPinsEq(prevNrfBus, brucePinsSetupDefaults.NRF24_bus) &&
             !stickS3SpiPinsEq(prevNrfBus, bruceConfigPins.CC1101_presets[0].companionPins));
        s_stickS3PackPresent = true;
        bruceConfigPins.setManualRfOverride(false);
        bruceConfigPins.applySpiPreset(bruceConfigPins.CC1101_presets[0], false, false, true);
        if (preserveDiyNrf) bruceConfigPins.NRF24_bus = prevNrfBus;
        initCC1101once(ccSpi);
    } else {
        if (canFastVerify) {
            bruceConfigPins.setManualRfOverride(false);
        }
        s_stickS3PackPresent = false;
        if (hasUnpluggedDiySnapshot) {
            bruceConfigPins = savedDiy;
            if (stickS3IsSafeDiyCc1101Bus(savedDiy.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedDiy.CC1101_bus.sck,
                    savedDiy.CC1101_bus.miso,
                    savedDiy.CC1101_bus.mosi
                ));
            }
            return;
        }
        if (hasManualEmptySnapshot) {
            bruceConfigPins = savedManual;
            if (stickS3IsSafeDiyCc1101Bus(savedManual.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedManual.CC1101_bus.sck,
                    savedManual.CC1101_bus.miso,
                    savedManual.CC1101_bus.mosi
                ));
            }
            return;
        }
        if (!bruceConfigPins.hasManualRfOverride() && bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
            (bruceConfigPins.rfPresetLabel.startsWith("PINGEQUA RF") ||
             bruceConfigPins.CC1101_bus.cs == (gpio_num_t)2)) {
            bruceConfigPins.deselectActiveRfPreset(false);
            bruceConfigPins.rfModule = M5_RF_MODULE;
        }
    }

    persistStickS3IfChanged();
    if (!useFastRefresh) {
        Serial.printf(
            "[RF_PACK_DETECT] sticks3 detected=%d preset=\"%s\" freq=%.2f\n",
            detected ? 1 : 0,
            bruceConfigPins.rfPresetLabel.c_str(),
            (double)bruceConfigPins.rfFreq
        );
    }
}

void stickS3AutoDetectRfPack() {
    s_stickS3HasProbedOnce = false;
    stickS3RunRfPackEngine(false, BoardRadioMenu::RF);
}

void stickS3RefreshRfPack(BoardRadioMenu menu) { stickS3RunRfPackEngine(true, menu); }

void stickS3EnsureRfPackProbed(BoardRadioMenu menu) {
    if (menu == BoardRadioMenu::LORA || s_stickS3HasProbedOnce) return;
    stickS3RunRfPackEngine(true, menu);
}

void _post_setup_gpio() {
    // PWM backlight setup
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);
}

void boardRefreshAttachedRadios(BoardRadioMenu menu) { stickS3RefreshRfPack(menu); }

void boardEnsureRadiosProbed(BoardRadioMenu menu) { stickS3EnsureRfPackProbed(menu); }

/*********************************************************************
** Function: setBrightness
** location: settings.cpp
** set brightness value
**********************************************************************/
void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

/***************************************************************************************
** Function name: getBattery()
** location: display.cpp
** Description:   Delivers the battery value from 1-100
***************************************************************************************/
int getBattery() {
    int level = M5.Power.getBatteryLevel();
    return (level < 0) ? 0 : (level >= 100) ? 100 : level;
}

/*********************************************************************
** Function: InputHandler
** Handles the variables PrevPress, NextPress, SelPress, AnyKeyPress and EscPress
**********************************************************************/
void InputHandler(void) { hal_buttons_poll_2(); }

/*********************************************************************
** Function: powerOff
** location: mykeyboard.cpp
** Turns off the device (or try to)
**********************************************************************/
void powerOff() { M5.Power.powerOff(); }

/*********************************************************************
** Function: checkReboot
** location: mykeyboard.cpp
** Btn logic to tornoff the device (name is odd btw)
**********************************************************************/
void checkReboot() {}

bool isCharging() {
    // Strategy to stop buzzing
    static int lastState = -1;
    bool charging = M5.Power.isCharging();
    if (charging && lastState != 1) {
        lastState = 1;
        M5.Power.setExtOutput(false);
    } else if (!charging && lastState != 0) {
        lastState = 0;
        M5.Power.setExtOutput(true);
    }
    return charging;
}

/*********************************************************************
** Function: _setup_codec_speaker
** location: modules/others/audio.cpp
** Handles audio CODEC to enable/disable speaker
**********************************************************************/
static TimerHandle_t speaker_off_timer = NULL;

static void speaker_off_timer_cb(TimerHandle_t xTimer) {
    if (!speaker_off_timer) return;
    static constexpr const uint8_t disabled_bulk_data[] = {0};
    i2c_bulk_write(&Wire1, ES8311_ADDR, disabled_bulk_data); // Shutdown ES8311
    M5.In_I2C.bitOff(0x6E, 0x11, 1 << 3, 100000);            // Set gpio3 output low (turn off PA)
}

void _setup_codec_speaker(bool enable) {

    static constexpr const uint8_t enabled_bulk_data[] = {
        2, 0x00, 0x80, // 0x00 RESET/  CSM POWER ON
        2, 0x01, 0xB5, // 0x01 CLOCK_MANAGER/ MCLK=BCLK
        2, 0x02, 0x18, // 0x02 CLOCK_MANAGER/ MULT_PRE=3
        2, 0x0D, 0x01, // 0x0D SYSTEM/ Power up analog circuitry
        2, 0x12, 0x00, // 0x12 SYSTEM/ power-up DAC - NOT default
        2, 0x13, 0x10, // 0x13 SYSTEM/ Enable output to HP drive - NOT default
        2, 0x32, 0xBF, // 0x32 DAC/ DAC volume (0xBF == +-0 dB )
        2, 0x37, 0x08, // 0x37 DAC/ Bypass DAC equalizer - NOT default
        0
    };

    if (speaker_off_timer == NULL) {
        speaker_off_timer =
            xTimerCreate("SpkOffTimer", pdMS_TO_TICKS(100), pdFALSE, (void *)0, speaker_off_timer_cb);
    }

    if (enable) {
        if (speaker_off_timer != NULL && xTimerIsTimerActive(speaker_off_timer)) {
            xTimerStop(speaker_off_timer, 0); // Cancel pending shutdown
        } else {
            i2c_bulk_write(&Wire1, ES8311_ADDR, enabled_bulk_data);
            M5.In_I2C.bitOn(0x6E, 0x11, 1 << 3, 100000); // Set gpio3 output high (turn on PA)
        }
    } else {
        if (speaker_off_timer != NULL) {
            xTimerReset(speaker_off_timer, 0); // Start/reset shutdown timeout for 100ms
        }
    }
}

/*********************************************************************
** Function: _setup_codec_mic
** location: modules/others/mic.cpp
** Handles audio CODEC to enable/disable microphone
**********************************************************************/
void _setup_codec_mic(bool enable) {
    static constexpr const uint8_t enabled_bulk_data[] = {
        2, 0x00, 0x80, // 0x00 RESET/  CSM POWER ON
        2, 0x01, 0xBA, // 0x01 CLOCK_MANAGER/ MCLK=BCLK
        2, 0x02, 0x18, // 0x02 CLOCK_MANAGER/ MULT_PRE=3
        2, 0x0D, 0x01, // 0x0D SYSTEM/ Power up analog circuitry
        2, 0x0E, 0x02, // 0x0E SYSTEM/ : Enable analog PGA, enable ADC modulator
        2, 0x14, 0x10, // ES8311_ADC_REG14 : select Mic1p-Mic1n / PGA GAIN (minimum)
        2, 0x17, 0xBF, // ES8311_ADC_REG17 : ADC_VOLUME 0xBF == +- 0 dB
        2, 0x1C, 0x6A, // ES8311_ADC_REG1C : ADC Equalizer bypass, cancel DC offset in digital domain
        0
    };
    static constexpr const uint8_t disabled_bulk_data[] = {
        2,
        0x0D,
        0xFC, // 0x0D SYSTEM/ Power down analog circuitry
        2,
        0x0E,
        0x6A, // 0x0E SYSTEM
        2,
        0x00,
        0x00, // 0x00 RESET/  CSM POWER DOWN
        0
    };

    i2c_bulk_write(&Wire1, ES8311_ADDR, enable ? enabled_bulk_data : disabled_bulk_data);
}
