#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include "modules/rf/rf_utils.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>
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

#define SEL_BTN 37

#define DW_BTN 39
#define UP_BTN 35

static DeviceButtons buttonsCfg() {
    DeviceButtons cfg{UP_BTN, DW_BTN, SEL_BTN};
    cfg.pullup = false; // no internal/external pull-ups on these pins
    return cfg;
}

/***************************************************************************************
** Function name: _setup_gpio()
** Location: main.cpp
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    bruceConfigPins.mic_bus = {(gpio_num_t)0, (gpio_num_t)34, GPIO_NUM_NC, MIC_TYPE_PDM}; // clk,data,ws,type
    bruceConfigPins.buzzer = 2;
    bruceConfigPins.i2c_bus = {(gpio_num_t)32, (gpio_num_t)33}; // sda, scl (Grove)
    bruceConfigPins.sys_i2c = {(gpio_num_t)21, (gpio_num_t)22}; // sda, scl
    bruceConfigPins.rfTx = 32;
    bruceConfigPins.rfRx = 33;
    bruceConfigPins.irTx = 19;
    bruceConfigPins.irRx = 33;
    bruceConfigPins.rotation = 3;
    bruceConfigPins.badusb_bus = {(gpio_num_t)33, (gpio_num_t)32}; // rx, tx (Grove)
    // Board's default/generic SPI bus (used by drivers without their own bus, e.g. RC522-SPI)
    bruceConfigPins.outer_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    // No dedicated PN532 pins on this board; reuse the shared/outer SPI slot (same convention
    // used for RC522-SPI on other boards).
    bruceConfigPins.PN532_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    // CC1101/NRF24/W5500/SDCARD share the same physical SPI bus (sck=0, miso=33, mosi=32),
    // switching between SD/RF via shared CS logic below.
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25
    }; // sck,miso,mosi,cs(ss),ce
    bruceConfigPins.SDCARD_bus = {
        (gpio_num_t)0, (gpio_num_t)25, (gpio_num_t)26, (gpio_num_t)14
    }; // sck,miso,mosi,cs
    // Alt wiring: CC1101/NRF24 dongle sharing the SD card's SPI bus instead of the Grove module,
    // plus PINGEQUA Stick RF 424 top/Grove module (locks 433.92 MHz + 387-464 MHz narrowband scan).
    {
        BruceConfigPins::SPIPinPreset stickRfCc;
        stickRfCc.label = "PINGEQUA Stick RF";
        stickRfCc.legacyLabel = "PINGEQUA Stick RF 424";
        stickRfCc.pins = bruceConfigPins.CC1101_bus;
        stickRfCc.wiringQrUrl = "https://wiki.pingequa.com/stick-rf";
        stickRfCc.hasCompanionPins = true;
        stickRfCc.companionPins = bruceConfigPins.NRF24_bus;
        stickRfCc.shortLabel = "PINGEQUA Stick 424";
        stickRfCc.defaultFreq = 433.92f;
        stickRfCc.defaultScanRange = 1;

        BruceConfigPins::SPIPinPreset stickRfNrf = stickRfCc;
        stickRfNrf.pins = bruceConfigPins.NRF24_bus;
        stickRfNrf.companionPins = bruceConfigPins.CC1101_bus;

        bruceConfigPins.CC1101_presets = {
            {"Shared SPI",
             {bruceConfigPins.SDCARD_bus.sck,
              bruceConfigPins.SDCARD_bus.miso,
              bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33,
              GPIO_NUM_32,
              GPIO_NUM_NC},
             "https://github.com/pr3y/Bruce/blob/main/media/connections/cc1101_stick_SDCard.jpg"},
            stickRfCc,
        };
        bruceConfigPins.NRF24_presets = {
            {"Shared SPI",
             {bruceConfigPins.SDCARD_bus.sck,
              bruceConfigPins.SDCARD_bus.miso,
              bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33,
              GPIO_NUM_32,
              GPIO_NUM_NC}},
            stickRfNrf,
        };
    }
#if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,int,rst
    bruceConfigPins.LoRa_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)-1, (gpio_num_t)25
    }; // sck,miso,mosi,cs,rst,dio0
#endif

    setSysI2CBus(&Wire1); // BM8563 RTC lives on Wire1
#if defined(HAS_RTC)
    _rtc.setWire(getSysI2CBus());
#endif
    hal_buttons_init(buttonsCfg(), 3);
    pinMode(4, OUTPUT);    // Keeps the Stick alive after take off the USB cable
    digitalWrite(4, HIGH); // Keeps the Stick alive after take off the USB cable
    gpio_pulldown_dis(GPIO_NUM_36);
    gpio_pullup_dis(GPIO_NUM_36);
    pinMode(32, OUTPUT);
    pinMode(33, OUTPUT);
    digitalWrite(32, LOW);
    digitalWrite(33, HIGH);
    //=========================================================================
    // Issue: During startup, the SD card might keep the MISO line at a high level continuously, causing RF
    // initialization to fail. Solution：Forcing switch to SD card and sending dummy clocks
    //=========================================================================
    int pin_shared_ctrl = 33; // Controls CS: HIGH=SD_Select, LOW=RF_Select
    int pin_sck = 0;          // SCK Pin for M5StickC Plus 2
    pinMode(pin_shared_ctrl, OUTPUT);
    pinMode(pin_sck, OUTPUT);
    digitalWrite(pin_shared_ctrl, HIGH); // Force Select SD Card
    delay(10);
    for (int i = 0; i < 80; i++) {
        digitalWrite(pin_sck, HIGH);
        delayMicroseconds(10);
        digitalWrite(pin_sck, LOW);
        delayMicroseconds(10);
    } // send dummy clocks
    digitalWrite(pin_shared_ctrl, HIGH); // Keep the SD card selected.
}
/***************************************************************************************
** Function name: _post_setup_gpio()
** Description:   second stage gpio setup after TFT is initialized
***************************************************************************************/
static bool s_stickCPlus2Present = false;
static bool s_stickCPlus2DiyVerified = false;
static bool s_stickCPlus2HasProbedOnce = false;

static bool stickCPlus2IsSafeDiyCc1101Bus(const BruceConfigPins::SPIPins &bus) {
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
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0) ? (int)bruceConfigPins.SDCARD_bus.cs : 14;
    auto isForbidden = [&](int p) {
        if (p == 4 || p == 21 || p == 22 || p == sdCs) return true;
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

static bool stickCPlus2UartConflictsPins() {
    if (!isUartSerialRedirected()) return false;
    const bool checkCustomCc = bruceConfigPins.hasCustomNonPresetRfWiring();
    auto hit = [&](int p) {
        if (p < 0) return false;
        if (p == 0 || p == 25 || p == 26 || p == 32 || p == 33) return true;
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

static bool stickCPlus2ProbeDiyCc1101(bool fastOnly) {
    const auto &bus = bruceConfigPins.CC1101_bus;
    if (!stickCPlus2IsSafeDiyCc1101Bus(bus)) return false;
    const int sck = (int)bus.sck, miso = (int)bus.miso, mosi = (int)bus.mosi, cs = (int)bus.cs;

    if (isUartSerialRedirected()) {
        const int urx = (int)bruceConfigPins.uart_bus.rx, utx = (int)bruceConfigPins.uart_bus.tx;
        auto matchBus = [&](int u) {
            return u >= 0 && (u == sck || u == miso || u == mosi || u == cs ||
                              u == (int)bus.io0 || u == (int)bus.io2);
        };
        if (matchBus(urx) || matchBus(utx)) return true;
    }

    SPIClass *diySpi = acquireSPIBus(bus.sck, bus.miso, bus.mosi);
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);

    if (diySpi != nullptr) {
        ELECHOUSE_cc1101.setBeginEndLogic(false);
        ELECHOUSE_cc1101.setSPIinstance(diySpi);
        ELECHOUSE_cc1101.setSpiPin(sck, miso, mosi, cs);
        if (!fastOnly) {
            ELECHOUSE_cc1101.setSres();
            delay(2);
        }
    } else {
        ELECHOUSE_cc1101.setBeginEndLogic(true);
        ELECHOUSE_cc1101.setSPIinstance(nullptr);
        ELECHOUSE_cc1101.setSpiPin(sck, miso, mosi, cs);
        ELECHOUSE_cc1101.Init();
    }
    const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool ok = (p1 == 0x00 && ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM) == 0x00 &&
                     v1 == ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION) && v1 > 0x00 && v1 < 0xFF);
    if (ok) {
        if (!fastOnly && diySpi != nullptr) {
            ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
            ELECHOUSE_cc1101.setSidle();
        }
        digitalWrite(cs, HIGH);
        initCC1101once(diySpi);
        return true;
    }
    digitalWrite(cs, HIGH);
    pinMode(cs, INPUT);
    return false;
}

static void stickCPlus2ReleaseGrovePins() {
    pinMode(26, INPUT);
    pinMode(25, INPUT);
    pinMode(32, OUTPUT);
    digitalWrite(32, LOW);
    pinMode(33, OUTPUT);
    digitalWrite(33, HIGH);
}

static void stickCPlus2RunStickRfEngine(bool isMenuRefresh, BoardRadioMenu menu) {
    if (!isMenuRefresh) {
        s_stickCPlus2Present = false;
        s_stickCPlus2DiyVerified = false;
    }
    if (sdcardMounted) return;
    if (isMenuRefresh && menu == BoardRadioMenu::LORA) return;
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && bruceConfigPins.CC1101_bus.cs == (gpio_num_t)33) return;
    if (stickCPlus2UartConflictsPins()) return;
    const bool useFastRefresh = isMenuRefresh && s_stickCPlus2HasProbedOnce;
    s_stickCPlus2HasProbedOnce = true;

    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        bool rawOk = stickCPlus2ProbeDiyCc1101(true);
        if (!rawOk) rawOk = stickCPlus2ProbeDiyCc1101(false);
        if (rawOk) {
            if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
                s_stickCPlus2DiyVerified = true;
                s_stickCPlus2Present = false;
            }
            return;
        }
        bruceConfigPins.setManualRfOverride(false);
        s_stickCPlus2Present = false;
        s_stickCPlus2DiyVerified = false;
    }

    bool hasManualEmptySnapshot = false;
    BruceConfigPins savedManual;
    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == M5_RF_MODULE && !s_stickCPlus2Present) {
        if (s_stickCPlus2DiyVerified) {
            bool diyStill = stickCPlus2ProbeDiyCc1101(true);
            if (!diyStill) diyStill = stickCPlus2ProbeDiyCc1101(false);
            if (diyStill) return;
            s_stickCPlus2DiyVerified = false;
            bruceConfigPins.setManualRfOverride(false);
        }
        savedManual = bruceConfigPins;
        hasManualEmptySnapshot = true;
    }

    bool hasUnpluggedDiySnapshot = false;
    BruceConfigPins savedDiy;
    if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
        const bool fastDiy = useFastRefresh && s_stickCPlus2DiyVerified;
        bool diyOk = stickCPlus2ProbeDiyCc1101(fastDiy);
        if (!diyOk && fastDiy) diyOk = stickCPlus2ProbeDiyCc1101(false);
        if (diyOk) {
            s_stickCPlus2DiyVerified = true;
            s_stickCPlus2Present = false;
            return;
        }
        s_stickCPlus2DiyVerified = false;
        savedDiy = bruceConfigPins;
        hasUnpluggedDiySnapshot = true;
    }

    const int prevMod = bruceConfigPins.rfModule, prevRange = bruceConfigPins.rfScanRange;
    const String prevLbl = bruceConfigPins.rfPresetLabel;
    const float prevFreq = bruceConfigPins.rfFreq;
    const gpio_num_t prevCs = bruceConfigPins.CC1101_bus.cs;

    auto persistCPlus2IfChanged = [&]() {
        if (bruceConfigPins.rfModule != prevMod || bruceConfigPins.rfPresetLabel != prevLbl ||
            fabsf(bruceConfigPins.rfFreq - prevFreq) > 0.001f || bruceConfigPins.rfScanRange != prevRange ||
            bruceConfigPins.CC1101_bus.cs != prevCs) {
            bruceConfigPins.saveFile();
        }
    };

    SPIClass *ccSpi = acquireSPIBus((gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32);
    const bool canFastVerify =
        useFastRefresh && !hasUnpluggedDiySnapshot && !hasManualEmptySnapshot &&
        (s_stickCPlus2Present ||
         (!bruceConfigPins.hasManualRfOverride() && bruceConfigPins.findActiveCC1101PresetIndex() == 1));

    if (canFastVerify) {
        pinMode(26, OUTPUT);
        digitalWrite(26, HIGH);
        pinMode(25, INPUT);
        if (ccSpi != nullptr) {
            ELECHOUSE_cc1101.setBeginEndLogic(false);
            ELECHOUSE_cc1101.setSPIinstance(ccSpi);
            ELECHOUSE_cc1101.setSpiPin(0, 33, 32, 26);
            ELECHOUSE_cc1101.setGDO0(25);
        } else {
            ELECHOUSE_cc1101.setBeginEndLogic(true);
            ELECHOUSE_cc1101.setSPIinstance(nullptr);
            ELECHOUSE_cc1101.setSpiPin(0, 33, 32, 26);
            ELECHOUSE_cc1101.setGDO0(25);
            ELECHOUSE_cc1101.Init();
        }
        const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
        const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
        const bool ok = (p1 == 0x00 && ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM) == 0x00 &&
                         v1 == ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION) && v1 > 0x00 && v1 < 0xFF);
        if (ok) {
            s_stickCPlus2Present = true;
            digitalWrite(26, HIGH);
            return;
        }
        // Fall through to full setSres() + delay(2) verification before declaring unplug.
    }

    if (ccSpi != nullptr) {
        pinMode(26, OUTPUT);
        digitalWrite(26, HIGH);
        pinMode(25, INPUT);
        ELECHOUSE_cc1101.setBeginEndLogic(false);
        ELECHOUSE_cc1101.setSPIinstance(ccSpi);
        ELECHOUSE_cc1101.setSpiPin(0, 33, 32, 26);
        ELECHOUSE_cc1101.setGDO0(25);
        ELECHOUSE_cc1101.setSres();
        delay(2);
    } else {
        ELECHOUSE_cc1101.setBeginEndLogic(true);
        ELECHOUSE_cc1101.setSPIinstance(nullptr);
        ELECHOUSE_cc1101.setSpiPin(0, 33, 32, 26);
        ELECHOUSE_cc1101.setGDO0(25);
        ELECHOUSE_cc1101.Init();
    }
    const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM), v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool ok = (p1 == 0x00 && ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM) == 0x00 &&
                     v1 == ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION) && v1 > 0x00 && v1 < 0xFF);
    if (ok && bruceConfigPins.CC1101_presets.size() > 1) {
        if (canFastVerify && s_stickCPlus2Present && bruceConfigPins.hasManualRfOverride()) {
            digitalWrite(26, HIGH);
            return;
        }
        const auto prevNrfBus = bruceConfigPins.NRF24_bus;
        auto eqNrf = [](const BruceConfigPins::SPIPins &a, const BruceConfigPins::SPIPins &b) {
            return a.sck == b.sck && a.miso == b.miso && a.mosi == b.mosi && a.cs == b.cs &&
                   a.io0 == b.io0 && a.io2 == b.io2;
        };
        const bool preserveCustomNrf =
            (prevNrfBus.cs >= 0 && (int)prevNrfBus.cs < GPIO_PIN_COUNT &&
             !eqNrf(prevNrfBus, brucePinsSetupDefaults.NRF24_bus) &&
             !eqNrf(prevNrfBus, bruceConfigPins.CC1101_presets[1].companionPins));
        s_stickCPlus2Present = true;
        bruceConfigPins.setManualRfOverride(false);
        ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
        ELECHOUSE_cc1101.setSidle();
        pinMode(26, OUTPUT);
        digitalWrite(26, HIGH);
        bruceConfigPins.applySpiPreset(
            bruceConfigPins.CC1101_presets[1], false, false, !hasUnpluggedDiySnapshot && prevMod == CC1101_SPI_MODULE
        );
        if (preserveCustomNrf) bruceConfigPins.NRF24_bus = prevNrfBus;
    } else {
        if (canFastVerify) {
            bruceConfigPins.setManualRfOverride(false);
        }
        s_stickCPlus2Present = false;
        stickCPlus2ReleaseGrovePins();
        if (hasUnpluggedDiySnapshot) {
            bruceConfigPins = savedDiy;
            if (savedDiy.CC1101_bus.cs == (gpio_num_t)32) pinMode(32, INPUT);
            if (stickCPlus2IsSafeDiyCc1101Bus(savedDiy.CC1101_bus)) {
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
            if (savedManual.CC1101_bus.cs == (gpio_num_t)32) pinMode(32, INPUT);
            if (stickCPlus2IsSafeDiyCc1101Bus(savedManual.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedManual.CC1101_bus.sck,
                    savedManual.CC1101_bus.miso,
                    savedManual.CC1101_bus.mosi
                ));
            }
            return;
        }
        if (!bruceConfigPins.hasManualRfOverride() && bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
            (prevLbl == "PINGEQUA Stick RF" || prevLbl == "PINGEQUA Stick RF 424" ||
             bruceConfigPins.CC1101_bus.cs == (gpio_num_t)26)) {
            bruceConfigPins.deselectActiveRfPreset(false);
            bruceConfigPins.rfModule = M5_RF_MODULE;
        }
    }
    persistCPlus2IfChanged();
}

void stickCPlus2AutoDetectStickRf() {
    s_stickCPlus2HasProbedOnce = false;
    stickCPlus2RunStickRfEngine(false, BoardRadioMenu::RF);
}

void stickCPlus2RefreshStickRf(BoardRadioMenu menu) { stickCPlus2RunStickRfEngine(true, menu); }

void stickCPlus2EnsureStickRfProbed(BoardRadioMenu menu) {
    if (menu == BoardRadioMenu::LORA || s_stickCPlus2HasProbedOnce) return;
    stickCPlus2RunStickRfEngine(true, menu);
}

void _post_setup_gpio() {
    // Backlight control via PWM (must be after TFT init)
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100); // Full brightness initially
}

void boardRefreshAttachedRadios(BoardRadioMenu menu) { stickCPlus2RefreshStickRf(menu); }

void boardEnsureRadiosProbed(BoardRadioMenu menu) { stickCPlus2EnsureStickRfProbed(menu); }
/*********************************************************************
** Function: setBrightness
** location: settings.cpp
** set brightness value
**********************************************************************/
void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

/*********************************************************************
** Function: InputHandler
** Handles the variables PrevPress, NextPress, SelPress, AnyKeyPress and EscPress
**********************************************************************/
void InputHandler(void) { hal_buttons_poll_3(buttonsCfg()); }

/*********************************************************************
** Function: powerOff
** location: mykeyboard.cpp
** Turns off the device (or try to)
**********************************************************************/
void powerOff() {
    digitalWrite(4, LOW);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)UP_BTN, LOW);
    esp_deep_sleep_start();
}

/*********************************************************************
** Function: checkReboot
** location: mykeyboard.cpp
** Btn logic to turn off the device (name is odd btw)
**********************************************************************/
void checkReboot() {
    int countDown = 0;
    /* Long press power off */
    if (digitalRead(UP_BTN) == LOW) {
        uint32_t time_count = millis();
        while (digitalRead(UP_BTN) == LOW) {
            // Display poweroff bar only if holding button
            if (millis() - time_count > 500) {
                if (countDown == 0) {
                    int textWidth = tft.textWidth("PWR OFF IN 3/3", 1);
                    tft.fillRect(60, 7, textWidth, 18, bruceConfig.bgColor);
                }
                tft.setCursor(60, 12);
                tft.setTextSize(1);
                tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
                countDown = (millis() - time_count) / 1000 + 1;
                tft.printf(" PWR OFF IN %d/3\n", countDown);
                vTaskDelay(10 / portTICK_RATE_MS);
            }
        }

        // Clear text after releasing the button
        if (millis() - time_count > 500) {
            tft.fillRect(60, 12, 16 * LW, tft.fontHeight(1), bruceConfig.bgColor);
            drawStatusBar();
        }
        PrevPress = true;
    }
}
