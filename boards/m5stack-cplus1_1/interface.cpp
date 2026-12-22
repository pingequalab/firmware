#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "modules/rf/rf_utils.h"
#include <AXP192.h>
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
AXP192 axp192;

/***************************************************************************************
** Function name: _setup_gpio()
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    bruceConfigPins.mic_bus = {(gpio_num_t)0, (gpio_num_t)34, GPIO_NUM_NC, MIC_TYPE_PDM}; // clk,data,ws,type
    bruceConfigPins.buzzer = 2;
    bruceConfigPins.i2c_bus = {(gpio_num_t)32, (gpio_num_t)33};   // sda, scl (Grove)
    bruceConfigPins.sys_i2c = {(gpio_num_t)21, (gpio_num_t)22};   // sda, scl
    bruceConfigPins.rfTx = 32;
    bruceConfigPins.rfRx = 33;
    bruceConfigPins.irTx = 9;
    bruceConfigPins.irRx = 33;
    bruceConfigPins.rotation = 3;
    bruceConfigPins.uart_bus = {(gpio_num_t)33, (gpio_num_t)32};    // rx, tx (was SERIAL_TX/RX, via GROVE fallback)
    bruceConfigPins.gps_bus = {(gpio_num_t)33, (gpio_num_t)32};     // rx, tx (was GPS_SERIAL_TX/RX, via GROVE fallback)
    bruceConfigPins.badusb_bus = {(gpio_num_t)33, (gpio_num_t)32};  // rx, tx (CH9329, Grove)
    // Board's default/generic SPI bus (used by drivers without their own bus, e.g. RC522-SPI)
    bruceConfigPins.outer_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    // No dedicated PN532 pins on this board; PN532_bus shares the same slot as outer_bus
    bruceConfigPins.PN532_bus = {(gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26};
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32, (gpio_num_t)26, (gpio_num_t)25
    }; // sck,miso,mosi,cs(ss),ce
    bruceConfigPins.SDCARD_bus = {(gpio_num_t)0, (gpio_num_t)36, (gpio_num_t)26, (gpio_num_t)14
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
             {bruceConfigPins.SDCARD_bus.sck, bruceConfigPins.SDCARD_bus.miso, bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33, GPIO_NUM_32, GPIO_NUM_NC},
             "https://github.com/pr3y/Bruce/blob/main/media/connections/cc1101_stick_SDCard.jpg"},
            stickRfCc,
        };
        bruceConfigPins.NRF24_presets = {
            {"Shared SPI",
             {bruceConfigPins.SDCARD_bus.sck, bruceConfigPins.SDCARD_bus.miso, bruceConfigPins.SDCARD_bus.mosi,
              GPIO_NUM_33, GPIO_NUM_32, GPIO_NUM_NC}},
            stickRfNrf,
        };
    }
#if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        (gpio_num_t)0, (gpio_num_t)36, (gpio_num_t)26, (gpio_num_t)33, (gpio_num_t)25, GPIO_NUM_NC
    }; // sck,miso,mosi,cs,int,rst
#endif

    pinMode(SEL_BTN, INPUT);
    pinMode(DW_BTN, INPUT);
    setSysI2CBus(&Wire1); // AXP192 (BM8563 RTC included) lives on Wire1
#if defined(HAS_RTC)
    _rtc.setWire(getSysI2CBus());
#endif
    axp192.begin(); // Start the energy management of AXP192
}

/***************************************************************************************
** Function name: getBattery()
** Description:   Delivers the battery value from 1-100
***************************************************************************************/

int getBattery() {
    int percent = 0;
#ifndef LITE_VERSION
    float b = axp192.GetBatVoltage();
    percent = ((b - 3.0) / 1.2) * 100;
#endif
    return (percent < 0) ? 1 : (percent >= 100) ? 100 : percent;
}

/*********************************************************************
**  Function: setBrightness
**  set brightness value
**********************************************************************/
void _setBrightness(uint8_t brightval) {
    if (brightval > 100) brightval = 100;
    axp192.ScreenBreath(brightval);
}

/*********************************************************************
** Function: InputHandler
** Handles the variables PrevPress, NextPress, SelPress, AnyKeyPress and EscPress
**********************************************************************/
void InputHandler(void) {
    static unsigned long tm = 0;
    if (millis() - tm < 200 && !LongPress) return;

    bool upPressed = (axp192.GetBtnPress());
    bool selPressed = (digitalRead(SEL_BTN) == LOW);
    bool dwPressed = (digitalRead(DW_BTN) == LOW);

    bool anyPressed = upPressed || selPressed || dwPressed;
    if (anyPressed) tm = millis();
    if (anyPressed && wakeUpScreen()) return;

    AnyKeyPress = anyPressed;
    if (upPressed && dwPressed) {
        EscPress = true;
        return;
    }
    PrevPress = upPressed;
    NextPress = dwPressed;
    SelPress = selPressed;
}

static bool s_stickCPlus11Present = false;
static bool s_stickCPlus11DiyVerified = false;
static bool s_stickCPlus11HasProbedOnce = false;

static bool stickCPlus11IsSafeDiyCc1101Bus(const BruceConfigPins::SPIPins &bus) {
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
        if (p == 21 || p == 22 || p == sdCs) return true;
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

static bool stickCPlus11UartConflictsPins() {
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

static bool stickCPlus11ProbeDiyCc1101(bool fastOnly) {
    const auto &bus = bruceConfigPins.CC1101_bus;
    if (!stickCPlus11IsSafeDiyCc1101Bus(bus)) return false;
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

static void stickCPlus11RunStickRfEngine(bool isMenuRefresh, BoardRadioMenu menu) {
    if (!isMenuRefresh) {
        s_stickCPlus11Present = false;
        s_stickCPlus11DiyVerified = false;
    }
    if (sdcardMounted) return;
    if (isMenuRefresh && menu == BoardRadioMenu::LORA) return;
    if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && bruceConfigPins.CC1101_bus.cs == (gpio_num_t)33) return;
    if (stickCPlus11UartConflictsPins()) return;
    const bool useFastRefresh = isMenuRefresh && s_stickCPlus11HasProbedOnce;
    s_stickCPlus11HasProbedOnce = true;

    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        bool rawOk = stickCPlus11ProbeDiyCc1101(true);
        if (!rawOk) rawOk = stickCPlus11ProbeDiyCc1101(false);
        if (rawOk) {
            if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
                s_stickCPlus11DiyVerified = true;
                s_stickCPlus11Present = false;
            }
            return;
        }
        bruceConfigPins.setManualRfOverride(false);
        s_stickCPlus11Present = false;
        s_stickCPlus11DiyVerified = false;
    }

    bool hasManualEmptySnapshot = false;
    BruceConfigPins savedManual;
    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == M5_RF_MODULE && !s_stickCPlus11Present) {
        if (s_stickCPlus11DiyVerified) {
            bool diyStill = stickCPlus11ProbeDiyCc1101(true);
            if (!diyStill) diyStill = stickCPlus11ProbeDiyCc1101(false);
            if (diyStill) return;
            s_stickCPlus11DiyVerified = false;
            bruceConfigPins.setManualRfOverride(false);
        }
        savedManual = bruceConfigPins;
        hasManualEmptySnapshot = true;
    }

    bool hasUnpluggedDiySnapshot = false;
    BruceConfigPins savedDiy;
    if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
        const bool fastDiy = useFastRefresh && s_stickCPlus11DiyVerified;
        bool diyOk = stickCPlus11ProbeDiyCc1101(fastDiy);
        if (!diyOk && fastDiy) diyOk = stickCPlus11ProbeDiyCc1101(false);
        if (diyOk) {
            s_stickCPlus11DiyVerified = true;
            s_stickCPlus11Present = false;
            return;
        }
        s_stickCPlus11DiyVerified = false;
        savedDiy = bruceConfigPins;
        hasUnpluggedDiySnapshot = true;
    }

    const int prevMod = bruceConfigPins.rfModule, prevRange = bruceConfigPins.rfScanRange;
    const String prevLbl = bruceConfigPins.rfPresetLabel;
    const float prevFreq = bruceConfigPins.rfFreq;
    const gpio_num_t prevCs = bruceConfigPins.CC1101_bus.cs;

    auto persistCPlus11IfChanged = [&]() {
        if (bruceConfigPins.rfModule != prevMod || bruceConfigPins.rfPresetLabel != prevLbl ||
            fabsf(bruceConfigPins.rfFreq - prevFreq) > 0.001f || bruceConfigPins.rfScanRange != prevRange ||
            bruceConfigPins.CC1101_bus.cs != prevCs) {
            bruceConfigPins.saveFile();
        }
    };

    SPIClass *ccSpi = acquireSPIBus((gpio_num_t)0, (gpio_num_t)33, (gpio_num_t)32);
    const bool canFastVerify =
        useFastRefresh && !hasUnpluggedDiySnapshot && !hasManualEmptySnapshot &&
        (s_stickCPlus11Present ||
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
            s_stickCPlus11Present = true;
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
        if (canFastVerify && s_stickCPlus11Present && bruceConfigPins.hasManualRfOverride()) {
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
        s_stickCPlus11Present = true;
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
        s_stickCPlus11Present = false;
        pinMode(26, INPUT);
        pinMode(25, INPUT);
        if (hasUnpluggedDiySnapshot) {
            bruceConfigPins = savedDiy;
            if (stickCPlus11IsSafeDiyCc1101Bus(savedDiy.CC1101_bus)) {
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
            if (stickCPlus11IsSafeDiyCc1101Bus(savedManual.CC1101_bus)) {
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
    persistCPlus11IfChanged();
}

void stickCPlus11AutoDetectStickRf() {
    s_stickCPlus11HasProbedOnce = false;
    stickCPlus11RunStickRfEngine(false, BoardRadioMenu::RF);
}

void stickCPlus11RefreshStickRf(BoardRadioMenu menu) { stickCPlus11RunStickRfEngine(true, menu); }

void stickCPlus11EnsureStickRfProbed(BoardRadioMenu menu) {
    if (menu == BoardRadioMenu::LORA || s_stickCPlus11HasProbedOnce) return;
    stickCPlus11RunStickRfEngine(true, menu);
}

void boardRefreshAttachedRadios(BoardRadioMenu menu) { stickCPlus11RefreshStickRf(menu); }

void boardEnsureRadiosProbed(BoardRadioMenu menu) { stickCPlus11EnsureStickRfProbed(menu); }

void powerOff() { axp192.PowerOff(); }
#ifndef LITE_VERSION
/*********************************************************************
** Function: checkReboot
** location: mykeyboard.cpp
** Btn logic to tornoff the device (name is odd btw)
**********************************************************************/
void checkReboot() {
    int countDown = 0;
    /* Long press power off */
    if (axp192.GetBtnPress()) {
        uint32_t time_count = millis();
        while (axp192.GetBtnPress()) {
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

/***************************************************************************************
** Function name: isCharging()
** Description:   Determines if the device is charging
***************************************************************************************/
bool isCharging() {
    return axp192.GetBatCurrent() > 20; // need testing
}
#endif
