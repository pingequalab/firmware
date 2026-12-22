#include "pingequa_hydra_rf.h"
#include "core/bus_HAL.h"
#include "core/display.h"
#if !defined(LITE_VERSION)
#include "modules/lora/LoRaRF.h"
#endif
#include "modules/rf/rf_utils.h"
#include <ELECHOUSE_CC1101_SRC_DRV.h>
#include <globals.h>

#ifndef CC1101_IOCFG2
#define CC1101_IOCFG2 0x00
#endif
#ifndef CC1101_IOCFG1
#define CC1101_IOCFG1 0x01
#endif
#ifndef CC1101_PARTNUM
#define CC1101_PARTNUM 0x30
#endif
#ifndef CC1101_VERSION
#define CC1101_VERSION 0x31
#endif

extern bool UseTCA8418;
static PingequaAdvCapDetectResult s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
static bool s_m5CapPowerEnPowered = false;
static uint8_t s_advProbedMask = 0;

PingequaAdvCapDetectResult pingequaAdvGetLastDetectedCap() { return s_lastAdvCapDetect; }

uint8_t pingequaAdvGetProbedMask() { return s_advProbedMask; }

void pingequaAdvResetProbeState() {
    s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
    s_m5CapPowerEnPowered = false;
    s_advProbedMask = 0;
}

static uint8_t advRequiredProbeBits(BoardRadioMenu menu) {
    switch (menu) {
        case BoardRadioMenu::NRF24: return PINGEQUA_ADV_PROBE_BIT_HYDRA;
        case BoardRadioMenu::LORA: return PINGEQUA_ADV_PROBE_BIT_LORA;
        case BoardRadioMenu::RF:
        default: return PINGEQUA_ADV_PROBE_MASK_ALL;
    }
}

static bool spiPinsEqual(const BruceConfigPins::SPIPins &a, const BruceConfigPins::SPIPins &b) {
    return a.sck == b.sck && a.miso == b.miso && a.mosi == b.mosi && a.cs == b.cs && a.io0 == b.io0 &&
           a.io2 == b.io2;
}

static void deassertSdCardCs() {
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0)
                         ? (int)bruceConfigPins.SDCARD_bus.cs
                         : PINGEQUA_HYDRA_SD_CS_PIN;
    pinMode(sdCs, OUTPUT);
    digitalWrite(sdCs, HIGH);
}

bool pingequaHydraIsActive() {
    if (!UseTCA8418) return false;
    return bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
           bruceConfigPins.CC1101_bus.sck == (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN &&
           bruceConfigPins.CC1101_bus.miso == (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN &&
           bruceConfigPins.CC1101_bus.mosi == (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN &&
           bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN &&
           bruceConfigPins.CC1101_bus.io0 == (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN;
}

void pingequaHydraOnSelect() {
    if (!UseTCA8418) return;
    s_m5CapPowerEnPowered = false;
#if !defined(LITE_VERSION)
    if (bruceConfigPins.ST25R_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN) {
        if (bruceConfigPins.rfidModule == ST25R3916_SPI_MODULE) {
            bruceConfigPins.rfidModule = M5_RFID2_MODULE;
        }
        bruceConfigPins.ST25R_bus.cs = GPIO_NUM_NC;
    }
#endif
    // Detach G13/G15 from GPS UART matrix before driving SPI CS / RF band switch.
    gpio_reset_pin((gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN);
    gpio_reset_pin((gpio_num_t)PINGEQUA_HYDRA_SW_PIN);

    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_HYDRA_NRF24_CS_PIN, HIGH);

    // G4 rule (C-01): never hold high; park low then release to INPUT when NRF24 is idle.
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);

    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
    deassertSdCardCs();
}

void pingequaHydraOnDeselect() {
    if (!UseTCA8418) return;
    s_m5CapPowerEnPowered = false;
    if (bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN) {
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
    }

    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_CC1101_GDO0_PIN, INPUT);
    if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    }
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
}

void pingequaHydraOnNrf24Enter() {
    if (!UseTCA8418) return;
    if (pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, OUTPUT);
        digitalWrite(PINGEQUA_HYDRA_CC1101_CS_PIN, HIGH);
    }
    deassertSdCardCs();
}

void pingequaHydraOnNrf24Exit() {
    if (!UseTCA8418) return;
    if (pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, OUTPUT);
        digitalWrite(PINGEQUA_HYDRA_NRF24_CS_PIN, HIGH);
    } else {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    }
    digitalWrite(PINGEQUA_HYDRA_NRF24_CE_PIN, LOW);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
}

void pingequaM5CapOnSelect() {
    if (!UseTCA8418) return;
    s_m5CapPowerEnPowered = false;
    gpio_reset_pin((gpio_num_t)PINGEQUA_M5CAP_CC1101_SW0_PIN);
    gpio_reset_pin((gpio_num_t)PINGEQUA_M5CAP_CC1101_GDO0_PIN);
#if !defined(LITE_VERSION)
    bruceConfigPins.ST25R_bus = {
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_M5CAP_NFC_CS_PIN,
        (gpio_num_t)PINGEQUA_M5CAP_NFC_IRQ_PIN,
        GPIO_NUM_NC
    };
    bruceConfigPins.rfidModule = ST25R3916_SPI_MODULE;
#endif
    // G4 rule (C-01): NFC_IRQ / G4 stays strictly INPUT (zero drive).
    // Keep G5/G6 INPUT while G3 (POWER_EN) is OFF so we never back-power an unpowered Cap via ESD diodes
    // or contend with SX1262 BUSY (G6=LOW) / Scout Cap C5_TX if "M5 Cap" was misclicked on another Cap.
    pinMode(PINGEQUA_M5CAP_NFC_IRQ_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_NFC_CS_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_CC1101_GDO0_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_CC1101_SW0_PIN, INPUT);
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    deassertSdCardCs();
}

void pingequaM5CapOnDeselect() {
    if (!UseTCA8418) return;
    s_m5CapPowerEnPowered = false;
    if (bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN) {
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
    }
#if !defined(LITE_VERSION)
    if (bruceConfigPins.ST25R_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_NFC_CS_PIN) {
        if (bruceConfigPins.rfidModule == ST25R3916_SPI_MODULE) {
            bruceConfigPins.rfidModule = M5_RFID2_MODULE;
        }
        bruceConfigPins.ST25R_bus.cs = GPIO_NUM_NC;
    }
#endif
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_NFC_IRQ_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_NFC_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);
}

static bool silentProbeAdvCc1101(int csPin, int gdo0Pin) {
    deassertSdCardCs();
    SPIClass *ccSpi = acquireSPIBus(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN
    );
    if (ccSpi == nullptr) {
        // Avoid calling setSres() with a null cc_spi pointer (SmartRC driver only binds &_cc_spi in Init()).
        pinMode(csPin, INPUT);
        return false;
    }
    gpio_reset_pin((gpio_num_t)csPin);
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    pinMode(gdo0Pin, INPUT);

    ELECHOUSE_cc1101.setBeginEndLogic(false);
    ELECHOUSE_cc1101.setSPIinstance(ccSpi);
    ELECHOUSE_cc1101.setSpiPin(
        PINGEQUA_HYDRA_SPI_SCK_PIN,
        PINGEQUA_HYDRA_SPI_MISO_PIN,
        PINGEQUA_HYDRA_SPI_MOSI_PIN,
        csPin
    );
    ELECHOUSE_cc1101.setGDO0(gdo0Pin);
    ELECHOUSE_cc1101.setSres();
    delay(2);

    const uint8_t part1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t ver1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const uint8_t part2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t ver2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool valid = (part1 == 0x00 && part2 == 0x00 && ver1 == ver2 && ver1 > 0x00 && ver1 < 0xFF);
    if (valid) {
        ELECHOUSE_cc1101.SpiWriteReg(CC1101_IOCFG1, 0x2E);
        ELECHOUSE_cc1101.setSidle();
        digitalWrite(csPin, HIGH);
    } else {
        digitalWrite(csPin, HIGH);
        pinMode(csPin, INPUT);
    }
    return valid;
}

static bool silentProbeHydraCc1101OnCs13() {
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    return silentProbeAdvCc1101(PINGEQUA_HYDRA_CC1101_CS_PIN, PINGEQUA_HYDRA_CC1101_GDO0_PIN);
}

static bool fastVerifyAdvCc1101Present(int csPin) {
    deassertSdCardCs();
    const bool manualM5Rf =
        bruceConfigPins.hasManualRfOverride() && bruceConfigPins.rfModule == M5_RF_MODULE;
    if (csPin == PINGEQUA_HYDRA_CC1101_CS_PIN) {
        if (!(pingequaHydraIsActive() && digitalRead(PINGEQUA_HYDRA_NRF24_CS_PIN) == HIGH)) {
            pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
        }
    } else if (csPin == PINGEQUA_M5CAP_CC1101_CS_PIN) {
        if (!s_m5CapPowerEnPowered && !bruceConfigPins.hasManualRfOverride() &&
            bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
            bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN &&
            digitalRead(PINGEQUA_M5CAP_POWER_EN_PIN) == HIGH) {
            s_m5CapPowerEnPowered = true;
        }
        if (!s_m5CapPowerEnPowered) {
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, OUTPUT);
            digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, HIGH);
            delay(10);
        }
        pinMode(PINGEQUA_M5CAP_NFC_CS_PIN, INPUT_PULLUP);
    }

    SPIClass *ccSpi = acquireSPIBus(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN
    );
    if (ccSpi == nullptr) {
        if (csPin == PINGEQUA_M5CAP_CC1101_CS_PIN && (!s_m5CapPowerEnPowered || manualM5Rf)) {
            digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
            if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                pinMode(PINGEQUA_M5CAP_NFC_CS_PIN, INPUT);
            }
            s_m5CapPowerEnPowered = false;
        }
        return false;
    }

    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);

    ELECHOUSE_cc1101.setBeginEndLogic(false);
    ELECHOUSE_cc1101.setSPIinstance(ccSpi);
    ELECHOUSE_cc1101.setSpiPin(
        PINGEQUA_HYDRA_SPI_SCK_PIN,
        PINGEQUA_HYDRA_SPI_MISO_PIN,
        PINGEQUA_HYDRA_SPI_MOSI_PIN,
        csPin
    );
    if (!manualM5Rf) {
        const int gdo0Pin = (csPin == PINGEQUA_HYDRA_CC1101_CS_PIN)
                                ? PINGEQUA_HYDRA_CC1101_GDO0_PIN
                                : PINGEQUA_M5CAP_CC1101_GDO0_PIN;
        ELECHOUSE_cc1101.setGDO0(gdo0Pin);
    }

    const uint8_t p1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t v1 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const uint8_t p2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_PARTNUM);
    const uint8_t v2 = ELECHOUSE_cc1101.SpiReadStatus(CC1101_VERSION);
    const bool ok = (p1 == 0x00 && p2 == 0x00 && v1 == v2 && v1 > 0x00 && v1 < 0xFF);
    digitalWrite(csPin, HIGH);

    if (csPin == PINGEQUA_M5CAP_CC1101_CS_PIN) {
        if (!ok || manualM5Rf) {
            digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
            if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                pinMode(PINGEQUA_M5CAP_NFC_CS_PIN, INPUT);
            }
            s_m5CapPowerEnPowered = false;
        } else {
            s_m5CapPowerEnPowered = true;
        }
    } else if (!ok || manualM5Rf) {
        pinMode(csPin, INPUT);
    }
    return ok;
}

static bool probeAdvLora1262VersionSpi(bool releaseCsOnFail) {
    SPIClass *spi = acquireSPIBus(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN
    );
    if (spi == nullptr) return false;

    deassertSdCardCs();
    pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, OUTPUT);
    digitalWrite(PINGEQUA_M5CAP_LORA_CS_PIN, HIGH);

    // SX126x CMD_READ_REGISTER (0x1D) @ REG_VERSION_STRING (0x0320) + 1 status NOP -> "SX1261" / "SX1262"
    spi->beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PINGEQUA_M5CAP_LORA_CS_PIN, LOW);
    spi->transfer(0x1D);
    spi->transfer(0x03);
    spi->transfer(0x20);
    spi->transfer(0x00);
    char ver[7] = {0};
    for (int i = 0; i < 6; i++) {
        ver[i] = (char)spi->transfer(0x00);
    }
    digitalWrite(PINGEQUA_M5CAP_LORA_CS_PIN, HIGH);
    spi->endTransaction();

    const bool valid =
        (memcmp(ver, "SX126", 5) == 0 && (ver[5] == '1' || ver[5] == '2' || ver[5] == '8'));
    if (!valid && releaseCsOnFail) {
        pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, INPUT);
    }
    return valid;
}

static bool fastVerifyAdvLora1262Present() {
    pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT_PULLUP);
    if (digitalRead(PINGEQUA_M5CAP_LORA_BUSY_PIN) != LOW) {
        pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
        return false;
    }
    const bool valid = probeAdvLora1262VersionSpi(false);
    pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
    return valid;
}

static bool isCustomAdvDiyNrf24Bus(const BruceConfigPins::SPIPins &bus) {
    if (bus.cs < 0 || (int)bus.cs >= GPIO_PIN_COUNT) return false;
    const BruceConfigPins::SPIPins advDefaultNrf(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CE_PIN,
        GPIO_NUM_NC
    );
    return !spiPinsEqual(bus, advDefaultNrf);
}

static bool isSafeAdvDiyCc1101Bus(const BruceConfigPins::SPIPins &bus) {
    const int sck = (int)bus.sck;
    const int miso = (int)bus.miso;
    const int mosi = (int)bus.mosi;
    const int cs = (int)bus.cs;
    const int io0 = (int)bus.io0;
    const int io2 = (int)bus.io2;
    if (sck < 0 || miso < 0 || mosi < 0 || cs < 0) return false;
    if (sck >= GPIO_PIN_COUNT || miso >= GPIO_PIN_COUNT || mosi >= GPIO_PIN_COUNT || cs >= GPIO_PIN_COUNT) {
        return false;
    }
    if (sck == miso || sck == mosi || sck == cs || miso == mosi || miso == cs || mosi == cs) {
        return false;
    }
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0)
                         ? (int)bruceConfigPins.SDCARD_bus.cs
                         : PINGEQUA_HYDRA_SD_CS_PIN;
    auto isForbidden = [&](int p) {
        if (p == 3 || p == 4 || p == 8 || p == 9 || p == 11 || p == sdCs) return true;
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

static bool advUartConflictsCapPins() {
    if (!isUartSerialRedirected()) return false;
    const int sdCs = (bruceConfigPins.SDCARD_bus.cs >= 0)
                         ? (int)bruceConfigPins.SDCARD_bus.cs
                         : PINGEQUA_HYDRA_SD_CS_PIN;
    const bool checkCustomCc = bruceConfigPins.hasCustomNonPresetRfWiring();
    auto hit = [&](int p) {
        if (p < 0) return false;
        if (p == 3 || p == 4 || p == 5 || p == 6 || p == 13 || p == 14 || p == 15 || p == 39 ||
            p == 40 || p == sdCs) {
            return true;
        }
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

static bool probeCustomDiyCc1101(bool fastOnly) {
    const auto &bus = bruceConfigPins.CC1101_bus;
    if (!isSafeAdvDiyCc1101Bus(bus)) return false;
    const int sck = (int)bus.sck;
    const int miso = (int)bus.miso;
    const int mosi = (int)bus.mosi;
    const int cs = (int)bus.cs;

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

    deassertSdCardCs();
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
    const bool valid = (p1 == 0x00 && p2 == 0x00 && v1 == v2 && v1 > 0x00 && v1 < 0xFF);
    if (valid) {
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

static bool silentProbeM5CapLora1262() {
    // Prerequisite: G3 (SX1262 RST) is HIGH for >=10ms, G4=INPUT, G6=INPUT_PULLUP, SD_CS=HIGH.
    // An idle SX1262 in STDBY_RC actively pulls BUSY (G6) LOW; empty slot / Scout Cap / Cap CC1101 read HIGH.
    bool busyReady = (digitalRead(PINGEQUA_M5CAP_LORA_BUSY_PIN) == LOW);
    if (!busyReady) {
        for (int waitMs = 0; waitMs < 4; waitMs++) {
            delay(1);
            if (digitalRead(PINGEQUA_M5CAP_LORA_BUSY_PIN) == LOW) {
                busyReady = true;
                break;
            }
        }
    }
    if (!busyReady) return false;
    return probeAdvLora1262VersionSpi(true);
}

bool pingequaM5CapProbeFailRescue() {
    if (!UseTCA8418) return false;
    s_m5CapPowerEnPowered = false;
    // Immediately release G3 (M5 Cap POWER_EN), G5 (M5 Cap CS / Hydra GDO0), and G6 (if ST25R unused).
    digitalWrite(3, LOW);
    pinMode(3, INPUT);
    pinMode(5, INPUT);
    if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE && !pingequaHydraIsActive()) {
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    }

    auto restoreRolledBackPins = []() {
        if (pingequaHydraIsActive()) {
            pingequaHydraOnSelect();
        } else if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) {
            pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, OUTPUT);
            digitalWrite(PINGEQUA_M5CAP_LORA_CS_PIN, HIGH);
            pinMode(PINGEQUA_M5CAP_LORA_RST_PIN, OUTPUT);
            digitalWrite(PINGEQUA_M5CAP_LORA_RST_PIN, HIGH);
            pinMode(PINGEQUA_M5CAP_LORA_IRQ_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
        } else {
            pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
            if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                if (bruceConfigPins.NRF24_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN) {
                    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
                } else {
                    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
                }
            }
        }
        if (bruceConfigPins.rfModule == CC1101_SPI_MODULE && bruceConfigPins.CC1101_bus.cs >= 0) {
            initCC1101once(acquireSPIBus(
                bruceConfigPins.CC1101_bus.sck,
                bruceConfigPins.CC1101_bus.miso,
                bruceConfigPins.CC1101_bus.mosi
            ));
        }
    };

    if (!silentProbeHydraCc1101OnCs13()) {
        restoreRolledBackPins();
        return false;
    }

    drawMainBorder(true);
    int8_t choice = displayMessage(
        "PINGEQUA Hydra RF\ndetected on CS=13.\nSwitch preset now?",
        "No",
        nullptr,
        "Yes",
        bruceConfig.priColor
    );
    if (choice == 1) {
        static const char *kHydraLabels[3] = {
            "PINGEQUA Hydra RF 424",
            "PINGEQUA Hydra RF 824",
            "PINGEQUA Hydra RF 924",
        };
        int defaultModel = 0;
        if (bruceConfigPins.rfFreq > 890.0f) defaultModel = 2;
        else if (bruceConfigPins.rfFreq >= 779.0f) defaultModel = 1;

        int chosenModel = -1;
        options = {
            {"Hydra RF 424 (433M)", [&]() { chosenModel = 0; }},
            {"Hydra RF 824 (868M)", [&]() { chosenModel = 1; }},
            {"Hydra RF 924 (915M)", [&]() { chosenModel = 2; }},
            {"Cancel",              [&]() { chosenModel = -1; }},
        };
        loopOptions(options, defaultModel);
        options.clear();

        if (chosenModel < 0 || chosenModel > 2) {
            restoreRolledBackPins();
            return true;
        }

        const BruceConfigPins beforeRescue = bruceConfigPins;
        for (const auto &p : bruceConfigPins.CC1101_presets) {
            if (p.label && strcmp(p.label, kHydraLabels[chosenModel]) == 0) {
                bruceConfigPins.applySpiPreset(p, false, false);
                if (initRfModule("probe")) {
                    bruceConfigPins.saveFile();
                    deinitRfModule();
                    const char *badge = p.shortLabel ? p.shortLabel : p.label;
                    displaySuccess(String(badge) + " Ready");
                    delay(500);
                    return true;
                }
                pingequaHydraOnDeselect();
                bruceConfigPins = beforeRescue;
                break;
            }
        }
        restoreRolledBackPins();
        return false;
    }

    restoreRolledBackPins();
    return true;
}

static bool isOfficialCapCc1101Label(const char *label) {
    return label &&
           (strcmp(label, "M5 CAP CC1101") == 0 || strcmp(label, "Cap CC1101") == 0 ||
            strcmp(label, "M5 Cap") == 0);
}

void pingequaHydraRegisterPresets() {
    if (!UseTCA8418) return;
    for (const auto &p : bruceConfigPins.CC1101_presets) {
        if (p.label && strcmp(p.label, "PINGEQUA Hydra RF 424") == 0) return;
    }

    for (auto &p : bruceConfigPins.CC1101_presets) {
        if (isOfficialCapCc1101Label(p.label)) {
            p.label = "M5 CAP CC1101";
            p.legacyLabel = "M5 Cap";
            p.altLegacyLabel = "Cap CC1101";
            p.wiringQrUrl = PINGEQUA_M5CAP_CC1101_DOCS_URL;
            p.bandSwitchPolicy = BruceConfigPins::BandSwitchPolicy::GPIO_AND_GDO2_3BAND_INV_LOW;
            p.bandSwitchPin = PINGEQUA_M5CAP_CC1101_SW0_PIN;
            p.onSelect = &pingequaM5CapOnSelect;
            p.onDeselect = &pingequaM5CapOnDeselect;
            p.onProbeFail = &pingequaM5CapProbeFailRescue;
        }
    }

    const BruceConfigPins::SPIPins ccPins(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_CC1101_GDO0_PIN,
        GPIO_NUM_NC
    );
    const BruceConfigPins::SPIPins nrfPins(
        (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN,
        (gpio_num_t)PINGEQUA_HYDRA_NRF24_CE_PIN,
        GPIO_NUM_NC
    );

    auto makeHydraPreset = [&](const char *label,
                               const char *shortLabel,
                               const char *variantLabel,
                               float freq,
                               int scanRange) {
        BruceConfigPins::SPIPinPreset p;
        p.label = label;
        p.pins = ccPins;
        p.wiringQrUrl = PINGEQUA_HYDRA_WIKI_URL;
        p.hasCompanionPins = true;
        p.companionPins = nrfPins;
        p.shortLabel = shortLabel;
        p.defaultFreq = freq;
        p.defaultScanRange = scanRange;
        p.bandSwitchPolicy = BruceConfigPins::BandSwitchPolicy::GPIO_AND_GDO2_3BAND;
        p.bandSwitchPin = PINGEQUA_HYDRA_SW_PIN;
        p.onSelect = &pingequaHydraOnSelect;
        p.onDeselect = &pingequaHydraOnDeselect;
        p.onNrf24Enter = &pingequaHydraOnNrf24Enter;
        p.onNrf24Exit = &pingequaHydraOnNrf24Exit;
        p.groupLabel = "PINGEQUA Hydra RF";
        p.variantLabel = variantLabel;
        return p;
    };

    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 424", "PINGEQUA Hydra 424", "424 (433.92 MHz)", 433.92f, 1)
    );
    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 824", "PINGEQUA Hydra 824", "824 (868.35 MHz)", 868.35f, 2)
    );
    bruceConfigPins.CC1101_presets.push_back(
        makeHydraPreset("PINGEQUA Hydra RF 924", "PINGEQUA Hydra 924", "924 (915.00 MHz)", 915.00f, 2)
    );
}

static PingequaAdvCapDetectResult runAdvCapDetectEngine(bool isMenuRefresh, BoardRadioMenu menu) {
    if (!UseTCA8418) {
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
        s_m5CapPowerEnPowered = false;
        s_advProbedMask = 0;
        return s_lastAdvCapDetect;
    }
    pingequaHydraRegisterPresets();
    if (advUartConflictsCapPins()) {
        return s_lastAdvCapDetect;
    }

    const uint8_t reqBits = advRequiredProbeBits(menu);
    const bool domainAlreadyProbed = ((s_advProbedMask & reqBits) == reqBits);
    const bool useFastRefresh = isMenuRefresh && domainAlreadyProbed;

    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
        bool rawPresent = false;
        const auto &cb = bruceConfigPins.CC1101_bus;
        if (cb.sck == (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN &&
            cb.miso == (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN &&
            cb.mosi == (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN &&
            (cb.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN ||
             cb.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN)) {
            rawPresent = fastVerifyAdvCc1101Present((int)cb.cs);
            if (!rawPresent && cb.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN) {
                rawPresent = silentProbeHydraCc1101OnCs13();
            }
            if (rawPresent) {
                initCC1101once(acquireSPIBus(cb.sck, cb.miso, cb.mosi));
            }
        } else {
            rawPresent = probeCustomDiyCc1101(true);
            if (!rawPresent) rawPresent = probeCustomDiyCc1101(false);
        }
        if (rawPresent) {
            if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
                s_lastAdvCapDetect = PingequaAdvCapDetectResult::SKIPPED_CUSTOM_DIY;
            }
            s_advProbedMask |= reqBits;
            return s_lastAdvCapDetect;
        }
        bruceConfigPins.setManualRfOverride(false);
        if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_CC1101) {
            pingequaM5CapOnDeselect();
        } else if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::HYDRA_RF) {
            pingequaHydraOnDeselect();
        }
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
    }

    bool hasManualEmptySnapshot = false;
    BruceConfigPins savedManual;
    if (isMenuRefresh && bruceConfigPins.hasManualRfOverride() &&
        bruceConfigPins.rfModule == M5_RF_MODULE &&
        (s_lastAdvCapDetect == PingequaAdvCapDetectResult::SKIPPED_CUSTOM_DIY ||
         s_lastAdvCapDetect == PingequaAdvCapDetectResult::NONE)) {
        if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::SKIPPED_CUSTOM_DIY) {
            bool diyStill = probeCustomDiyCc1101(true);
            if (!diyStill) diyStill = probeCustomDiyCc1101(false);
            if (diyStill) {
                s_advProbedMask |= reqBits;
                return s_lastAdvCapDetect;
            }
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
            bruceConfigPins.setManualRfOverride(false);
        }
        savedManual = bruceConfigPins;
        hasManualEmptySnapshot = true;
    }

    bool hasUnpluggedDiySnapshot = false;
    BruceConfigPins savedDiy;
    if (bruceConfigPins.hasCustomNonPresetRfWiring()) {
        if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::HYDRA_RF) {
            const auto diyBus = bruceConfigPins.CC1101_bus;
            pingequaHydraOnDeselect();
            bruceConfigPins.CC1101_bus = diyBus;
        } else if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_CC1101) {
            const auto diyBus = bruceConfigPins.CC1101_bus;
            pingequaM5CapOnDeselect();
            bruceConfigPins.CC1101_bus = diyBus;
        } else if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) {
#if !defined(LITE_VERSION)
            clearLoraRadio();
#endif
            digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
            s_m5CapPowerEnPowered = false;
            pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_LORA_IRQ_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
        }
        const bool fastDiy =
            useFastRefresh && (s_lastAdvCapDetect == PingequaAdvCapDetectResult::SKIPPED_CUSTOM_DIY);
        bool diyPresent = probeCustomDiyCc1101(fastDiy);
        if (!diyPresent && fastDiy) {
            diyPresent = probeCustomDiyCc1101(false);
        }
        if (diyPresent) {
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::SKIPPED_CUSTOM_DIY;
            s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
            if (!useFastRefresh) {
                Serial.println("[CAP_DETECT] result=SKIPPED_CUSTOM_DIY");
            }
            return s_lastAdvCapDetect;
        }
        savedDiy = bruceConfigPins;
        hasUnpluggedDiySnapshot = true;
    }

    const uint32_t t0 = micros();
    const int prevRfModule = bruceConfigPins.rfModule;
    const String prevLabel = bruceConfigPins.rfPresetLabel;
    const float prevFreq = bruceConfigPins.rfFreq;
    const int prevRange = bruceConfigPins.rfScanRange;
    const auto prevCcBus = bruceConfigPins.CC1101_bus;
    const auto prevNrfBus = bruceConfigPins.NRF24_bus;
    const int prevRfid = bruceConfigPins.rfidModule;
    const int prevIrRx = bruceConfigPins.irRx;
#if !defined(LITE_VERSION)
    const auto prevSt25Bus = bruceConfigPins.ST25R_bus;
    const auto prevLoraBus = bruceConfigPins.LoRa_bus;
#endif
    const auto prevGpsBus = bruceConfigPins.gps_bus;
    const int prevGpsBaud = bruceConfigPins.gpsBaudrate;

    auto persistIfChanged = [&]() {
        bool changed = (bruceConfigPins.rfModule != prevRfModule) ||
                       (bruceConfigPins.rfPresetLabel != prevLabel) ||
                       (fabsf(bruceConfigPins.rfFreq - prevFreq) > 0.001f) ||
                       (bruceConfigPins.rfScanRange != prevRange) ||
                       !spiPinsEqual(bruceConfigPins.CC1101_bus, prevCcBus) ||
                       !spiPinsEqual(bruceConfigPins.NRF24_bus, prevNrfBus) ||
                       (bruceConfigPins.rfidModule != prevRfid) ||
                       (bruceConfigPins.irRx != prevIrRx) ||
                       (bruceConfigPins.gps_bus.rx != prevGpsBus.rx) ||
                       (bruceConfigPins.gps_bus.tx != prevGpsBus.tx) ||
                       (bruceConfigPins.gpsBaudrate != prevGpsBaud);
#if !defined(LITE_VERSION)
        if (!spiPinsEqual(bruceConfigPins.ST25R_bus, prevSt25Bus) ||
            !spiPinsEqual(bruceConfigPins.LoRa_bus, prevLoraBus)) {
            changed = true;
        }
#endif
        if (changed) bruceConfigPins.saveFile();
    };

    bool fullFourStateRescan = !isMenuRefresh;
    if (useFastRefresh && !hasUnpluggedDiySnapshot && !hasManualEmptySnapshot) {
        PingequaAdvCapDetectResult effectiveLast = s_lastAdvCapDetect;
        if (effectiveLast == PingequaAdvCapDetectResult::NONE && !bruceConfigPins.hasManualRfOverride()) {
            if (((s_advProbedMask & PINGEQUA_ADV_PROBE_BIT_HYDRA) != 0) && pingequaHydraIsActive()) {
                effectiveLast = PingequaAdvCapDetectResult::HYDRA_RF;
            } else if (((s_advProbedMask & PINGEQUA_ADV_PROBE_BIT_CAP_CC) != 0) &&
                       bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
                       bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN) {
                effectiveLast = PingequaAdvCapDetectResult::M5_CAP_CC1101;
            }
        }

        if (effectiveLast == PingequaAdvCapDetectResult::HYDRA_RF) {
            if (fastVerifyAdvCc1101Present(PINGEQUA_HYDRA_CC1101_CS_PIN)) {
                s_lastAdvCapDetect = PingequaAdvCapDetectResult::HYDRA_RF;
                if (bruceConfigPins.irRx == 3) {
                    bruceConfigPins.irRx = 1;
                    persistIfChanged();
                }
                return s_lastAdvCapDetect;
            }
            pingequaHydraOnDeselect();
            bruceConfigPins.setManualRfOverride(false);
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
            fullFourStateRescan = true;
        } else if (effectiveLast == PingequaAdvCapDetectResult::M5_CAP_CC1101) {
            if (fastVerifyAdvCc1101Present(PINGEQUA_M5CAP_CC1101_CS_PIN)) {
                s_lastAdvCapDetect = PingequaAdvCapDetectResult::M5_CAP_CC1101;
                if (bruceConfigPins.irRx == 3) {
                    bruceConfigPins.irRx = 1;
                    persistIfChanged();
                }
                return s_lastAdvCapDetect;
            }
            pingequaM5CapOnDeselect();
            delay(2);
            bruceConfigPins.setManualRfOverride(false);
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
            fullFourStateRescan = true;
        } else if (effectiveLast == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) {
            if (fastVerifyAdvLora1262Present()) {
                s_lastAdvCapDetect = PingequaAdvCapDetectResult::M5_CAP_LORA_1262;
                if (bruceConfigPins.irRx == 3) {
                    bruceConfigPins.irRx = 1;
                    persistIfChanged();
                }
                return s_lastAdvCapDetect;
            }
#if !defined(LITE_VERSION)
            clearLoraRadio();
#endif
            digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
            s_m5CapPowerEnPowered = false;
            pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
            pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
            pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
            delay(2);
            bruceConfigPins.setManualRfOverride(false);
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
            fullFourStateRescan = true;
        }
    }

    const bool runStep1Hydra = fullFourStateRescan || (menu != BoardRadioMenu::LORA);
    const bool runStep2Caps = fullFourStateRescan || (menu != BoardRadioMenu::NRF24);
    const bool runStep2BCc1101 = fullFourStateRescan || (menu == BoardRadioMenu::RF);

    // Step 0: contention-free guard (G4 strictly INPUT per C-01; G6 weak INPUT_PULLUP against LoRa BUSY / Scout C5_TX).
    deassertSdCardCs();
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    if (runStep1Hydra) {
        if (fullFourStateRescan || menu == BoardRadioMenu::RF) {
            pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
            pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
            s_m5CapPowerEnPowered = false;
        }
        pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
        pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);

        // Step 1: Probe PINGEQUA Hydra RF on CS=13 (zero G3/G4/G5 drive).
        if (silentProbeHydraCc1101OnCs13()) {
            bruceConfigPins.setManualRfOverride(false);
            if (bruceConfigPins.irRx == 3) bruceConfigPins.irRx = 1;
            const bool preserveDiyNrf = isCustomAdvDiyNrf24Bus(prevNrfBus);
            for (const auto &p : bruceConfigPins.CC1101_presets) {
                if (p.label && strcmp(p.label, "PINGEQUA Hydra RF 424") == 0) {
                    bruceConfigPins.applySpiPreset(p, false, false, true);
                    break;
                }
            }
            if (preserveDiyNrf) {
                bruceConfigPins.NRF24_bus = prevNrfBus;
                if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
                }
            }
            initCC1101once(acquireSPIBus(
                bruceConfigPins.CC1101_bus.sck,
                bruceConfigPins.CC1101_bus.miso,
                bruceConfigPins.CC1101_bus.mosi
            ));
            persistIfChanged();
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::HYDRA_RF;
            s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
            Serial.printf(
                "[CAP_DETECT] result=HYDRA_RF preset=\"%s\" freq=%.2f elapsed=%luus\n",
                bruceConfigPins.rfPresetLabel.c_str(),
                (double)bruceConfigPins.rfFreq,
                (unsigned long)(micros() - t0)
            );
            return s_lastAdvCapDetect;
        }
    }

    if (!runStep2Caps) {
        s_m5CapPowerEnPowered = false;
        pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
        pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
        const bool anyCapUnprobed =
            ((s_advProbedMask & (PINGEQUA_ADV_PROBE_BIT_LORA | PINGEQUA_ADV_PROBE_BIT_CAP_CC)) !=
             (PINGEQUA_ADV_PROBE_BIT_LORA | PINGEQUA_ADV_PROBE_BIT_CAP_CC));
        if (anyCapUnprobed) {
            pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, INPUT_PULLUP);
            if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
                pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
            }
        } else if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE) {
            pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
        }
        if (hasUnpluggedDiySnapshot) {
            bruceConfigPins = savedDiy;
            if (isSafeAdvDiyCc1101Bus(savedDiy.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedDiy.CC1101_bus.sck,
                    savedDiy.CC1101_bus.miso,
                    savedDiy.CC1101_bus.mosi
                ));
            }
        } else if (hasManualEmptySnapshot) {
            bruceConfigPins = savedManual;
            if (isSafeAdvDiyCc1101Bus(savedManual.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedManual.CC1101_bus.sck,
                    savedManual.CC1101_bus.miso,
                    savedManual.CC1101_bus.mosi
                ));
            }
        } else if (!bruceConfigPins.hasManualRfOverride() && pingequaHydraIsActive()) {
            bruceConfigPins.deselectActiveRfPreset(false);
            bruceConfigPins.rfModule = M5_RF_MODULE;
            bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
            persistIfChanged();
        }
        deassertSdCardCs();
        s_advProbedMask |= PINGEQUA_ADV_PROBE_BIT_HYDRA;
        if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::HYDRA_RF) {
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
        }
        return s_lastAdvCapDetect;
    }

    // Step 2: Pulse G3 LOW (250us >= 100us SX1262 NRESET spec) then HIGH for 10ms so SX1262 deterministically
    // resets into STDBY_RC (BUSY=LOW) across warm reboots, or enables M5 Cap CC1101 DC-DC.
    pinMode(
        PINGEQUA_HYDRA_CC1101_CS_PIN,
        ((s_advProbedMask & PINGEQUA_ADV_PROBE_BIT_HYDRA) == 0) ? INPUT_PULLUP : INPUT
    );
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, INPUT_PULLUP);
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT_PULLUP);
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, OUTPUT);
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
    delayMicroseconds(250);
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, HIGH);
    delay(10);

    // Step 2A: Check SX1262 first when G6 (BUSY) is pulled LOW so SX1262 never receives CC1101 SRES(0x30).
    if (silentProbeM5CapLora1262()) {
        s_m5CapPowerEnPowered = false;
        bruceConfigPins.setManualRfOverride(false);
        if (bruceConfigPins.irRx == 3) bruceConfigPins.irRx = 1;
        bruceConfigPins.deselectActiveRfPreset(false);
        bruceConfigPins.rfModule = M5_RF_MODULE;
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
        if (!isCustomAdvDiyNrf24Bus(prevNrfBus)) {
            bruceConfigPins.NRF24_bus = {
                (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
                (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
                (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
                (gpio_num_t)PINGEQUA_HYDRA_NRF24_CS_PIN,
                (gpio_num_t)PINGEQUA_HYDRA_NRF24_CE_PIN,
                GPIO_NUM_NC
            };
        }
#if !defined(LITE_VERSION)
        if (bruceConfigPins.ST25R_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_NFC_CS_PIN) {
            if (bruceConfigPins.rfidModule == ST25R3916_SPI_MODULE) {
                bruceConfigPins.rfidModule = M5_RFID2_MODULE;
            }
            bruceConfigPins.ST25R_bus.cs = GPIO_NUM_NC;
        }
        bruceConfigPins.LoRa_bus = {
            (gpio_num_t)PINGEQUA_HYDRA_SPI_SCK_PIN,
            (gpio_num_t)PINGEQUA_HYDRA_SPI_MISO_PIN,
            (gpio_num_t)PINGEQUA_HYDRA_SPI_MOSI_PIN,
            (gpio_num_t)PINGEQUA_M5CAP_LORA_CS_PIN,
            (gpio_num_t)PINGEQUA_M5CAP_LORA_RST_PIN,
            (gpio_num_t)PINGEQUA_M5CAP_LORA_IRQ_PIN
        };
#endif
        bruceConfigPins.gps_bus = {(gpio_num_t)15, (gpio_num_t)13};
        bruceConfigPins.gpsBaudrate = 115200;

        pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, OUTPUT);
        digitalWrite(PINGEQUA_M5CAP_LORA_CS_PIN, HIGH);
        pinMode(PINGEQUA_M5CAP_LORA_RST_PIN, OUTPUT);
        digitalWrite(PINGEQUA_M5CAP_LORA_RST_PIN, HIGH);
        pinMode(PINGEQUA_M5CAP_LORA_IRQ_PIN, INPUT);
        pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
        pinMode(13, INPUT);
        pinMode(15, INPUT);
        deassertSdCardCs();

        persistIfChanged();
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::M5_CAP_LORA_1262;
        s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
        Serial.printf(
            "[CAP_DETECT] result=M5_CAP_LORA_1262 elapsed=%luus\n", (unsigned long)(micros() - t0)
        );
        return s_lastAdvCapDetect;
    }

    if (!runStep2BCc1101) {
        s_m5CapPowerEnPowered = false;
        digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
        pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
        pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
        const bool hydraUnprobed = ((s_advProbedMask & PINGEQUA_ADV_PROBE_BIT_HYDRA) == 0);
        const bool capCcUnprobed = ((s_advProbedMask & PINGEQUA_ADV_PROBE_BIT_CAP_CC) == 0);
        pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, hydraUnprobed ? INPUT_PULLUP : INPUT);
        if (bruceConfigPins.rfModule != CC1101_SPI_MODULE ||
            bruceConfigPins.CC1101_bus.cs != (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN) {
            pinMode(PINGEQUA_M5CAP_LORA_CS_PIN, (hydraUnprobed || capCcUnprobed) ? INPUT_PULLUP : INPUT);
        }
        if (bruceConfigPins.rfidModule != ST25R3916_SPI_MODULE && !pingequaHydraIsActive()) {
            pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, (hydraUnprobed || capCcUnprobed) ? INPUT_PULLUP : INPUT);
        }
        if (hasUnpluggedDiySnapshot) {
            bruceConfigPins = savedDiy;
            if (isSafeAdvDiyCc1101Bus(savedDiy.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedDiy.CC1101_bus.sck,
                    savedDiy.CC1101_bus.miso,
                    savedDiy.CC1101_bus.mosi
                ));
            }
        } else if (hasManualEmptySnapshot) {
            bruceConfigPins = savedManual;
            if (isSafeAdvDiyCc1101Bus(savedManual.CC1101_bus)) {
                initCC1101once(acquireSPIBus(
                    savedManual.CC1101_bus.sck,
                    savedManual.CC1101_bus.miso,
                    savedManual.CC1101_bus.mosi
                ));
            }
        }
        deassertSdCardCs();
        s_advProbedMask |= PINGEQUA_ADV_PROBE_BIT_LORA;
        if (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) {
            s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
        }
        return s_lastAdvCapDetect;
    }

    // Step 2B: Probe official M5 Cap CC1101 (+ onboard ST25R3916 NFC) on CS=5.
    if (runStep2BCc1101 &&
        silentProbeAdvCc1101(PINGEQUA_M5CAP_CC1101_CS_PIN, PINGEQUA_M5CAP_CC1101_GDO0_PIN)) {
        bruceConfigPins.setManualRfOverride(false);
        if (bruceConfigPins.irRx == 3) bruceConfigPins.irRx = 1;
        for (const auto &p : bruceConfigPins.CC1101_presets) {
            if (isOfficialCapCc1101Label(p.label)) {
                bruceConfigPins.applySpiPreset(p, false, false, true);
                break;
            }
        }
        initCC1101once(acquireSPIBus(
            bruceConfigPins.CC1101_bus.sck,
            bruceConfigPins.CC1101_bus.miso,
            bruceConfigPins.CC1101_bus.mosi
        ));
        persistIfChanged();
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::M5_CAP_CC1101;
        s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
        Serial.printf(
            "[CAP_DETECT] result=M5_CAP_CC1101 freq=%.2f elapsed=%luus\n",
            (double)bruceConfigPins.rfFreq,
            (unsigned long)(micros() - t0)
        );
        return s_lastAdvCapDetect;
    }

    // Step 3: No SPI Cap present (bare ADV or UART Scout Cap v1.0) -> release all Cap GPIOs to INPUT
    // and silently retire any stale SPI Cap / NFC preset while preserving user rfFreq & custom GPS.
    s_m5CapPowerEnPowered = false;
    digitalWrite(PINGEQUA_M5CAP_POWER_EN_PIN, LOW);
    pinMode(PINGEQUA_M5CAP_POWER_EN_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_NRF24_CE_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_CC1101_CS_PIN, INPUT);
    pinMode(PINGEQUA_HYDRA_SW_PIN, INPUT);

    if (hasUnpluggedDiySnapshot) {
        bruceConfigPins = savedDiy;
        deassertSdCardCs();
        if (isSafeAdvDiyCc1101Bus(savedDiy.CC1101_bus)) {
            initCC1101once(acquireSPIBus(
                savedDiy.CC1101_bus.sck,
                savedDiy.CC1101_bus.miso,
                savedDiy.CC1101_bus.mosi
            ));
        }
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
        s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
        if (!useFastRefresh) {
            Serial.printf("[CAP_DETECT] result=NONE elapsed=%luus\n", (unsigned long)(micros() - t0));
        }
        return s_lastAdvCapDetect;
    }
    if (hasManualEmptySnapshot) {
        bruceConfigPins = savedManual;
        deassertSdCardCs();
        if (isSafeAdvDiyCc1101Bus(savedManual.CC1101_bus)) {
            initCC1101once(acquireSPIBus(
                savedManual.CC1101_bus.sck,
                savedManual.CC1101_bus.miso,
                savedManual.CC1101_bus.mosi
            ));
        }
        s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
        s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
        return s_lastAdvCapDetect;
    }

    if (!bruceConfigPins.hasManualRfOverride() && bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
        (bruceConfigPins.rfPresetLabel.length() > 0 ||
         bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_HYDRA_CC1101_CS_PIN ||
         bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN)) {
        bruceConfigPins.deselectActiveRfPreset(false);
        bruceConfigPins.rfModule = M5_RF_MODULE;
        bruceConfigPins.CC1101_bus.cs = GPIO_NUM_NC;
    }
#if !defined(LITE_VERSION)
    if (runStep2BCc1101 && bruceConfigPins.ST25R_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_NFC_CS_PIN) {
        if (bruceConfigPins.rfidModule == ST25R3916_SPI_MODULE) {
            bruceConfigPins.rfidModule = M5_RFID2_MODULE;
        }
        bruceConfigPins.ST25R_bus.cs = GPIO_NUM_NC;
    }
#endif
    pinMode(PINGEQUA_HYDRA_NRF24_CS_PIN, INPUT);
    if (bruceConfigPins.gps_bus.rx < 0 || bruceConfigPins.gps_bus.tx < 0) {
        bruceConfigPins.gps_bus = {(gpio_num_t)15, (gpio_num_t)13};
        bruceConfigPins.gpsBaudrate = 115200;
    }
    deassertSdCardCs();

    persistIfChanged();
    s_lastAdvCapDetect = PingequaAdvCapDetectResult::NONE;
    s_advProbedMask = PINGEQUA_ADV_PROBE_MASK_ALL;
    if (!useFastRefresh) {
        Serial.printf("[CAP_DETECT] result=NONE elapsed=%luus\n", (unsigned long)(micros() - t0));
    }
    return s_lastAdvCapDetect;
}

PingequaAdvCapDetectResult pingequaAdvAutoDetectCaps() {
    s_advProbedMask = 0;
    return runAdvCapDetectEngine(false, BoardRadioMenu::RF);
}

void pingequaAdvRefreshCaps(BoardRadioMenu menu) {
    runAdvCapDetectEngine(true, menu);
}

void pingequaAdvEnsureProbed(BoardRadioMenu menu) {
    if (!UseTCA8418) return;
    const uint8_t req = advRequiredProbeBits(menu);
    if ((s_advProbedMask & req) == req) return;
    runAdvCapDetectEngine(true, menu);
}

#if !defined(LITE_VERSION)
int boardLoraBusyPin() { return UseTCA8418 ? PINGEQUA_M5CAP_LORA_BUSY_PIN : GPIO_NUM_NC; }

bool prepareBoardLoRaRadio() {
    if (!UseTCA8418) return true;
    pingequaAdvEnsureProbed(BoardRadioMenu::LORA);
    if (bruceConfigPins.LoRa_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_LORA_CS_PIN &&
        s_lastAdvCapDetect != PingequaAdvCapDetectResult::M5_CAP_LORA_1262 &&
        (s_advProbedMask & (PINGEQUA_ADV_PROBE_BIT_HYDRA | PINGEQUA_ADV_PROBE_BIT_CAP_CC)) !=
            (PINGEQUA_ADV_PROBE_BIT_HYDRA | PINGEQUA_ADV_PROBE_BIT_CAP_CC)) {
        // Verify neither Hydra RF (GDO0=G5) nor official M5 Cap CC1101 (CS=G5) occupies G5 before RadioLib drives LoRa CS=G5.
        pingequaAdvEnsureProbed(BoardRadioMenu::RF);
    }
    // Refuse to drive LoRa CS=G5 if an incompatible SubGHz Cap (Hydra GDO0=G5 or M5 Cap CC1101 CS=G5) is active!
    if (bruceConfigPins.LoRa_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_LORA_CS_PIN &&
        (pingequaHydraIsActive() ||
         (bruceConfigPins.rfModule == CC1101_SPI_MODULE &&
          bruceConfigPins.CC1101_bus.cs == (gpio_num_t)PINGEQUA_M5CAP_CC1101_CS_PIN))) {
        return false;
    }
    deassertSdCardCs();
    // Release G6 from any prior NFC/NRF24 CS drive so SX1262 BUSY output is never contended.
    pinMode(PINGEQUA_M5CAP_LORA_BUSY_PIN, INPUT);
    pinMode(PINGEQUA_M5CAP_LORA_IRQ_PIN, INPUT);
    return true;
}

const char *boardDefaultLoraRadio() {
    if (!UseTCA8418) return nullptr;
    pingequaAdvEnsureProbed(BoardRadioMenu::LORA);
    return (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) ? "SX1262" : nullptr;
}

const char *boardDefaultLoraFrequency() {
    if (!UseTCA8418) return nullptr;
    pingequaAdvEnsureProbed(BoardRadioMenu::LORA);
    return (s_lastAdvCapDetect == PingequaAdvCapDetectResult::M5_CAP_LORA_1262) ? "868000000.00" : nullptr;
}
#endif
