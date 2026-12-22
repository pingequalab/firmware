#pragma once

#include <Arduino.h>
#include "core/configPins.h"

#define PINGEQUA_HYDRA_SPI_SCK_PIN 40
#define PINGEQUA_HYDRA_SPI_MISO_PIN 39
#define PINGEQUA_HYDRA_SPI_MOSI_PIN 14
#define PINGEQUA_HYDRA_SD_CS_PIN 12

#define PINGEQUA_HYDRA_CC1101_CS_PIN 13
#define PINGEQUA_HYDRA_CC1101_GDO0_PIN 5
#define PINGEQUA_HYDRA_SW_PIN 15

#define PINGEQUA_HYDRA_NRF24_CS_PIN 6
#define PINGEQUA_HYDRA_NRF24_CE_PIN 4

// Official M5 Cap pins on Cardputer-Adv Cap-Bus (Hydra RF has no IR RX on G3)
#define PINGEQUA_M5CAP_POWER_EN_PIN 3
#define PINGEQUA_M5CAP_CC1101_CS_PIN 5
#define PINGEQUA_M5CAP_CC1101_GDO0_PIN 15
#define PINGEQUA_M5CAP_CC1101_SW0_PIN 13
#define PINGEQUA_M5CAP_NFC_CS_PIN 6
#define PINGEQUA_M5CAP_NFC_IRQ_PIN 4

#define PINGEQUA_M5CAP_LORA_CS_PIN 5
#define PINGEQUA_M5CAP_LORA_RST_PIN 3
#define PINGEQUA_M5CAP_LORA_IRQ_PIN 4
#define PINGEQUA_M5CAP_LORA_BUSY_PIN 6

#define PINGEQUA_HYDRA_WIKI_URL "https://wiki.pingequa.com/hydra-rf"
#define PINGEQUA_M5CAP_CC1101_DOCS_URL "https://docs.m5stack.com/en/cap/Cap_CC1101"

enum class PingequaAdvCapDetectResult : uint8_t {
    NONE = 0,
    SKIPPED_CUSTOM_DIY = 1,
    HYDRA_RF = 2,
    M5_CAP_LORA_1262 = 3,
    M5_CAP_CC1101 = 4,
};

#define PINGEQUA_ADV_PROBE_BIT_HYDRA 0x01
#define PINGEQUA_ADV_PROBE_BIT_LORA 0x02
#define PINGEQUA_ADV_PROBE_BIT_CAP_CC 0x04
#define PINGEQUA_ADV_PROBE_MASK_ALL 0x07

void pingequaHydraRegisterPresets();
bool pingequaHydraIsActive();
PingequaAdvCapDetectResult pingequaAdvAutoDetectCaps();
void pingequaAdvRefreshCaps(BoardRadioMenu menu);
void pingequaAdvEnsureProbed(BoardRadioMenu menu);
PingequaAdvCapDetectResult pingequaAdvGetLastDetectedCap();
uint8_t pingequaAdvGetProbedMask();
void pingequaAdvResetProbeState();

void pingequaHydraOnSelect();
void pingequaHydraOnDeselect();
void pingequaHydraOnNrf24Enter();
void pingequaHydraOnNrf24Exit();

void pingequaM5CapOnSelect();
void pingequaM5CapOnDeselect();
bool pingequaM5CapProbeFailRescue();
