#include "RFMenu.h"
#include "core/display.h"
#include "core/settings.h"
#include "core/utils.h"
#include "modules/rf/record.h"
#include "modules/rf/rf_bruteforce.h"
#include "modules/rf/rf_jammer.h"
#include "modules/rf/rf_listen.h"
#include "modules/rf/rf_scan.h"
#include "modules/rf/rf_send.h"
#include "modules/rf/rf_spectrum.h"
#include "modules/rf/rf_utils.h"
#include "modules/rf/rf_waterfall.h"
#include "modules/rf/rf_protopirate.h"

void RFMenu::optionsMenu() {
    boardRefreshAttachedRadios(BoardRadioMenu::RF);
    bool stayInRfMenu = true;
    int selectedIdx = 0;
    while (stayInRfMenu) {
        stayInRfMenu = false;
        char freqOptLabel[28];
        snprintf(freqOptLabel, sizeof(freqOptLabel), "Freq: %.2f MHz", bruceConfigPins.rfFreq);
        options.clear();
        if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
            options.push_back(
                {freqOptLabel,
                 [&stayInRfMenu]() {
                     stayInRfMenu = true;
                     setRFFreqMenu();
                 }}
            );
        }
        options.push_back({"Scan/copy", [=]() { RFScan(); }});
#if !defined(LITE_VERSION)
        options.push_back({"ProtoPirate", rf_protopirate});
        options.push_back({"Record RAW", rf_raw_record}); // Pablo-Ortiz-Lopez
        options.push_back({"Custom SubGhz", sendCustomRF});
#endif
        options.push_back({"Spectrum", rf_spectrum});
#if !defined(LITE_VERSION)
        options.push_back({"RSSI Spectrum", rf_CC1101_rssi});   // @Pirata
        options.push_back({"SquareWave Spec", rf_SquareWave}); // @Pirata
        options.push_back({"Spectogram", rf_waterfall});       // dev_eclipse
#if defined(RF_LISTEN_H)
        options.push_back({"Listen", rf_listen}); // dev_eclipse
#endif
        options.push_back({"Bruteforce", rf_bruteforce}); // dev_eclipse
        options.push_back({"Jammer", [=]() { RFJammer(true); }});
#endif
        options.push_back(
            {"Config",
             [this, &stayInRfMenu]() {
                 stayInRfMenu = true;
                 configMenu();
             }}
        );
        addOptionToMainMenu();

        delay(200);
        String txt = "Radio Frequency";
        if (bruceConfigPins.rfModule == CC1101_SPI_MODULE) {
            String badge = bruceConfigPins.formatActiveRfBadge(bruceConfigPins.rfFreq);
            if (badge.length() > 0) {
                txt = badge + " (" + String(bruceConfigPins.rfFreq, 2) + ")";
            } else {
                txt += " (CC1101 " + String(bruceConfigPins.rfFreq, 2) + ")";
            }
        } else {
            txt += " Tx: " + String(bruceConfigPins.rfTx) + " Rx: " + String(bruceConfigPins.rfRx);
        }

        selectedIdx = loopOptions(options, MENU_TYPE_SUBMENU, txt.c_str(), selectedIdx);
        options.clear();
        if (selectedIdx < 0 || returnToMenu) break;
    }
}

void RFMenu::configMenu() {
    options = {
        {"RF TX Pin",    lambdaHelper(gsetRfTxPin, true)},
        {"RF RX Pin",    lambdaHelper(gsetRfRxPin, true)},
        {"RF Module",    setRFModuleMenu                },
        {"RF Frequency", setRFFreqMenu                  },
        {"Back",         []() {}                        },
    };

    loopOptions(options, MENU_TYPE_SUBMENU, "RF Config");
}

void RFMenu::drawIcon(float scale) {
    clearIconArea();
    int radius = scale * 7;
    int deltaRadius = scale * 10;
    int triangleSize = scale * 30;

    if (triangleSize % 2 != 0) triangleSize++;

    // Body
    tft.fillCircle(iconCenterX, iconCenterY - radius, radius, bruceConfig.priColor);
    tft.fillTriangle(
        iconCenterX,
        iconCenterY,
        iconCenterX - triangleSize / 2,
        iconCenterY + triangleSize,
        iconCenterX + triangleSize / 2,
        iconCenterY + triangleSize,
        bruceConfig.priColor
    );

    // Left Arcs
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius,
        2 * radius,
        40,
        140,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius + deltaRadius,
        2 * radius + deltaRadius,
        40,
        140,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius + 2 * deltaRadius,
        2 * radius + 2 * deltaRadius,
        40,
        140,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );

    // Right Arcs
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius,
        2 * radius,
        220,
        320,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius + deltaRadius,
        2 * radius + deltaRadius,
        220,
        320,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
    tft.drawArc(
        iconCenterX,
        iconCenterY - radius,
        2.5 * radius + 2 * deltaRadius,
        2 * radius + 2 * deltaRadius,
        220,
        320,
        bruceConfig.priColor,
        bruceConfig.bgColor
    );
}
