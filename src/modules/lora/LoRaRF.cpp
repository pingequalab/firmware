#if !defined(LITE_VERSION)
#include "LoRaRF.h"
#include "WString.h"
#include "core/bus_HAL.h"
#include "core/config.h"
#include "core/configPins.h"
#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>
#include <RadioLib.h>
#include <core/display.h>
#include <core/mykeyboard.h>
#include <core/utils.h>
#include <globals.h>
#include <vector>

extern BruceConfigPins bruceConfigPins;

bool update = false;
String msg;
String rcvmsg;
String displayName;
bool intlora = true;
// scrolling thing
std::vector<String> messages;
int scrollOffset = 0;
const int maxMessages = 19;

#define spreadingFactor 9
#define SignalBandwidth 31.25E3
#define codingRateDenominator 8
#define preambleLength 8

int contentWidth = tftWidth - 20;
int yStart = 35;
int yPos = yStart;
int ySpacing = LH * FP + 2;
int rightColumnX = tftWidth / 2 + 10;
SPIClass *loraSpi = nullptr;
Module *loraModule = nullptr;
SX1276 *lora1276 = nullptr;
SX1262 *lora1262 = nullptr;
volatile bool loraPacketReceived = false;
volatile bool loraInterruptEnabled = true;
enum class LoRaRadioVariant { SX1276, SX1262 };
LoRaRadioVariant loraRadioVariant = LoRaRadioVariant::SX1276;

#ifndef DEFAULT_LORA_RADIO
#define DEFAULT_LORA_RADIO "SX1276"
#endif

#ifndef DEFAULT_LORA_FREQUENCY
#define DEFAULT_LORA_FREQUENCY "434500000.00"
#endif

bool __attribute__((weak)) prepareBoardLoRaRadio() { return true; }
const char *__attribute__((weak)) boardDefaultLoraRadio() { return nullptr; }
const char *__attribute__((weak)) boardDefaultLoraFrequency() { return nullptr; }
static bool s_userOverrodeLoraRadio = false;

int getLoraIrqPin() {
#ifdef LORA_IRQ
    return LORA_IRQ;
#else
    return bruceConfigPins.LoRa_bus.io2;
#endif
}

// Boards whose BUSY pin is only known at runtime (hardware variants probed at
// boot) override this instead of setting LORA_BUSY.
int __attribute__((weak)) boardLoraBusyPin() { return GPIO_NUM_NC; }

int getLoraBusyPin() {
#ifdef LORA_BUSY
    return LORA_BUSY;
#else
    return boardLoraBusyPin();
#endif
}

int getLoraResetPin() { return bruceConfigPins.LoRa_bus.io0; }
int getLoraCsPin() { return bruceConfigPins.LoRa_bus.cs; }

void clearLoraRadio() {
    loraInterruptEnabled = false;
    intlora = false;
    if (lora1262 || lora1276) {
        const int irqPin = getLoraIrqPin();
        if (irqPin >= 0) {
            detachInterrupt(digitalPinToInterrupt(irqPin));
        }
    }
    if (lora1276) {
        delete lora1276;
        lora1276 = nullptr;
    }
    if (lora1262) {
        delete lora1262;
        lora1262 = nullptr;
    }
    if (loraModule) {
        delete loraModule;
        loraModule = nullptr;
    }
}

void onLoraPacket() {
    if (!loraInterruptEnabled) return;
    loraPacketReceived = true;
}

SPIClass *selectLoraSPIBus() {
    SPIClass *bus = acquireSPIBus(
        bruceConfigPins.LoRa_bus.sck, bruceConfigPins.LoRa_bus.miso, bruceConfigPins.LoRa_bus.mosi
    );
    if (!bus) {
        Serial.println("No hardware SPI bus available for LoRa, falling back to default SPI");
        return &SPI;
    }
    return bus;
}

bool startLoraRadio(float bandMHz) {
    intlora = false;
    loraPacketReceived = false;
    loraInterruptEnabled = true;
    const int irqPin = getLoraIrqPin();
    if (getLoraCsPin() == GPIO_NUM_NC || bruceConfigPins.LoRa_bus.mosi == GPIO_NUM_NC ||
        bruceConfigPins.LoRa_bus.miso == GPIO_NUM_NC || bruceConfigPins.LoRa_bus.sck == GPIO_NUM_NC) {
        Serial.println("LoRa pins not configured!");
        displayError("LoRa pins not configured!", true);
        return false;
    }
    if (irqPin == GPIO_NUM_NC) {
        Serial.println("LoRa IRQ pin not configured!");
        displayError("LoRa IRQ pin not configured!", true);
        return false;
    }

    if (!prepareBoardLoRaRadio()) {
        Serial.println("Preparing LoRa frontend failed!");
        displayError("LoRa Init Failed", true);
        return false;
    }

    loraSpi = selectLoraSPIBus();
    clearLoraRadio();
    loraInterruptEnabled = true;
    const int busyPin = (loraRadioVariant == LoRaRadioVariant::SX1262) ? getLoraBusyPin() : GPIO_NUM_NC;
    if (loraRadioVariant == LoRaRadioVariant::SX1262 && busyPin == GPIO_NUM_NC) {
        Serial.println("Warning: SX1262 selected but BUSY pin is not configured");
    }
    loraModule = new Module(getLoraCsPin(), irqPin, getLoraResetPin(), busyPin, *loraSpi);

    int state = RADIOLIB_ERR_NONE;
    if (loraRadioVariant == LoRaRadioVariant::SX1276) {
        lora1276 = new SX1276(loraModule);
        state = lora1276->begin(bandMHz);
        if (state == RADIOLIB_ERR_NONE) { lora1276->setDio0Action(onLoraPacket, CHANGE); }
        if (state == RADIOLIB_ERR_NONE) state = lora1276->setSpreadingFactor(spreadingFactor);
        if (state == RADIOLIB_ERR_NONE) state = lora1276->setBandwidth(SignalBandwidth / 1000.0);
        if (state == RADIOLIB_ERR_NONE) state = lora1276->setCodingRate(codingRateDenominator);
        if (state == RADIOLIB_ERR_NONE) state = lora1276->setPreambleLength(preambleLength);
        if (state == RADIOLIB_ERR_NONE) state = lora1276->startReceive();
    } else {
        lora1262 = new SX1262(loraModule);
        state = lora1262->begin(bandMHz);
        if (state == RADIOLIB_ERR_NONE) { lora1262->setDio1Action(onLoraPacket); }
        if (state == RADIOLIB_ERR_NONE) state = lora1262->setSpreadingFactor(spreadingFactor);
        if (state == RADIOLIB_ERR_NONE) state = lora1262->setBandwidth(SignalBandwidth / 1000.0);
        if (state == RADIOLIB_ERR_NONE) state = lora1262->setCodingRate(codingRateDenominator);
        if (state == RADIOLIB_ERR_NONE) state = lora1262->setPreambleLength(preambleLength);
        if (state == RADIOLIB_ERR_NONE) state = lora1262->startReceive();
    }

    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("Starting LoRa failed! Err %d\n", state);
        displayError("LoRa Init Failed", true);
        clearLoraRadio();
        return false;
    }
    intlora = true;
    Serial.println("LoRa Started");
    return true;
}

bool sendLoraMessage(String &payload) {
    if (!intlora) return false;
    loraInterruptEnabled = false;
    int state = RADIOLIB_ERR_NONE;
    if (loraRadioVariant == LoRaRadioVariant::SX1276 && lora1276) {
        state = lora1276->transmit(payload);
        lora1276->startReceive();
    } else if (loraRadioVariant == LoRaRadioVariant::SX1262 && lora1262) {
        state = lora1262->transmit(payload);
        lora1262->startReceive();
    } else {
        loraInterruptEnabled = true;
        return false;
    }
    loraInterruptEnabled = true;
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("LoRa transmit failed: %d\n", state);
        displayError("LoRa send failed");
        return false;
    }
    return true;
}

void reciveMessage() {
    if (!loraPacketReceived || !intlora) return;
    loraInterruptEnabled = false;
    loraPacketReceived = false;
    String incoming;
    int state = (loraRadioVariant == LoRaRadioVariant::SX1262 && lora1262)
                    ? lora1262->readData(incoming)
                    : (lora1276 ? lora1276->readData(incoming) : -1);
    if (state == RADIOLIB_ERR_NONE) {
        rcvmsg = incoming;
        Serial.println("Recived:" + rcvmsg);
        File file = LittleFS.open("/chats.txt", "a");
        file.println(rcvmsg);
        file.close();
        messages.push_back(rcvmsg);
        if (messages.size() > maxMessages) { scrollOffset = messages.size() - maxMessages; }
        update = true;
    } else {
        Serial.printf("LoRa read failed: %d\n", state);
    }
    if (loraRadioVariant == LoRaRadioVariant::SX1262 && lora1262) {
        lora1262->startReceive();
    } else if (lora1276) {
        lora1276->startReceive();
    }
    loraInterruptEnabled = true;
}

// render stuff

void render() {
    if (!update) return;
    tft.setTextSize(FP);
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(0x6DFC);
    if (!intlora) { tft.drawString("Lora Init Failed", 10, 13); }
    Serial.println(String(displayName));
    tft.drawString("USRN: " + String(displayName), 10, 25);

    int yPos = yStart;
    int endLine = scrollOffset + maxMessages;
    if (endLine > messages.size()) endLine = messages.size();
    for (int i = scrollOffset; i < endLine; i++) {
        tft.setTextColor(bruceConfig.priColor);
        tft.drawString(messages[i], 10, yPos);
        yPos += ySpacing;
    }
    update = false;
}

void loadMessages() {
    messages.clear();
    File file = LittleFS.open("/chats.txt", "r");
    while (file.available()) {
        String line = file.readStringUntil('\n');
        messages.push_back(line);
    }
    file.close();
    if (messages.size() > maxMessages) {
        scrollOffset = messages.size() - maxMessages;
    } else {
        scrollOffset = 0;
    }
}

// optional call funcs
void sendmsg() {
    Serial.println("C bttn");
    tft.fillScreen(TFT_BLACK);
    if (!intlora) {
        tft.setTextColor(bruceConfig.priColor);

        tft.setTextColor(TFT_RED);
        tft.setTextSize(FM);
        tft.setCursor(BORDER_PAD_X, tftHeight / 2 - BORDER_PAD_X);
        tft.print("LoRa not init!");

        tft.drawCentreString("LoRa not initialized!", tftWidth / 2, tftHeight / 2, 2);
        delay(1500);
        update = true;
        return;
    }
    msg = keyboard(msg, 256, "Message:");
    if (msg == "\x1B") return;
    msg = String(displayName) + ": " + msg;
    if (msg == "") return;
    Serial.println(msg);
    if (!sendLoraMessage(msg)) {
        update = true;
        return;
    }
    tft.fillScreen(TFT_BLACK);
    update = true;
    File file = LittleFS.open("/chats.txt", "a");
    file.println(msg);
    file.close();

    messages.push_back(msg);
    if (messages.size() > maxMessages) { scrollOffset = messages.size() - maxMessages; }
    msg = "";
}

void upress() {
    Serial.println("Up Pressed");
    if (scrollOffset > 0) {
        scrollOffset--;
        update = true;
    }
}

void downpress() {
    Serial.println("Down Pressed");
    if (scrollOffset < messages.size() - maxMessages) {
        scrollOffset++;
        update = true;
    }
}

static void ensureLoraSettingsLoaded(JsonDocument &doc) {
    const char *probedRadio = boardDefaultLoraRadio();
    const char *probedFreq = boardDefaultLoraFrequency();
    if (!LittleFS.exists("/lora_settings.json")) {
        File file = LittleFS.open("/lora_settings.json", "w");
        doc["LoRa_Frequency"] = probedFreq ? probedFreq : DEFAULT_LORA_FREQUENCY;
        doc["LoRa_Name"] = "BruceTest";
        doc["LoRa_Radio"] = probedRadio ? probedRadio : DEFAULT_LORA_RADIO;
        if (file) {
            serializeJson(doc, file);
            file.close();
        }
        return;
    }

    File file = LittleFS.open("/lora_settings.json", "r");
    if (file) {
        deserializeJson(doc, file);
        file.close();
    }
    bool dirty = false;
    if (!doc["LoRa_Name"].is<const char *>()) {
        doc["LoRa_Name"] = "BruceTest";
        dirty = true;
    }
    if (!doc["LoRa_Frequency"].is<const char *>()) {
        doc["LoRa_Frequency"] = probedFreq ? probedFreq : DEFAULT_LORA_FREQUENCY;
        dirty = true;
    } else if (probedFreq && String(doc["LoRa_Frequency"].as<const char *>()) == "434500000.00" &&
               !s_userOverrodeLoraRadio &&
               (!doc["LoRa_Radio"].is<const char *>() ||
                !String(doc["LoRa_Radio"].as<const char *>()).equalsIgnoreCase(probedRadio ? probedRadio : ""))) {
        doc["LoRa_Frequency"] = probedFreq;
        dirty = true;
    }
    if (probedRadio && !s_userOverrodeLoraRadio) {
        String curRadio = doc["LoRa_Radio"] | "";
        if (!curRadio.equalsIgnoreCase(probedRadio)) {
            doc["LoRa_Radio"] = probedRadio;
            dirty = true;
        }
    } else if (!doc["LoRa_Radio"].is<const char *>()) {
        doc["LoRa_Radio"] = DEFAULT_LORA_RADIO;
        dirty = true;
    }
    if (dirty) {
        File out = LittleFS.open("/lora_settings.json", "w");
        if (out) {
            serializeJson(doc, out);
            out.close();
        }
    }
}

float getConfiguredLoraFreqMHz() {
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    double raw = doc["LoRa_Frequency"].as<String>().toDouble();
    float mhz = (raw > 2000.0) ? (float)(raw / 1000000.0) : (float)raw;
    return (mhz >= 137.0f && mhz <= 1020.0f) ? mhz : 868.0f;
}

const char *getConfiguredLoraRadioName() {
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    String stored = doc["LoRa_Radio"] | (boardDefaultLoraRadio() ? boardDefaultLoraRadio() : DEFAULT_LORA_RADIO);
    if (stored.equalsIgnoreCase("SX1262")) {
        loraRadioVariant = LoRaRadioVariant::SX1262;
        return "SX1262";
    }
    loraRadioVariant = LoRaRadioVariant::SX1276;
    return "SX1276";
}

void selectRadioVariant(JsonDocument &doc) {
    String stored = doc["LoRa_Radio"] | (boardDefaultLoraRadio() ? boardDefaultLoraRadio() : DEFAULT_LORA_RADIO);
    loraRadioVariant = stored.equalsIgnoreCase("SX1262") ? LoRaRadioVariant::SX1262 : LoRaRadioVariant::SX1276;
    std::vector<Option> radioOptions = {
        {"SX1276", []() {}},
        {"SX1262", []() {}}
    };
    int selected = loopOptions(
        radioOptions, MENU_TYPE_SUBMENU, "LoRa Radio", (loraRadioVariant == LoRaRadioVariant::SX1262) ? 1 : 0
    );
    if (selected >= 0) {
        s_userOverrodeLoraRadio = true;
        loraRadioVariant = (selected == 1) ? LoRaRadioVariant::SX1262 : LoRaRadioVariant::SX1276;
        doc["LoRa_Radio"] = (loraRadioVariant == LoRaRadioVariant::SX1262) ? "SX1262" : "SX1276";
        File cfg = LittleFS.open("/lora_settings.json", "w");
        if (cfg) {
            serializeJson(doc, cfg);
            cfg.close();
        }
    }
}

void selectLoraRadioMenu() {
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    selectRadioVariant(doc);
}

void mainloop() {
    long pressStartTime = 0;
    bool isPressing = false;
    bool breakloop = false;
    while (true) {
        render();
        reciveMessage();
        if (breakloop) { break; }
#ifdef HAS_3_BUTTONS
        if (EscPress) {
            long _tmp = millis();

            LongPress = true;
            while (EscPress) {
                if (millis() - _tmp > 200) {
                    // start drawing arc after short delay; animate over 500ms
                    int sweep = 0;
                    long elapsed = millis() - (_tmp + 200);
                    if (elapsed > 0) sweep = 360 * elapsed / 500;
                    if (sweep > 360) sweep = 360;
                    tft.drawArc(
                        tftWidth / 2,
                        tftHeight / 2,
                        25,
                        15,
                        0,
                        sweep,
                        getColorVariation(bruceConfig.priColor),
                        bruceConfig.bgColor
                    );
                }
                vTaskDelay(10 / portTICK_PERIOD_MS);
            }
            // clear arc
            tft.drawArc(
                tftWidth / 2, tftHeight / 2, 25, 15, 0, 360, bruceConfig.bgColor, bruceConfig.bgColor
            );
            LongPress = false;
            // #endif

            // decide short vs long after release
            if (millis() - _tmp > 700) {
                // long press -> exit
                breakloop = true;
            } else {
                // short press -> scroll down; consume flag first
                check(EscPress);
                upress();
            }
        }

        if (check(NextPress)) downpress();
        if (check(SelPress)) sendmsg();
#else

        if (check(NextPress)) downpress();
        if (check(EscPress)) break;
        if (check(PrevPress)) upress();
        if (check(SelPress)) sendmsg();
#endif

        delay(20);
    }
}

void lorachat() {
    if (!LittleFS.exists("/chats.txt")) {
        File file = LittleFS.open("/chats.txt", "w");
        if (file) file.close();
        Serial.println("chat file created :)");
    }
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    displayName = doc["LoRa_Name"].as<String>();
    double BAND = doc["LoRa_Frequency"].as<String>().toDouble();
    String storedRadio = doc["LoRa_Radio"] | "";
    if (storedRadio.equalsIgnoreCase("SX1262")) {
        loraRadioVariant = LoRaRadioVariant::SX1262;
    } else if (storedRadio.equalsIgnoreCase("SX1276")) {
        loraRadioVariant = LoRaRadioVariant::SX1276;
    } else {
        selectRadioVariant(doc);
    }
    float bandMHz = (BAND > 2000.0) ? (float)(BAND / 1000000.0) : (float)BAND;
    if (!(bandMHz >= 137.0f && bandMHz <= 1020.0f)) {
        displayError("Invalid LoRa frequency", true);
        return;
    }
    tft.fillScreen(TFT_BLACK);
    update = true;
    Serial.println("Initializing LoRa...");
    Serial.println(
        "Pins: SCK:" + String(bruceConfigPins.LoRa_bus.sck) +
        " MISO:" + String(bruceConfigPins.LoRa_bus.miso) + " MOSI:" + String(bruceConfigPins.LoRa_bus.mosi) +
        " CS:" + String(bruceConfigPins.LoRa_bus.cs) + " RST:" + String(getLoraResetPin()) +
        " IRQ:" + String(getLoraIrqPin()) + "BAND: " + String(bandMHz) +
        "MHz Radio: " + ((loraRadioVariant == LoRaRadioVariant::SX1262) ? "SX1262" : "SX1276") +
        " DisplayName:  " + displayName
    );

    if (!startLoraRadio(bandMHz)) {
        update = true;
        return;
    }
    tft.setTextWrap(true, true);
    tft.setTextDatum(TL_DATUM);
    loadMessages();
    mainloop();
    clearLoraRadio();
}

// settings
// check the saving and loading
void changeusername() {
    tft.fillScreen(TFT_BLACK);
    String username = keyboard("", 64, "Username:");
    if (username == "" || username == "\x1B") return;
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    doc["LoRa_Name"] = username;
    File file = LittleFS.open("/lora_settings.json", "w");
    if (file) {
        serializeJson(doc, file);
        file.close();
    }
}

void chfreq() {
    JsonDocument doc;
    ensureLoraSettingsLoaded(doc);
    double raw = doc["LoRa_Frequency"].as<String>().toDouble();
    float curMHz = (raw > 2000.0) ? (float)(raw / 1000000.0) : (float)raw;
    if (curMHz < 137.0f || curMHz > 1020.0f) curMHz = 868.000f;

    static constexpr float kLoraPresets[5] = {433.175f, 868.000f, 869.525f, 915.000f, 923.200f};
    static const char *kLoraLabels[5] = {
        "433.175 MHz (433)",
        "868.000 MHz (EU868)",
        "869.525 MHz (Mesh EU)",
        "915.000 MHz (US/AU915)",
        "923.200 MHz (AS923)",
    };

    int defaultIdx = 5;
    for (int i = 0; i < 5; i++) {
        if (fabsf(curMHz - kLoraPresets[i]) < 0.05f) {
            defaultIdx = i;
            break;
        }
    }

    int action = 0;
    double chosenMHz = curMHz;
    options.clear();
    for (int i = 0; i < 5; i++) {
        options.push_back(
            {kLoraLabels[i],
             [&, i]() {
                 chosenMHz = kLoraPresets[i];
                 action = 1;
             }}
        );
    }
    options.push_back({"Custom Input...", [&]() { action = 2; }});
    options.push_back({"Back", [&]() { action = 0; }});
    loopOptions(options, MENU_TYPE_SUBMENU, "LoRa Frequency", defaultIdx);
    options.clear();

    if (action == 2) {
        tft.fillScreen(TFT_BLACK);
        char buf[16];
        snprintf(buf, sizeof(buf), "%.3f", curMHz);
        String freq = num_keyboard(buf, 12, "Frequency (MHz):");
        if (freq == "\x1B" || freq.length() == 0) return;
        double parsed = freq.toDouble();
        if (!(parsed >= 137.0 && parsed <= 1020.0)) {
            displayError("Invalid LoRa freq");
            return;
        }
        chosenMHz = parsed;
        action = 1;
    }

    if (action == 1) {
        char hzBuf[20];
        snprintf(hzBuf, sizeof(hzBuf), "%.2f", chosenMHz * 1000000.0);
        doc["LoRa_Frequency"] = hzBuf;
        File file = LittleFS.open("/lora_settings.json", "w");
        if (file) {
            serializeJson(doc, file);
            file.close();
        }
    }
}
#endif
