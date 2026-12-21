
// #ifndef __LORA_MENU_H__
// #define __LORA_MENU_H__
#ifndef __LORA_RF_H__
#define __LORA_RF_H__
#if !defined(LITE_VERSION)
#include "HWCDC.h"
void lorachat();
void loraconf();
void changeusername();
void chfreq();
void selectLoraRadioMenu();
float getConfiguredLoraFreqMHz();
const char *getConfiguredLoraRadioName();
void clearLoraRadio();
#endif
#endif
