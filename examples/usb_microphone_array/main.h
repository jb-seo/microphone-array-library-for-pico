#ifndef MAIN__H
#define MAIN__H

#include <stdint.h>

#include "decimator.h"

//-------------------------
// I2s defines
//-------------------------
#ifndef PIN_SCK
    #define PIN_SCK 0
#endif //PIN_SCK

#ifndef PIN_WS
    #define PIN_WS (PIN_SCK+1) // needs to be PIN_SCK +1
#endif //PIN_WS

#ifndef PIN_SD0
    #define PIN_SD0 6 // MIC_D0..D3 use consecutive GPIOs GP6..GP9
#endif //PIN_SD0

#ifndef PIN_SD1
    #define PIN_SD1 (PIN_SD0 + 1)  // needs to be PIN_SD0 +1
#endif //PIN_SD1

#ifndef PIN_SD2
    #define PIN_SD2 (PIN_SD1 + 1)  // needs to be PIN_SD1 +1
#endif //PIN_SD2

#ifndef PIN_SD3
    #define PIN_SD3 (PIN_SD2 + 1)  // needs to be PIN_SD2 +1
#endif //PIN_SD3

#ifndef BPS
    #define BPS 32 // 24 is not valid in this implementation, but INMP441 outputs 24 bits samples
#endif //BPS

// I2S capture rate. The mics run at twice the USB rate and decimator.c brings
// it back down, so their own filter edge (~0.42 fs) moves above the USB band.
#ifndef RATE
    #define RATE (CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE * DECIMATOR_FACTOR)
#endif //RATE

#ifndef LED_PIN_CLK
    #define LED_PIN_CLK 15
#endif //LED_PIN_CLK

#ifndef LED_PIN_DIN
    #define LED_PIN_DIN 14
#endif //LED_PIN_DIN

#ifndef N_LEDS
    #define N_LEDS 12
#endif //N_LEDS

// Global brightness value 0->31
#ifndef BRIGHTNESS
    #define BRIGHTNESS 15
#endif //BRIGHTNESS

typedef int32_t usb_audio_sample;

//-------------------------

#endif //MAIN__H
