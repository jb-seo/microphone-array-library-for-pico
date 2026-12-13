#pragma once

#include <stdint.h>

#include "pico/sk9822.h"

// Device-level vendor requests handled on USB endpoint zero.  No additional
// USB interface or endpoint is required, so these requests do not consume any
// of the microphone's isochronous bandwidth.
enum {
  USB_LED_REQ_GET_STATE = 0x00,
  USB_LED_REQ_SET_MODE = 0x01,
  USB_LED_REQ_SET_SOLID = 0x02,
  USB_LED_REQ_SET_RING = 0x03,
  USB_LED_REQ_SET_PIXEL = 0x04,
  USB_LED_REQ_SET_FRAME = 0x05,
  USB_LED_REQ_SET_BRIGHTNESS = 0x06,
  USB_LED_REQ_SET_INTERVAL = 0x07,
};

enum {
  USB_LED_MODE_OFF = 0,
  USB_LED_MODE_SOLID = 1,
  USB_LED_MODE_RING = 2,
  USB_LED_MODE_FRAME = 3,
  USB_LED_MODE_DEMO = 4,
};

#define USB_LED_PROTOCOL_VERSION 1
#define USB_LED_STATE_SIZE 12

void usb_led_control_init(sk9822_obj *strip, uint8_t led_count,
                          uint8_t default_brightness);
void usb_led_control_task(void);
