#include "usb_led_control.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "bsp/board_api.h"
#include "tusb.h"

#define USB_LED_MAX_PIXELS 32
#define USB_LED_BYTES_PER_PIXEL 4
#define USB_LED_MIN_INTERVAL_MS 5
#define USB_LED_MAX_INTERVAL_MS 5000
#define USB_LED_DEFAULT_INTERVAL_MS 40

typedef struct {
  sk9822_obj *strip;
  uint8_t led_count;
  uint8_t mode;
  uint8_t brightness;
  uint8_t red;
  uint8_t green;
  uint8_t blue;
  uint8_t ring_position;
  uint8_t demo_hue;
  uint8_t startup_steps_remaining;
  uint16_t interval_ms;
  uint32_t last_update_ms;
  bool dirty;
  sk9822_pixel frame[USB_LED_MAX_PIXELS];
} usb_led_context_t;

static usb_led_context_t led;
static uint8_t control_buffer[USB_LED_MAX_PIXELS * USB_LED_BYTES_PER_PIXEL];
static uint8_t state_buffer[USB_LED_STATE_SIZE];
static uint8_t pending_request;

static uint8_t clamp_brightness(uint8_t value) {
  return value > 31 ? 31 : value;
}

static bool interval_is_valid(uint16_t interval_ms) {
  return interval_ms >= USB_LED_MIN_INTERVAL_MS &&
         interval_ms <= USB_LED_MAX_INTERVAL_MS;
}

static bool mode_is_valid(uint16_t mode) {
  return mode <= USB_LED_MODE_DEMO;
}

static void color_wheel(uint8_t position, uint8_t *red, uint8_t *green,
                        uint8_t *blue) {
  if (position < 85) {
    *red = (uint8_t)(255 - position * 3);
    *green = (uint8_t)(position * 3);
    *blue = 0;
  } else if (position < 170) {
    position = (uint8_t)(position - 85);
    *red = 0;
    *green = (uint8_t)(255 - position * 3);
    *blue = (uint8_t)(position * 3);
  } else {
    position = (uint8_t)(position - 170);
    *red = (uint8_t)(position * 3);
    *green = 0;
    *blue = (uint8_t)(255 - position * 3);
  }
}

static void render_ring(uint8_t red, uint8_t green, uint8_t blue) {
  set_all_pixels_sk9822(led.strip, 0, 0, 0, led.brightness);

  // A bright head and two progressively dimmer trailing pixels.
  static const uint8_t scale[] = {255, 110, 35};
  for (uint8_t tail = 0; tail < sizeof(scale); tail++) {
    uint8_t pixel = (uint8_t)((led.ring_position + led.led_count - tail) %
                              led.led_count);
    set_pixel_sk9822(led.strip, pixel,
                     (uint8_t)(((uint16_t)red * scale[tail]) / 255),
                     (uint8_t)(((uint16_t)green * scale[tail]) / 255),
                     (uint8_t)(((uint16_t)blue * scale[tail]) / 255),
                     led.brightness);
  }
  show_non_blocking_sk9822(led.strip);
  led.ring_position = (uint8_t)((led.ring_position + 1) % led.led_count);
}

static void render_static_mode(void) {
  switch (led.mode) {
    case USB_LED_MODE_OFF:
      set_all_pixels_sk9822(led.strip, 0, 0, 0, 0);
      break;

    case USB_LED_MODE_SOLID:
      set_all_pixels_sk9822(led.strip, led.red, led.green, led.blue,
                            led.brightness);
      break;

    case USB_LED_MODE_FRAME:
      for (uint8_t pixel = 0; pixel < led.led_count; pixel++) {
        sk9822_pixel value = led.frame[pixel];
        set_pixel_sk9822(led.strip, pixel, value.r, value.g, value.b,
                         value.brightness);
      }
      break;

    default:
      return;
  }

  show_non_blocking_sk9822(led.strip);
  led.dirty = false;
}

static void fill_state_buffer(void) {
  state_buffer[0] = USB_LED_PROTOCOL_VERSION;
  state_buffer[1] = led.led_count;
  state_buffer[2] = led.mode;
  state_buffer[3] = led.brightness;
  state_buffer[4] = led.red;
  state_buffer[5] = led.green;
  state_buffer[6] = led.blue;
  state_buffer[7] = 0;
  state_buffer[8] = (uint8_t)led.interval_ms;
  state_buffer[9] = (uint8_t)(led.interval_ms >> 8);
  uint16_t frame_size = (uint16_t)(led.led_count * USB_LED_BYTES_PER_PIXEL);
  state_buffer[10] = (uint8_t)frame_size;
  state_buffer[11] = (uint8_t)(frame_size >> 8);
}

static bool apply_control_data(uint8_t request) {
  switch (request) {
    case USB_LED_REQ_SET_SOLID:
      led.red = control_buffer[0];
      led.green = control_buffer[1];
      led.blue = control_buffer[2];
      led.brightness = clamp_brightness(control_buffer[3]);
      led.mode = USB_LED_MODE_SOLID;
      led.dirty = true;
      return true;

    case USB_LED_REQ_SET_RING: {
      uint16_t interval_ms =
          (uint16_t)(control_buffer[4] | ((uint16_t)control_buffer[5] << 8));
      if (!interval_is_valid(interval_ms)) return false;
      led.red = control_buffer[0];
      led.green = control_buffer[1];
      led.blue = control_buffer[2];
      led.brightness = clamp_brightness(control_buffer[3]);
      led.interval_ms = interval_ms;
      led.mode = USB_LED_MODE_RING;
      led.last_update_ms = board_millis() - led.interval_ms;
      return true;
    }

    case USB_LED_REQ_SET_PIXEL: {
      uint8_t pixel = control_buffer[0];
      if (pixel >= led.led_count) return false;
      led.frame[pixel].r = control_buffer[1];
      led.frame[pixel].g = control_buffer[2];
      led.frame[pixel].b = control_buffer[3];
      led.frame[pixel].brightness = clamp_brightness(control_buffer[4]);
      led.brightness = led.frame[pixel].brightness;
      led.mode = USB_LED_MODE_FRAME;
      led.dirty = true;
      return true;
    }

    case USB_LED_REQ_SET_FRAME:
      for (uint8_t pixel = 0; pixel < led.led_count; pixel++) {
        size_t offset = (size_t)pixel * USB_LED_BYTES_PER_PIXEL;
        led.frame[pixel].r = control_buffer[offset];
        led.frame[pixel].g = control_buffer[offset + 1];
        led.frame[pixel].b = control_buffer[offset + 2];
        led.frame[pixel].brightness =
            clamp_brightness(control_buffer[offset + 3]);
      }
      if (led.led_count > 0) led.brightness = led.frame[0].brightness;
      led.mode = USB_LED_MODE_FRAME;
      led.dirty = true;
      return true;

    default:
      return false;
  }
}

void usb_led_control_init(sk9822_obj *strip, uint8_t led_count,
                          uint8_t default_brightness) {
  memset(&led, 0, sizeof(led));
  led.strip = strip;
  led.led_count = led_count > USB_LED_MAX_PIXELS ? USB_LED_MAX_PIXELS : led_count;
  led.mode = USB_LED_MODE_DEMO;
  led.brightness = clamp_brightness(default_brightness);
  led.red = 255;
  led.interval_ms = USB_LED_DEFAULT_INTERVAL_MS;
  // At power-up, show one revolution as a short hardware check and then turn
  // the LEDs off. A host-issued DEMO command runs continuously.
  led.startup_steps_remaining = led.led_count;
  led.last_update_ms = board_millis() - led.interval_ms;
}

void usb_led_control_task(void) {
  if (led.strip == NULL || led.led_count == 0) return;

  if (led.mode == USB_LED_MODE_OFF || led.mode == USB_LED_MODE_SOLID ||
      led.mode == USB_LED_MODE_FRAME) {
    if (led.dirty) render_static_mode();
    return;
  }

  uint32_t now_ms = board_millis();
  if (now_ms - led.last_update_ms < led.interval_ms) return;
  led.last_update_ms = now_ms;

  if (led.mode == USB_LED_MODE_RING) {
    render_ring(led.red, led.green, led.blue);
  } else if (led.mode == USB_LED_MODE_DEMO) {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
    color_wheel(led.demo_hue++, &red, &green, &blue);
    render_ring(red, green, blue);
    if (led.startup_steps_remaining > 0 &&
        --led.startup_steps_remaining == 0) {
      led.mode = USB_LED_MODE_OFF;
      led.dirty = true;
    }
  }
}

// TinyUSB routes device-recipient vendor requests here even though the device
// has no vendor-class interface.  OUT payloads are committed only after their
// data stage completes successfully.
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                tusb_control_request_t const *request) {
  if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR ||
      request->bmRequestType_bit.recipient != TUSB_REQ_RCPT_DEVICE) {
    return false;
  }

  if (stage == CONTROL_STAGE_DATA) {
    if (request->bmRequestType_bit.direction == TUSB_DIR_IN) return true;
    return apply_control_data(pending_request);
  }
  if (stage == CONTROL_STAGE_ACK) return true;

  if (request->bRequest == USB_LED_REQ_GET_STATE) {
    if (request->bmRequestType_bit.direction != TUSB_DIR_IN ||
        request->wLength != USB_LED_STATE_SIZE) {
      return false;
    }
    fill_state_buffer();
    return tud_control_xfer(rhport, request, state_buffer, sizeof(state_buffer));
  }

  if (request->bmRequestType_bit.direction != TUSB_DIR_OUT) return false;

  switch (request->bRequest) {
    case USB_LED_REQ_SET_MODE:
      if (request->wLength != 0 || !mode_is_valid(request->wValue)) return false;
      led.mode = (uint8_t)request->wValue;
      led.startup_steps_remaining = 0;
      led.dirty = true;
      led.last_update_ms = board_millis() - led.interval_ms;
      return tud_control_status(rhport, request);

    case USB_LED_REQ_SET_BRIGHTNESS:
      if (request->wLength != 0 || request->wValue > 31) return false;
      led.brightness = (uint8_t)request->wValue;
      if (led.mode == USB_LED_MODE_FRAME) {
        for (uint8_t pixel = 0; pixel < led.led_count; pixel++) {
          led.frame[pixel].brightness = led.brightness;
        }
      }
      led.dirty = true;
      return tud_control_status(rhport, request);

    case USB_LED_REQ_SET_INTERVAL:
      if (request->wLength != 0 || !interval_is_valid(request->wValue)) {
        return false;
      }
      led.interval_ms = request->wValue;
      led.last_update_ms = board_millis() - led.interval_ms;
      return tud_control_status(rhport, request);

    case USB_LED_REQ_SET_SOLID:
      if (request->wLength != 4) return false;
      break;

    case USB_LED_REQ_SET_RING:
      if (request->wLength != 6) return false;
      break;

    case USB_LED_REQ_SET_PIXEL:
      if (request->wLength != 5) return false;
      break;

    case USB_LED_REQ_SET_FRAME:
      if (request->wLength != led.led_count * USB_LED_BYTES_PER_PIXEL) {
        return false;
      }
      break;

    default:
      return false;
  }

  pending_request = request->bRequest;
  return tud_control_xfer(rhport, request, control_buffer, request->wLength);
}
