/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2020 Reinhard Panhuber
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

/* plot_audio_samples.py requires following modules:
 * $ sudo apt install libportaudio
 * $ pip3 install sounddevice matplotlib
 *
 * Then run
 * $ python3 plot_audio_samples.py
 */

#include "main.h"

#include "pico/microphone_array_i2s.h"
#include "pico/sk9822.h"
#include "usb_led_control.h"

#include "bsp/board_api.h"
#include "tusb.h"
#include "tusb_config.h"

//--------------------------------------------------------------------+
// MACRO CONSTANT TYPEDEF PROTYPES
//--------------------------------------------------------------------+
#define AUDIO_SAMPLE_RATE CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE
#define SAMPLE_BUFFER_SIZE  (AUDIO_SAMPLE_RATE/1000)
// Keep 16 complete DMA blocks (16 ms at 16 kHz), plus the ring's sentinel byte.
#define I2S_RING_BUFFER_SIZE (16 * SIZEOF_HALF_DMA_BUFFER_IN_BYTES + 1)

#define FIXED_MIC_GAIN 8

/* Blink pattern
 * - 250 ms  : device not mounted
 * - 1000 ms : device mounted
 * - 2500 ms : device is suspended
 */
enum {
  BLINK_NOT_MOUNTED = 250,
  BLINK_MOUNTED = 1000,
  BLINK_SUSPENDED = 2500,
};

uint32_t sampFreq;
uint8_t clkValid;

audio_control_range_4_n_t(1) sampleFreqRng;
static uint32_t blink_interval_ms = BLINK_NOT_MOUNTED;

#if CFG_TUD_AUDIO_ENABLE_ENCODING
// Each buffer contains one stereo pair from a microphone data line.
uint32_t usb_audio_buffer[CFG_TUD_AUDIO_FUNC_1_N_TX_SUPP_SW_FIFO][CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX*(CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE/1000)/CFG_TUD_AUDIO_FUNC_1_N_TX_SUPP_SW_FIFO];
#else
// Eight interleaved output channels, one millisecond per batch.
uint32_t usb_audio_buffer[CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX*CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE/1000];
#endif

void led_blinking_task(void);
void audio_task(void);

//-------------------------
// callback functions
//-------------------------
void usb_microphone_current_status_set_handler(uint32_t blink_interval_ms_in);
uint32_t i2s_to_usb_32b_sample_convert(uint32_t sample);
//-------------------------

// Pointer to I2S handler
microphone_array_i2s_obj_t* i2s0 = NULL;
static bool audio_streaming = false;

static sk9822_config led_config = {
    .led_strip_id = 0,
    .pio = pio1,
    .pin_clk = LED_PIN_CLK,
    .pin_din = LED_PIN_DIN,
    .num_of_pixels = N_LEDS,
};

static sk9822_obj *led_strip = NULL;

void refresh_i2s_connections()
{
  i2s0 = create_microphone_array_i2s(0, PIN_SCK, PIN_SD0, BPS, I2S_RING_BUFFER_SIZE, RATE);
}

/*------------- MAIN -------------*/
int main(void) {

  board_init();

  led_strip = init_sk9822(&led_config);
  usb_led_control_init(led_strip, N_LEDS, BRIGHTNESS);

  // init device stack on configured roothub port
  tud_init(BOARD_TUD_RHPORT);

  if (board_init_after_tusb) {
    board_init_after_tusb();
  }

  refresh_i2s_connections();

  // Init values
  sampFreq = AUDIO_SAMPLE_RATE;
  clkValid = 1;

  sampleFreqRng.wNumSubRanges = 1;
  sampleFreqRng.subrange[0].bMin = AUDIO_SAMPLE_RATE;
  sampleFreqRng.subrange[0].bMax = AUDIO_SAMPLE_RATE;
  sampleFreqRng.subrange[0].bRes = 0;

  while (1) {
    audio_task();
    tud_task();// tinyusb device task
    led_blinking_task();
    usb_led_control_task();
  }
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+

// Invoked when device is mounted
void tud_mount_cb(void) {
  usb_microphone_current_status_set_handler(BLINK_MOUNTED);
}

// Invoked when device is unmounted
void tud_umount_cb(void) {
  audio_streaming = false;
  usb_microphone_current_status_set_handler(BLINK_NOT_MOUNTED);
}

// Invoked when usb bus is suspended
// remote_wakeup_en : if host allow us  to perform remote wakeup
// Within 7ms, device must draw an average of current less than 2.5 mA from bus
void tud_suspend_cb(bool remote_wakeup_en) {
  (void) remote_wakeup_en;
  usb_microphone_current_status_set_handler(BLINK_SUSPENDED);
}

// Invoked when usb bus is resumed
void tud_resume_cb(void) {
  usb_microphone_current_status_set_handler(tud_mounted() ? BLINK_MOUNTED : BLINK_NOT_MOUNTED);
}

//--------------------------------------------------------------------+
// Application Callback API Implementations
//--------------------------------------------------------------------+

// Invoked when audio class specific set request received for an EP
bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff) {
  (void) rhport;
  (void) p_request;
  (void) pBuff;
  return false;
}

// Invoked when audio class specific set request received for an interface
bool tud_audio_set_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff) {
  (void) rhport;
  (void) p_request;
  (void) pBuff;
  return false;
}

// Invoked when audio class specific set request received for an entity
bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff) {
  (void) rhport;
  (void) p_request;
  (void) pBuff;
  return false;
}

// Invoked when audio class specific get request received for an EP
bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
  (void) rhport;
  (void) p_request;
  return false;
}

// Invoked when audio class specific get request received for an interface
bool tud_audio_get_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
  (void) rhport;
  (void) p_request;
  return false;
}

// Invoked when audio class specific get request received for an entity
bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request) {
  (void) rhport;

  // Page 91 in UAC2 specification
  uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
  // uint8_t itf = TU_U16_LOW(p_request->wIndex);       // Since we have only one audio function implemented, we do not need the itf value
  uint8_t entityID = TU_U16_HIGH(p_request->wIndex);

  // Input terminal (Microphone input)
  if (entityID == 1) {
    switch (ctrlSel) {
      case AUDIO_TE_CTRL_CONNECTOR: {
        // The terminal connector control only has a get request with only the CUR attribute.
        audio_desc_channel_cluster_t ret;

        // Those are dummy values for now
        ret.bNrChannels = CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX;
        ret.bmChannelConfig = (audio_channel_config_t) 0;
        ret.iChannelNames = 0;


        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, (void *) &ret, sizeof(ret));
      } break;

        // Unknown/Unsupported control selector
      default:
        TU_BREAKPOINT();
        return false;
    }
  }

  // Clock Source unit
  if (entityID == 4) {
    switch (ctrlSel) {
      case AUDIO_CS_CTRL_SAM_FREQ:
        switch (p_request->bRequest) {
          case AUDIO_CS_REQ_CUR:
            // Buffered control transfer is needed for IN flow control to work
            return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &sampFreq, sizeof(sampFreq));

          case AUDIO_CS_REQ_RANGE:
            return tud_control_xfer(rhport, p_request, &sampleFreqRng, sizeof(sampleFreqRng));

            // Unknown/Unsupported control
          default:
            TU_BREAKPOINT();
            return false;
        }
        break;

      case AUDIO_CS_CTRL_CLK_VALID:
        // Only cur attribute exists for this request
        return tud_control_xfer(rhport, p_request, &clkValid, sizeof(clkValid));

      // Unknown/Unsupported control
      default:
        TU_BREAKPOINT();
        return false;
    }
  }

  return false;// Yet not implemented
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
  (void) rhport;
  if (TU_U16_LOW(p_request->wIndex) == 1) {
    audio_streaming = TU_U16_LOW(p_request->wValue) != 0;
  }
  return true;
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
  (void) rhport;
  if (TU_U16_LOW(p_request->wIndex) == 1) audio_streaming = false;
  return true;
}

//--------------------------------------------------------------------+
// BLINKING TASK
//--------------------------------------------------------------------+
void led_blinking_task(void) {
  static uint32_t start_ms = 0;
  static bool led_state = false;

  // Blink every interval ms
  if (board_millis() - start_ms < blink_interval_ms) return;// not enough time
  start_ms += blink_interval_ms;

  board_led_write(led_state);
  led_state = 1 - led_state;// toggle
}

//-------------------------
// callback functions
//-------------------------
void usb_microphone_current_status_set_handler(uint32_t blink_interval_ms_in)
{
  blink_interval_ms = blink_interval_ms_in;
}

// Feed TinyUSB from captured data, independently of the host's USB frame clock.
// Its IN flow control can then send 15/16/17 frames to track the I2S sample clock.
void audio_task(void)
{
  if (i2s0 == NULL) return;

  bool streaming = audio_streaming && tud_mounted() && !tud_suspended();
  size_t frames_to_read = SAMPLE_BUFFER_SIZE;
  if (streaming) {
#if CFG_TUD_AUDIO_ENABLE_ENCODING
    for (uint8_t ch = 0; ch < CFG_TUD_AUDIO_FUNC_1_N_TX_SUPP_SW_FIFO; ch++) {
      tu_fifo_t *fifo = tud_audio_get_tx_support_ff(ch);
      if (fifo == NULL) return;
      size_t free_frames = tu_fifo_remaining(fifo) /
          (CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * CFG_TUD_AUDIO_FUNC_1_CHANNEL_PER_FIFO_TX);
      if (frames_to_read > free_frames) frames_to_read = free_frames;
    }
#else
    tu_fifo_t *fifo = tud_audio_get_ep_in_ff();
    if (fifo == NULL) return;
    size_t free_frames = tu_fifo_remaining(fifo) /
        (CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX);
    if (frames_to_read > free_frames) frames_to_read = free_frames;
#endif
  }
  if (frames_to_read == 0) return;

  i2s_audio_sample buffer[SAMPLE_BUFFER_SIZE];
  int num_bytes_read = microphone_array_i2s_read_available(i2s0, buffer,
      frames_to_read * sizeof(buffer[0]));
  // Also drain capture while stopped/suspended so a new recording gets fresh data.
  if (num_bytes_read <= 0 || !streaming) return;
  size_t num_of_frames_read = (size_t)num_bytes_read / sizeof(buffer[0]);

#if CFG_TUD_AUDIO_ENABLE_ENCODING
  for (size_t i = 0; i < num_of_frames_read; i++) {
    i2s_audio_sample sample = decode_sample(&buffer[i]);
    usb_audio_buffer[0][i*2+0] = i2s_to_usb_32b_sample_convert(sample.sample_l[0]);
    usb_audio_buffer[0][i*2+1] = i2s_to_usb_32b_sample_convert(sample.sample_r[0]);
    usb_audio_buffer[1][i*2+0] = i2s_to_usb_32b_sample_convert(sample.sample_l[1]);
    usb_audio_buffer[1][i*2+1] = i2s_to_usb_32b_sample_convert(sample.sample_r[1]);
    usb_audio_buffer[2][i*2+0] = i2s_to_usb_32b_sample_convert(sample.sample_l[2]);
    usb_audio_buffer[2][i*2+1] = i2s_to_usb_32b_sample_convert(sample.sample_r[2]);
    // MIC_DAT3 has only the center microphone, strapped to the I2S right slot.
    // Expose it as logical channel 7 and leave channel 8 unused.
    usb_audio_buffer[3][i*2+0] = i2s_to_usb_32b_sample_convert(sample.sample_r[3]);
    usb_audio_buffer[3][i*2+1] = 0;
  }
  uint16_t bytes_per_fifo = (uint16_t)(num_of_frames_read *
      CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * CFG_TUD_AUDIO_FUNC_1_CHANNEL_PER_FIFO_TX);
  for (uint8_t ch = 0; ch < CFG_TUD_AUDIO_FUNC_1_N_TX_SUPP_SW_FIFO; ch++) {
    tud_audio_write_support_ff(ch, usb_audio_buffer[ch], bytes_per_fifo);
  }
#else
  for (size_t i = 0; i < num_of_frames_read; i++) {
    i2s_audio_sample sample = decode_sample(&buffer[i]);
    usb_audio_buffer[i*8+0] = i2s_to_usb_32b_sample_convert(sample.sample_l[0]);
    usb_audio_buffer[i*8+1] = i2s_to_usb_32b_sample_convert(sample.sample_r[0]);
    usb_audio_buffer[i*8+2] = i2s_to_usb_32b_sample_convert(sample.sample_l[1]);
    usb_audio_buffer[i*8+3] = i2s_to_usb_32b_sample_convert(sample.sample_r[1]);
    usb_audio_buffer[i*8+4] = i2s_to_usb_32b_sample_convert(sample.sample_l[2]);
    usb_audio_buffer[i*8+5] = i2s_to_usb_32b_sample_convert(sample.sample_r[2]);
    // MIC_DAT3 has only the center microphone, strapped to the I2S right slot.
    // Expose it as logical channel 7 and leave channel 8 unused.
    usb_audio_buffer[i*8+6] = i2s_to_usb_32b_sample_convert(sample.sample_r[3]);
    usb_audio_buffer[i*8+7] = 0;
  }
  uint16_t bytes_to_write = (uint16_t)(num_of_frames_read *
      CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX);
  tud_audio_write(usb_audio_buffer, bytes_to_write);
#endif
}

uint32_t i2s_to_usb_32b_sample_convert(uint32_t sample){
  // The PIO shifts in the whole 32-bit I2S slot, so the mic's 24-bit word arrives
  // left-justified: it already is a signed 32-bit sample (no 24-bit sign extension).
  int64_t sample_tmp = (int64_t)(int32_t)sample * FIXED_MIC_GAIN;
  if (sample_tmp > INT32_MAX) sample_tmp = INT32_MAX;
  if (sample_tmp < INT32_MIN) sample_tmp = INT32_MIN;
  return (uint32_t)(int32_t)sample_tmp;
}
