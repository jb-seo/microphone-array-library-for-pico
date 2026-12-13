"""Run the production ring-buffer/audio-task functions with a fake USB sink.

Usage: python tests/audio_pipeline_regression.py --cc cc
       python tests/audio_pipeline_regression.py --cc cl  (MSVC developer shell)

Hardware setup is excluded; the functions under test are extracted unchanged
from the firmware sources, compiled for the host, and exercised in both USB
encoding modes. This does not simulate DMA interrupt timing or the USB hardware.
"""

import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(rf"^[\w* ]+\b{re.escape(name)}\([^;]*?\)\s*\{{", source, re.M)
    if not match:
        raise ValueError(f"Function not found: {name}")
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + "\n"


def define(source, name):
    return re.search(rf"^#define {name}\s+[^\n]+", source, re.M).group() + "\n"


PRELUDE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define STATIC static
#define __dmb() ((void)0)
#define SAMPLE_BUFFER_SIZE (CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE / 1000)
#define CFG_TUD_AUDIO_FUNC_1_CHANNEL_PER_FIFO_TX 2
#define CFG_TUD_AUDIO_FUNC_1_N_TX_SUPP_SW_FIFO 4
typedef struct {
    ring_buf_t ring_buffer;
    uint8_t *ring_buffer_storage;
    uint32_t dma_overflow_count, dma_overflow_bytes;
} microphone_array_i2s_obj_t;
static microphone_array_i2s_obj_t mic;
static microphone_array_i2s_obj_t *i2s0 = &mic;
static uint8_t storage[I2S_RING_BUFFER_SIZE];
static bool audio_streaming, mounted = true, suspended;
typedef struct { uint16_t remaining; } tu_fifo_t;
static tu_fifo_t fifo[4];
static uint8_t captured[4][512];
static uint16_t written[4];
static bool tud_mounted(void) { return mounted; }
static bool tud_suspended(void) { return suspended; }
static tu_fifo_t *tud_audio_get_ep_in_ff(void) { return &fifo[0]; }
static tu_fifo_t *tud_audio_get_tx_support_ff(uint8_t ch) { return &fifo[ch]; }
static uint16_t tu_fifo_remaining(tu_fifo_t *ff) { return ff->remaining; }
static uint16_t tud_audio_write_support_ff(uint8_t ch, const void *data, uint16_t len) {
    assert(len <= fifo[ch].remaining);
    assert(len <= sizeof(captured[ch]));
    memcpy(captured[ch], data, len);
    written[ch] = len;
    fifo[ch].remaining -= len;
    return len;
}
static uint16_t tud_audio_write(const void *data, uint16_t len) {
    return tud_audio_write_support_ff(0, data, len);
}
"""

CHECKS = r"""
static void reset(void) {
    memset(&mic, 0, sizeof(mic));
    mic.ring_buffer_storage = storage;
    ringbuf_init(&mic.ring_buffer, storage, sizeof(storage));
    memset(written, 0, sizeof(written));
    memset(captured, 0, sizeof(captured));
    for (int i = 0; i < 4; i++) fifo[i].remaining = 512;
    audio_streaming = true; mounted = true; suspended = false;
}

int main(void) {
    uint8_t block[SIZEOF_HALF_DMA_BUFFER_IN_BYTES], out[sizeof(block)];
    reset();
    assert(microphone_array_i2s_read_available(&mic, out, sizeof(out)) == 0);
    assert(microphone_array_i2s_read_available(&mic, NULL, 0) == 0);
    assert(microphone_array_i2s_read_available(NULL, out, sizeof(out)) == -2);
    assert(microphone_array_i2s_read_available(&mic, NULL, 32) == -2);
    assert(microphone_array_i2s_read_available(&mic, out, 4) == -2);
    memset(block, 0x5a, sizeof(block));
    assert(ringbuf_write(&mic.ring_buffer, block, 31));
    assert(microphone_array_i2s_read_available(&mic, out, 32) == 0);
    assert(ringbuf_available_data(&mic.ring_buffer) == 31);
    assert(ringbuf_write(&mic.ring_buffer, block, 1));
    assert(microphone_array_i2s_read_available(&mic, out, 64) == 32);
    assert(memcmp(out, block, 32) == 0);

    // A 16 ms consumer stall fits exactly; the seventeenth block is dropped whole.
    reset();
    for (int i = 0; i < 17; i++) {
        memset(block, i, sizeof(block));
        empty_dma(&mic, block);
    }
    assert(mic.dma_overflow_count == 1);
    assert(mic.dma_overflow_bytes == sizeof(block));
    for (int i = 0; i < 16; i++) {
        assert(microphone_array_i2s_read_available(&mic, out, sizeof(out)) == sizeof(out));
        for (size_t j = 0; j < sizeof(out); j++) assert(out[j] == i);
    }

    // Wrap in the middle of a frame: the extra sentinel byte makes this frequent.
    reset();
    for (int i = 0; i < 10000; i++) {
        for (size_t j = 0; j < sizeof(block); j++) block[j] = (uint8_t)(i + j);
        empty_dma(&mic, block);
        assert(microphone_array_i2s_read_available(&mic, out, 224) == 224);
        assert(microphone_array_i2s_read_available(&mic, out + 224, 288) == 288);
        assert(memcmp(out, block, sizeof(block)) == 0);
    }
    assert(mic.dma_overflow_count == 0);

    // No data means no write and no wait. A full USB FIFO must not consume I2S.
    reset();
    audio_task();
    assert(written[0] == 0);
    memset(block, 0, sizeof(block));
    empty_dma(&mic, block);
    for (int i = 0; i < 4; i++) fifo[i].remaining = 0;
    audio_task();
    assert(ringbuf_available_data(&mic.ring_buffer) == sizeof(block));
    assert(written[0] == 0);

    // With room for three frames, send exactly three and retain the other 13.
    for (int i = 0; i < 4; i++) fifo[i].remaining =
        CFG_TUD_AUDIO_ENABLE_ENCODING ? 3 * 8 : 3 * 32;
    audio_task();
    assert(written[0] == (CFG_TUD_AUDIO_ENABLE_ENCODING ? 24 : 96));
    assert(ringbuf_available_data(&mic.ring_buffer) == 13 * 32);
    memset(written, 0, sizeof(written));
    for (int i = 0; i < 4; i++) fifo[i].remaining = 512;
    audio_task();
    assert(written[0] == (CFG_TUD_AUDIO_ENABLE_ENCODING ? 104 : 416));
    assert(ringbuf_available_data(&mic.ring_buffer) == 0);
    memset(written, 0, sizeof(written));
    audio_task();
    assert(written[0] == 0); // Never replay the previous buffer on an underrun.

    // Idle, disconnected and suspended captures are discarded, never queued.
    for (int state = 0; state < 3; state++) {
        reset();
        empty_dma(&mic, block);
        audio_streaming = state != 0;
        mounted = state != 1;
        suspended = state == 2;
        audio_task();
        assert(ringbuf_available_data(&mic.ring_buffer) == 0);
        assert(written[0] == 0);
    }

    // One known raw frame: SD0 carries INT32_MIN on left and zero on right.
    // Check channel order and that every FIFO receives only one complete frame.
    reset();
    memset(block, 0, sizeof(block));
    uint32_t raw_word = UINT32_C(0x10000000);
    memcpy(block, &raw_word, sizeof(raw_word));
    assert(ringbuf_write(&mic.ring_buffer, block, 32));
    audio_task();
    assert(written[0] == (CFG_TUD_AUDIO_ENABLE_ENCODING ? 8 : 32));
    int32_t sample;
    memcpy(&sample, captured[0], sizeof(sample));
    assert(sample == INT32_MIN);
    for (size_t i = 4; i < written[0]; i++) assert(captured[0][i] == 0);
    if (CFG_TUD_AUDIO_ENABLE_ENCODING) {
        for (int i = 1; i < 4; i++) {
            assert(written[i] == 8);
            for (int j = 0; j < 8; j++) assert(captured[i][j] == 0);
        }
    }

    // Preserve the fixed 8x gain and saturation at both limits.
    assert(i2s_to_usb_32b_sample_convert(4096) == 32768);
    assert(i2s_to_usb_32b_sample_convert(INT32_MAX) == INT32_MAX);
    assert((int32_t)i2s_to_usb_32b_sample_convert((uint32_t)INT32_MIN) == INT32_MIN);
    puts("PASS: empty/partial reads, 16-block capacity, overflow, 10000 wraps, USB backpressure, idle/suspend, channel order, fixed gain");
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    driver = (ROOT / "src/microphone_array_i2s.c").read_text()
    header = (ROOT / "src/include/pico/microphone_array_i2s.h").read_text()
    app = (ROOT / "examples/usb_microphone_array/main.c").read_text()
    config = (ROOT / "examples/usb_microphone_array/tusb_config.h").read_text()
    includes, mocks = PRELUDE.split("typedef struct {", 1)
    source = includes
    for name in ("SIZEOF_DMA_BUFFER_IN_BYTES", "SIZEOF_HALF_DMA_BUFFER_IN_BYTES"):
        source += define(header, name)
    for name in ("CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE", "CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX", "CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX"):
        source += define(config, name)
    source += define(app, "I2S_RING_BUFFER_SIZE")
    source += define(app, "FIXED_MIC_GAIN")
    for name in ("i2s_audio_sample", "ring_buf_t"):
        source += re.search(rf"typedef struct[^{{]*\{{[^}}]*\}} {name};", header).group() + "\n"
    source += "typedef struct {" + mocks
    start = app.index("#if CFG_TUD_AUDIO_ENABLE_ENCODING")
    source += app[start:app.index("#endif", start) + len("#endif")] + "\n"
    for name in ("ringbuf_init", "ringbuf_available_data", "ringbuf_available_space", "ringbuf_read", "ringbuf_write", "empty_dma", "microphone_array_i2s_read_available", "deinterleave_words", "decode_sample"):
        source += function(driver, name)
    source += function(app, "i2s_to_usb_32b_sample_convert")
    source += function(app, "audio_task") + CHECKS
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="audio-regression-", dir=build) as temp:
        temp = Path(temp)
        c_file = temp / "regression.c"
        c_file.write_text(source)
        for encoding in (0, 1):
            exe = temp / f"regression-{encoding}.exe"
            if Path(args.cc).stem.lower() == "cl":
                command = [args.cc, "/nologo", "/std:c11", "/W3", f"/DCFG_TUD_AUDIO_ENABLE_ENCODING={encoding}", str(c_file), f"/Fe:{exe}"]
            else:
                command = [args.cc, "-std=c11", f"-DCFG_TUD_AUDIO_ENABLE_ENCODING={encoding}", str(c_file), "-o", str(exe)]
            subprocess.run(command, cwd=temp, check=True, timeout=30)
            print(f"Encoding={encoding}", flush=True)
            subprocess.run([str(exe)], check=True, timeout=10)


if __name__ == "__main__":
    main()
