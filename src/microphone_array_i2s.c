#include "pico/microphone_array_i2s.h"
#include "hardware/sync.h"

STATIC microphone_array_i2s_obj_t* microphone_array_i2s_obj[MAX_I2S_RP2] = {NULL, NULL};

// The frame map is used with the readinto() method to transform the audio sample data coming
// from DMA memory (32-bit stereo) to the format specified
// in the I2S constructor.  e.g.  16-bit mono
STATIC const int8_t i2s_frame_map[NUM_I2S_USER_FORMATS][I2S_RX_FRAME_SIZE_IN_BYTES] = {
    {-1, -1,  0,  1, -1, -1, -1, -1 },  // Mono, 16-bits
    { 0,  1,  2,  3, -1, -1, -1, -1 },  // Mono, 32-bits
    {-1, -1,  0,  1, -1, -1,  2,  3 },  // Stereo, 16-bits
    { 0,  1,  2,  3,  4,  5,  6,  7 },  // Stereo, 32-bits
};

STATIC const PIO pio_instances[NUM_PIOS] = {pio0, pio1};

STATIC uint8_t dma_get_bits(int8_t bits);
STATIC void dma_irq0_handler(void);
STATIC void dma_irq1_handler(void);
STATIC void microphone_array_i2s_deinit(microphone_array_i2s_obj_t *self);
STATIC void deinterleave_words(uint32_t const in[4], uint32_t out[4]);

// Ring Buffer
// Thread safe when used with these constraints:
// - Single Producer, Single Consumer
// - Sequential atomic operations
// One byte of capacity is used to detect buffer empty/full

STATIC void ringbuf_init(ring_buf_t *rbuf, uint8_t *buffer, size_t size) {
    rbuf->buffer = buffer;
    rbuf->size = size;
    rbuf->head = 0;
    rbuf->tail = 0;
}

STATIC bool ringbuf_push(ring_buf_t *rbuf, uint8_t data) {
    size_t next_tail = (rbuf->tail + 1) % rbuf->size;

    if (next_tail != rbuf->head) {
        rbuf->buffer[rbuf->tail] = data;
        rbuf->tail = next_tail;
        return true;
    }

    // full
    return false;
}

STATIC bool ringbuf_pop(ring_buf_t *rbuf, uint8_t *data) {
    if (rbuf->head == rbuf->tail) {
        // empty
        return false;
    }

    *data = rbuf->buffer[rbuf->head];
    rbuf->head = (rbuf->head + 1) % rbuf->size;
    return true;
}

STATIC bool ringbuf_is_empty(ring_buf_t *rbuf) {
    return rbuf->head == rbuf->tail;
}

STATIC bool ringbuf_is_full(ring_buf_t *rbuf) {
    return ((rbuf->tail + 1) % rbuf->size) == rbuf->head;
}

STATIC size_t ringbuf_available_data(ring_buf_t *rbuf) {
    return (rbuf->tail - rbuf->head + rbuf->size) % rbuf->size;
}

STATIC size_t ringbuf_available_space(ring_buf_t *rbuf) {
    return rbuf->size - ringbuf_available_data(rbuf) - 1;
}

// Publish indices only after the copy, so the DMA producer and application
// consumer never see partially copied blocks. Neither operation waits for data.
STATIC size_t ringbuf_read(ring_buf_t *rbuf, void *dest, size_t len) {
    size_t available = ringbuf_available_data(rbuf);
    if (len > available) len = available;
    if (len == 0) return 0;

    size_t head = rbuf->head;
    size_t first = rbuf->size - head;
    if (first > len) first = len;
    __dmb();
    memcpy(dest, rbuf->buffer + head, first);
    memcpy((uint8_t *)dest + first, rbuf->buffer, len - first);
    __dmb();
    rbuf->head = (head + len) % rbuf->size;
    return len;
}

STATIC bool ringbuf_write(ring_buf_t *rbuf, const void *src, size_t len) {
    if (ringbuf_available_space(rbuf) < len) return false;

    size_t tail = rbuf->tail;
    size_t first = rbuf->size - tail;
    if (first > len) first = len;
    __dmb();
    memcpy(rbuf->buffer + tail, src, first);
    memcpy(rbuf->buffer, (const uint8_t *)src + first, len - first);
    __dmb();
    rbuf->tail = (tail + len) % rbuf->size;
    return true;
}

STATIC int8_t get_frame_mapping_index(int8_t bits) {
    return 3;
}

STATIC uint32_t fill_appbuf_from_ringbuf(microphone_array_i2s_obj_t *self, mp_buffer_info_t *appbuf) {

    // copy audio samples from the ring buffer to the app buffer
    // loop, copying samples until the app buffer is filled
    // For uasyncio mode, the loop will make an early exit if the ring buffer becomes empty
    // Example:
    //   a MicroPython I2S object is configured for 16-bit mono (2 bytes per audio sample).
    //   For every frame coming from the ring buffer (8 bytes), 2 bytes are "cherry picked" and
    //   copied to the supplied app buffer.
    //   Thus, for every 1 byte copied to the app buffer, 4 bytes are read from the ring buffer.
    //   If a 8kB app buffer is supplied, 32kB of audio samples is read from the ring buffer.

    uint8_t *app_p = (uint8_t *)appbuf->buf;
    uint32_t num_bytes_copied_to_appbuf = 0;

    // This driver captures the raw 4-data-line I2S frame stream. The caller
    // decodes the 32-byte i2s_audio_sample records with decode_sample().
    while (num_bytes_copied_to_appbuf < appbuf->len) {
        while (ringbuf_pop(&self->ring_buffer, app_p) == false) {
            ;
        }
        num_bytes_copied_to_appbuf++;
        app_p++;
    }

    return num_bytes_copied_to_appbuf;
}

STATIC uint32_t copy_appbuf_to_ringbuf(microphone_array_i2s_obj_t *self, mp_buffer_info_t *appbuf) {

    // copy audio samples from the app buffer to the ring buffer
    // loop, reading samples until the app buffer is emptied
    // for uasyncio mode, the loop will make an early exit if the ring buffer becomes full

    uint32_t a_index = 0;

    while (a_index < appbuf->len) {
        if (self->io_mode == BLOCKING) {
            // copy a byte to the ringbuf when space becomes available
            while (ringbuf_push(&self->ring_buffer, ((uint8_t *)appbuf->buf)[a_index]) == false) {
                ;
            }
            a_index++;
        } else if (self->io_mode == UASYNCIO) {
            if (ringbuf_push(&self->ring_buffer, ((uint8_t *)appbuf->buf)[a_index]) == false) {
                // ring buffer is full, exit
                break;
            } else {
                a_index++;
            }
        } else {
            return 0;  // should never get here (non-blocking mode does not use this function)
        }
    }

    return a_index;
}

// function is used in IRQ context
STATIC void empty_dma(microphone_array_i2s_obj_t *self, uint8_t *dma_buffer_p) {
    // Drop a whole DMA block on overflow, preserving the I2S frame boundary.
    if (!ringbuf_write(&self->ring_buffer, dma_buffer_p, SIZEOF_HALF_DMA_BUFFER_IN_BYTES)) {
        self->dma_overflow_count++;
        self->dma_overflow_bytes += SIZEOF_HALF_DMA_BUFFER_IN_BYTES;
    }
}

// function is used in IRQ context
STATIC void feed_dma(microphone_array_i2s_obj_t *self, uint8_t *dma_buffer_p) {
    // when data exists, copy samples from ring buffer
    if (ringbuf_available_data(&self->ring_buffer) >= SIZEOF_HALF_DMA_BUFFER_IN_BYTES) {

        // copy a block of samples from the ring buffer to the dma buffer.
        // STM32 HAL API has a stereo I2S implementation, but not mono
        // mono format is implemented by duplicating each sample into both L and R channels.
        
        // STEREO, both 16-bit and 32-bit
        for (uint32_t i = 0; i < SIZEOF_HALF_DMA_BUFFER_IN_BYTES; i++) {
            ringbuf_pop(&self->ring_buffer, &dma_buffer_p[i]);
        }
    } else {
        // underflow.  clear buffer to transmit "silence" on the I2S bus
        memset(dma_buffer_p, 0, SIZEOF_HALF_DMA_BUFFER_IN_BYTES);
    }
}

STATIC void irq_configure(microphone_array_i2s_obj_t *self) {
    if (self->i2s_id == 0) {
        irq_set_exclusive_handler(DMA_IRQ_0, dma_irq0_handler);
        irq_set_enabled(DMA_IRQ_0, true);
    } else {
        irq_set_exclusive_handler(DMA_IRQ_1, dma_irq1_handler);
        irq_set_enabled(DMA_IRQ_1, true);
    }
}

STATIC void irq_deinit(microphone_array_i2s_obj_t *self) {
    if (self->i2s_id == 0) {
        irq_set_enabled(DMA_IRQ_0, false);
        irq_remove_handler(DMA_IRQ_0, dma_irq0_handler);
    } else {
        irq_set_enabled(DMA_IRQ_1, false);
        irq_remove_handler(DMA_IRQ_1, dma_irq1_handler);
    }
}

STATIC int pio_configure(microphone_array_i2s_obj_t *self) {
    self->pio_program = &microphone_array_i2s_program;

    // find a PIO with a free state machine and adequate program space
    PIO candidate_pio;
    bool is_free_sm;
    bool can_add_program;
    for (uint8_t p = 0; p < NUM_PIOS; p++) {
        candidate_pio = pio_instances[p];
        is_free_sm = false;
        can_add_program = false;

        for (uint8_t sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) {
            if (!pio_sm_is_claimed(candidate_pio, sm)) {
                is_free_sm = true;
                break;
            }
        }

        if (pio_can_add_program(candidate_pio,  self->pio_program)) {
            can_add_program = true;
        }

        if (is_free_sm && can_add_program) {
            break;
        }
    }

    if (!is_free_sm) {
        return -1;
    }

    if (!can_add_program) {
        return -2;
    }

    self->pio = candidate_pio;
    self->sm = pio_claim_unused_sm(self->pio, false);
    self->prog_offset = pio_add_program(self->pio, self->pio_program);

    // microphone_array_i2s_pio_init(
    //     self->pio, self->sm, self->prog_offset, self->rate,
    //     self->sck, self->ws, 
    //     self->sd + 0, self->sd + 1, 
    //     self->sd + 2, self->sd + 3 );

    pio_sm_init(self->pio, self->sm, self->prog_offset, NULL);

    pio_sm_config config = pio_get_default_sm_config();

    float pio_freq = self->rate *
        SAMPLES_PER_FRAME *
        dma_get_bits(self->bits) *
        PIO_INSTRUCTIONS_PER_BIT;
    float clkdiv = clock_get_hz(clk_sys) / pio_freq;
    sm_config_set_clkdiv(&config, clkdiv);

    
    sm_config_set_in_pins(&config, self->sd_base+0);
    //sm_config_set_in_pins(&config, self->sd_base+1);
    //sm_config_set_in_pins(&config, self->sd_base+2);
    //sm_config_set_in_pins(&config, self->sd_base+3);
    sm_config_set_in_shift(&config, false, true, dma_get_bits(self->bits));
    sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_RX);  // double RX FIFO size
    

    sm_config_set_sideset(&config, 2, false, false);
    sm_config_set_sideset_pins(&config, self->sck_base);
    sm_config_set_wrap(&config, self->prog_offset, self->prog_offset + self->pio_program->length - 1);
    pio_sm_set_config(self->pio, self->sm, &config);

    return 0;
}

STATIC void pio_deinit(microphone_array_i2s_obj_t *self) {
    if (self->pio) {
        pio_sm_set_enabled(self->pio, self->sm, false);
        pio_sm_unclaim(self->pio, self->sm);
        pio_remove_program(self->pio, self->pio_program, self->prog_offset);
    }
}

STATIC void gpio_init_i2s(PIO pio, uint8_t sm, mp_hal_pin_obj_t pin_num, uint8_t pin_val, gpio_dir_t pin_dir) {
    uint32_t pinmask = 1 << pin_num;
    pio_sm_set_pins_with_mask(pio, sm, pin_val << pin_num, pinmask);
    pio_sm_set_pindirs_with_mask(pio, sm, pin_dir << pin_num, pinmask);
    pio_gpio_init(pio, pin_num);
}

STATIC void gpio_configure(microphone_array_i2s_obj_t *self) {
    gpio_init_i2s(self->pio, self->sm, self->sck_base+0, 0, GP_OUTPUT);
    gpio_init_i2s(self->pio, self->sm, self->sck_base+1, 0, GP_OUTPUT);

    gpio_init_i2s(self->pio, self->sm, self->sd_base+0, 0, GP_INPUT);
    gpio_init_i2s(self->pio, self->sm, self->sd_base+1, 0, GP_INPUT);
    gpio_init_i2s(self->pio, self->sm, self->sd_base+2, 0, GP_INPUT);
    gpio_init_i2s(self->pio, self->sm, self->sd_base+3, 0, GP_INPUT);
}

STATIC uint8_t dma_get_bits(int8_t bits) {
    // always read 32 bit words for I2S e.g.  I2S MEMS microphones
    return 32;
}

// determine which DMA channel is associated to this IRQ
STATIC uint dma_map_irq_to_channel(uint irq_index) {
    for (uint ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
        if ((dma_irqn_get_channel_status(irq_index, ch))) {
            return ch;
        }
    }
    // This should never happen
    return -1;
}

// note:  first DMA channel is mapped to the top half of buffer, second is mapped to the bottom half
STATIC uint8_t *dma_get_buffer(microphone_array_i2s_obj_t *i2s_obj, uint channel) {
    for (uint8_t ch = 0; ch < I2S_NUM_DMA_CHANNELS; ch++) {
        if (i2s_obj->dma_channel[ch] == channel) {
            return i2s_obj->dma_buffer + (SIZEOF_HALF_DMA_BUFFER_IN_BYTES * ch);
        }
    }
    // This should never happen
    return NULL;
}

STATIC int dma_configure(microphone_array_i2s_obj_t *self) {
    uint8_t num_free_dma_channels = 0;
    for (uint8_t ch = 0; ch < NUM_DMA_CHANNELS; ch++) {
        if (!dma_channel_is_claimed(ch)) {
            num_free_dma_channels++;
        }
    }
    if (num_free_dma_channels < I2S_NUM_DMA_CHANNELS) {
        return -1;
    }

    for (uint8_t ch = 0; ch < I2S_NUM_DMA_CHANNELS; ch++) {
        self->dma_channel[ch] = dma_claim_unused_channel(false);
    }

    // The DMA channels are chained together.  The first DMA channel is used to access
    // the top half of the DMA buffer.  The second DMA channel accesses the bottom half of the DMA buffer.
    // With chaining, when one DMA channel has completed a data transfer, the other
    // DMA channel automatically starts a new data transfer.
    enum dma_channel_transfer_size dma_size = (dma_get_bits(self->bits) == 16) ? DMA_SIZE_16 : DMA_SIZE_32;
    for (uint8_t ch = 0; ch < I2S_NUM_DMA_CHANNELS; ch++) {
        dma_channel_config dma_config = dma_channel_get_default_config(self->dma_channel[ch]);
        channel_config_set_transfer_data_size(&dma_config, dma_size);
        channel_config_set_chain_to(&dma_config, self->dma_channel[(ch + 1) % I2S_NUM_DMA_CHANNELS]);

        uint8_t *dma_buffer = self->dma_buffer + (SIZEOF_HALF_DMA_BUFFER_IN_BYTES * ch);
        
        channel_config_set_dreq(&dma_config, pio_get_dreq(self->pio, self->sm, false));
        channel_config_set_read_increment(&dma_config, false);
        channel_config_set_write_increment(&dma_config, true);
        dma_channel_configure(self->dma_channel[ch],
            &dma_config,
            dma_buffer,                                             // dest = DMA buffer
            (void *)&self->pio->rxf[self->sm],                      // src = PIO RX FIFO
            SIZEOF_HALF_DMA_BUFFER_IN_BYTES / (dma_get_bits(self->bits) / 8),
            false);
        
    }

    for (uint8_t ch = 0; ch < I2S_NUM_DMA_CHANNELS; ch++) {
        dma_irqn_acknowledge_channel(self->i2s_id, self->dma_channel[ch]);  // clear pending.  e.g. from SPI
        dma_irqn_set_channel_enabled(self->i2s_id, self->dma_channel[ch], true);
    }

    return 0;
}

STATIC void dma_deinit(microphone_array_i2s_obj_t *self) {
    for (uint8_t ch = 0; ch < I2S_NUM_DMA_CHANNELS; ch++) {
        int channel = self->dma_channel[ch];

        // unchain the channel to prevent triggering a transfer in the chained-to channel
        dma_channel_config dma_config = dma_get_channel_config(channel);
        channel_config_set_chain_to(&dma_config, channel);
        dma_channel_set_config(channel, &dma_config, false);

        dma_irqn_set_channel_enabled(self->i2s_id, channel, false);
        dma_channel_abort(channel);  // in case a transfer is in flight
        dma_channel_unclaim(channel);
    }
}

STATIC void dma_irq_handler(uint8_t irq_index) {
    int dma_channel = dma_map_irq_to_channel(irq_index);
    if (dma_channel == -1) {
        // This should never happen
        return;
    }

    microphone_array_i2s_obj_t *self = microphone_array_i2s_obj[irq_index];
    if (self == NULL) {
        // This should never happen
        return;
    }

    uint8_t *dma_buffer = dma_get_buffer(self, dma_channel);
    if (dma_buffer == NULL) {
        // This should never happen
        return;
    }

    empty_dma(self, dma_buffer);
    dma_irqn_acknowledge_channel(irq_index, dma_channel);
    dma_channel_set_write_addr(dma_channel, dma_buffer, false);
}

STATIC void dma_irq0_handler(void) {
    dma_irq_handler(0);
}

STATIC void dma_irq1_handler(void) {
    dma_irq_handler(1);
}

// Gather bit `line` of each of the word's 8 nibbles into one byte, MSB first.
static inline uint32_t gather_line_bits(uint32_t word, uint32_t line) {
    uint32_t x = (word >> line) & 0x11111111u;
    x = (x | (x >> 3)) & 0x03030303u;
    x = (x | (x >> 6)) & 0x000f000fu;
    return (x | (x >> 12)) & 0xffu;
}

// Each word holds 8 consecutive bit times of the 4 data lines (one nibble per
// bit time, line n in bit n). Runs for every captured frame, so no bit loop.
STATIC void deinterleave_words(uint32_t const in[4], uint32_t out[4]) {
    for (uint32_t line = 0; line < 4; line++) {
        out[line] = (gather_line_bits(in[0], line) << 24) |
                    (gather_line_bits(in[1], line) << 16) |
                    (gather_line_bits(in[2], line) << 8) |
                    gather_line_bits(in[3], line);
    }
}


STATIC int microphone_array_i2s_init_helper(microphone_array_i2s_obj_t *self,
              mp_hal_pin_obj_t sck_base, mp_hal_pin_obj_t sd_base,
              int8_t i2s_bits, int32_t ring_buffer_len, int32_t i2s_rate) {
    //
    // ---- Check validity of arguments ----
    //

    // This implementation captures raw 32-bit I2S words from four data lines.
    if (i2s_bits != 32) {
        return -3;
    }

    // is Rate valid?
    // Not checked

    // is Ibuf valid?
    if (ring_buffer_len > 0) {
        self->ring_buffer_storage = m_new(uint8_t, ring_buffer_len);
        if (self->ring_buffer_storage == NULL) {
            return -5;
        }
        ringbuf_init(&self->ring_buffer, self->ring_buffer_storage, ring_buffer_len);
    } else {
        return -5;
    }

    self->sck_base = sck_base;
    self->sd_base = sd_base;
    self->bits = i2s_bits;
    self->rate = i2s_rate;
    self->ibuf = ring_buffer_len;
    self->io_mode = BLOCKING;
    self->dma_overflow_count = 0;
    self->dma_overflow_bytes = 0;

    irq_configure(self);
    int err = pio_configure(self);
    if (err != 0) {
        irq_deinit(self);
        free(self->ring_buffer_storage);
        self->ring_buffer_storage = NULL;
        return err;
    }
    gpio_configure(self);
    err = dma_configure(self);
    if (err != 0) {
        pio_deinit(self);
        self->pio = NULL;
        irq_deinit(self);
        free(self->ring_buffer_storage);
        self->ring_buffer_storage = NULL;
        return err;
    }

    pio_sm_set_enabled(self->pio, self->sm, true);
    dma_channel_start(self->dma_channel[0]);

    return 0;
}

STATIC microphone_array_i2s_obj_t* microphone_array_i2s_make_new(uint8_t i2s_id,
              mp_hal_pin_obj_t sck_base, mp_hal_pin_obj_t sd_base,
              int8_t i2s_bits, int32_t ring_buffer_len, int32_t i2s_rate) {
    if (i2s_id >= MAX_I2S_RP2) {
        return NULL;
    }

    microphone_array_i2s_obj_t *self;
    if (microphone_array_i2s_obj[i2s_id] == NULL) {
        self = m_new_obj(microphone_array_i2s_obj_t);
        memset(self, 0, sizeof(*self));
        microphone_array_i2s_obj[i2s_id] = self;
        self->i2s_id = i2s_id;
    } else {
        self = microphone_array_i2s_obj[i2s_id];
        microphone_array_i2s_deinit(self);
    }

    if (microphone_array_i2s_init_helper(self, sck_base, sd_base, i2s_bits,
            ring_buffer_len, i2s_rate) != 0) {
        return NULL;
    }
    return self;
}

STATIC void microphone_array_i2s_deinit(microphone_array_i2s_obj_t *self) {
    // use self->pio as in indication that I2S object has already been de-initialized
    if (self->pio != NULL) {
        irq_deinit(self);
        dma_deinit(self);
        pio_deinit(self);
        free(self->ring_buffer_storage);
        self->ring_buffer_storage = NULL;
        self->pio = NULL;  // flag object as de-initialized
    }
}

STATIC int microphone_array_i2s_stream_read(microphone_array_i2s_obj_t *self, void *buf_in, size_t size) {
    if (size % sizeof(uint32_t) != 0) {
        return -2;
    }

    if (size == 0) {
        return 0;
    }

    mp_buffer_info_t appbuf;
    appbuf.buf = (void *)buf_in;
    appbuf.len = size;
    uint32_t num_bytes_read = fill_appbuf_from_ringbuf(self, &appbuf);
    return num_bytes_read;
}


microphone_array_i2s_obj_t* create_microphone_array_i2s(uint8_t i2s_id,
              mp_hal_pin_obj_t sck_base, mp_hal_pin_obj_t sd_base,
              int8_t i2s_bits, int32_t ring_buffer_len, int32_t i2s_rate)
{
    return microphone_array_i2s_make_new(i2s_id, sck_base, sd_base, i2s_bits, ring_buffer_len, i2s_rate);
}


int microphone_array_i2s_read_stream(microphone_array_i2s_obj_t *self, void *buf_in, size_t size)
{
    return microphone_array_i2s_stream_read(self, buf_in, size);
}

int microphone_array_i2s_read_available(microphone_array_i2s_obj_t *self, void *buf_in, size_t size)
{
    const size_t frame_size = sizeof(i2s_audio_sample);
    if (self == NULL || self->ring_buffer_storage == NULL ||
            (size != 0 && buf_in == NULL) || size % frame_size != 0) {
        return -2;
    }

    size_t available = ringbuf_available_data(&self->ring_buffer);
    if (size > available) size = available;
    size -= size % frame_size;
    return (int)ringbuf_read(&self->ring_buffer, buf_in, size);
}


i2s_audio_sample decode_sample(i2s_audio_sample* sample_ptr_in)
{
    i2s_audio_sample res;

    deinterleave_words(sample_ptr_in->sample_l, res.sample_l);
    deinterleave_words(sample_ptr_in->sample_r, res.sample_r);

    return res;
}
