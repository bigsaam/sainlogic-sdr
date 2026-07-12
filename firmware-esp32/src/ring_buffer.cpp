#include "ring_buffer.h"

uint8_t samples[SAMPLE_LEN / 8];
volatile size_t samples_head = 0;
volatile uint8_t sample_pin = 0;
volatile uint32_t edges = 0;
volatile bool last_level = false;
volatile uint8_t aux_pin = 0;
volatile uint32_t aux_edges = 0;
volatile bool aux_last_level = false;
size_t samples_tail = 0;

static portMUX_TYPE sampler_mux = portMUX_INITIALIZER_UNLOCKED;

void set_sample_pin(uint8_t pin) {
  sample_pin = pin;
}

void set_aux_pin(uint8_t pin) {
  aux_pin = pin;
}

// GPIO0..31 live in GPIO.in; the tap pins (4 and 5) are always in that range.
static inline bool IRAM_ATTR fast_read(uint8_t pin) {
  return (GPIO.in >> pin) & 0x1;
}

void IRAM_ATTR sample_input() {
  const bool level = fast_read(sample_pin);

  if (level != last_level) {
    edges++;
    last_level = level;
  }

  const bool aux = fast_read(aux_pin);
  if (aux != aux_last_level) {
    aux_edges++;
    aux_last_level = aux;
  }

  const int bit_idx = samples_head % 8;
  const int byte_idx = samples_head / 8;
  if (level) {
    samples[byte_idx] |= (1 << bit_idx);
  } else {
    samples[byte_idx] &= ~(1 << bit_idx);
  }
  samples_head = (samples_head + 1) % SAMPLE_LEN;
}

size_t num_samples() {
  size_t len;
  portENTER_CRITICAL(&sampler_mux);
  if (samples_head >= samples_tail) {
    len = samples_head - samples_tail;
  } else {
    len = samples_head + SAMPLE_LEN - samples_tail;
  }
  portEXIT_CRITICAL(&sampler_mux);
  return len;
}

bool get_next_sample() {
  const int bit_idx = samples_tail % 8;
  const int byte_idx = samples_tail / 8;
  samples_tail = (samples_tail + 1) % SAMPLE_LEN;
  return (samples[byte_idx] >> bit_idx) & 0x1;
}

void reset_sampler() {
  portENTER_CRITICAL(&sampler_mux);
  samples_head = 0;
  portEXIT_CRITICAL(&sampler_mux);
  samples_tail = 0;
}

uint32_t edge_count() {
  portENTER_CRITICAL(&sampler_mux);
  const uint32_t count = edges;
  portEXIT_CRITICAL(&sampler_mux);
  return count;
}

uint32_t aux_edge_count() {
  portENTER_CRITICAL(&sampler_mux);
  const uint32_t count = aux_edges;
  portEXIT_CRITICAL(&sampler_mux);
  return count;
}

bool sample_level() {
  return last_level;
}

bool aux_level() {
  return aux_last_level;
}
