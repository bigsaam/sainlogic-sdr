/**
 * Bit packed ring buffer for sampling digital value on a pin
 *
 * Does not handle overflow or underflow at all.
 *
 * Sampler is interrupt safe
 *
 * ESP32 port of the original ESP8266 sampler:
 *   - ICACHE_RAM_ATTR -> IRAM_ATTR
 *   - digitalRead() -> direct GPIO register read (digitalRead is not
 *     guaranteed to live in IRAM, so calling it from the ISR can fault
 *     when flash is busy)
 *   - added an edge counter so the tap can be proven alive from the
 *     network without a scope
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <Arduino.h>

#define SAMPLE_LEN 10240

// The digital pin to sample in the sample function
void set_sample_pin(uint8_t pin);

// Callback for ISR or polling to add samples to buffer
void IRAM_ATTR sample_input();

// How many samples are in buffer
size_t num_samples();

// Pops the oldest bit off of the buffer
bool get_next_sample();

// Clears all data from buffer
void reset_sampler();

// The second tap line, watched only so it can be reported on. A pin that is
// never sampled can still be told apart from a dead one, which is how a
// swapped pair gets caught.
void set_aux_pin(uint8_t pin);

// Total level transitions seen on each tap line since boot.
//
// A disconnected or undriven line reads a constant level and so never
// increments. This is the single most useful health signal: the data line
// should climb by thousands per packet, while the strobe moves only a
// handful of times per packet. If those two are the wrong way round, the
// wires are on the wrong pins.
uint32_t edge_count();
uint32_t aux_edge_count();

// Current logic level of each line, to tell "flat low" from "flat high".
bool sample_level();
bool aux_level();

#endif
