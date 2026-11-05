#include <Arduino.h>
#include "esp_timer.h"

// =====================================================================
// FLEXIBLE M-FSK TRANSMITTER
//
// Set BITS_PER_SYMBOL from 1 through 4. The first NUM_TONES entries in
// TONE_FREQ_HZ are used, where NUM_TONES = 2^BITS_PER_SYMBOL.
//
// Tone slots use Gray coding:
//   symbol value = tone_slot ^ (tone_slot >> 1)
//
// The repeating bit pattern must contain a whole number of symbols.
// No preamble is transmitted.
// =====================================================================

#define SQUARE_OUT_PIN 17
#define LEDC_RES_BITS  1
#define LEDC_DUTY      1

#define BITS_PER_SYMBOL 2
static_assert(BITS_PER_SYMBOL >= 1 && BITS_PER_SYMBOL <= 4,
              "BITS_PER_SYMBOL must be 1..4");

constexpr int NUM_TONES = 1 << BITS_PER_SYMBOL;

// Set these in increasing-frequency order. Only the first NUM_TONES values
// are used. Keep the array at 16 entries so BITS_PER_SYMBOL can be changed
// without changing its declaration.
static const float TONE_FREQ_HZ[16] = {
    18164.0f,  // tone 0
    20833.0f,  // tone 1
    22917.0f,  // tone 2
    25000.0f,  // tone 3
    27000.0f,  // tone 4
    29000.0f,  // tone 5
    31000.0f,  // tone 6
    33000.0f,  // tone 7
    35000.0f,  // tone 8
    37000.0f,  // tone 9
    39000.0f,  // tone 10
    41000.0f,  // tone 11
    43000.0f,  // tone 12
    45000.0f,  // tone 13
    47000.0f,  // tone 14
    49000.0f   // tone 15
};

#define SYMBOL_RATE_HZ   75
#define SYMBOL_PERIOD_US (1000000ULL / SYMBOL_RATE_HZ)

// The number of bits must be divisible by BITS_PER_SYMBOL.
static const char BIT_PATTERN[] = "0011111001100101";
static constexpr size_t PATTERN_BITS = sizeof(BIT_PATTERN) - 1;
static constexpr size_t PATTERN_SYMBOLS = PATTERN_BITS / BITS_PER_SYMBOL;

static uint64_t next_symbol_deadline_us = 0;

static uint8_t gray_value(uint8_t tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}

static uint8_t gray_to_binary(uint8_t gray) {
    uint8_t binary = gray;
    for (uint8_t shift = 1; shift < 8; shift <<= 1) {
        binary ^= (uint8_t)(gray >> shift);
    }
    return binary & (NUM_TONES - 1);
}

static void set_tone(float frequency_hz) {
    ledcChangeFrequency(SQUARE_OUT_PIN,
                        (uint32_t)lroundf(frequency_hz),
                        LEDC_RES_BITS);
}

static void tone_on() {
    ledcWrite(SQUARE_OUT_PIN, LEDC_DUTY);
}

static void tone_off() {
    ledcWrite(SQUARE_OUT_PIN, 0);
}

static void wait_until_us(uint64_t deadline_us) {
    while ((int64_t)(esp_timer_get_time() - deadline_us) < 0) {
        delayMicroseconds(20);
    }
}

static uint8_t bits_to_symbol(size_t first_bit) {
    uint8_t value = 0;

    for (int i = 0; i < BITS_PER_SYMBOL; i++) {
        value <<= 1;
        if (BIT_PATTERN[first_bit + i] == '1') value |= 1;
    }

    return value;
}

static void transmit_symbol(uint8_t symbol_value) {
    // Gray-coded symbol value -> physical tone slot.
    uint8_t tone_slot = gray_to_binary(symbol_value);

    set_tone(TONE_FREQ_HZ[tone_slot]);
    tone_on();

    next_symbol_deadline_us += SYMBOL_PERIOD_US;
    wait_until_us(next_symbol_deadline_us);
}

static void transmit_pattern_once() {
    uint64_t now = esp_timer_get_time();

    if (next_symbol_deadline_us < now ||
        next_symbol_deadline_us > now + 2 * SYMBOL_PERIOD_US) {
        next_symbol_deadline_us = now;
    }

    for (size_t symbol = 0; symbol < PATTERN_SYMBOLS; symbol++) {
        transmit_symbol(bits_to_symbol(symbol * BITS_PER_SYMBOL));
    }
}

static bool validate_configuration() {
    if (PATTERN_BITS == 0 || PATTERN_BITS % BITS_PER_SYMBOL != 0) {
        Serial.printf("ERROR: BIT_PATTERN length must be a nonzero multiple "
                      "of %d.\n", BITS_PER_SYMBOL);
        return false;
    }

    for (size_t i = 0; i < PATTERN_BITS; i++) {
        if (BIT_PATTERN[i] != '0' && BIT_PATTERN[i] != '1') {
            Serial.printf("ERROR: BIT_PATTERN[%u] is not 0 or 1.\n",
                          (unsigned)i);
            return false;
        }
    }

    for (int i = 0; i < NUM_TONES; i++) {
        if (TONE_FREQ_HZ[i] <= 0.0f) {
            Serial.printf("ERROR: TONE_FREQ_HZ[%d] is invalid.\n", i);
            return false;
        }
    }

    return true;
}

void setup() {
    Serial.begin(115200);
    delay(500);

    if (!validate_configuration()) {
        while (true) delay(1000);
    }

    ledcAttach(SQUARE_OUT_PIN,
               (uint32_t)lroundf(TONE_FREQ_HZ[0]),
               LEDC_RES_BITS);
    tone_off();
    next_symbol_deadline_us = esp_timer_get_time();

    Serial.println("==== Flexible M-FSK transmitter ====");
    Serial.printf("Bits/symbol: %d, tones: %d\n",
                  BITS_PER_SYMBOL, NUM_TONES);
    Serial.printf("Pattern: %s (%u bits, %u symbols)\n",
                  BIT_PATTERN, (unsigned)PATTERN_BITS,
                  (unsigned)PATTERN_SYMBOLS);
    Serial.printf("Symbol rate: %d symbols/s\n", SYMBOL_RATE_HZ);
    Serial.printf("Bit rate: approximately %d bits/s\n",
                  SYMBOL_RATE_HZ * BITS_PER_SYMBOL);

    for (int i = 0; i < NUM_TONES; i++) {
        Serial.printf("tone[%d] = %.1f Hz, symbol value %u\n",
                      i, TONE_FREQ_HZ[i], gray_value(i));
    }

    Serial.println("No preamble; repeating pattern continuously.");
    Serial.println("====================================");
}

void loop() {
    transmit_pattern_once();
}
