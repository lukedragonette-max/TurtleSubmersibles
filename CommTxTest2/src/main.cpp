#include <Arduino.h>
#include "esp_timer.h"

// =====================================================================
//  4-FSK TRANSMITTER: TWO BITS PER SYMBOL
//
//  Each symbol is two input bits. Gray mapping:
//      00 -> tone 0
//      01 -> tone 1
//      11 -> tone 2
//      10 -> tone 3
//
//  GPIO17 outputs a square wave through LEDC. No preamble is transmitted.
//  The receiver must already know the symbol timing and tone frequencies.
// =====================================================================

#define SQUARE_OUT_PIN        17
#define LEDC_RES_BITS         1       // A square wave only needs 1-bit duty
#define LEDC_DUTY             1

// These should match the receiver and your measured clean frequencies.
static const float TONE_FREQ_HZ[4] = {
    18164.0f,   // tone 0: 00
    20833.0f,   // tone 1: 01
    22917.0f,   // tone 2: 11
    25000.0f    // tone 3: 10
};

#define SYMBOL_RATE_HZ       75
#define SYMBOL_PERIOD_US     (1000000ULL / SYMBOL_RATE_HZ)

// Must contain an even number of 0/1 characters because each symbol is 2 bits.
static const char BIT_PATTERN[] = "1111111100000000";
static constexpr size_t PATTERN_BITS = sizeof(BIT_PATTERN) - 1;
static constexpr size_t PATTERN_SYMBOLS = PATTERN_BITS / 2;

static uint64_t next_symbol_deadline_us = 0;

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

// Gray mapping: bit pair -> tone slot.
static uint8_t pair_to_tone(uint8_t pair) {
    switch (pair & 0x03) {
        case 0b00: return 0;
        case 0b01: return 1;
        case 0b11: return 2;
        case 0b10: return 3;
        default:   return 0;
    }
}

static void transmit_symbol(uint8_t tone_slot) {
    set_tone(TONE_FREQ_HZ[tone_slot]);
    tone_on();

    next_symbol_deadline_us += SYMBOL_PERIOD_US;
    wait_until_us(next_symbol_deadline_us);
}

static void transmit_pattern_once() {
    if (PATTERN_BITS == 0 || (PATTERN_BITS & 1U)) return;

    uint64_t now = esp_timer_get_time();
    if (next_symbol_deadline_us < now ||
        next_symbol_deadline_us > now + 2 * SYMBOL_PERIOD_US) {
        next_symbol_deadline_us = now;
    }

    for (size_t symbol = 0; symbol < PATTERN_SYMBOLS; symbol++) {
        char b0 = BIT_PATTERN[2 * symbol];
        char b1 = BIT_PATTERN[2 * symbol + 1];

        uint8_t pair = 0;
        if (b0 == '1') pair |= 0b10; // first printed bit is MSB
        if (b1 == '1') pair |= 0b01;

        transmit_symbol(pair_to_tone(pair));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    if (PATTERN_BITS == 0 || (PATTERN_BITS & 1U)) {
        Serial.println("ERROR: BIT_PATTERN must have an even nonzero length.");
        while (true) delay(1000);
    }

    for (size_t i = 0; i < PATTERN_BITS; i++) {
        if (BIT_PATTERN[i] != '0' && BIT_PATTERN[i] != '1') {
            Serial.printf("ERROR: invalid BIT_PATTERN[%u].\n", (unsigned)i);
            while (true) delay(1000);
        }
    }

    ledcAttach(SQUARE_OUT_PIN,
               (uint32_t)lroundf(TONE_FREQ_HZ[0]),
               LEDC_RES_BITS);
    tone_off();

    next_symbol_deadline_us = esp_timer_get_time();

    Serial.println("==== 4-FSK 2-bit transmitter ====");
    Serial.printf("Pattern: %s (%u bits, %u symbols)\n",
                  BIT_PATTERN,
                  (unsigned)PATTERN_BITS,
                  (unsigned)PATTERN_SYMBOLS);
    Serial.printf("Symbol rate: %d symbols/s\n", SYMBOL_RATE_HZ);
    Serial.printf("Symbol period: %llu us\n",
                  (unsigned long long)SYMBOL_PERIOD_US);
    Serial.println("Mapping: 00->tone0, 01->tone1, 11->tone2, 10->tone3");
    for (int i = 0; i < 4; i++) {
        Serial.printf("tone[%d] = %.1f Hz\n", i, TONE_FREQ_HZ[i]);
    }
    Serial.println("=================================");
}

void loop() {
    transmit_pattern_once();
}
