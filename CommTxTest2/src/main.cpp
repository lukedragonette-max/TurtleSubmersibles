#include <Arduino.h>
#include "esp_timer.h"

// GPIO17 outputs the FSK square wave.
#define SQUARE_OUT_PIN       17
#define SQUARE_LEDC_RES_BITS 8
#define SQUARE_DUTY          128

// FSK frequencies: 0 -> DATA_LOW_HZ, 1 -> DATA_HIGH_HZ.
#define DATA_LOW_HZ          18164.0f
#define DATA_HIGH_HZ         25000.0f

// Number of transmitted bits per second.
#define BIT_RATE_HZ          75
#define BIT_PERIOD_US        (1000000ULL / BIT_RATE_HZ)

// Set the desired pattern here. It is transmitted left-to-right, repeatedly.
static const char BIT_PATTERN[] = "101001100011110000";
static constexpr size_t PATTERN_LENGTH = sizeof(BIT_PATTERN) - 1;

// Pattern repetition rate. Set to 0 for immediate back-to-back repetition.
#define PATTERN_REPEAT_HZ    0

static uint64_t next_bit_deadline_us = 0;
static uint64_t next_pattern_deadline_us = 0;

static void set_tone(float freq_hz) {
    ledcChangeFrequency(SQUARE_OUT_PIN,
                        (uint32_t)lroundf(freq_hz),
                        SQUARE_LEDC_RES_BITS);
}

static void tone_off() {
    ledcWrite(SQUARE_OUT_PIN, 0);
}

static void tone_on() {
    ledcWrite(SQUARE_OUT_PIN, SQUARE_DUTY);
}

static void wait_until_us(uint64_t deadline_us) {
    while ((int64_t)(esp_timer_get_time() - deadline_us) < 0) {
        delayMicroseconds(20);
    }
}

static void transmit_bit(char bit) {
    set_tone(bit == '1' ? DATA_HIGH_HZ : DATA_LOW_HZ);
    tone_on();

    next_bit_deadline_us += BIT_PERIOD_US;
    wait_until_us(next_bit_deadline_us);
}

static void transmit_pattern_once() {
    if (PATTERN_LENGTH == 0) return;

    uint64_t now = esp_timer_get_time();
    if (next_bit_deadline_us < now ||
        next_bit_deadline_us > now + 2 * BIT_PERIOD_US) {
        next_bit_deadline_us = now;
    }

    for (size_t i = 0; i < PATTERN_LENGTH; i++) {
        char bit = BIT_PATTERN[i];
        if (bit != '0' && bit != '1') continue;
        transmit_bit(bit);
    }

    tone_off();

#if PATTERN_REPEAT_HZ > 0
    // Keep the start of each pattern on a fixed repetition schedule.
    const uint64_t pattern_period_us = 1000000ULL / PATTERN_REPEAT_HZ;
    next_pattern_deadline_us += pattern_period_us;
    wait_until_us(next_pattern_deadline_us);
#else
    // No gap: immediately begin the next pattern.
    next_pattern_deadline_us = esp_timer_get_time();
#endif
}

void setup() {
    Serial.begin(115200);
    delay(500);

    if (PATTERN_LENGTH == 0) {
        Serial.println("ERROR: BIT_PATTERN is empty.");
        while (true) delay(1000);
    }

    for (size_t i = 0; i < PATTERN_LENGTH; i++) {
        if (BIT_PATTERN[i] != '0' && BIT_PATTERN[i] != '1') {
            Serial.printf("ERROR: BIT_PATTERN[%u] is not 0 or 1.\n",
                          (unsigned)i);
            while (true) delay(1000);
        }
    }

    ledcAttach(SQUARE_OUT_PIN,
               (uint32_t)DATA_LOW_HZ,
               SQUARE_LEDC_RES_BITS);
    tone_off();

    const uint64_t now = esp_timer_get_time();
    next_bit_deadline_us = now;
    next_pattern_deadline_us = now;

    Serial.printf("Pattern: %s (%u bits)\n",
                  BIT_PATTERN, (unsigned)PATTERN_LENGTH);
    Serial.printf("Bit rate: %d bit/s, bit period: %llu us\n",
                  BIT_RATE_HZ,
                  (unsigned long long)BIT_PERIOD_US);
#if PATTERN_REPEAT_HZ > 0
    Serial.printf("Pattern repeat rate: %d Hz\n", PATTERN_REPEAT_HZ);
#else
    Serial.println("Pattern repeat mode: back-to-back");
#endif
}

void loop() {
    transmit_pattern_once();
}
