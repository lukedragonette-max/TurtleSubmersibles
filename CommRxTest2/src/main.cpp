#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"

// =====================================================================
// FLEXIBLE M-FSK RECEIVER
//
// Set BITS_PER_SYMBOL from 1 through 4. The first NUM_TONES entries in
// TONE_FREQ_HZ are used, where NUM_TONES = 2^BITS_PER_SYMBOL.
//
// Tone slots are Gray decoded:
//   tone_slot -> symbol value = tone_slot ^ (tone_slot >> 1)
//
// No preamble is used. The receiver emits the detected tone once when it
// changes and repeats the current tone at each symbol deadline when there
// is no edge. This preserves the existing edge-based test architecture.
// =====================================================================

#define ADC_CHANNEL       ADC_CHANNEL_6
#define ADC_UNIT_USED     ADC_UNIT_1
#define SAMPLE_RATE_HZ    200000
#define FFT_SIZE          512
#define FRAMES_IN_RING    8
#define FRAME_BYTES       (FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES)

#define BITS_PER_SYMBOL 2
static_assert(BITS_PER_SYMBOL >= 1 && BITS_PER_SYMBOL <= 4,
              "BITS_PER_SYMBOL must be 1..4");

constexpr int NUM_TONES = 1 << BITS_PER_SYMBOL;

// Must exactly match the transmitter, in increasing-frequency order.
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

#define SYMBOL_RATE_HZ         75
#define SYMBOL_PERIOD_US       (1000000UL / SYMBOL_RATE_HZ)
#define REQUIRED_STABLE_FRAMES 1
#define SEARCH_BINS            3
#define MIN_TONE_DB            48.0f
#define MIN_MARGIN_DB          3.0f
#define EDGE_GUARD_US          3000UL

// ---------------- BER ----------------
#define MAX_EXPECTED_PATTERN       256
#define BER_ACQUISITION_PERIODS    3
#define BER_REPORT_INTERVAL_BITS   0
#define PRINT_BER_MISMATCHES       0

static adc_continuous_handle_t adc_handle = nullptr;
static TaskHandle_t fft_task_handle = nullptr;

__attribute__((aligned(16))) static float fft_buf[FFT_SIZE * 2];
static float window_fn[FFT_SIZE];
static float samples[FFT_SIZE];
static float magnitude[FFT_SIZE / 2 + 1];
static int tone_bin[NUM_TONES];

static int current_tone = -1;
static int candidate_tone = -1;
static int candidate_count = 0;
static bool transition_pending = false;

static uint32_t next_repeat_us = 0;
static bool repeat_timer_armed = false;
static bool have_symbol = false;

static char expected_pattern[MAX_EXPECTED_PATTERN + 1] = "";
static size_t expected_length = 0;
static size_t expected_index = 0;
static bool ber_enabled = false;
static bool ber_acquired = false;
static bool print_received_bits = true;
static uint64_t ber_total_bits = 0;
static uint64_t ber_error_bits = 0;
static uint64_t ber_reported_bits = 0;
static uint8_t acquisition_buffer[MAX_EXPECTED_PATTERN * BER_ACQUISITION_PERIODS];
static size_t acquisition_count = 0;

static uint8_t gray_value(uint8_t tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}

static inline bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

static inline int freq_to_bin(float frequency_hz) {
    return (int)roundf(frequency_hz * FFT_SIZE / SAMPLE_RATE_HZ);
}

static void reset_ber_counters() {
    expected_index = 0;
    ber_total_bits = 0;
    ber_error_bits = 0;
    ber_reported_bits = 0;
    ber_acquired = false;
    acquisition_count = 0;
}

static void print_ber_report() {
    if (!ber_enabled || ber_total_bits == 0) {
        Serial.println("BER: no measured bits yet");
        return;
    }

    double ber = (double)ber_error_bits / (double)ber_total_bits;
    Serial.printf("BER: errors=%llu total=%llu BER=%.6f (%.3f%%)\n",
                  (unsigned long long)ber_error_bits,
                  (unsigned long long)ber_total_bits,
                  ber, 100.0 * ber);
}

static void compare_bit(uint8_t bit) {
    if (!ber_enabled || expected_length == 0) return;

    if (!ber_acquired) {
        const size_t acquisition_length =
            expected_length * BER_ACQUISITION_PERIODS;

        if (acquisition_count < acquisition_length) {
            acquisition_buffer[acquisition_count++] = bit;
        }
        if (acquisition_count < acquisition_length) return;

        size_t best_phase = 0;
        size_t best_errors = SIZE_MAX;

        for (size_t phase = 0; phase < expected_length; phase++) {
            size_t errors = 0;
            for (size_t i = 0; i < acquisition_length; i++) {
                uint8_t expected = (uint8_t)(
                    expected_pattern[(phase + i) % expected_length] - '0');
                if (acquisition_buffer[i] != expected) errors++;
            }
            if (errors < best_errors) {
                best_errors = errors;
                best_phase = phase;
            }
        }

        expected_index = (best_phase + acquisition_length) % expected_length;
        ber_acquired = true;
        acquisition_count = 0;

        Serial.printf("BER aligned: phase=%u, acquisition errors=%u\n",
                      (unsigned)best_phase, (unsigned)best_errors);
        return;
    }

    uint8_t expected = (uint8_t)(expected_pattern[expected_index] - '0');
    ber_total_bits++;

    if (bit != expected) {
        ber_error_bits++;
#if PRINT_BER_MISMATCHES
        Serial.printf("BER mismatch: rx=%u expected=%u index=%u total=%llu\n",
                      bit, expected, (unsigned)expected_index,
                      (unsigned long long)ber_total_bits);
#endif
    }

    expected_index++;
    if (expected_index >= expected_length) expected_index = 0;

#if BER_REPORT_INTERVAL_BITS > 0
    if (ber_total_bits - ber_reported_bits >= BER_REPORT_INTERVAL_BITS) {
        ber_reported_bits = ber_total_bits;
        print_ber_report();
    }
#endif
}

static void emit_bit(uint8_t bit) {
    if (print_received_bits) {
        Serial.print(bit ? '1' : '0');
    }
    compare_bit(bit);
}

static void emit_symbol(uint8_t tone_slot) {
    uint8_t symbol = gray_value(tone_slot);

    // Emit most-significant bit first, matching the transmitter.
    for (int shift = BITS_PER_SYMBOL - 1; shift >= 0; shift--) {
        emit_bit((symbol >> shift) & 1U);
    }

    if (print_received_bits) {
        Serial.print(' ');  // visual separator between symbols
    }
    have_symbol = true;
}

static float tone_power(int center_bin) {
    float power = 0.0f;
    for (int offset = -SEARCH_BINS; offset <= SEARCH_BINS; offset++) {
        int k = center_bin + offset;
        if (k >= 1 && k < FFT_SIZE / 2) {
            power += magnitude[k] * magnitude[k];
        }
    }
    return power;
}

static int classify_tone() {
    float best = -1.0f;
    float second = -1.0f;
    int best_tone = -1;

    for (int i = 0; i < NUM_TONES; i++) {
        float power = tone_power(tone_bin[i]);
        if (power > best) {
            second = best;
            best = power;
            best_tone = i;
        } else if (power > second) {
            second = power;
        }
    }

    float best_db = 10.0f * log10f(best + 1e-12f);
    float second_db = 10.0f * log10f(second + 1e-12f);

    if (best_tone < 0 || best_db < MIN_TONE_DB ||
        best_db - second_db < MIN_MARGIN_DB) {
        return -1;
    }

    return best_tone;
}

static void service_repeat_timer() {
    if (!have_symbol || !repeat_timer_armed) return;
    if (transition_pending || candidate_tone >= 0) return;

    uint32_t now = micros();
    if (!time_reached(now, next_repeat_us + EDGE_GUARD_US)) return;

    emit_symbol(current_tone);
    next_repeat_us += SYMBOL_PERIOD_US;

    // Never emit a burst of catch-up symbols.
    if (time_reached(now, next_repeat_us + EDGE_GUARD_US)) {
        next_repeat_us = now + SYMBOL_PERIOD_US;
    }
}

static void process_classified_tone(int detected_tone) {
    if (detected_tone < 0) {
        transition_pending = true;
        return;
    }

    transition_pending = false;

    if (current_tone < 0) {
        current_tone = detected_tone;
        candidate_tone = -1;
        candidate_count = 0;
        emit_symbol(current_tone);
        next_repeat_us = micros() + SYMBOL_PERIOD_US;
        repeat_timer_armed = true;
        return;
    }

    if (detected_tone == current_tone) {
        candidate_tone = -1;
        candidate_count = 0;
        service_repeat_timer();
        return;
    }

    if (candidate_tone != detected_tone) {
        candidate_tone = detected_tone;
        candidate_count = 1;
    } else {
        candidate_count++;
    }

    if (candidate_count < REQUIRED_STABLE_FRAMES) return;

    current_tone = candidate_tone;
    candidate_tone = -1;
    candidate_count = 0;
    emit_symbol(current_tone);
    next_repeat_us = micros() + SYMBOL_PERIOD_US;
    repeat_timer_armed = true;
}

static bool process_one_frame() {
    static uint8_t raw_buf[FRAME_BYTES];
    uint32_t bytes_read = 0;

    esp_err_t ret = adc_continuous_read(
        adc_handle, raw_buf, FRAME_BYTES, &bytes_read, 0);
    if (ret != ESP_OK || bytes_read != FRAME_BYTES) return false;

    adc_digi_output_data_t *p =
        reinterpret_cast<adc_digi_output_data_t *>(raw_buf);

    float mean = 0.0f;
    for (int i = 0; i < FFT_SIZE; i++) {
        samples[i] = (float)p[i].type1.data;
        mean += samples[i];
    }
    mean /= FFT_SIZE;

    for (int i = 0; i < FFT_SIZE; i++) {
        float value = (samples[i] - mean) * window_fn[i];
        fft_buf[2 * i] = value;
        fft_buf[2 * i + 1] = 0.0f;
    }

    dsps_fft2r_fc32(fft_buf, FFT_SIZE);
    dsps_bit_rev_fc32(fft_buf, FFT_SIZE);

    for (int k = 0; k <= FFT_SIZE / 2; k++) {
        float re = fft_buf[2 * k];
        float im = fft_buf[2 * k + 1];
        magnitude[k] = sqrtf(re * re + im * im);
    }

    process_classified_tone(classify_tone());
    return true;
}

static bool IRAM_ATTR adc_conv_done_cb(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *edata,
    void *user_data) {
    BaseType_t must_yield = pdFALSE;
    vTaskNotifyGiveFromISR(fft_task_handle, &must_yield);
    return must_yield == pdTRUE;
}

static void adc_init() {
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = (uint32_t)(FRAME_BYTES * FRAMES_IN_RING),
        .conv_frame_size = FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_digi_pattern_config_t pattern = {
        .atten = ADC_ATTEN_DB_12,
        .channel = ADC_CHANNEL,
        .unit = ADC_UNIT_USED,
        .bit_width = ADC_BITWIDTH_12,
    };

    adc_continuous_config_t config = {
        .pattern_num = 1,
        .adc_pattern = &pattern,
        .sample_freq_hz = SAMPLE_RATE_HZ,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };

    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &config));
    adc_continuous_evt_cbs_t callbacks = {
        .on_conv_done = adc_conv_done_cb,
    };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(
        adc_handle, &callbacks, nullptr));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

static void fft_task(void *parameter) {
    while (true) {
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
        while (process_one_frame()) taskYIELD();
    }
}

static void handle_serial_commands() {
    static char line[MAX_EXPECTED_PATTERN + 8];
    static size_t length = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c != '\n' && c != '\r') {
            if (length < sizeof(line) - 1) line[length++] = c;
            continue;
        }

        if (length == 0) continue;
        line[length] = '\0';

        // Accept commands with optional leading whitespace.
        size_t command_start = 0;
        while (line[command_start] == ' ' || line[command_start] == '\t') {
            command_start++;
        }
        char command = line[command_start];

        if (command == 'p' || command == 'P') {
            size_t start = command_start + 1;
            while (line[start] == ' ' || line[start] == '\t') start++;

            size_t n = 0;
            bool valid = true;
            for (size_t i = start; line[i] != '\0'; i++) {
                if ((line[i] != '0' && line[i] != '1') ||
                    n >= MAX_EXPECTED_PATTERN) {
                    valid = false;
                    break;
                }
                expected_pattern[n++] = line[i];
            }

            if (valid && n > 0 && (n % BITS_PER_SYMBOL) == 0) {
                expected_pattern[n] = '\0';
                expected_length = n;
                ber_enabled = true;
                reset_ber_counters();
                Serial.printf("BER pattern set (%u bits): %s\n",
                              (unsigned)n, expected_pattern);
            } else {
                Serial.printf("Usage: p <pattern length divisible by %d>\n",
                              BITS_PER_SYMBOL);
            }
        } else if (command == 'r' || command == 'R') {
            print_ber_report();
        } else if (command == 'c' || command == 'C') {
            reset_ber_counters();
            Serial.println("BER counters cleared");
        } else if (command == 'b' || command == 'B') {
            print_received_bits = !print_received_bits;
            Serial.printf("Received-bit printing %s\n",
                          print_received_bits ? "ON" : "OFF");
        } else if (command == 'h' || command == 'H' || command == '?') {
            Serial.println();
            Serial.println("Commands:");
            Serial.printf("  p <bits>  Set BER pattern; length divisible by %d\n",
                          BITS_PER_SYMBOL);
            Serial.println("  r         Print BER report");
            Serial.println("  c         Clear BER counters and reacquire");
            Serial.println("  b         Toggle received-bit printing");
            Serial.println("  h or ?    Show this help");
        } else {
            Serial.println("Unknown command. Type h for help.");
        }

        length = 0;
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    for (int i = 0; i < NUM_TONES; i++) {
        tone_bin[i] = freq_to_bin(TONE_FREQ_HZ[i]);
    }

    Serial.println("==== Flexible M-FSK receiver ====");
    Serial.printf("Bits/symbol: %d, tones: %d\n",
                  BITS_PER_SYMBOL, NUM_TONES);
    Serial.printf("FFT: %d samples, %.2f ms/frame\n",
                  FFT_SIZE, 1000.0f * FFT_SIZE / SAMPLE_RATE_HZ);
    Serial.printf("Symbol rate: %d symbols/s, period: %lu us\n",
                  SYMBOL_RATE_HZ, (unsigned long)SYMBOL_PERIOD_US);

    for (int i = 0; i < NUM_TONES; i++) {
        Serial.printf("tone[%d] = %.1f Hz, bin %d, symbol value %u\n",
                      i, TONE_FREQ_HZ[i], tone_bin[i], gray_value(i));
    }

    Serial.println("Commands:");
    Serial.printf("  p <bits>  Set BER pattern; length divisible by %d\n",
                  BITS_PER_SYMBOL);
    Serial.println("  r         Print BER report");
    Serial.println("  c         Clear BER counters and reacquire");
    Serial.println("  b         Toggle received-bit printing");
    Serial.println("  h or ?    Show this help");
    Serial.println("Waiting for a tone; no preamble is used.");

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(nullptr, FFT_SIZE));
    dsps_wind_hann_f32(window_fn, FFT_SIZE);

    xTaskCreatePinnedToCore(
        fft_task, "fft_task", 8192, nullptr, 5, &fft_task_handle, 0);

    adc_init();
}

void loop() {
    handle_serial_commands();
    delay(1);
}
