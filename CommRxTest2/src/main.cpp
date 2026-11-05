#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"

// Detects transitions between two FSK tones and prints bits:
//   high -> low = 0
//   low  -> high = 1
// No preamble or packet framing is used.

#define ADC_CHANNEL       ADC_CHANNEL_6       // GPIO34 / ADC1 channel 6
#define ADC_UNIT_USED     ADC_UNIT_1
#define SAMPLE_RATE_HZ    200000
#define FFT_SIZE          1024
#define FRAMES_IN_RING    8
#define FRAME_BYTES       (FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES)

#define LOW_FREQ_HZ       18164.0f
#define HIGH_FREQ_HZ      25000.0f

// Candidate bandwidth around each expected tone.
#define SEARCH_BINS       3

// Require this many consecutive classifications before accepting a new state.
// Increase if transition frames are noisy; decrease for faster response.
#define REQUIRED_STABLE_FRAMES 1

// Ignore peaks that are too weak. Tune using the diagnostic output.
#define MIN_PEAK_DB       55.0f

// Repeated-bit decoder: if no new edge arrives by the next bit boundary,
// repeat the last decoded bit. Set this to the transmitter's bit period.
#define BIT_RATE_HZ          75
#define BIT_PERIOD_US        (1000000ULL / BIT_RATE_HZ)
//#define REPEAT_SERVICE_US      1000UL

// Delay a repeat slightly past its nominal deadline so an FFT frame that is
// just arriving at the boundary can confirm a real edge first. This should be
// at least roughly REQUIRED_STABLE_FRAMES * FFT frame duration.
#define EDGE_GUARD_US          500UL

#define PRINT_DIAGNOSTICS 0


// BER test control. Enter commands in the Serial Monitor:
//   p 01001101   set the expected pattern and reset BER counters
//   r            print the current BER report
//   c            clear BER counters while keeping the pattern
#define MAX_EXPECTED_PATTERN 256
#define BER_ACQUISITION_PERIODS 3
// Set to 0 to disable automatic reports; use the 'r' command instead.
#define BER_REPORT_INTERVAL_BITS 0
// Do not print one line per mismatch while the ADC/FFT task is running.
// Serial output can block long enough to make the receiver miss ADC frames.
#define PRINT_BER_MISMATCHES 0

// Keep a short rolling history so BER can recover if the edge decoder
// inserts or drops a bit. Without this, one timing slip shifts the expected
// phase permanently and makes every following bit appear wrong.
#define BER_RESYNC_WINDOW 64
#define BER_RESYNC_MIN_BITS 10

static adc_continuous_handle_t adc_handle = nullptr;
static TaskHandle_t fft_task_handle = nullptr;

__attribute__((aligned(16))) static float fft_buf[FFT_SIZE * 2];
static float window[FFT_SIZE];
static float samples[FFT_SIZE];
static float mag[FFT_SIZE / 2 + 1];

static int low_bin;
static int high_bin;
static int current_state = -1;       // 0 = low, 1 = high, -1 = unknown

// Timing state for repeating-bit decoding.
static uint32_t last_edge_us = 0;
static uint32_t next_repeat_us = 0;
static bool have_decoded_bit = false;
static uint8_t last_decoded_bit = 0;
static bool repeat_timer_armed = false;

// BER state. Bits are compared cyclically against expected_pattern[].
static char expected_pattern[MAX_EXPECTED_PATTERN + 1] = "";
static size_t expected_length = 0;
static size_t expected_index = 0;
static uint64_t ber_total_bits = 0;
static uint64_t ber_error_bits = 0;
static uint64_t ber_reported_bits = 0;
static bool ber_enabled = false;

// BER acquisition: received bits are buffered until one complete expected-pattern
// length has arrived. The buffer is aligned against every possible phase of the
// cyclic expected pattern; only bits after that alignment are counted.
static uint8_t ber_acquisition_buffer[MAX_EXPECTED_PATTERN * BER_ACQUISITION_PERIODS];
static size_t ber_acquisition_count = 0;
static bool ber_acquired = false;

// Rolling BER history. This lets the BER measurement recover after the
// edge decoder inserts or drops one bit. Otherwise one slip permanently
// shifts expected_index and makes all later bits look wrong.
static uint8_t ber_history[BER_RESYNC_WINDOW];
static size_t ber_history_count = 0;
static uint32_t ber_bits_since_resync_check = 0;

// A candidate transition means the tone has changed, but it has not yet
// survived REQUIRED_STABLE_FRAMES classifications. Do not emit a repeated
// bit while this is pending; the candidate may become a real edge shortly.
static int candidate_state = -1;
static int candidate_count = 0;
static bool transition_pending = false;

static inline bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

static uint8_t bits_on_line = 0;

static void reset_ber_counters() {
    expected_index = 0;
    ber_total_bits = 0;
    ber_error_bits = 0;
    ber_reported_bits = 0;
    ber_acquisition_count = 0;
    ber_acquired = false;
    ber_history_count = 0;
    ber_bits_since_resync_check = 0;
}

static void ber_history_push(uint8_t bit) {
    if (ber_history_count < BER_RESYNC_WINDOW) {
        ber_history[ber_history_count++] = bit;
        return;
    }

    memmove(ber_history,
            ber_history + 1,
            BER_RESYNC_WINDOW - 1);
    ber_history[BER_RESYNC_WINDOW - 1] = bit;
}

// If a repeat timer inserts or loses a bit, the displayed stream can still
// look plausible, but expected_index becomes permanently shifted. Compare the
// recent received history against every cyclic phase and repair the phase only
// when the improvement is substantial and unambiguous.
static void maybe_resync_ber() {
    if (!ber_acquired || expected_length == 0 ||
        ber_history_count < BER_RESYNC_MIN_BITS) {
        return;
    }

    size_t current_phase =
        (expected_index + expected_length - ber_history_count % expected_length) %
        expected_length;

    size_t current_errors = 0;
    size_t best_phase = current_phase;
    size_t best_errors = SIZE_MAX;
    size_t second_best_errors = SIZE_MAX;

    for (size_t phase = 0; phase < expected_length; phase++) {
        size_t errors = 0;
        for (size_t i = 0; i < ber_history_count; i++) {
            uint8_t expected = (uint8_t)(
                expected_pattern[(phase + i) % expected_length] - '0');
            if (ber_history[i] != expected) errors++;
        }

        if (phase == current_phase) current_errors = errors;

        if (errors < best_errors) {
            second_best_errors = best_errors;
            best_errors = errors;
            best_phase = phase;
        } else if (errors < second_best_errors) {
            second_best_errors = errors;
        }
    }

    bool clear_winner =
        (second_best_errors == SIZE_MAX) ||
        (second_best_errors >= best_errors + 2);
    bool meaningful_improvement = current_errors >= best_errors + 3;

    if (best_phase != current_phase && clear_winner && meaningful_improvement) {
        expected_index = (best_phase + ber_history_count) % expected_length;
        Serial.printf("\\nBER resynchronized: phase %u -> next index %u "
                      "(recent errors %u -> %u)\\n",
                      (unsigned)current_phase,
                      (unsigned)expected_index,
                      (unsigned)current_errors,
                      (unsigned)best_errors);
    }
}

static void print_ber_report() {
    if (!ber_enabled || ber_total_bits == 0) {
        Serial.println("BER: no bits measured");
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

    // Acquire over several complete pattern periods. One bad or extra bit
    // during a one-period acquisition can select the wrong phase; that makes
    // the displayed stream look correct while producing a large BER.
    if (!ber_acquired) {
        size_t acquisition_length = expected_length * BER_ACQUISITION_PERIODS;
        ber_acquisition_buffer[ber_acquisition_count++] = bit;

        if (ber_acquisition_count < acquisition_length) return;

        size_t best_phase = 0;
        size_t best_errors = acquisition_length + 1;

        for (size_t phase = 0; phase < expected_length; phase++) {
            size_t errors = 0;
            for (size_t i = 0; i < acquisition_length; i++) {
                uint8_t expected = (uint8_t)(
                    expected_pattern[(phase + i) % expected_length] - '0');
                if (ber_acquisition_buffer[i] != expected) errors++;
            }
            if (errors < best_errors) {
                best_errors = errors;
                best_phase = phase;
            }
        }

        // Advance by the full acquisition length. This is written explicitly
        // rather than assuming one period, which avoids phase mistakes when
        // acquiring over multiple periods.
        expected_index = (best_phase + acquisition_length) % expected_length;
        ber_acquired = true;
        ber_acquisition_count = 0;

        Serial.printf("BER pattern aligned at phase %u; next expected index %u; "
                      "%u acquisition errors excluded\n",
                      (unsigned)best_phase,
                      (unsigned)expected_index,
                      (unsigned)best_errors);

        Serial.print("BER acquisition received: ");
        for (size_t i = 0; i < acquisition_length; i++) {
            Serial.print(ber_acquisition_buffer[i]);
        }
        Serial.println();

        Serial.print("BER acquisition expected: ");
        for (size_t i = 0; i < acquisition_length; i++) {
            Serial.print(expected_pattern[(best_phase + i) % expected_length]);
        }
        Serial.println();
        return;
    }

    uint8_t expected = (uint8_t)(expected_pattern[expected_index] - '0');
    bool mismatch = (bit != expected);

    ber_total_bits++;
    ber_history_push(bit);
    ber_bits_since_resync_check++;

    if (mismatch) {
        ber_error_bits++;
#if PRINT_BER_MISMATCHES
        Serial.printf("\n[BER mismatch] rx=%u expected=%u pattern_index=%u total=%llu\n",
                      bit, expected, (unsigned)expected_index,
                      (unsigned long long)ber_total_bits);
#endif
    }

    expected_index++;
    if (expected_index >= expected_length) expected_index = 0;

    // Check periodically, not on every bit, so a single noisy bit cannot
    // cause a phase change. This repairs the BER comparison after an
    // insertion/deletion from the edge-repeat decoder.
    if (ber_bits_since_resync_check >= expected_length) {
        ber_bits_since_resync_check = 0;
        maybe_resync_ber();
    }

#if BER_REPORT_INTERVAL_BITS > 0
    if (ber_total_bits - ber_reported_bits >= BER_REPORT_INTERVAL_BITS) {
        ber_reported_bits = ber_total_bits;
        print_ber_report();
    }
#endif
}

static void emit_bit(uint8_t bit) {
    Serial.print(bit);
    bits_on_line++;

    if (bits_on_line >= 8) {
        Serial.println();
        bits_on_line = 0;
    }

    compare_bit(bit);
    last_decoded_bit = bit;
    have_decoded_bit = true;
}

static void service_repeat_timer() {
    if (!have_decoded_bit || !repeat_timer_armed) return;

    // A possible edge or ambiguous transition frame has appeared. Wait for
    // the classifier to confirm or reject it before printing a repeat.
    if (transition_pending) return;
    if (candidate_state >= 0 && candidate_state != current_state) return;

    uint32_t now = micros();
    uint32_t guarded_deadline = next_repeat_us + EDGE_GUARD_US;
    if (time_reached(now, guarded_deadline)) {
        emit_bit(last_decoded_bit);

        // Keep the repeat clock tied to the original edge. Do not restart it
        // from 'now', because EDGE_GUARD_US would accumulate on every repeat
        // and gradually move the decoder out of phase with the transmitter.
        next_repeat_us += BIT_PERIOD_US;

        // If processing was delayed by more than one bit period, discard the
        // missed slots without printing a burst of catch-up bits.
        if (time_reached(now, next_repeat_us + EDGE_GUARD_US)) {
            next_repeat_us = now + BIT_PERIOD_US;
        }
    }
}

static inline int freq_to_bin(float freq_hz) {
    return (int)roundf(freq_hz * FFT_SIZE / SAMPLE_RATE_HZ);
}

static float band_power_and_peak(int center_bin, int &peak_bin) {
    float best_power = 0.0f;
    float total_power = 0.0f;
    peak_bin = center_bin;

    for (int offset = -SEARCH_BINS; offset <= SEARCH_BINS; offset++) {
        int k = center_bin + offset;
        if (k < 1 || k >= FFT_SIZE / 2) continue;

        float power = mag[k] * mag[k];
        total_power += power;
        if (power > best_power) {
            best_power = power;
            peak_bin = k;
        }
    }

    return total_power;
}

static void classify_frame() {
    // Classify and confirm a possible edge before servicing the repeat timer.
    // This prevents the timer from printing an old bit on the same FFT frame
    // in which the new edge becomes confirmed.
    int low_peak_bin, high_peak_bin;
    float low_power = band_power_and_peak(low_bin, low_peak_bin);
    float high_power = band_power_and_peak(high_bin, high_peak_bin);

    float best_power = max(low_power, high_power);
    float best_db = 10.0f * log10f(best_power + 1e-12f);

    int detected_state = -1;
    if (best_db >= MIN_PEAK_DB) {
        detected_state = (high_power > low_power) ? 1 : 0;
    }

#if PRINT_DIAGNOSTICS
    Serial.printf("low=%.1f dB high=%.1f dB detected=%d\n",
                  10.0f * log10f(low_power + 1e-12f),
                  10.0f * log10f(high_power + 1e-12f),
                  detected_state);
#endif

    // Transition frames can contain both tones. Preserve a pending edge and
    // suppress repeats until the next classified frame resolves it.
    if (detected_state < 0) {
        transition_pending = true;
        return;
    }

    transition_pending = false;

    if (detected_state == current_state) {
        candidate_state = -1;
        candidate_count = 0;
        service_repeat_timer();
        return;
    }

    if (detected_state != candidate_state) {
        candidate_state = detected_state;
        candidate_count = 1;
    } else {
        candidate_count++;
    }

    if (candidate_count < REQUIRED_STABLE_FRAMES) return;

    // The first detected tone establishes the reference state. It does not
    // produce a bit because no transition has occurred yet.
    if (current_state == -1) {
        current_state = candidate_state;
    } else {
        // Required mapping: high -> low prints 0; low -> high prints 1.
        uint8_t bit = (current_state == 0 && candidate_state == 1) ? 1 : 0;
        uint32_t now = micros();

        emit_bit(bit);
        current_state = candidate_state;

        // A real edge starts the timeout for an identical next bit.
        // Keep the timer relative to this edge; the receiver's FFT frame
        // timing determines the practical precision.
        next_repeat_us = now + BIT_PERIOD_US;
        last_edge_us = now;
        repeat_timer_armed = true;
    }

    candidate_state = -1;
    candidate_count = 0;

    // Run this after state processing so a confirmed edge always wins over
    // a repeat deadline on the same frame.
    service_repeat_timer();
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
        float value = (samples[i] - mean) * window[i];
        fft_buf[2 * i] = value;
        fft_buf[2 * i + 1] = 0.0f;
    }

    dsps_fft2r_fc32(fft_buf, FFT_SIZE);
    dsps_bit_rev_fc32(fft_buf, FFT_SIZE);

    for (int k = 0; k <= FFT_SIZE / 2; k++) {
        float re = fft_buf[2 * k];
        float im = fft_buf[2 * k + 1];
        mag[k] = sqrtf(re * re + im * im);
    }

    classify_frame();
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
        // Decrement one notification at a time; do not discard queued frames.
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

        // Drain all complete ADC frames currently available.
        while (process_one_frame()) {
            taskYIELD();
        }
    }
}

static void handle_serial_commands() {
    static char line[MAX_EXPECTED_PATTERN + 8];
    static size_t length = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\n' || c == '\r') {
            if (length == 0) continue;
            line[length] = '\0';

            if (line[0] == 'p' || line[0] == 'P') {
                size_t start = 1;
                while (line[start] == ' ' || line[start] == '\t') start++;
                size_t n = 0;
                bool valid = true;

                for (size_t i = start; line[i] != '\0'; i++) {
                    if (line[i] != '0' && line[i] != '1') {
                        valid = false;
                        break;
                    }
                    if (n >= MAX_EXPECTED_PATTERN) {
                        valid = false;
                        break;
                    }
                    expected_pattern[n++] = line[i];
                }

                if (valid && n > 0) {
                    expected_pattern[n] = '\0';
                    expected_length = n;
                    ber_enabled = true;
                    reset_ber_counters();
                    Serial.printf("BER pattern set (%u bits): %s\n",
                                  (unsigned)expected_length, expected_pattern);
                } else {
                    Serial.println("Usage: p 01001101");
                }
            } else if (line[0] == 'r' || line[0] == 'R') {
                print_ber_report();
            } else if (line[0] == 'c' || line[0] == 'C') {
                reset_ber_counters();
                Serial.println("BER counters cleared");
            } else {
                Serial.println("Commands: p <bits>, r = report, c = clear");
            }

            length = 0;
        } else if (length < sizeof(line) - 1) {
            line[length++] = c;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    low_bin = freq_to_bin(LOW_FREQ_HZ);
    high_bin = freq_to_bin(HIGH_FREQ_HZ);

    Serial.printf("Low tone: %.1f Hz, bin %d\n", LOW_FREQ_HZ, low_bin);
    Serial.printf("High tone: %.1f Hz, bin %d\n", HIGH_FREQ_HZ, high_bin);
    Serial.println("Waiting for a tone; transitions print bits.");

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(nullptr, FFT_SIZE));
    dsps_wind_hann_f32(window, FFT_SIZE);

    xTaskCreatePinnedToCore(
        fft_task, "fft_task", 8192, nullptr, 5, &fft_task_handle, 0);

    adc_init();
}

void loop() {
    handle_serial_commands();
    delay(100);
}