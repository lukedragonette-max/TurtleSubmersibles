#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"
#include "driver/gpio.h"
#include "esp_timer.h"

// ============================================================================
// Acoustic FSK receiver + three ultrasonic sensors on an analog shared UART
//
// ADC1 is configured as a 10-entry repeating pattern:
//   GPIO35, GPIO35, GPIO35, GPIO35, GPIO35,
//   GPIO35, GPIO35, GPIO35, GPIO35, GPIO34
//
// At 2,000,000 aggregate conversions/s this gives:
//   GPIO35 analog UART: 1,800,000 samples/s (15.625 samples/bit at 115200)
//   GPIO34 acoustic FSK: 200,000 samples/s
//
// GPIO35 is decoded in software using a calibrated ADC raw threshold.
// GPIO0, GPIO2, and GPIO4 are software-UART TX pins for sensor triggering.
// The sensors' responses are expected on the shared GPIO35 line:
//   FF, distance_high, distance_low, checksum
// checksum = (FF + high + low) & FF
//
// This is intended for the classic ESP32 ADC1 channel mapping:
//   GPIO34 = ADC1_CHANNEL_6, GPIO35 = ADC1_CHANNEL_7.
// ============================================================================

#include "soc/soc_caps.h"

#define ACOUSTIC_ADC_CHANNEL ADC_CHANNEL_6
#define UART_ADC_CHANNEL     ADC_CHANNEL_7
#define ADC_UNIT_USED        ADC_UNIT_1

#define ADC_AGGREGATE_RATE_HZ 1200000//2000000
#define ADC_UART_RATE_HZ      1000000//1800000
#define ADC_ACOUSTIC_RATE_HZ  200000
#define ADC_PATTERN_LENGTH    6//10
#define ADC_UART_SLOTS        5//9
#define ADC_ACOUSTIC_SLOTS    1

#define FFT_SIZE              512
#define ADC_CONVERSIONS_FRAME (FFT_SIZE * ADC_PATTERN_LENGTH)
#define FRAME_BYTES           (ADC_CONVERSIONS_FRAME * SOC_ADC_DIGI_RESULT_BYTES)
#define FRAMES_IN_RING        8

// Set to 1 while diagnosing the analog UART. Decoded frames are printed
// whenever the stop bit is sampled.
#define UART_DEBUG_FRAMES     0

// Tune this using the raw ADC values measured for the actual 1.9 V and 3.3 V
// UART levels.  3100 is approximately 2.5 V on a nominal 0..3.3 V / 12-bit
// scale; the ESP32 ADC is not perfectly linear, so calibration is recommended.
#define UART_THRESHOLD_RAW    3100

#define SENSOR_BAUD           115200UL
#define SENSOR_BIT_US         (1000000UL / SENSOR_BAUD)
#define SENSOR_RESPONSE_MS    100
#define SENSOR_TRIGGER_BYTE   0x55
#define SENSOR_HEADER_BYTE    0xFF

// Automatic polling: scan sensors 1, 2, and 3 sequentially twice per second.
#define AUTO_SENSOR_POLL_ENABLED       1
#define AUTO_SENSOR_POLL_INTERVAL_MS   1000UL

#define SENSOR1_TX_PIN        0
#define SENSOR2_TX_PIN        2
#define SENSOR3_TX_PIN        4

#define BITS_PER_SYMBOL 2
static_assert(BITS_PER_SYMBOL >= 1 && BITS_PER_SYMBOL <= 4,
              "BITS_PER_SYMBOL must be 1..4");
constexpr int NUM_TONES = 1 << BITS_PER_SYMBOL;

static const float TONE_FREQ_HZ[16] = {
    18164.0f, 20833.0f, 22917.0f, 25000.0f,
    27000.0f, 29000.0f, 31000.0f, 33000.0f,
    35000.0f, 37000.0f, 39000.0f, 41000.0f,
    43000.0f, 45000.0f, 47000.0f, 49000.0f
};

#define SYMBOL_RATE_HZ         75
#define SYMBOL_PERIOD_US       (1000000UL / SYMBOL_RATE_HZ)
#define REQUIRED_STABLE_FRAMES 1
#define SEARCH_BINS            3
#define MIN_TONE_DB            48.0f
#define MIN_MARGIN_DB          3.0f
#define EDGE_GUARD_US          3000UL

#define MAX_EXPECTED_PATTERN    256
#define BER_ACQUISITION_PERIODS 3
#define BER_REPORT_INTERVAL_BITS 0
#define PRINT_BER_MISMATCHES    0

static adc_continuous_handle_t adc_handle = nullptr;
static TaskHandle_t adc_task_handle = nullptr;

__attribute__((aligned(16))) static float fft_buf[FFT_SIZE * 2];
static float window_fn[FFT_SIZE];
static float acoustic_samples[FFT_SIZE];
static float magnitude[FFT_SIZE / 2 + 1];
static int tone_bin[NUM_TONES];
static size_t acoustic_count = 0;

// ----------------------------- FSK state ----------------------------------
static int current_tone = -1;
static int candidate_tone = -1;
static int candidate_count = 0;
static bool transition_pending = false;
static uint32_t next_repeat_us = 0;
static bool repeat_timer_armed = false;
static bool have_symbol = false;

// ----------------------------- BER state ----------------------------------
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

// ------------------------- Analog UART state -------------------------------
// Fixed-point sample timing avoids accumulating fractional 15.625-sample bits.
static constexpr uint32_t UART_FP_SHIFT = 16;
static constexpr uint32_t UART_BIT_PERIOD_FP =
    (uint32_t)(((uint64_t)ADC_UART_RATE_HZ << UART_FP_SHIFT) / SENSOR_BAUD);
static constexpr uint32_t UART_HALF_START_FP = UART_BIT_PERIOD_FP +
    UART_BIT_PERIOD_FP / 2;

static bool uart_line_high = true;
static uint64_t uart_sample_index = 0;
static uint64_t uart_next_sample_fp = 0;
static uint8_t uart_byte = 0;
static uint8_t uart_bit_index = 0;
static enum class AnalogUartState : uint8_t { IDLE, DATA, STOP } uart_state = AnalogUartState::IDLE;

#define UART_RX_RING_SIZE 128
static volatile uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t uart_rx_head = 0;
static volatile uint16_t uart_rx_tail = 0;
static uint32_t uart_framing_errors = 0;
static uint32_t uart_overruns = 0;

static void analog_uart_push(uint8_t value) {
    uint16_t next = (uint16_t)((uart_rx_head + 1) % UART_RX_RING_SIZE);
    if (next == uart_rx_tail) {
        uart_overruns++;
        return;
    }
    uart_rx_ring[uart_rx_head] = value;
    uart_rx_head = next;
}

static bool analog_uart_available() {
    return uart_rx_head != uart_rx_tail;
}

static int analog_uart_read() {
    if (!analog_uart_available()) return -1;
    uint8_t value = uart_rx_ring[uart_rx_tail];
    uart_rx_tail = (uint16_t)((uart_rx_tail + 1) % UART_RX_RING_SIZE);
    return value;
}

static void analog_uart_flush() {
    uart_rx_tail = uart_rx_head;
}

static void analog_uart_sample(uint16_t raw) {
    bool high = raw >= UART_THRESHOLD_RAW;
    uint64_t now_fp = uart_sample_index << UART_FP_SHIFT;

    if (uart_state == AnalogUartState::IDLE) {
        if (uart_line_high && !high) {
            uart_state = AnalogUartState::DATA;
            uart_byte = 0;
            uart_bit_index = 0;
            uart_next_sample_fp = now_fp + UART_HALF_START_FP;
        }
        uart_line_high = high;
        uart_sample_index++;
        return;
    }

    if (now_fp >= uart_next_sample_fp) {
        if (uart_state == AnalogUartState::DATA) {
            if (high) uart_byte |= (uint8_t)(1U << uart_bit_index);
            uart_bit_index++;
            if (uart_bit_index >= 8) uart_state = AnalogUartState::STOP;
            uart_next_sample_fp += UART_BIT_PERIOD_FP;
        } else {
#if UART_DEBUG_FRAMES
            Serial.printf("UART frame: byte=0x%02X stop=%d\n",
                          uart_byte, high ? 1 : 0);
#endif
            if (high) {
                analog_uart_push(uart_byte);
            } else {
                uart_framing_errors++;
            }
            uart_state = AnalogUartState::IDLE;
            uart_next_sample_fp = 0;
        }
    }

    uart_line_high = high;
    uart_sample_index++;
}

// ---------------------------- BER helpers ---------------------------------
static uint8_t gray_value(uint8_t tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}

static inline bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

static inline int freq_to_bin(float frequency_hz) {
    return (int)roundf(frequency_hz * FFT_SIZE / ADC_ACOUSTIC_RATE_HZ);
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
        size_t acquisition_length = expected_length * BER_ACQUISITION_PERIODS;
        if (acquisition_count < acquisition_length)
            acquisition_buffer[acquisition_count++] = bit;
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
    expected_index = (expected_index + 1) % expected_length;

#if BER_REPORT_INTERVAL_BITS > 0
    if (ber_total_bits - ber_reported_bits >= BER_REPORT_INTERVAL_BITS) {
        ber_reported_bits = ber_total_bits;
        print_ber_report();
    }
#endif
}

static void emit_bit(uint8_t bit) {
    if (print_received_bits) Serial.print(bit ? '1' : '0');
    compare_bit(bit);
}

static void emit_symbol(uint8_t tone_slot) {
    uint8_t symbol = gray_value(tone_slot);
    for (int shift = BITS_PER_SYMBOL - 1; shift >= 0; shift--)
        emit_bit((symbol >> shift) & 1U);
    if (print_received_bits) Serial.print(' ');
    have_symbol = true;
}

static float tone_power(int center_bin) {
    float power = 0.0f;
    for (int offset = -SEARCH_BINS; offset <= SEARCH_BINS; offset++) {
        int k = center_bin + offset;
        if (k >= 1 && k < FFT_SIZE / 2) power += magnitude[k] * magnitude[k];
    }
    return power;
}

static int classify_tone() {
    float best = -1.0f, second = -1.0f;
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
        best_db - second_db < MIN_MARGIN_DB) return -1;
    return best_tone;
}

static void service_repeat_timer() {
    if (!have_symbol || !repeat_timer_armed) return;
    if (transition_pending || candidate_tone >= 0) return;
    uint32_t now = micros();
    if (!time_reached(now, next_repeat_us + EDGE_GUARD_US)) return;
    emit_symbol(current_tone);
    next_repeat_us += SYMBOL_PERIOD_US;
    if (time_reached(now, next_repeat_us + EDGE_GUARD_US))
        next_repeat_us = now + SYMBOL_PERIOD_US;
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

static void process_acoustic_frame() {
    float mean = 0.0f;
    for (int i = 0; i < FFT_SIZE; i++) mean += acoustic_samples[i];
    mean /= FFT_SIZE;

    for (int i = 0; i < FFT_SIZE; i++) {
        fft_buf[2 * i] = (acoustic_samples[i] - mean) * window_fn[i];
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
}

static bool process_one_adc_frame() {
    static uint8_t raw_buf[FRAME_BYTES];
    uint32_t bytes_read = 0;
    esp_err_t ret = adc_continuous_read(
        adc_handle, raw_buf, FRAME_BYTES, &bytes_read, 0);
    if (ret != ESP_OK || bytes_read != FRAME_BYTES) return false;

    adc_digi_output_data_t *p =
        reinterpret_cast<adc_digi_output_data_t *>(raw_buf);

    for (int i = 0; i < ADC_CONVERSIONS_FRAME; i++) {
        uint8_t channel = p[i].type1.channel;
        uint16_t raw = p[i].type1.data;

        if (channel == UART_ADC_CHANNEL) {
            analog_uart_sample(raw);
        } else if (channel == ACOUSTIC_ADC_CHANNEL) {
            acoustic_samples[acoustic_count++] = (float)raw;
            if (acoustic_count == FFT_SIZE) {
                process_acoustic_frame();
                acoustic_count = 0;
            }
        }
    }
    return true;
}

static bool IRAM_ATTR adc_conv_done_cb(
    adc_continuous_handle_t handle,
    const adc_continuous_evt_data_t *edata,
    void *user_data) {
    BaseType_t must_yield = pdFALSE;
    vTaskNotifyGiveFromISR(adc_task_handle, &must_yield);
    return must_yield == pdTRUE;
}

static void adc_init() {
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = (uint32_t)(FRAME_BYTES * FRAMES_IN_RING),
        .conv_frame_size = FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_digi_pattern_config_t pattern[ADC_PATTERN_LENGTH] = {};
    for (int i = 0; i < ADC_PATTERN_LENGTH; i++) {
        pattern[i].atten = ADC_ATTEN_DB_12;
        pattern[i].channel = (i == ADC_PATTERN_LENGTH - 1)
            ? ACOUSTIC_ADC_CHANNEL : UART_ADC_CHANNEL;
        pattern[i].unit = ADC_UNIT_USED;
        pattern[i].bit_width = ADC_BITWIDTH_12;
    }

    adc_continuous_config_t config = {
        .pattern_num = ADC_PATTERN_LENGTH,
        .adc_pattern = pattern,
        .sample_freq_hz = ADC_AGGREGATE_RATE_HZ,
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

static void adc_task(void *parameter) {
    constexpr int MAX_FRAMES_PER_BATCH = 4;

    while (true) {
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

        int frames_processed = 0;
        while (frames_processed < MAX_FRAMES_PER_BATCH &&
               process_one_adc_frame()) {
            frames_processed++;
        }

        // Prevent this high-priority task from starving IDLE0 and tripping
        // the task watchdog while retaining DMA headroom in the ring.
        vTaskDelay(1);
    }
}

// ------------------------ Sensor transmit/receive --------------------------
static void uart_tx_bit(bool level) {
    gpio_set_level((gpio_num_t)SENSOR1_TX_PIN, level ? 1 : 0);
}

static void send_sensor_byte(uint8_t tx_pin, uint8_t value) {
    int64_t target = esp_timer_get_time();
    gpio_set_level((gpio_num_t)tx_pin, 0); // start bit
    target += SENSOR_BIT_US;
    while (esp_timer_get_time() < target) {}

    for (int bit = 0; bit < 8; bit++) {
        gpio_set_level((gpio_num_t)tx_pin, (value >> bit) & 1U);
        target += SENSOR_BIT_US;
        while (esp_timer_get_time() < target) {}
    }

    gpio_set_level((gpio_num_t)tx_pin, 1); // stop bit
    target += SENSOR_BIT_US;
    while (esp_timer_get_time() < target) {}
}

static bool wait_for_sensor_byte(uint8_t &value, uint32_t timeout_ms) {
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < timeout_ms) {
        int v = analog_uart_read();
        if (v >= 0) {
            value = (uint8_t)v;
            return true;
        }
        delay(1);
    }
    return false;
}

static bool read_sensor(uint8_t tx_pin, uint16_t &distance_mm) {
    analog_uart_flush();
    uart_framing_errors = 0;
    uart_overruns = 0;

    send_sensor_byte(tx_pin, SENSOR_TRIGGER_BYTE);
    Serial.println("Trigger sent: 0x55");
    Serial.println("Received bytes:");

    uint8_t b[4] = {};
    size_t count = 0;
    uint32_t start = millis();

    // Collect the first four valid decoded bytes. The frame diagnostics above
    // show every attempted frame, including bytes rejected for bad stop bits.
    while (count < 4 &&
           (uint32_t)(millis() - start) < SENSOR_RESPONSE_MS) {
        int value = analog_uart_read();
        if (value >= 0) {
            b[count] = (uint8_t)value;
            Serial.printf("  byte[%u] = 0x%02X\\n",
                          (unsigned)count, b[count]);
            count++;
        } else {
            delay(1);
        }
    }

    if (count != 4) {
        Serial.printf("Only received %u/4 bytes; framing_errors=%lu\n",
                      (unsigned)count,
                      (unsigned long)uart_framing_errors);
        return false;
    }

    uint8_t checksum = (uint8_t)((b[0] + b[1] + b[2]) & 0xFF);
    Serial.printf("Packet: %02X %02X %02X %02X, calculated checksum=%02X\n",
                  b[0], b[1], b[2], b[3], checksum);

    if (b[0] != SENSOR_HEADER_BYTE) {
        Serial.println("Invalid header");
        return false;
    }

    if (checksum != b[3]) {
        Serial.println("Checksum mismatch");
        return false;
    }

    distance_mm = ((uint16_t)b[1] << 8) | b[2];
    return true;
}

static uint8_t sensor_pin_from_number(int sensor) {
    if (sensor == 1) return SENSOR1_TX_PIN;
    if (sensor == 2) return SENSOR2_TX_PIN;
    return SENSOR3_TX_PIN;
}

static void print_sensor_result(int sensor, bool ok, uint16_t distance_mm) {
    if (ok) {
        Serial.printf("Sensor %d: %u mm\n", sensor, distance_mm);
    } else {
        Serial.printf("Sensor %d: read failed\n", sensor);
    }
}

static void poll_all_sensors() {
    for (int sensor = 1; sensor <= 3; sensor++) {
        uint16_t distance = 0;
        bool ok = read_sensor(sensor_pin_from_number(sensor), distance);
        print_sensor_result(sensor, ok, distance);
        delay(5);
    }
}

// ---------------------------- Commands ------------------------------------
static void handle_serial_commands() {
    static char line[MAX_EXPECTED_PATTERN + 16];
    static size_t length = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c != '\n' && c != '\r') {
            if (length < sizeof(line) - 1) line[length++] = c;
            continue;
        }
        if (length == 0) continue;
        line[length] = '\0';

        size_t start = 0;
        while (line[start] == ' ' || line[start] == '\t') start++;
        char command = line[start];

        if (command == 's' || command == 'S') {
            int sensor = atoi(line + start + 1);
            if (sensor < 1 || sensor > 3) {
                Serial.println("Usage: s 1|2|3");
            } else {
                uint16_t distance = 0;
                bool ok = read_sensor(sensor_pin_from_number(sensor), distance);
                if (ok) Serial.printf("Sensor %d: %u mm\n", sensor, distance);
                else Serial.printf("Sensor %d: read failed\n", sensor);
            }
        } else if (command == 'p' || command == 'P') {
            size_t p = start + 1;
            while (line[p] == ' ' || line[p] == '\t') p++;
            size_t n = 0;
            bool valid = true;
            for (; line[p] != '\0'; p++) {
                if ((line[p] != '0' && line[p] != '1') ||
                    n >= MAX_EXPECTED_PATTERN) {
                    valid = false;
                    break;
                }
                expected_pattern[n++] = line[p];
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
            Serial.println("Commands:");
            Serial.println("  s 1|2|3   Trigger and read one sensor");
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

    pinMode(SENSOR1_TX_PIN, OUTPUT);
    pinMode(SENSOR2_TX_PIN, OUTPUT);
    pinMode(SENSOR3_TX_PIN, OUTPUT);
    digitalWrite(SENSOR1_TX_PIN, HIGH);
    digitalWrite(SENSOR2_TX_PIN, HIGH);
    digitalWrite(SENSOR3_TX_PIN, HIGH);

    for (int i = 0; i < NUM_TONES; i++) tone_bin[i] = freq_to_bin(TONE_FREQ_HZ[i]);

    Serial.println("==== Acoustic FSK + 1.8 MHz analog UART ====");
    Serial.printf("ADC aggregate: %d samples/s\n", ADC_AGGREGATE_RATE_HZ);
    Serial.printf("GPIO35 UART: %d samples/s, %.3f samples/bit\n",
                  ADC_UART_RATE_HZ, (double)ADC_UART_RATE_HZ / SENSOR_BAUD);
    Serial.printf("GPIO34 acoustic: %d samples/s\n", ADC_ACOUSTIC_RATE_HZ);
    Serial.printf("UART raw threshold: %d\n", UART_THRESHOLD_RAW);
    Serial.println("Commands: s 1|2|3, p <bits>, r, c, b, h");

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(nullptr, FFT_SIZE));
    dsps_wind_hann_f32(window_fn, FFT_SIZE);

    xTaskCreatePinnedToCore(
        adc_task, "adc_task", 12288, nullptr, 6, &adc_task_handle, 0);
    adc_init();
}

void loop() {
    handle_serial_commands();

#if AUTO_SENSOR_POLL_ENABLED
    static uint32_t next_sensor_poll_ms = 0;
    uint32_t now_ms = millis();

    if ((int32_t)(now_ms - next_sensor_poll_ms) >= 0) {
        next_sensor_poll_ms = now_ms + AUTO_SENSOR_POLL_INTERVAL_MS;
        poll_all_sensors();
    }
#endif

    delay(1);
}
