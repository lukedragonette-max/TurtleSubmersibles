#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"

// ---------------- Configuration ----------------
#define ADC_CHANNEL        ADC_CHANNEL_6      // GPIO34 on ADC1
#define ADC_UNIT_USED      ADC_UNIT_1
#define SAMPLE_RATE_HZ     200000
#define FFT_SIZE           1024               // ~195 Hz/bin, ~5.1 ms/frame
#define FRAMES_IN_RING     8                  // ~40 ms of slack for a busy loop()

#define FREQ_BAND_LOW_HZ   10000.0f
#define FREQ_BAND_HIGH_HZ  50000.0f

// --- Test square-wave output on GPIO17, via the LEDC (PWM) peripheral at
//     50% duty cycle. Runs in hardware off the LEDC timer -- no CPU/DMA
//     cost, and unlike the DAC cosine generator, LEDC supports retuning
//     frequency live with a single call (no stop/delete/recreate needed). ---
#define SQUARE_OUT_ENABLE   1
#define SQUARE_OUT_PIN      17
#define SQUARE_FREQ_HZ      20000   // pick anything within your 10-50kHz band to test
#define SQUARE_LEDC_CHANNEL 0
#define SQUARE_LEDC_RES_BITS 8      // duty resolution; 50% duty = 128/256 regardless of freq

// --- Rough ASCII spectrum display settings ---
#define NUM_BARS           20      // number of bars across the 10-50kHz band
#define BAR_MAX_CHARS      50      // widest a bar can print
#define DB_FLOOR           30.0f   // dB value that maps to an empty bar (set just below your noise floor)
#define DB_CEIL            100.0f  // dB value that maps to a full-width bar (set above your loudest expected signal)
#define PRINT_PERIOD       100


// One ADC "frame" = FFT_SIZE samples. ESP32 (original) continuous mode
// packs each sample into 2 bytes (type1 format).
#define FRAME_BYTES (FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES)

// ---------------- Globals ----------------
static adc_continuous_handle_t adc_handle = NULL;
static TaskHandle_t fft_task_handle = NULL;

__attribute__((aligned(16))) static float fft_buf[FFT_SIZE * 2]; // interleaved re/im
static float window[FFT_SIZE];
static float samples[FFT_SIZE];
static float mag[FFT_SIZE / 2 + 1];

static int bin_low, bin_high;
static int bar_bin_start[NUM_BARS + 1]; // bin edges for each bar's frequency group
static char bar_line[BAR_MAX_CHARS + 1];

static int frame_count = 0;

// Convert a linear magnitude bar into a fixed-width ASCII bar, logarithmic (dB) scale.
static void print_spectrum() {
    // Track the single loudest bin across the whole displayed band
    float peak_mag = 0.0f;
    int peak_bin = bin_low;

    for (int b = 0; b < NUM_BARS; b++) {
        // Average magnitude of all bins that fall in this bar's frequency range
        int k0 = bar_bin_start[b];
        int k1 = bar_bin_start[b + 1];
        if (k1 <= k0) k1 = k0 + 1;

        float sum = 0.0f;
        int count = 0;
        for (int k = k0; k < k1; k++) {
            sum += mag[k];
            count++;
            if (mag[k] > peak_mag) {   // track loudest individual bin, not the bar average
                peak_mag = mag[k];
                peak_bin = k;
            }
        }
        float avg_mag = (count > 0) ? (sum / count) : 0.0f;

        // Convert to dB (add a tiny epsilon to avoid log(0))
        float db = 20.0f * log10f(avg_mag + 1e-6f);

        // Map dB range to bar width
        float frac = (db - DB_FLOOR) / (DB_CEIL - DB_FLOOR);
        if (frac < 0.0f) frac = 0.0f;
        if (frac > 1.0f) frac = 1.0f;
        int bar_len = (int)(frac * BAR_MAX_CHARS);

        float freq_center = (float)(k0 + k1) * 0.5f * SAMPLE_RATE_HZ / FFT_SIZE;

        memset(bar_line, '#', bar_len);
        bar_line[bar_len] = '\0';
        Serial.printf("%6.0f Hz | %-*s %.1f dB\n", freq_center, BAR_MAX_CHARS, bar_line, db);
    }

    // Report the peak (loudest single bin) in the displayed band
    float peak_freq = (float)peak_bin * SAMPLE_RATE_HZ / FFT_SIZE;
    float peak_db = 20.0f * log10f(peak_mag + 1e-6f);
    Serial.printf("Peak: %.0f Hz (%.1f dB)\n", peak_freq, peak_db);

    Serial.println();
}

// ---------------- ADC DMA callback ----------------
// Fires from an ISR context whenever a full frame lands in the DMA buffer.
// Keep it tiny: just wake the processing task.
static bool IRAM_ATTR adc_conv_done_cb(adc_continuous_handle_t handle,
                                        const adc_continuous_evt_data_t *edata,
                                        void *user_data) {
    BaseType_t mustYield = pdFALSE;
    vTaskNotifyGiveFromISR(fft_task_handle, &mustYield);
    return (mustYield == pdTRUE);
}

static void adc_init() {
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = (uint32_t)(FRAME_BYTES * FRAMES_IN_RING),
        .conv_frame_size = FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    adc_digi_pattern_config_t adc_pattern = {
        .atten = ADC_ATTEN_DB_12,
        .channel = ADC_CHANNEL,
        .unit = ADC_UNIT_USED,
        .bit_width = ADC_BITWIDTH_12,
    };

    adc_continuous_config_t dig_cfg = {
        .pattern_num = 1,
        .adc_pattern = &adc_pattern,
        .sample_freq_hz = SAMPLE_RATE_HZ,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = adc_conv_done_cb,
    };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc_handle, &cbs, NULL));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

#if SQUARE_OUT_ENABLE
// GPIO17 has no DAC hardware, so we generate the test tone with the LEDC
// (PWM) peripheral instead: a 50%-duty PWM signal *is* a square wave.
// LEDC runs off its own hardware timer -- no CPU/DMA cost once configured,
// and (unlike the DAC cosine generator) it supports changing frequency
// live via ledcChangeFrequency(), no stop/delete/recreate needed.
#define SQUARE_FREQ_MIN_HZ  20000.0f
#define SQUARE_FREQ_MAX_HZ  40000.0f

static void square_out_init() {
    // Arduino-ESP32 core 3.x LEDC API: attach directly to a pin (no manual
    // channel numbers, no ledcSetup) -- the core picks/manages the channel.
    ledcAttach(SQUARE_OUT_PIN, SQUARE_FREQ_HZ, SQUARE_LEDC_RES_BITS);
    // 50% duty cycle regardless of resolution: half of (2^RES_BITS - 1)
    ledcWrite(SQUARE_OUT_PIN, (1 << (SQUARE_LEDC_RES_BITS - 1)));
}

// Retune the square wave to a new frequency. Safe to call repeatedly
// from loop() -- LEDC handles this live, duty is untouched (still 50%).
static void square_out_set_freq(uint32_t freq_hz) {
    ledcChangeFrequency(SQUARE_OUT_PIN, freq_hz, SQUARE_LEDC_RES_BITS);
}

// --- Serial command handling: type a number (Hz) + Enter to retune ---
// Accepts e.g. "25000" or "25000\n". Anything outside 20-40 kHz is rejected.
static void handle_serial_commands() {
    static char line_buf[32];
    static size_t line_len = 0;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (line_len > 0) {
                line_buf[line_len] = '\0';
                float freq = atof(line_buf);
                if (freq >= SQUARE_FREQ_MIN_HZ && freq <= SQUARE_FREQ_MAX_HZ) {
                    square_out_set_freq((uint32_t)freq);
                    Serial.printf("Square wave frequency set to %.0f Hz\n", freq);
                } else {
                    Serial.printf("Ignored '%s' -- enter a value between %.0f and %.0f Hz\n",
                                  line_buf, SQUARE_FREQ_MIN_HZ, SQUARE_FREQ_MAX_HZ);
                }
                line_len = 0;
            }
        } else if (line_len < sizeof(line_buf) - 1) {
            line_buf[line_len++] = c;
        }
    }
}
#endif

// ---------------- FFT / processing task ----------------
// Runs on core 0, blocked on a task notification until DMA has a frame ready.
// Never polls, never competes with your control logic on core 1.
static void fft_task(void *pvParameters) {
    static uint8_t raw_buf[FRAME_BYTES];

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t bytes_read = 0;
        esp_err_t ret = adc_continuous_read(adc_handle, raw_buf, FRAME_BYTES, &bytes_read, 0);
        if (ret != ESP_OK || bytes_read != FRAME_BYTES) {
            continue; // not a full frame yet, skip and wait for the next notification
        }

        // --- Unpack raw samples, compute DC offset ---
        adc_digi_output_data_t *p = (adc_digi_output_data_t *)raw_buf;
        float mean = 0.0f;
        for (int i = 0; i < FFT_SIZE; i++) {
            samples[i] = (float)(p[i].type1.data); // 0..4095 raw ADC counts
            mean += samples[i];
        }
        mean /= FFT_SIZE;

        // --- Remove DC, apply Hann window, load into complex FFT buffer ---
        for (int i = 0; i < FFT_SIZE; i++) {
            float s = (samples[i] - mean) * window[i];
            fft_buf[2 * i]     = s;    // real
            fft_buf[2 * i + 1] = 0.0f; // imag
        }

        // --- FFT (ESP-DSP, hand-optimized for Xtensa) ---
        dsps_fft2r_fc32(fft_buf, FFT_SIZE);
        dsps_bit_rev_fc32(fft_buf, FFT_SIZE);

        // --- Magnitude spectrum, bins 0..N/2 ---
        for (int k = 0; k <= FFT_SIZE / 2; k++) {
            float re = fft_buf[2 * k];
            float im = fft_buf[2 * k + 1];
            mag[k] = sqrtf(re * re + im * im);
        }

        // --- Print a rough ASCII-bar spectrum for the 10-50 kHz band ---
        if (++frame_count >= PRINT_PERIOD) {
            frame_count = 0;
            print_spectrum();
        }   
    }
}

void setup() {
    Serial.begin(921600);
    delay(500);

    bin_low  = (int)roundf(FREQ_BAND_LOW_HZ  * FFT_SIZE / SAMPLE_RATE_HZ);
    bin_high = (int)roundf(FREQ_BAND_HIGH_HZ * FFT_SIZE / SAMPLE_RATE_HZ);
    if (bin_high > FFT_SIZE / 2) bin_high = FFT_SIZE / 2;

    // Divide the bin_low..bin_high range into NUM_BARS equal-width groups
    for (int b = 0; b <= NUM_BARS; b++) {
        bar_bin_start[b] = bin_low + (int)roundf((float)(bin_high - bin_low) * b / NUM_BARS);
    }

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, FFT_SIZE));
    dsps_wind_hann_f32(window, FFT_SIZE);

    // Pin the capture/FFT task to core 0, leaving core 1 free for your
    // other control logic (motors, UI, comms, whatever it is).
    xTaskCreatePinnedToCore(
        fft_task,
        "fft_task",
        8192,
        NULL,
        5,              // priority: high enough to preempt loop() reliably
        &fft_task_handle,
        0               // core 0
    );

    adc_init();

#if SQUARE_OUT_ENABLE
    square_out_init();
#endif
}

void loop() {
    // Your other control logic goes here, running on core 1.
    // It can be as slow/blocking as it needs to be -- the ADC capture
    // and FFT processing on core 0 are unaffected.
#if SQUARE_OUT_ENABLE
    handle_serial_commands();
#endif
    delay(10);
}
