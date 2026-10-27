#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"
#include "driver/dac_cosine.h"


// ---------------- Configuration ----------------
#define ADC_CHANNEL        ADC_CHANNEL_6      // GPIO34 on ADC1
#define ADC_UNIT_USED      ADC_UNIT_1
#define SAMPLE_RATE_HZ     200000
#define FFT_SIZE           1024               // ~195 Hz/bin, ~5.1 ms/frame
#define FRAMES_IN_RING     8                  // ~40 ms of slack for a busy loop()

#define FREQ_BAND_LOW_HZ   10000.0f
#define FREQ_BAND_HIGH_HZ  50000.0f

// --- Test cosine output on GPIO25 (DAC_CHAN_0), via the DAC's hardware
//     cosine generator -- runs entirely in hardware, no CPU/DMA cost. ---
#define COSINE_OUT_ENABLE   1
#define COSINE_FREQ_HZ      30000   // pick anything within your 10-50kHz band to test
#define COSINE_ATTEN        DAC_COSINE_ATTEN_DEFAULT // amplitude: DEFAULT/DB_6/DB_12/DB_18 (each halves amplitude)


// --- Rough ASCII spectrum display settings ---
#define NUM_BARS           20      // number of bars across the 10-50kHz band
#define BAR_MAX_CHARS      50      // widest a bar can print
#define DB_FLOOR           30.0f    // dB value that maps to an empty bar
#define DB_CEIL            100.0f   // dB value that maps to a full-width bar
#define PRINT_PERIOD       100       // Define the ms between printing the spectrum to the serial monitor

// One ADC "frame" = FFT_SIZE samples. ESP32 (original) continuous mode
// packs each sample into 2 bytes (type1 format).
#define FRAME_BYTES (FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES)


// ---------------- Globals ----------------
static adc_continuous_handle_t adc_handle = NULL;
static TaskHandle_t fft_task_handle = NULL;
static dac_cosine_handle_t dac_cos_handle = NULL;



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

    float peak_mag = 0.0f;
    int peak_bin = bin_low;

    Serial.print("\033[H\033[2J");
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

#if COSINE_OUT_ENABLE
#define COSINE_FREQ_MIN_HZ 10000.0f
#define COSINE_FREQ_MAX_HZ 40000.0f
// GPIO25 is tied to DAC_CHAN_0 on the classic ESP32. The DAC's built-in
// cosine generator runs free in hardware once started -- no CPU, no DMA,
// no interaction with the ADC/FFT path at all.
static void dac_cosine_out_start(uint32_t freq_hz) {
    dac_cosine_config_t cos_cfg = {
        .chan_id = DAC_CHAN_0,          // GPIO25
        .freq_hz = freq_hz,
        .clk_src = DAC_COSINE_CLK_SRC_DEFAULT,
        .atten = COSINE_ATTEN,
        .phase = DAC_COSINE_PHASE_0,
        .offset = 0,
        .flags = { .force_set_freq = false },
    };
    ESP_ERROR_CHECK(dac_cosine_new_channel(&cos_cfg, &dac_cos_handle));
    ESP_ERROR_CHECK(dac_cosine_start(dac_cos_handle));
}


static void dac_cosine_out_init() {
    dac_cosine_out_start(COSINE_FREQ_HZ);
}

// Retune the cosine output to a new frequency. Safe to call repeatedly
// from loop() -- recreates the hardware channel under the hood.
static void dac_cosine_set_freq(uint32_t freq_hz) {
    if (dac_cos_handle != NULL) {
        ESP_ERROR_CHECK(dac_cosine_stop(dac_cos_handle));
        ESP_ERROR_CHECK(dac_cosine_del_channel(dac_cos_handle));
        dac_cos_handle = NULL;
    }
    dac_cosine_out_start(freq_hz);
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
                if (freq >= COSINE_FREQ_MIN_HZ && freq <= COSINE_FREQ_MAX_HZ) {
                    dac_cosine_set_freq((uint32_t)freq);
                    Serial.printf("Cosine frequency set to %.0f Hz\n", freq);
                } else {
                    Serial.printf("Ignored '%s' -- enter a value between %.0f and %.0f Hz\n",
                                  line_buf, COSINE_FREQ_MIN_HZ, COSINE_FREQ_MAX_HZ);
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
    Serial.begin(115200);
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

#if COSINE_OUT_ENABLE
        dac_cosine_out_init();
#endif
}

void loop() {
    // Your other control logic goes here, running on core 1.
    // It can be as slow/blocking as it needs to be -- the ADC capture
    // and FFT processing on core 0 are unaffected.
#if COSINE_OUT_ENABLE
    handle_serial_commands();
#endif
    delay(10);
}
