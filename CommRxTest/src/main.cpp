#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"

// =====================================================================
//  M-ARY FSK RECEIVER
//  - Reuses the ADC-DMA + FFT pipeline from the spectrum analyzer.
//  - Classifies energy at a fixed set of tone bins instead of drawing
//    a full spectrum (though 's' + Enter still shows you the spectrum).
//  - Looks for an alternating two-tone preamble to lock symbol timing,
//    then decodes length/payload/checksum using Gray-coded M-ary tones.
// =====================================================================

// ---------------- ADC / FFT configuration (unchanged) ----------------
#define ADC_CHANNEL        ADC_CHANNEL_6      // GPIO34 on ADC1
#define ADC_UNIT_USED      ADC_UNIT_1
#define SAMPLE_RATE_HZ     200000
#define FFT_SIZE           1024               // ~195 Hz/bin, ~5.1 ms/frame
#define FRAMES_IN_RING     8

#define FRAME_BYTES (FFT_SIZE * SOC_ADC_DIGI_RESULT_BYTES)

// ---------------- Link configuration (tune these) ----------------
// Overall band your front end / hardware can actually pass cleanly.
// Used only for the optional spectrum display + a harmonic sanity check.
#define HW_BAND_LOW_HZ     5000.0f
#define HW_BAND_HIGH_HZ    50000.0f

// Data band actually used for FSK tones -- a 16 kHz slice inside the HW band.
#define DATA_LOW_HZ        18000.0f
#define DATA_HIGH_HZ       25000.0f

// 1-4 bits per symbol -> 2, 4, 8, or 16 tones. Must match the transmitter.
#define BITS_PER_SYMBOL    1
static_assert(BITS_PER_SYMBOL >= 1 && BITS_PER_SYMBOL <= 4,
              "BITS_PER_SYMBOL must be 1-4");
#define NUM_TONES (1 << BITS_PER_SYMBOL)   // M

// Symbol length is defined as an exact integer number of FFT frames, not a
// millisecond value -- rounding 40ms to the nearest frame (8 frames = 40.96ms)
// previously caused ~1ms/symbol drift against a TX using delay(40), which
// accumulated enough over a message to corrupt the final checksum symbol.
// TX must hold each tone for exactly SYMBOL_PERIOD_FRAMES * FRAME_PERIOD_US.
#define SYMBOL_PERIOD_FRAMES 8      // ~41 ms/symbol at FFT_SIZE=1024, Fs=200kHz
#define PREAMBLE_SYMBOLS    8       // alternating sync-tone count TX sends
#define MAX_PAYLOAD_BYTES   64

// Detection thresholds -- tune against your measured noise floor (~40 dB
// per your bench testing). Winning tone must clear the noise floor AND
// beat the runner-up tone by the margin to count as a confident read.
#define NOISE_FLOOR_DB      62.0f
#define DETECT_MARGIN_DB    8.0f

// Set to 1 to print diagnostic info: a periodic "best sync candidate" line
// while idle (so you can see raw dB levels even if nothing ever locks), plus
// every decoded symbol value once a frame is in progress. Turn off once the
// link is working -- it's chatty and will visibly slow the serial output.
#define DEBUG_RX            0
#define DEBUG_IDLE_PERIOD_FRAMES  40   // print idle debug every ~200ms

// ---------------- Spectrum display (unchanged from before) ----------------
#define NUM_BARS           20
#define BAR_MAX_CHARS      50
#define DB_FLOOR           30.0f
#define DB_CEIL            100.0f

// ---------------- Globals ----------------
static adc_continuous_handle_t adc_handle = NULL;
static TaskHandle_t fft_task_handle = NULL;

__attribute__((aligned(16))) static float fft_buf[FFT_SIZE * 2];
static float window[FFT_SIZE];
static float samples[FFT_SIZE];
static float mag[FFT_SIZE / 2 + 1];

// Spectrum display bin bookkeeping (HW band)
static int bin_low, bin_high;
static int bar_bin_start[NUM_BARS + 1];
static char bar_line[BAR_MAX_CHARS + 1];
static volatile bool spectrum_requested = false;

// Tone table (data tones + two dedicated sync tones outside the data band)
static float tone_freq[NUM_TONES];
static int   tone_bin[NUM_TONES];
static float sync_low_freq, sync_high_freq;
static int   sync_low_bin, sync_high_bin;

static float frame_period_ms;
static int   symbol_period_frames;

static int sync_run_idx = -1;
static int sync_run_frames = 0;
static int sync_invalid_frames = 0;
static int preamble_tone_count = 0;
static uint32_t sync_run_start_frame = 0;

#define MIN_SYNC_RUN_FRAMES  4
#define MAX_SYNC_RUN_FRAMES  12
#define MAX_SYNC_INVALID     2

// ---------------- Receiver state machine ----------------
enum RxState { RX_IDLE, RX_PREAMBLE, RX_WAIT_START, RX_LENGTH, RX_PAYLOAD, RX_CHECKSUM };
static RxState rx_state = RX_IDLE;

static uint32_t frame_counter = 0;
static uint32_t symbol_start_frame = 0;

static int last_sync_idx = -1;   // 0 = sync_low, 1 = sync_high, -1 = none yet
static int edge_count = 0;

static int vote_counts[NUM_TONES];
static int valid_votes_in_symbol = 0;
static int frames_in_symbol = 0;

static uint32_t bit_accum = 0;
static int bit_accum_count = 0;

static uint8_t rx_length = 0;
static uint8_t rx_payload[MAX_PAYLOAD_BYTES];
static int rx_byte_index = 0;

// ---------------- Helpers ----------------
static inline int freq_to_bin(float freq_hz) {
    return (int)roundf(freq_hz * FFT_SIZE / SAMPLE_RATE_HZ);
}

// Gray code: tone slot t (0..M-1, in increasing frequency order) carries
// symbol value t ^ (t>>1). Adjacent tones differ by exactly one bit, so a
// single tone misread (confusing neighboring tones) flips only one bit.
static inline uint8_t gray_value(int tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}


static float tone_power(int center_bin) {
    float power = 0.0f;

    for (int offset = -2; offset <= 2; offset++) {
        int k = center_bin + offset;
        if (k >= 0 && k <= FFT_SIZE / 2) {
            power += mag[k] * mag[k];
        }
    }

    return power;
}



struct Detection { int idx; float db; bool valid; };

// Pick the loudest bin among `count` candidate bins; require it to clear
// the noise floor and beat the runner-up by DETECT_MARGIN_DB to be valid.
static Detection classify(const int *bins, int count) {
    float best_db = -1000.0f, second_db = -1000.0f;
    int best_idx = -1;

    for (int i = 0; i < count; i++) {
        float power = tone_power(bins[i]);
        float db = 10.0f * log10f(power + 1e-12f);
        if (db > best_db) {
            second_db = best_db;
            best_db = db;
            best_idx = i;
        } else if (db > second_db) {
            second_db = db;
        }
    }
    Detection d;
    d.idx = best_idx;
    d.db = best_db;
    d.valid = (best_idx >= 0) && (best_db >= NOISE_FLOOR_DB) &&
              ((best_db - second_db) >= DETECT_MARGIN_DB);
    return d;
}

static void abort_to_idle(const char *reason) {
    if (reason) Serial.printf(">>> %s -- back to idle <<<\n", reason);
    rx_state = RX_IDLE;
    last_sync_idx = -1;
    edge_count = 0;
    bit_accum = 0;
    bit_accum_count = 0;
}

static void deliver_byte(uint8_t b) {
    switch (rx_state) {
        case RX_LENGTH:
            rx_length = b;
            if (rx_length == 0 || rx_length > MAX_PAYLOAD_BYTES) {
                abort_to_idle("Bad length byte");
                return;
            }
            rx_byte_index = 0;
            rx_state = RX_PAYLOAD;
            break;

        case RX_PAYLOAD:
            rx_payload[rx_byte_index++] = b;
            if (rx_byte_index >= rx_length) {
                rx_state = RX_CHECKSUM;
            }
            break;

        case RX_CHECKSUM: {
            uint8_t calc = 0;
            for (int i = 0; i < rx_length; i++) calc ^= rx_payload[i];
            if (calc == b) {
                Serial.print(">>> Message received: \"");
                for (int i = 0; i < rx_length; i++) Serial.write(rx_payload[i]);
                Serial.println("\" <<<");
            } else {
                Serial.printf(">>> Message received but CHECKSUM FAILED "
                               "(expected 0x%02X, got 0x%02X) <<<\n", calc, b);
                Serial.print(">>> Decoded Message: \"");
                for (int i = 0; i < rx_length; i++) Serial.write(rx_payload[i]);
                Serial.println("\" <<<");
            }
            abort_to_idle(nullptr);
            break;
        }
        default:
            break;
    }
}

static void push_symbol_bits(uint8_t value) {
    bit_accum |= ((uint32_t)value << bit_accum_count);
    bit_accum_count += BITS_PER_SYMBOL;
    while (bit_accum_count >= 8) {
        uint8_t byte_out = (uint8_t)(bit_accum & 0xFF);
        bit_accum >>= 8;
        bit_accum_count -= 8;
        deliver_byte(byte_out);
        if (rx_state == RX_IDLE) return; // aborted mid-byte
    }
}

// Called once per FFT frame while inside a symbol window: classify the
// data tones for this frame and add a vote if it's a confident reading.
static void accumulate_symbol_vote() {
    Detection d = classify(tone_bin, NUM_TONES);
    if (d.valid) {
        vote_counts[d.idx]++;
        valid_votes_in_symbol++;
    }
    frames_in_symbol++;
}

// Majority vote across the symbol window -> Gray-decoded value, then reset.
static void finish_symbol_and_decode() {
    int best_slot = -1, best_count = -1;
    for (int i = 0; i < NUM_TONES; i++) {
        if (vote_counts[i] > best_count) { best_count = vote_counts[i]; best_slot = i; }
    }
    memset(vote_counts, 0, sizeof(vote_counts));
    frames_in_symbol = 0;

    if (valid_votes_in_symbol == 0 || best_slot < 0) {
        abort_to_idle("Lost signal mid-symbol");
        return;
    }
    valid_votes_in_symbol = 0;

#if DEBUG_RX
    Serial.printf("[symbol] state=%d  tone_slot=%d  freq=%.0f Hz  votes=%d  "
                  "-> symbol_value=%u\n",
                  (int)rx_state, best_slot, tone_freq[best_slot], best_count,
                  gray_value(best_slot));
#endif

    push_symbol_bits(gray_value(best_slot));
}

// Main per-frame state machine, called from fft_task after mag[] is ready.
static void process_rx_frame() {
    frame_counter++;
    int sync_bins[2] = { sync_low_bin, sync_high_bin };

    switch (rx_state) {
        case RX_IDLE:
        case RX_PREAMBLE: {
            Detection d = classify(sync_bins, 2);

#if DEBUG_RX
            if (rx_state == RX_IDLE && (frame_counter % DEBUG_IDLE_PERIOD_FRAMES) == 0) {
                // Show raw levels at both sync bins even when nothing is
                // "valid" yet, so you can see whether ANY energy is arriving
                // and how close it is to the detection thresholds.
                float db_low  = 20.0f * log10f(mag[sync_low_bin] + 1e-6f);
                float db_high = 20.0f * log10f(mag[sync_high_bin] + 1e-6f);
                Serial.printf("[idle] sync_low(%0.f Hz)=%.1f dB  sync_high(%0.f Hz)=%.1f dB  "
                              "(need >= %.1f dB and %.1f dB clear of runner-up)\n",
                              sync_low_freq, db_low, sync_high_freq, db_high,
                              NOISE_FLOOR_DB, DETECT_MARGIN_DB);
            }
#endif

            if (d.valid) {
                if (d.idx != last_sync_idx) {
                    edge_count = (last_sync_idx == -1) ? 1 : (edge_count + 1);
                    last_sync_idx = d.idx;
                    rx_state = RX_PREAMBLE;

                    if (edge_count >= PREAMBLE_SYMBOLS - 1) {
                        Serial.println(">>> Preamble detected, locking symbol timing <<<");
                        symbol_start_frame = frame_counter + symbol_period_frames;
                        edge_count = 0;
                        last_sync_idx = -1;
                        memset(vote_counts, 0, sizeof(vote_counts));
                        valid_votes_in_symbol = 0;
                        frames_in_symbol = 0;
                        bit_accum = 0;
                        bit_accum_count = 0;
                        rx_state = RX_WAIT_START;
                    }
                }
            } else if (rx_state == RX_PREAMBLE) {
                abort_to_idle(nullptr); // silent reset, noise broke the pattern
            }
            break;
        }

        case RX_WAIT_START:
            if (frame_counter >= symbol_start_frame) {
                rx_state = RX_LENGTH;
                accumulate_symbol_vote();
            }
            break;

        case RX_LENGTH:
        case RX_PAYLOAD:
        case RX_CHECKSUM:
            accumulate_symbol_vote();
            if (frames_in_symbol >= symbol_period_frames) {
                finish_symbol_and_decode();
            }
            break;
    }
}

// ---------------- Spectrum display (serial command: 's') ----------------
static void print_spectrum() {
    float peak_mag = 0.0f;
    int peak_bin = bin_low;

    Serial.print("\033[H\033[2J");
    for (int b = 0; b < NUM_BARS; b++) {
        int k0 = bar_bin_start[b];
        int k1 = bar_bin_start[b + 1];
        if (k1 <= k0) k1 = k0 + 1;

        float sum = 0.0f;
        int count = 0;
        for (int k = k0; k < k1; k++) {
            sum += mag[k];
            count++;
            if (mag[k] > peak_mag) { peak_mag = mag[k]; peak_bin = k; }
        }
        float avg_mag = (count > 0) ? (sum / count) : 0.0f;
        float db = 20.0f * log10f(avg_mag + 1e-6f);

        float frac = (db - DB_FLOOR) / (DB_CEIL - DB_FLOOR);
        if (frac < 0.0f) frac = 0.0f;
        if (frac > 1.0f) frac = 1.0f;
        int bar_len = (int)(frac * BAR_MAX_CHARS);

        float freq_center = (float)(k0 + k1) * 0.5f * SAMPLE_RATE_HZ / FFT_SIZE;

        memset(bar_line, '#', bar_len);
        bar_line[bar_len] = '\0';
        Serial.printf("%6.0f Hz | %-*s %.1f dB\n", freq_center, BAR_MAX_CHARS, bar_line, db);
    }

    float peak_freq = (float)peak_bin * SAMPLE_RATE_HZ / FFT_SIZE;
    float peak_db = 20.0f * log10f(peak_mag + 1e-6f);
    Serial.printf("Peak: %.0f Hz (%.1f dB)\n", peak_freq, peak_db);
    Serial.println();
}

// ---------------- Serial command handling ----------------
// Type 's' (no Enter needed) to print the current spectrum once.
static void handle_serial_commands() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == 's' || c == 'S') {
            spectrum_requested = true;
        }
    }
}

// ---------------- ADC DMA callback ----------------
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

    adc_continuous_evt_cbs_t cbs = { .on_conv_done = adc_conv_done_cb };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc_handle, &cbs, NULL));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

// ---------------- FFT / processing task ----------------
static void fft_task(void *pvParameters) {
    static uint8_t raw_buf[FRAME_BYTES];

    while (true) {
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

        uint32_t bytes_read = 0;
        esp_err_t ret = adc_continuous_read(adc_handle, raw_buf, FRAME_BYTES, &bytes_read, 0);
        if (ret != ESP_OK || bytes_read != FRAME_BYTES) continue;

        adc_digi_output_data_t *p = (adc_digi_output_data_t *)raw_buf;
        float mean = 0.0f;
        for (int i = 0; i < FFT_SIZE; i++) {
            samples[i] = (float)(p[i].type1.data);
            mean += samples[i];
        }
        mean /= FFT_SIZE;

        for (int i = 0; i < FFT_SIZE; i++) {
            float s = (samples[i] - mean) * window[i];
            fft_buf[2 * i]     = s;
            fft_buf[2 * i + 1] = 0.0f;
        }

        dsps_fft2r_fc32(fft_buf, FFT_SIZE);
        dsps_bit_rev_fc32(fft_buf, FFT_SIZE);

        for (int k = 0; k <= FFT_SIZE / 2; k++) {
            float re = fft_buf[2 * k];
            float im = fft_buf[2 * k + 1];
            mag[k] = sqrtf(re * re + im * im);
        }

        process_rx_frame();

        if (spectrum_requested) {
            print_spectrum();
            spectrum_requested = false;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    // ---- Spectrum display bin setup (HW band) ----
    bin_low  = freq_to_bin(HW_BAND_LOW_HZ);
    bin_high = freq_to_bin(HW_BAND_HIGH_HZ);
    if (bin_high > FFT_SIZE / 2) bin_high = FFT_SIZE / 2;
    for (int b = 0; b <= NUM_BARS; b++) {
        bar_bin_start[b] = bin_low + (int)roundf((float)(bin_high - bin_low) * b / NUM_BARS);
    }

    // ---- Tone table setup ----
    float spacing = (DATA_HIGH_HZ - DATA_LOW_HZ) / (float)(NUM_TONES - 1);
    for (int i = 0; i < NUM_TONES; i++) {
        tone_freq[i] = DATA_LOW_HZ + i * spacing;
        tone_bin[i] = freq_to_bin(tone_freq[i]);
    }
    // Sync-low must stay at/above HW_BAND_LOW_HZ (propagation floor) even if
    // DATA_LOW_HZ - spacing would otherwise land lower. Add a small margin so
    // bin-snapping can't drop it back under the floor.
    //sync_low_freq  = fmaxf(DATA_LOW_HZ - spacing, HW_BAND_LOW_HZ + 500.0f);
    //sync_high_freq = DATA_HIGH_HZ + spacing;
    sync_low_freq = 11000;
    sync_high_freq = 27000;
    sync_low_bin  = freq_to_bin(sync_low_freq);
    sync_high_bin = freq_to_bin(sync_high_freq);

    // ---- Harmonic safety check (3rd harmonic of lowest tone must clear
    //      the highest tone used, including sync tones) ----
    float min_freq_used = sync_low_freq;
    float max_freq_used = sync_high_freq;
    if (max_freq_used >= 3.0f * min_freq_used) {
        Serial.println("WARNING: tone set may collide with 3rd harmonic of "
                        "lowest tone -- consider narrowing the band or "
                        "raising DATA_LOW_HZ.");
    }
    if (sync_low_freq < HW_BAND_LOW_HZ || sync_high_freq > HW_BAND_HIGH_HZ) {
        Serial.println("WARNING: sync tones fall outside HW_BAND_LOW/HIGH_HZ "
                        "-- widen the HW band or narrow the data band.");
    }

    // ---- Timing setup ----
    frame_period_ms = 1000.0f * FFT_SIZE / SAMPLE_RATE_HZ;
    symbol_period_frames = SYMBOL_PERIOD_FRAMES;
    if (symbol_period_frames < 2) {
        Serial.println("WARNING: SYMBOL_PERIOD_FRAMES is too small relative "
                        "to the FFT frame period -- increase it.");
    }

    Serial.println("==== FSK Receiver Config ====");
    Serial.printf("Data band: %.0f - %.0f Hz, %d tones (%d bits/symbol)\n",
                  DATA_LOW_HZ, DATA_HIGH_HZ, NUM_TONES, BITS_PER_SYMBOL);
    for (int i = 0; i < NUM_TONES; i++) {
        Serial.printf("  tone[%d] = %.0f Hz (bin %d) -> symbol value %u\n",
                      i, tone_freq[i], tone_bin[i], gray_value(i));
    }
    Serial.printf("Sync tones: %.0f Hz / %.0f Hz\n", sync_low_freq, sync_high_freq);
    Serial.printf("Frame period: %.2f ms, symbol period: %d frames (~%.1f ms)\n",
                  frame_period_ms, symbol_period_frames,
                  symbol_period_frames * frame_period_ms);
    Serial.printf("Effective data rate: ~%.1f bits/sec\n",
                  1000.0f * BITS_PER_SYMBOL / (symbol_period_frames * frame_period_ms));
    Serial.println("Type 's' to print the current spectrum.");
    Serial.println("==============================");

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, FFT_SIZE));
    dsps_wind_hann_f32(window, FFT_SIZE);

    xTaskCreatePinnedToCore(fft_task, "fft_task", 8192, NULL, 5, &fft_task_handle, 0);

    adc_init();
}

void loop() {
    handle_serial_commands();
    delay(5);
}
