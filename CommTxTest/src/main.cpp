#include <Arduino.h>

// Output pin (GPIO 18 works on most ESP32 variants)
#define OUTPUT_PIN 17
#define LEDC_RES_BITS 8
#define SQUARE_DUTY 128  // 50% duty cycle

// Sync tones
#define SYNC_LOW_FREQ 11000.0
#define SYNC_HIGH_FREQ 27000.0

// Preamble definition
#define PREAMBLE_SYMBOLS 16
static int preamble[PREAMBLE_SYMBOLS] = {1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0};

// Symbol timing (in microseconds)
#define SYMBOL_PERIOD_US 1000000  // 1000 ms per symbol for testing

// --------- Tone control ---------
static void set_tone(float freq_hz) {
    ledcChangeFrequency(OUTPUT_PIN, (uint32_t)freq_hz, LEDC_RES_BITS);
}

static void tone_on() {
    ledcWrite(OUTPUT_PIN, SQUARE_DUTY);
}

static void tone_off() {
    ledcWrite(OUTPUT_PIN, 0);
}

// --------- Preamble transmission ---------
static void send_preamble() {
    Serial.println("\n>>> SENDING PREAMBLE <<<");
    for (int i = 0; i < PREAMBLE_SYMBOLS; i++) {
        float freq = (preamble[i] == 1) ? SYNC_LOW_FREQ : SYNC_HIGH_FREQ;
        Serial.printf("Symbol %d: %.0f Hz\n", i, freq);
        
        set_tone(freq);
        tone_on();
        delayMicroseconds(SYMBOL_PERIOD_US);
        tone_off();
    }
    Serial.println(">>> PREAMBLE COMPLETE <<<\n");
}

// --------- Serial input ---------
static void handle_serial_input() {
    while (Serial.available() > 0) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            send_preamble();
        }
    }
}

// --------- Setup & Loop ---------
void setup() {
    Serial.begin(115200);
    delay(500);
    
    // Initialize PWM output
    ledcAttach(OUTPUT_PIN, 11000, LEDC_RES_BITS);
    tone_off();
    
    Serial.println("=== FSK Preamble Test ===");
    Serial.printf("Output pin: GPIO %d\n", OUTPUT_PIN);
    Serial.printf("Sync tones: %.0f Hz / %.0f Hz\n", SYNC_LOW_FREQ, SYNC_HIGH_FREQ);
    Serial.printf("Symbol period: %u us\n", SYMBOL_PERIOD_US);
    Serial.printf("Preamble symbols: %d\n", PREAMBLE_SYMBOLS);
    Serial.println("Press Enter to send preamble");
    Serial.println("========================\n");
}

void loop() {
    handle_serial_input();
    delay(10);
}


/*#include <Arduino.h>

// ---------------- Output pin ----------------
#define SQUARE_OUT_PIN      17
#define SQUARE_LEDC_RES_BITS 8   // 8-bit duty resolution
#define SQUARE_DUTY         128  // 50% of 2^8 -> clean square wave

#define PREAMBLE_SYMBOLS 16
#define FFT_SIZE 1 //1024
#define SAMPLE_RATE_HZ 1 //200000
#define SYMBOL_PERIOD_FRAMES 1 //8
#define MAX_PAYLOAD_BYTES 64

#define BITS_PER_SYMBOL 1
#define NUM_TONES (1 << BITS_PER_SYMBOL)


#define SYMBOL_PERIOD_US ((uint32_t)(10000000.0 * FFT_SIZE / SAMPLE_RATE_HZ * SYMBOL_PERIOD_FRAMES))



// ---------------- Globals ----------------
static float sync_low_freq = 11000.0;
static float sync_high_freq = 27000.0;

static float tone_freq[NUM_TONES];


static char line_buf[MAX_PAYLOAD_BYTES + 1];
static size_t line_len = 0;

// ---- Continuous single-tone test mode (press 't', type freq, Enter) ----
enum InputMode { MODE_IDLE, MODE_TONE_FREQ_ENTRY };
static InputMode input_mode = MODE_IDLE;
static char freq_buf[16];
static size_t freq_len = 0;

static int preamble[] = {1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0};
static bool continuous_tone_active = false;



static void set_tone(float freq_hz) {
    ledcChangeFrequency(SQUARE_OUT_PIN, (uint32_t)freq_hz, SQUARE_LEDC_RES_BITS);
}

static void tone_off() {
    ledcWrite(SQUARE_OUT_PIN, 0);
}

static void tone_on() {
    ledcWrite(SQUARE_OUT_PIN, SQUARE_DUTY);
}

// Start (or retune) a continuous, unmodulated test tone at an
// arbitrary frequency. It stays on indefinitely -- until a new
// message is sent (send_message stops it) or another 't' command
// retunes it.
static void start_continuous_tone(float freq_hz) {
    set_tone(freq_hz);
    tone_on();
    continuous_tone_active = true;
    Serial.printf("Continuous tone ON at %.1f Hz. Type a message to stop it, "
                  "or 't' again to retune.\n", freq_hz);
}

// Hold a given frequency on the output for exactly one symbol period.
static void send_tone_symbol(float freq_hz) {
    set_tone(freq_hz);
    tone_on();
    delayMicroseconds(SYMBOL_PERIOD_US);
}


// ---------------- Frame transmission ----------------
static void send_preamble() {
    Serial.println("Sending preamble...");
    // Alternating sync_low/sync_high, PREAMBLE_SYMBOLS tones total.
    // Receiver locks timing after seeing (PREAMBLE_SYMBOLS - 1) transitions,
    // referenced from the start of the LAST preamble symbol -- so the first
    // data symbol must begin immediately when this function returns.
    for (int i = 0; i < PREAMBLE_SYMBOLS; i++) {
        float f = (preamble[i]) ? sync_low_freq : sync_high_freq;
        Serial.printf("Sending %f\n", f);
        send_tone_symbol(f);
    }
    Serial.println("Done");
}

// ---------------- Serial command handling ----------------
// Default mode: type a message and press Enter to transmit it.
// Press 't' (as the first character of a line) to enter tone-test mode:
// then type a frequency in Hz and press Enter to transmit that single
// tone continuously until the next message or 't' command.
static void handle_serial_input() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (input_mode == MODE_IDLE) {
            /*if (line_len == 0 && (c == 't' || c == 'T')) {
                // Enter frequency-entry mode instead of treating 't' as
                // the start of a message.
                input_mode = MODE_TONE_FREQ_ENTRY;
                freq_len = 0;
                Serial.println("Enter tone frequency (Hz) and press Enter:");
                continue;
            }

            if (c == '\n' || c == '\r') {
                if (line_len > 0) {
                    //send_message(line_buf, line_len);
                    send_preamble();
                    Serial.println("Sending Preamble");
                    line_len = 0;
                }
            } else if (line_len < MAX_PAYLOAD_BYTES) {
                line_buf[line_len++] = c;
            }
            // silently drop extra characters beyond MAX_PAYLOAD_BYTES

        } else { // MODE_TONE_FREQ_ENTRY
            /*if (c == '\n' || c == '\r') {
                if (freq_len > 0) {
                    freq_buf[freq_len] = '\0';
                    float freq_hz = atof(freq_buf);
                    if (freq_hz >= HW_BAND_LOW_HZ && freq_hz <= HW_BAND_HIGH_HZ) {
                        start_continuous_tone(freq_hz);
                    } else {
                        Serial.printf("Ignored '%s' -- enter a value between "
                                      "%.0f and %.0f Hz\n",
                                      freq_buf, HW_BAND_LOW_HZ, HW_BAND_HIGH_HZ);
                    }
                    freq_len = 0;
                }
                input_mode = MODE_IDLE;
            } else if (freq_len < sizeof(freq_buf) - 1) {
                freq_buf[freq_len++] = c;
            }
        }
    }
}


void setup() {
    Serial.begin(115200);
    delay(500);

    // ---- Tone table setup (must mirror the receiver's logic exactly) ----
    /*float spacing = (DATA_HIGH_HZ - DATA_LOW_HZ) / (float)(NUM_TONES - 1);
    for (int i = 0; i < NUM_TONES; i++) {
        tone_freq[i] = DATA_LOW_HZ + i * spacing;
    }
    // Sync-low must stay at/above HW_BAND_LOW_HZ (propagation floor) even if
    // DATA_LOW_HZ - spacing would otherwise land lower. Must match receiver.
    //sync_low_freq  = fmaxf(DATA_LOW_HZ - spacing, HW_BAND_LOW_HZ + 500.0f);
    sync_low_freq = 10000.0;
    sync_high_freq = DATA_HIGH_HZ + spacing;

    // ---- Harmonic / band sanity checks (same as receiver) ----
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

    // ---- LEDC square-wave output setup ----
    ledcAttach(SQUARE_OUT_PIN, (uint32_t) sync_low_freq, SQUARE_LEDC_RES_BITS);
    tone_off();

    Serial.println("==== FSK Transmitter Config ====");
    //Serial.printf("Data band: %.0f - %.0f Hz, %d tones (%d bits/symbol)\n",
    //              DATA_LOW_HZ, DATA_HIGH_HZ, NUM_TONES, BITS_PER_SYMBOL);
    /*for (int i = 0; i < NUM_TONES; i++) {
        Serial.printf("  tone[%d] = %.0f Hz -> symbol value %u\n",
                      i, tone_freq[i], gray_value(i));
    }
    Serial.printf("Sync tones: %.0f Hz / %.0f Hz\n", sync_low_freq, sync_high_freq);
    Serial.printf("Symbol period: %u us (%d frames), preamble: %d symbols\n",
                  SYMBOL_PERIOD_US, SYMBOL_PERIOD_FRAMES, PREAMBLE_SYMBOLS);
    Serial.printf("Effective data rate: ~%.1f bits/sec\n",
                  1000000.0f * BITS_PER_SYMBOL / SYMBOL_PERIOD_US);
    Serial.println("Type a message and press Enter to transmit it.");
    /*Serial.printf("Press 't' + Enter, then enter a frequency (%.0f-%.0f Hz) "
                  "to transmit a continuous test tone until the next message.\n",
                  HW_BAND_LOW_HZ, HW_BAND_HIGH_HZ);
    Serial.println("=================================");
}

void loop() {
    handle_serial_input();
    delay(2);
}



// =====================================================================
//  M-ARY FSK TRANSMITTER
//  - Square-wave tone generator on GPIO17 via LEDC (50% duty).
//  - Type a message + Enter into the serial monitor to send it.
//  - Frame: [preamble][length byte][payload bytes][XOR checksum byte]
//  - Must match the receiver's constants exactly: DATA_LOW/HIGH_HZ,
//    BITS_PER_SYMBOL, SYMBOL_PERIOD_MS, PREAMBLE_SYMBOLS.
// =====================================================================

// ---------------- Output pin ----------------
#define SQUARE_OUT_PIN      17
#define SQUARE_LEDC_RES_BITS 8   // 8-bit duty resolution
#define SQUARE_DUTY         128  // 50% of 2^8 -> clean square wave

// ---------------- Link configuration (MUST MATCH RECEIVER) ----------------
#define HW_BAND_LOW_HZ      1000.0f
#define HW_BAND_HIGH_HZ     50000.0f

#define DATA_LOW_HZ         12000.0f
#define DATA_HIGH_HZ        28000.0f

#define BITS_PER_SYMBOL     1      // 1-4, must match receiver
static_assert(BITS_PER_SYMBOL >= 1 && BITS_PER_SYMBOL <= 4,
              "BITS_PER_SYMBOL must be 1-4");
#define NUM_TONES (1 << BITS_PER_SYMBOL)   // M

// Must match RX's SYMBOL_PERIOD_FRAMES exactly, expressed here as an exact
// microsecond hold time instead of delay(ms). Using delay(40) against an RX
// window rounded to 8 frames (40.96ms) previously drifted ~1ms/symbol and
// corrupted the checksum by the end of a message -- this removes the drift.
#define FFT_SIZE             1024
#define SAMPLE_RATE_HZ       200000
#define SYMBOL_PERIOD_FRAMES 8      // must match receiver
#define SYMBOL_PERIOD_US \
    ((uint32_t)(1000000.0 * FFT_SIZE / SAMPLE_RATE_HZ * SYMBOL_PERIOD_FRAMES))
#define PREAMBLE_SYMBOLS    8      // alternating sync-tone count
#define MAX_PAYLOAD_BYTES   64

// ---------------- Globals ----------------
static float tone_freq[NUM_TONES];
static float sync_low_freq, sync_high_freq;

static char line_buf[MAX_PAYLOAD_BYTES + 1];
static size_t line_len = 0;

// ---- Continuous single-tone test mode (press 't', type freq, Enter) ----
enum InputMode { MODE_IDLE, MODE_TONE_FREQ_ENTRY };
static InputMode input_mode = MODE_IDLE;
static char freq_buf[16];
static size_t freq_len = 0;
static bool continuous_tone_active = false;

// ---------------- Helpers ----------------

// Gray code: tone slot t (0..M-1) carries symbol value t ^ (t>>1).
// Must match the receiver's gray_value() exactly.
static inline uint8_t gray_value(int tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}

// Inverse of gray_value(): recover the tone slot (0..M-1) that encodes
// a given symbol value, so we know which tone to actually transmit.
static inline uint8_t gray_to_binary(uint8_t g) {
    uint8_t b = g;
    for (int shift = 1; shift < 8; shift <<= 1) {
        b ^= (uint8_t)(b >> shift);
    }
    return b;
}

static void set_tone(float freq_hz) {
    ledcChangeFrequency(SQUARE_OUT_PIN, (uint32_t)freq_hz, SQUARE_LEDC_RES_BITS);
}

static void tone_off() {
    ledcWrite(SQUARE_OUT_PIN, 0);
}

static void tone_on() {
    ledcWrite(SQUARE_OUT_PIN, SQUARE_DUTY);
}

// Hold a given frequency on the output for exactly one symbol period.
static void send_tone_symbol(float freq_hz) {
    set_tone(freq_hz);
    tone_on();
    delayMicroseconds(SYMBOL_PERIOD_US);
}

// ---------------- Frame transmission ----------------
static void send_preamble() {
    Serial.println("Sending preamble...");
    // Alternating sync_low/sync_high, PREAMBLE_SYMBOLS tones total.
    // Receiver locks timing after seeing (PREAMBLE_SYMBOLS - 1) transitions,
    // referenced from the start of the LAST preamble symbol -- so the first
    // data symbol must begin immediately when this function returns.
    for (int i = 0; i < PREAMBLE_SYMBOLS; i++) {
        float f = (i % 2 == 0) ? sync_low_freq : sync_high_freq;
        send_tone_symbol(f);
    }
}

// Push the bits of one byte (LSB first) into a running bit accumulator,
// emitting a tone for every full BITS_PER_SYMBOL-wide chunk as it becomes
// available. This mirrors the receiver's bit-packing exactly, just inverted.
static uint32_t bit_accum = 0;
static int bit_accum_count = 0;

static void push_byte(uint8_t byte_in) {
    bit_accum |= ((uint32_t)byte_in << bit_accum_count);
    bit_accum_count += 8;

    while (bit_accum_count >= BITS_PER_SYMBOL) {
        uint8_t symbol_value = (uint8_t)(bit_accum & (NUM_TONES - 1));
        bit_accum >>= BITS_PER_SYMBOL;
        bit_accum_count -= BITS_PER_SYMBOL;

        uint8_t tone_slot = gray_to_binary(symbol_value);
        send_tone_symbol(tone_freq[tone_slot]);
    }
}

// Flush any leftover bits (<BITS_PER_SYMBOL) as one final zero-padded symbol.
// The receiver stops decoding right after the checksum byte, so this tail
// padding (if any) is simply never read.
static void flush_remaining_bits() {
    if (bit_accum_count > 0) {
        uint8_t symbol_value = (uint8_t)(bit_accum & (NUM_TONES - 1));
        uint8_t tone_slot = gray_to_binary(symbol_value);
        send_tone_symbol(tone_freq[tone_slot]);
        bit_accum = 0;
        bit_accum_count = 0;
    }
}

static void send_message(const char *msg, size_t len) {
    if (len == 0) return;
    if (len > MAX_PAYLOAD_BYTES) len = MAX_PAYLOAD_BYTES;

    // A continuous test tone takes priority on the output pin until the
    // user explicitly sends something else -- stop it first so the framed
    // transmission starts clean.
    if (continuous_tone_active) {
        tone_off();
        continuous_tone_active = false;
        Serial.println("Stopped continuous tone.");
    }

    uint8_t checksum = 0;
    for (size_t i = 0; i < len; i++) checksum ^= (uint8_t)msg[i];

    Serial.printf("Transmitting %u bytes: \"%.*s\"\n", (unsigned)len, (int)len, msg);

    bit_accum = 0;
    bit_accum_count = 0;

    send_preamble();
    push_byte((uint8_t)len);
    for (size_t i = 0; i < len; i++) push_byte((uint8_t)msg[i]);
    push_byte(checksum);
    flush_remaining_bits();

    tone_off();
    Serial.println("Transmission complete.\n");
}

// Start (or retune) a continuous, unmodulated test tone at an
// arbitrary frequency. It stays on indefinitely -- until a new
// message is sent (send_message stops it) or another 't' command
// retunes it.
static void start_continuous_tone(float freq_hz) {
    set_tone(freq_hz);
    tone_on();
    continuous_tone_active = true;
    Serial.printf("Continuous tone ON at %.1f Hz. Type a message to stop it, "
                  "or 't' again to retune.\n", freq_hz);
}

// ---------------- Serial command handling ----------------
// Default mode: type a message and press Enter to transmit it.
// Press 't' (as the first character of a line) to enter tone-test mode:
// then type a frequency in Hz and press Enter to transmit that single
// tone continuously until the next message or 't' command.
static void handle_serial_input() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (input_mode == MODE_IDLE) {
            if (line_len == 0 && (c == 't' || c == 'T')) {
                // Enter frequency-entry mode instead of treating 't' as
                // the start of a message.
                input_mode = MODE_TONE_FREQ_ENTRY;
                freq_len = 0;
                Serial.println("Enter tone frequency (Hz) and press Enter:");
                continue;
            }

            if (c == '\n' || c == '\r') {
                if (line_len > 0) {
                    send_message(line_buf, line_len);
                    line_len = 0;
                }
            } else if (line_len < MAX_PAYLOAD_BYTES) {
                line_buf[line_len++] = c;
            }
            // silently drop extra characters beyond MAX_PAYLOAD_BYTES

        } else { // MODE_TONE_FREQ_ENTRY
            if (c == '\n' || c == '\r') {
                if (freq_len > 0) {
                    freq_buf[freq_len] = '\0';
                    float freq_hz = atof(freq_buf);
                    if (freq_hz >= HW_BAND_LOW_HZ && freq_hz <= HW_BAND_HIGH_HZ) {
                        start_continuous_tone(freq_hz);
                    } else {
                        Serial.printf("Ignored '%s' -- enter a value between "
                                      "%.0f and %.0f Hz\n",
                                      freq_buf, HW_BAND_LOW_HZ, HW_BAND_HIGH_HZ);
                    }
                    freq_len = 0;
                }
                input_mode = MODE_IDLE;
            } else if (freq_len < sizeof(freq_buf) - 1) {
                freq_buf[freq_len++] = c;
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    // ---- Tone table setup (must mirror the receiver's logic exactly) ----
    float spacing = (DATA_HIGH_HZ - DATA_LOW_HZ) / (float)(NUM_TONES - 1);
    for (int i = 0; i < NUM_TONES; i++) {
        tone_freq[i] = DATA_LOW_HZ + i * spacing;
    }
    // Sync-low must stay at/above HW_BAND_LOW_HZ (propagation floor) even if
    // DATA_LOW_HZ - spacing would otherwise land lower. Must match receiver.
    //sync_low_freq  = fmaxf(DATA_LOW_HZ - spacing, HW_BAND_LOW_HZ + 500.0f);
    sync_low_freq = 10000.0;
    sync_high_freq = DATA_HIGH_HZ + spacing;

    // ---- Harmonic / band sanity checks (same as receiver) ----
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

    // ---- LEDC square-wave output setup ----
    ledcAttach(SQUARE_OUT_PIN, (uint32_t)tone_freq[0], SQUARE_LEDC_RES_BITS);
    tone_off();

    Serial.println("==== FSK Transmitter Config ====");
    Serial.printf("Data band: %.0f - %.0f Hz, %d tones (%d bits/symbol)\n",
                  DATA_LOW_HZ, DATA_HIGH_HZ, NUM_TONES, BITS_PER_SYMBOL);
    for (int i = 0; i < NUM_TONES; i++) {
        Serial.printf("  tone[%d] = %.0f Hz -> symbol value %u\n",
                      i, tone_freq[i], gray_value(i));
    }
    Serial.printf("Sync tones: %.0f Hz / %.0f Hz\n", sync_low_freq, sync_high_freq);
    Serial.printf("Symbol period: %u us (%d frames), preamble: %d symbols\n",
                  SYMBOL_PERIOD_US, SYMBOL_PERIOD_FRAMES, PREAMBLE_SYMBOLS);
    Serial.printf("Effective data rate: ~%.1f bits/sec\n",
                  1000000.0f * BITS_PER_SYMBOL / SYMBOL_PERIOD_US);
    Serial.println("Type a message and press Enter to transmit it.");
    Serial.printf("Press 't' + Enter, then enter a frequency (%.0f-%.0f Hz) "
                  "to transmit a continuous test tone until the next message.\n",
                  HW_BAND_LOW_HZ, HW_BAND_HIGH_HZ);
    Serial.println("=================================");
}

void loop() {
    handle_serial_input();
    delay(2);
}*/
