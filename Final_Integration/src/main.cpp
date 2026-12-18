#include <Arduino.h>
#include <math.h>
#include "../../Position Control System/src/Motor.h"
#include "../../Position Control System/src/IMU.h"
#include "../../Position Control System/src/DistanceSensor.h"
#include "SoftwareSerial.h"

#include "esp_adc/adc_continuous.h"
#include "esp_dsp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// =====================================================================
// ACOUSTIC PACKET PROTOCOL (receiver side is implemented below)
//
// Tone layer: identical to the standalone FSK receiver you already had -
// BITS_PER_SYMBOL Gray-coded tones out of TONE_FREQ_HZ[], SYMBOL_RATE_HZ
// symbols/sec, no symbol-level preamble/framing. Bits come out of the
// demodulator as a flat, continuous stream (MSB-first per symbol).
//
// On top of that raw bit stream we run a byte-level framing layer:
//
//   [PREAMBLE 0xAA][DIRECTION byte][SPEED byte][CHECKSUM byte]
//
//   PREAMBLE  : fixed sync byte 0xAA (10101010). The receiver slides an
//               8-bit window over the incoming bits and looks for this
//               exact pattern anywhere in the stream (no byte alignment
//               is assumed), so the transmitter can just keep repeating
//               the whole packet back-to-back.
//   DIRECTION : 0=stop 1=forward 2=backward 3=left 4=right 5=up 6=down
//   SPEED     : raw PWM value 0-255, passed straight to runMotion()
//   CHECKSUM  : DIRECTION ^ SPEED ^ 0xA5  (cheap but catches most
//               false syncs/bit errors; a bad checksum just drops the
//               packet and the receiver goes back to hunting preamble)
//
// Total packet = 32 bits. At BITS_PER_SYMBOL=2 / SYMBOL_RATE_HZ=20 that's
// 16 symbols -> 0.8s per packet. The transmitter should repeat the packet
// continuously (e.g. every 1-2s) so a missed/garbled copy is corrected
// by the next one. The sub only acts on a packet once its checksum
// passes.
// =====================================================================

const uint32_t SERIAL_BAUD = 115200;
const int LED_PIN = 2;
const uint8_t DEFAULT_SPEED = 180;
const uint8_t MAX_TOKENS = 5;
const size_t SERIAL_LINE_MAX = 96;

const uint32_t SENSOR_STREAM_INTERVAL_MS = 250;
const uint32_t IMU_STREAM_INTERVAL_MS = 250;
const uint32_t MOTOR_MAX_RUNTIME_MS = 10000;

// Auto-depth waits for the selected sensor to produce a non-zero reading.
// That first valid reading becomes the hold target.
const uint8_t AUTODEPTH_SENSOR = 3;
const uint32_t AUTODEPTH_SENSOR_INTERVAL_MS = 250;
const uint32_t AUTODEPTH_CONTROL_INTERVAL_MS = 100;
const uint16_t AUTODEPTH_TOLERANCE_MM = 10;
const uint8_t AUTODEPTH_MIN_PWM = 100;
const uint8_t AUTODEPTH_MAX_PWM = 180;

const uint8_t AUTODEPTH_START_PWM = 170;
const uint8_t AUTODEPTH_STOP_KICK_PWM = 170;
const uint32_t AUTODEPTH_START_BOOST_MS = 100;
const uint32_t AUTODEPTH_STOP_KICK_MS = 100;

const float AUTODEPTH_KP = 1.20f;
const float AUTODEPTH_KI = 0.08f;

const uint16_t AUTODEPTH_INITIAL_OUTLIER_CENTER_MM = 1000;
const uint16_t AUTODEPTH_INITIAL_OUTLIER_WINDOW_MM = 100;
const uint16_t AUTODEPTH_INITIAL_MAX_STEP_MM = 75;


const uint16_t AUTODEPTH_MIN_VALID_MM = 2;
const uint16_t AUTODEPTH_MAX_VALID_MM = 2000;
const uint16_t AUTODEPTH_MAX_JUMP_MM = 250;
const uint8_t AUTODEPTH_REQUIRED_VALID_SAMPLES = 3;

// For a bottom-facing sensor, a larger distance normally means the sub is
// higher in the water. Change to false if the vertical response is reversed.
const bool AUTODEPTH_READING_INCREASES_WHEN_GOING_UP = true;


String serialLine;
bool serialLineOverflow = false;

bool sensorStreamActive = false;
uint8_t sensorStreamNumber = 0;
uint32_t nextSensorStreamMs = 0;

bool imuStreamActive = false;
uint32_t nextImuStreamMs = 0;

bool motorWatchdogActive = false;
uint32_t motorStopDeadlineMs = 0;

enum AutoDepthState {
    AUTODEPTH_IDLE,
    AUTODEPTH_WAITING_FOR_WATER,
    AUTODEPTH_HOLDING
};

AutoDepthState autoDepthState = AUTODEPTH_IDLE;
uint32_t nextAutoDepthSensorMs = 0;
uint32_t nextAutoDepthControlMs = 0;
uint32_t lastAutoDepthControlMs = 0;

uint16_t autoDepthTargetMm = 0;
uint16_t autoDepthReadingMm = 0;
float autoDepthFilteredMm = 0.0f;
float autoDepthIntegral = 0.0f;
bool autoDepthFilterValid = false;
int autoDepthLastPwm = -1;
bool autoDepthLastUp = false;
bool autoDepthMotorsRunning = false;

uint8_t autoDepthValidSampleCount = 0;
uint16_t autoDepthLastAcceptedMm = 0;

Motor motor1(13, 14, 12, 1);  // right vertical
Motor motor2(25, 27, 26, 2);  // horizontal
Motor motor3(23, 33, 32, 3);  // left vertical
Motor motor4(19, 18, 5, 4);   // left horizontal

IMU imu(20);
float angles[3] = {0.0f, 0.0f, 0.0f};
int rawImuValues[6] = {0, 0, 0, 0, 0, 0};

DistanceSensor sensor1(16, 0, 1); // Pointing down
DistanceSensor sensor2(16, 4, 2); // Pointing forward
DistanceSensor sensor3(16, 2, 3); // Pointing left
DistanceSensor* sensors[] = {&sensor1, &sensor2, &sensor3};

String currentMotion = "stop";
uint8_t currentSpeed = 0;
String lastCommand = "none";

void printHelp();
void processCommand(String line);
void readSerialInput();
void stopAllMotors();
void runMotion(const String& motion, uint8_t speed);
void runMotor(uint8_t number, const String& direction, uint8_t speed);
void startMotorWatchdog();
void updateMotorWatchdog();
void updateAutoDepth();
void startAutoDepth(uint16_t targetMm);
void stopAutoDepth();
void stopVerticalMotors();
void runVerticalMotors(bool up, uint8_t speed);
void dance();
void printStatus();
void readOneSensor(uint8_t number);
void readAllSensors();
void updateSensorStream();
void startSensorStream(uint8_t number);
void stopSensorStream();
void printImuSample();
void updateImuStream();
void startImuStream();
void stopImuStream();
void printOk(const String& command, const String& details = "");
void printError(const String& code, const String& message);

bool parseSpeed(const String& value, uint8_t& speed) {
    long parsed = value.toInt();
    if (value.length() == 0 || parsed < 0 || parsed > 255) return false;
    speed = static_cast<uint8_t>(parsed);
    return true;
}

uint8_t tokenize(const String& line, String tokens[], uint8_t maxTokens) {
    uint8_t count = 0;
    int start = 0;

    while (start < line.length() && count < maxTokens) {
        while (start < line.length() && line[start] == ' ') start++;
        if (start >= line.length()) break;

        int end = line.indexOf(' ', start);
        if (end < 0) end = line.length();

        tokens[count++] = line.substring(start, end);
        start = end + 1;
    }

    return count;
}

// =====================================================================
// ACOUSTIC FSK RECEIVER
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
    18164.0f, 20833.0f, 22917.0f, 25000.0f, 27000.0f, 29000.0f, 31000.0f,
    33000.0f, 35000.0f, 37000.0f, 39000.0f, 41000.0f, 43000.0f, 45000.0f,
    47000.0f, 49000.0f
};

#define SYMBOL_RATE_HZ         10
#define SYMBOL_PERIOD_US       (1000000UL / SYMBOL_RATE_HZ)
#define REQUIRED_STABLE_FRAMES 1
#define SEARCH_BINS            3
#define MIN_TONE_DB            48.0f
#define MIN_MARGIN_DB          3.0f
#define EDGE_GUARD_US          3000UL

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

static uint8_t gray_value(uint8_t tone_slot) {
    return (uint8_t)(tone_slot ^ (tone_slot >> 1));
}

static inline bool time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

static inline int freq_to_bin(float frequency_hz) {
    return (int)roundf(frequency_hz * FFT_SIZE / SAMPLE_RATE_HZ);
}

// ---- Packet framing (preamble + direction/speed/checksum) ----

struct AcousticCommand {
    uint8_t directionCode;
    uint8_t speed;
};

static QueueHandle_t acousticCommandQueue = nullptr;

// Set by the "acoustic on/off" serial command. Read from core 0 (fft_task)
// and written from core 1 (processCommand), but it's just a bool flag that
// only gates whether we print - a torn read just means the stream turns on
// or off a frame late, which is harmless here.
volatile bool acousticStreamActive = false;

enum AcousticRxState { ACOUSTIC_SEARCH_PREAMBLE, ACOUSTIC_CAPTURE_PACKET };
static AcousticRxState acousticState = ACOUSTIC_SEARCH_PREAMBLE;
static uint8_t preambleWindow = 0;
static uint32_t packetBits = 0;
static uint8_t packetBitCount = 0;

#define ACOUSTIC_PREAMBLE_BYTE  0xAA
#define ACOUSTIC_PACKET_BITS    24   // direction(8) + speed(8) + checksum(8)
#define ACOUSTIC_CHECKSUM_SALT 0xA5

static void acoustic_feed_bit(uint8_t bit) {
    if (acousticStreamActive) {
        Serial.print(bit ? '1' : '0');
    }

    if (acousticState == ACOUSTIC_SEARCH_PREAMBLE) {
        preambleWindow = (uint8_t)((preambleWindow << 1) | bit);
        if (preambleWindow == ACOUSTIC_PREAMBLE_BYTE) {
            if (acousticStreamActive) Serial.print(" [SYNC] ");
            acousticState = ACOUSTIC_CAPTURE_PACKET;
            packetBits = 0;
            packetBitCount = 0;
        }
        return;
    }

    packetBits = (packetBits << 1) | bit;
    packetBitCount++;

    if (packetBitCount < ACOUSTIC_PACKET_BITS) return;

    uint8_t directionCode   = (uint8_t)((packetBits >> 16) & 0xFF);
    uint8_t speed           = (uint8_t)((packetBits >> 8) & 0xFF);
    uint8_t checksum        = (uint8_t)(packetBits & 0xFF);
    uint8_t expectedChecksum =
        (uint8_t)(directionCode ^ speed ^ ACOUSTIC_CHECKSUM_SALT);

    // Whether this packet validates or not, go back to hunting for the
    // next preamble so a bad sync can't wedge the receiver.
    acousticState = ACOUSTIC_SEARCH_PREAMBLE;
    preambleWindow = 0;

    if (checksum != expectedChecksum) {
        if (acousticStreamActive) {
            Serial.printf(" [BAD_CHECKSUM dir=0x%02X speed=0x%02X got=0x%02X want=0x%02X]\n",
                          directionCode, speed, checksum, expectedChecksum);
        }
        return; // false sync or bit error; next repeated packet will retry
    }

    if (acousticStreamActive) {
        Serial.printf(" [PACKET_OK dir=%u speed=%u]\n", directionCode, speed);
    }

    AcousticCommand cmd = { directionCode, speed };
    if (acousticCommandQueue != nullptr) {
        xQueueSend(acousticCommandQueue, &cmd, 0);
    }
}

static void emit_bit(uint8_t bit) {
    acoustic_feed_bit(bit);
}

static void emit_symbol(uint8_t tone_slot) {
    uint8_t symbol = gray_value(tone_slot);

    // Emit most-significant bit first, matching the transmitter.
    for (int shift = BITS_PER_SYMBOL - 1; shift >= 0; shift--) {
        emit_bit((symbol >> shift) & 1U);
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

static void acoustic_adc_init() {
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

static void acoustic_receiver_init() {
    for (int i = 0; i < NUM_TONES; i++) {
        tone_bin[i] = freq_to_bin(TONE_FREQ_HZ[i]);
    }

    acousticCommandQueue = xQueueCreate(4, sizeof(AcousticCommand));

    Serial.println("INFO acoustic_receiver bits_per_symbol=" + String(BITS_PER_SYMBOL) +
                    " tones=" + String(NUM_TONES) +
                    " symbol_rate_hz=" + String(SYMBOL_RATE_HZ));

    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(nullptr, FFT_SIZE));
    dsps_wind_hann_f32(window_fn, FFT_SIZE);

    xTaskCreatePinnedToCore(
        fft_task, "fft_task", 8192, nullptr, 5, &fft_task_handle, 0);

    acoustic_adc_init();
}

// Runs on the main loop (core 1), never from fft_task, so it's safe to
// touch Motor/Serial/state exactly like a serial command would.
void runAcousticMotion(const String& direction, uint8_t speed) {
    lastCommand = "acoustic:" + direction + ":" + String(speed);
    runMotion(direction, speed);
    Serial.printf("INFO acoustic_command direction=%s speed=%u\n",
                  direction.c_str(), speed);
}

void processAcousticCommand(const AcousticCommand& cmd) {
    switch (cmd.directionCode) {
        case 0: // stop
            stopAllMotors();
            stopAutoDepth();
            stopSensorStream();
            stopImuStream();
            lastCommand = "acoustic:stop";
            printOk("acoustic", "direction=stop");
            break;
        case 1: runAcousticMotion("forward", cmd.speed); break;
        case 2: runAcousticMotion("backward", cmd.speed); break;
        case 3: runAcousticMotion("left", cmd.speed); break;
        case 4: runAcousticMotion("right", cmd.speed); break;
        case 5: runAcousticMotion("up", cmd.speed); break;
        case 6: runAcousticMotion("down", cmd.speed); break;
        default:
            printError("ACOUSTIC_DIRECTION", "unknown_direction_code=" +
                        String(cmd.directionCode));
            break;
    }
}

void updateAcousticReceiver() {
    AcousticCommand cmd;
    while (acousticCommandQueue != nullptr &&
           xQueueReceive(acousticCommandQueue, &cmd, 0) == pdTRUE) {
        processAcousticCommand(cmd);
    }
}

// =====================================================================

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(500);

    motor1.begin();
    motor2.begin();
    motor3.begin();
    motor4.begin();
    imu.init();

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    serialLine.reserve(SERIAL_LINE_MAX);

    Serial.println("INFO ready baud=115200 protocol=line-v1");
    Serial.println("INFO type=help_for_commands");

    acoustic_receiver_init();
}

void loop() {
    updateMotorWatchdog();
    updateAutoDepth();
    updateSensorStream();
    updateImuStream();
    updateAcousticReceiver();
    readSerialInput();
}

void readSerialInput() {
    while (Serial.available() > 0) {
        char incoming = static_cast<char>(Serial.read());

        if (incoming == '\n' || incoming == '\r') {
            if (serialLineOverflow) {
                printError("INPUT", "command_too_long");
            } else if (serialLine.length() > 0) {
                digitalWrite(LED_PIN, HIGH);
                processCommand(serialLine);
                digitalWrite(LED_PIN, LOW);
            }

            serialLine = "";
            serialLineOverflow = false;
            continue;
        }

        if (incoming == '\b' || incoming == 127) {
            if (serialLine.length() > 0) {
                serialLine.remove(serialLine.length() - 1);
            }
            continue;
        }

        if (incoming < 32) continue;

        if (serialLine.length() < SERIAL_LINE_MAX - 1) {
            serialLine += incoming;
        } else {
            serialLineOverflow = true;
        }
    }
}

void processCommand(String line) {
    line.trim();

    String token[MAX_TOKENS];
    uint8_t count = tokenize(line, token, MAX_TOKENS);
    if (count == 0) return;

    String command = token[0];
    command.toLowerCase();
    lastCommand = line;

    if (count == 1 && command.length() == 1) {
        if (command == "f") { runMotion("forward", DEFAULT_SPEED); return; }
        if (command == "b") { runMotion("backward", DEFAULT_SPEED); return; }
        if (command == "l") { runMotion("left", DEFAULT_SPEED); return; }
        if (command == "r") { runMotion("right", DEFAULT_SPEED); return; }
        if (command == "u") { runMotion("up", DEFAULT_SPEED); return; }
        if (command == "d") { runMotion("down", DEFAULT_SPEED); return; }
        if (command == "s") {
            stopAllMotors();
            stopAutoDepth();
            stopSensorStream();
            stopImuStream();
            printOk("stop");
            return;
        }
        if (command == "1") { runMotor(1, "forward", DEFAULT_SPEED); return; }
        if (command == "2") { runMotor(2, "forward", DEFAULT_SPEED); return; }
        if (command == "3") { runMotor(3, "forward", DEFAULT_SPEED); return; }
        if (command == "4") { runMotor(4, "forward", DEFAULT_SPEED); return; }
    }

    if (count == 1 &&
        (command == "forward" || command == "backward" ||
         command == "left" || command == "right" ||
         command == "up" || command == "down")) {
        runMotion(command, DEFAULT_SPEED);
        return;
    }

    if (count == 1 && command == "allon") {
        motor1.forward(DEFAULT_SPEED);
        delay(100);
        motor2.forward(DEFAULT_SPEED);
        delay(100);
        motor3.forward(DEFAULT_SPEED);
        delay(100);
        motor4.forward(DEFAULT_SPEED);

        currentMotion = "all_forward";
        currentSpeed = DEFAULT_SPEED;
        startMotorWatchdog();

        printOk("allon", "speed=" + String(DEFAULT_SPEED) +
                " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
        return;
    }

   if (command == "autodepth") {
    if (count > 2) {
        printError("ARGS", "usage_autodepth [DEPTH_MM]");
        return;
    }

    uint16_t targetMm = 0;

    if (count == 2) {
        long parsed = token[1].toInt();

        if (parsed <= 0 || parsed > 65535) {
            printError("DEPTH", "depth_must_be_1_to_65535_mm");
            return;
        }

        targetMm = static_cast<uint16_t>(parsed);
    }

    startAutoDepth(targetMm);
    return;
}
    if (command == "dance") {
        if (count != 1) {
            printError("ARGS", "usage_dance");
            return;
        }
        dance();
        return;
    }

    if (command == "help" || command == "?") {
        printHelp();
        return;
    }

    if (command == "ping") {
        Serial.printf("OK ping uptime_ms=%lu\n", (unsigned long)millis());
        return;
    }

    if (command == "status") {
        printStatus();
        return;
    }

    if (command == "stop") {
        stopAllMotors();
        stopAutoDepth();
        stopSensorStream();
        stopImuStream();
        printOk("stop");
        return;
    }

    if (command == "move") {
        if (count < 2 || count > 3) {
            printError("ARGS", "usage_move_DIRECTION_SPEED");
            return;
        }

        uint8_t speed = DEFAULT_SPEED;
        if (count == 3 && !parseSpeed(token[2], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }

        String direction = token[1];
        direction.toLowerCase();
        runMotion(direction, speed);
        return;
    }

    if (command == "all") {
        if (count < 2 || count > 3) {
            printError("ARGS", "usage_all_ON_OFF_SPEED");
            return;
        }

        String state = token[1];
        state.toLowerCase();

        if (state == "off") {
            stopAllMotors();
            printOk("all_off");
            return;
        }

        if (state == "on") {
            uint8_t speed = DEFAULT_SPEED;
            if (count == 3 && !parseSpeed(token[2], speed)) {
                printError("SPEED", "speed_must_be_0_to_255");
                return;
            }

            motor1.forward(speed);
            delay(100);
            motor2.forward(speed);
            delay(100);
            motor3.forward(speed);
            delay(100);
            motor4.forward(speed);

            currentMotion = "all_forward";
            currentSpeed = speed;
            startMotorWatchdog();

            printOk("all_on", "speed=" + String(speed) +
                    " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
            return;
        }

        printError("VALUE", "all_requires_on_or_off");
        return;
    }

    if (command == "motor") {
        if (count < 3 || count > 4) {
            printError("ARGS", "usage_motor_NUMBER_DIRECTION_SPEED");
            return;
        }

        int number = token[1].toInt();
        uint8_t speed = DEFAULT_SPEED;

        if (count == 4 && !parseSpeed(token[3], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }

        if (number < 1 || number > 4) {
            printError("MOTOR", "motor_must_be_1_to_4");
            return;
        }

        runMotor(static_cast<uint8_t>(number), token[2], speed);
        return;
    }

    if (command.length() == 6 && command.startsWith("motor") &&
        command[5] >= '1' && command[5] <= '4') {
        uint8_t number = static_cast<uint8_t>(command[5] - '0');
        String direction = "forward";
        uint8_t speed = DEFAULT_SPEED;

        if (count >= 2) direction = token[1];

        if (count >= 3 && !parseSpeed(token[2], speed)) {
            printError("SPEED", "speed_must_be_0_to_255");
            return;
        }

        if (count > 3) {
            printError("ARGS", "usage_motorN_DIRECTION_SPEED");
            return;
        }

        runMotor(number, direction, speed);
        return;
    }

    if (command == "sensor" || command == "ds") {
        if (count != 2) {
            printError("ARGS", "usage_sensor_NUMBER_or_off");
            return;
        }

        String value = token[1];
        value.toLowerCase();

        if (value == "off") {
            stopSensorStream();
            printOk("sensor_stream", "state=off");
            return;
        }

        int number = value.toInt();
        if (number < 1 || number > 3) {
            printError("SENSOR", "sensor_must_be_1_to_3_or_off");
            return;
        }

        startSensorStream(static_cast<uint8_t>(number));
        return;
    }

    if (command == "sensors") {
        if (count == 2) {
            String state = token[1];
            state.toLowerCase();

            if (state == "off") {
                stopSensorStream();
                printOk("sensor_stream", "state=off");
                return;
            }
        }

        if (count != 1) {
            printError("ARGS", "usage_sensors_or_sensors_off");
            return;
        }

        startSensorStream(0);
        return;
    }

    if (command == "imu") {
        if (count == 2) {
            String state = token[1];
            state.toLowerCase();

            if (state == "off") {
                stopImuStream();
                printOk("imu_stream", "state=off");
                return;
            }

            if (state != "on") {
                printError("VALUE", "imu_requires_on_or_off");
                return;
            }
        } else if (count != 1) {
            printError("ARGS", "usage_imu_or_imu_off");
            return;
        }

        startImuStream();
        return;
    }

    if (command == "acoustic") {
        if (count != 2) {
            printError("ARGS", "usage_acoustic_ON_OFF");
            return;
        }

        String state = token[1];
        state.toLowerCase();

        if (state == "on") {
            acousticStreamActive = true;
        } else if (state == "off") {
            acousticStreamActive = false;
        } else {
            printError("VALUE", "acoustic_requires_on_or_off");
            return;
        }

        printOk("acoustic_stream", "state=" + state +
                " format=bits_with_SYNC_and_PACKET_OK_BAD_CHECKSUM_markers");
        return;
    }

    if (command == "led") {
        if (count != 2) {
            printError("ARGS", "usage_led_ON_OFF");
            return;
        }

        String state = token[1];
        state.toLowerCase();

        if (state == "on") {
            digitalWrite(LED_PIN, HIGH);
        } else if (state == "off") {
            digitalWrite(LED_PIN, LOW);
        } else {
            printError("VALUE", "led_requires_on_or_off");
            return;
        }

        printOk("led", "state=" + state);
        return;
    }

    if (command == "ds1" || command == "ds2" || command == "ds3") {
        startSensorStream(static_cast<uint8_t>(command.substring(2).toInt()));
        return;
    }

    printError("UNKNOWN", "type_help_for_commands");
}

void stopAllMotors() {
  if (autoDepthState == AUTODEPTH_IDLE) {
    motor1.stop();
    motor3.stop();
  }
  motor2.stop();
  motor4.stop();
  currentMotion = "stop";
  currentSpeed = 0;
  motorWatchdogActive = false;
}

void startMotorWatchdog() {
    motorWatchdogActive = true;
    motorStopDeadlineMs = millis() + MOTOR_MAX_RUNTIME_MS;
}
void updateMotorWatchdog() {
  if (!motorWatchdogActive) return;
  if ((int32_t)(millis() - motorStopDeadlineMs) >= 0) {
    if (autoDepthState == AUTODEPTH_IDLE) {
      motor1.stop();
      motor3.stop();
    }
    motor2.stop();
    motor4.stop();
    currentMotion = "stop";
    currentSpeed = 0;
    motorWatchdogActive = false;
    Serial.println("ERR MOTOR_TIMEOUT message=motors_stopped_after_10_seconds");
  }
}

void runMotion(const String& motion, uint8_t speed) {
    String direction = motion;
    direction.toLowerCase();

    if (autoDepthState != AUTODEPTH_IDLE && (direction == "up" || direction == "down")) {
        printError("BUSY", "autodepth_owns_vertical_motors");
        return;
    }

    stopAllMotors();

    if (direction == "forward") {
        motor2.forward(speed);
        delay(100);
        motor4.forward(speed);
    } else if (direction == "backward") {
        motor2.backward(speed);
        delay(100);
        motor4.backward(speed);
    } else if (direction == "left") {
        motor2.forward(speed);
        delay(100);
        motor4.backward(speed);
    } else if (direction == "right") {
        motor2.backward(speed);
        delay(100);
        motor4.forward(speed);
    } else if (direction == "up") {
        motor1.forward(speed);
        delay(100);
        motor3.forward(speed);
    } else if (direction == "down") {
        motor1.backward(speed);
        delay(100);
        motor3.backward(speed);
    } else {
        printError("DIRECTION", "valid_forward_backward_left_right_up_down");
        return;
    }

    currentMotion = direction;
    currentSpeed = speed;
    startMotorWatchdog();

    printOk("move", "direction=" + direction +
            " speed=" + String(speed) +
            " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
}

void runMotor(uint8_t number, const String& rawDirection, uint8_t speed) {
    String direction = rawDirection;
    direction.toLowerCase();

    Motor* motor = (number == 1) ? &motor1 :
                   (number == 2) ? &motor2 :
                   (number == 3) ? &motor3 : &motor4;

    if (direction == "forward") {
        motor->forward(speed);
    } else if (direction == "backward") {
        motor->backward(speed);
    } else if (direction == "stop") {
        motor->stop();
        motorWatchdogActive = false;
        currentMotion = "stop";
        currentSpeed = 0;
    } else {
        printError("DIRECTION", "motor_direction_forward_backward_stop");
        return;
    }

    if (direction == "forward" || direction == "backward") {
        currentMotion = "motor_" + String(number) + "_" + direction;
        currentSpeed = speed;
        startMotorWatchdog();
    }

    printOk("motor", "number=" + String(number) +
            " direction=" + direction +
            " speed=" + String(speed) +
            " max_runtime_ms=" + String(MOTOR_MAX_RUNTIME_MS));
}

void stopVerticalMotors() {
    // Do not repeatedly apply the reverse kick while the motors are already
    // stopped. This function is called every control cycle inside the deadband.
    if (autoDepthMotorsRunning) {
        // Briefly run in the opposite direction to cancel vertical drift.
        if (autoDepthLastUp) {
            motor1.backward(AUTODEPTH_STOP_KICK_PWM);
            motor3.backward(AUTODEPTH_STOP_KICK_PWM);
        } else {
            motor1.forward(AUTODEPTH_STOP_KICK_PWM);
            motor3.forward(AUTODEPTH_STOP_KICK_PWM);
        }

        delay(AUTODEPTH_STOP_KICK_MS);
    }

    motor1.stop();
    motor3.stop();

    autoDepthMotorsRunning = false;
    autoDepthLastPwm = -1;

    if (autoDepthState == AUTODEPTH_HOLDING ||
        autoDepthState == AUTODEPTH_WAITING_FOR_WATER) {
        currentMotion = "depth_hold";
    } else {
        currentMotion = "stop";
    }

    currentSpeed = 0;
    motorWatchdogActive = false;
}

void runVerticalMotors(bool up, uint8_t speed) {
    bool directionChanged = autoDepthMotorsRunning &&
                            (up != autoDepthLastUp);

    // A direction change first stops the old direction and applies the reverse
    // drift-cancellation pulse. The new direction then gets its startup boost.
    if (directionChanged) {
        stopVerticalMotors();
    }

    bool needsStartupBoost = !autoDepthMotorsRunning;

    if (needsStartupBoost) {
        uint8_t startupPwm = speed;
        if (startupPwm < AUTODEPTH_START_PWM) {
            startupPwm = AUTODEPTH_START_PWM;
        }

        // Start both vertical motors strongly, then drop immediately to the
        // controller's calculated PWM after they have begun spinning.
        if (up) {
            motor1.forward(startupPwm);
            delay(50);
            motor3.forward(startupPwm);
        } else {
            motor1.backward(startupPwm);
            delay(50);
            motor3.backward(startupPwm);
        }

        delay(AUTODEPTH_START_BOOST_MS);

        if (up) {
            motor1.forward(speed);
            delay(50);
            motor3.forward(speed);
        } else {
            motor1.backward(speed);
            delay(50);
            motor3.backward(speed);
        }

        autoDepthMotorsRunning = true;
    } else {
        // Motors are already spinning in the same direction; apply only the
        // normal calculated PWM.
        if (up) {
            motor1.forward(speed);
            delay(50);
            motor3.forward(speed);
            delay(50);
        } else {
            motor1.backward(speed);
            delay(50);
            motor3.backward(speed);
            delay(50);
        }
    }

    autoDepthLastUp = up;
    currentMotion = up ? "up" : "down";
    currentSpeed = speed;
    motorWatchdogActive = false;
}
bool acceptAutoDepthReading(uint16_t reading, uint16_t referenceMm) {
    if (reading < AUTODEPTH_MIN_VALID_MM ||
        reading > AUTODEPTH_MAX_VALID_MM) {
        return false;
    }

    if (referenceMm > 0 &&
        abs(static_cast<int>(reading) - static_cast<int>(referenceMm)) >
            AUTODEPTH_MAX_JUMP_MM) {
        return false;
    }

    return true;
}

bool isInitialAutoDepthOutlier(uint16_t reading) {
    uint16_t lowerLimit =
        AUTODEPTH_INITIAL_OUTLIER_CENTER_MM -
        AUTODEPTH_INITIAL_OUTLIER_WINDOW_MM;

    uint16_t upperLimit =
        AUTODEPTH_INITIAL_OUTLIER_CENTER_MM +
        AUTODEPTH_INITIAL_OUTLIER_WINDOW_MM;

    return reading >= lowerLimit && reading <= upperLimit;
}

void startAutoDepth(uint16_t targetMm) {
    if (autoDepthState != AUTODEPTH_IDLE) {
        printError("BUSY", "autodepth_already_running");
        return;
    }

    stopAllMotors();
    stopSensorStream();

    autoDepthState = AUTODEPTH_WAITING_FOR_WATER;
    nextAutoDepthSensorMs = 0;
    nextAutoDepthControlMs = 0;
    lastAutoDepthControlMs = millis();

    autoDepthTargetMm = targetMm;
    autoDepthReadingMm = 0;
    autoDepthFilteredMm = 0.0f;
    autoDepthIntegral = 0.0f;
    autoDepthFilterValid = false;
    autoDepthLastPwm = -1;

    Serial.printf("OK command=autodepth state=waiting_for_water sensor=%u\n",
                  AUTODEPTH_SENSOR);
}

void stopAutoDepth() {
    if (autoDepthState != AUTODEPTH_IDLE) {
        stopVerticalMotors();
        motor2.stop();
        motor4.stop();
        Serial.println("OK command=autodepth state=off");
    }

    autoDepthState = AUTODEPTH_IDLE;
    autoDepthTargetMm = 0;
    autoDepthReadingMm = 0;
    autoDepthFilteredMm = 0.0f;
    autoDepthIntegral = 0.0f;
    autoDepthFilterValid = false;
    autoDepthLastPwm = -1;
    autoDepthMotorsRunning = false;
}

void updateAutoDepth() {
    if (autoDepthState == AUTODEPTH_IDLE) return;

    uint32_t now = millis();

    if (autoDepthState == AUTODEPTH_WAITING_FOR_WATER) {
        if ((int32_t)(now - nextAutoDepthSensorMs) < 0) return;

        nextAutoDepthSensorMs = now + AUTODEPTH_SENSOR_INTERVAL_MS;

               uint16_t reading = 0;
        bool success =
            sensors[AUTODEPTH_SENSOR - 1]->readSensor(reading, 0);

        // Keep all motors stopped until a valid reading is received.
        if (!success || reading == 0) {
            autoDepthValidSampleCount = 0;
            autoDepthLastAcceptedMm = 0;

            Serial.printf(
                "DATA autodepth_start reading_mm=%u accepted=false "
                "reason=invalid_reading\n",
                reading);

            return;
        }

        // Reject the known startup glitch around 1000 mm.
        if (isInitialAutoDepthOutlier(reading)) {
            autoDepthValidSampleCount = 0;
            autoDepthLastAcceptedMm = 0;

            Serial.printf(
                "DATA autodepth_start reading_mm=%u accepted=false "
                "reason=initial_outlier\n",
                reading);

            return;
        }

        // Require consecutive readings that remain reasonably close.
        if (autoDepthValidSampleCount == 0) {
            autoDepthLastAcceptedMm = reading;
            autoDepthValidSampleCount = 1;

            Serial.printf(
                "DATA autodepth_start reading_mm=%u accepted=true "
                "sample=%u/%u state=stabilizing\n",
                reading,
                autoDepthValidSampleCount,
                AUTODEPTH_REQUIRED_VALID_SAMPLES);

            return;
        }

        int sampleDifference =
            abs(static_cast<int>(reading) -
                static_cast<int>(autoDepthLastAcceptedMm));

        if (sampleDifference > AUTODEPTH_INITIAL_MAX_STEP_MM) {
            autoDepthValidSampleCount = 0;
            autoDepthLastAcceptedMm = 0;

            Serial.printf(
                "DATA autodepth_start reading_mm=%u accepted=false "
                "reason=unstable_sample difference_mm=%d\n",
                reading,
                sampleDifference);

            return;
        }

        autoDepthLastAcceptedMm = reading;
        autoDepthValidSampleCount++;

        Serial.printf(
            "DATA autodepth_start reading_mm=%u accepted=true "
            "sample=%u/%u state=stabilizing\n",
            reading,
            autoDepthValidSampleCount,
            AUTODEPTH_REQUIRED_VALID_SAMPLES);

        if (autoDepthValidSampleCount < AUTODEPTH_REQUIRED_VALID_SAMPLES) {
            return;
        }

        // Startup readings are now valid and stable.
        if (autoDepthTargetMm == 0) {
            autoDepthTargetMm = reading;
        }

        autoDepthReadingMm = reading;
        autoDepthFilteredMm = static_cast<float>(reading);
        autoDepthFilterValid = true;
        autoDepthIntegral = 0.0f;
        lastAutoDepthControlMs = now;
        nextAutoDepthControlMs = now;
        autoDepthLastPwm = -1;

        autoDepthState = AUTODEPTH_HOLDING;

        Serial.printf(
            "OK command=autodepth state=holding target_mm=%u "
            "initial_reading_mm=%u sensor=%u\n",
            autoDepthTargetMm,
            reading,
            AUTODEPTH_SENSOR);

        return;
    }

    if (autoDepthState != AUTODEPTH_HOLDING) return;

    if ((int32_t)(now - nextAutoDepthControlMs) < 0) return;
    nextAutoDepthControlMs = now + AUTODEPTH_CONTROL_INTERVAL_MS;

    uint16_t reading = 0;
    bool success = sensors[AUTODEPTH_SENSOR - 1]->readSensor(reading, 0);

    
    
    if (!success || reading == 0) {
        // Fail safe: stop vertical motors and wait for a valid reading.
        stopVerticalMotors();
        autoDepthIntegral = 0.0f;
        autoDepthLastPwm = -1;

        Serial.printf("ERR DEPTH_READ sensor=%u message=motors_stopped_waiting_for_valid_reading\n",
                      AUTODEPTH_SENSOR);
        return;
    }

     // Reject the sample before it reaches the filter or controller.
    uint16_t referenceMm = autoDepthFilterValid
                               ? static_cast<uint16_t>(autoDepthFilteredMm)
                               : autoDepthReadingMm;

    if (!acceptAutoDepthReading(reading, referenceMm)) {
        Serial.printf(
            "DATA autodepth_raw reading_mm=%u accepted=false "
            "filtered_mm=%.1f state=outlier_rejected\n",
            reading,
            autoDepthFilteredMm);

        // Keep the previous filtered value and motor command unchanged.
        return;
    }

    autoDepthReadingMm = reading;

    if (!autoDepthFilterValid) {
        autoDepthFilteredMm = static_cast<float>(reading);
        autoDepthFilterValid = true;
    } else {
        autoDepthFilteredMm = 0.25f * static_cast<float>(reading) +
                              0.75f * autoDepthFilteredMm;
    }

    float errorMm = static_cast<float>(autoDepthTargetMm) - autoDepthFilteredMm;
    float absoluteError = fabsf(errorMm);

    uint32_t elapsedMs = now - lastAutoDepthControlMs;
    lastAutoDepthControlMs = now;
    float dt = constrain(elapsedMs / 1000.0f, 0.01f, 1.0f);

    if (absoluteError <= AUTODEPTH_TOLERANCE_MM) {
        stopVerticalMotors();
        autoDepthIntegral = 0.0f;
        autoDepthLastPwm = 0;

        Serial.printf("DATA autodepth target_mm=%u reading_mm=%u filtered_mm=%.1f error_mm=%.1f state=held\n",
                      autoDepthTargetMm,
                      autoDepthReadingMm,
                      autoDepthFilteredMm,
                      errorMm);
        return;
    }

    autoDepthIntegral += errorMm * dt;
    autoDepthIntegral = constrain(autoDepthIntegral, -1000.0f, 1000.0f);

    float control = AUTODEPTH_KP * errorMm +
                    AUTODEPTH_KI * autoDepthIntegral;

    bool moveUp = control > 0.0f;
    if (!AUTODEPTH_READING_INCREASES_WHEN_GOING_UP) {
        moveUp = !moveUp;
    }

    int pwm = static_cast<int>(fabsf(control));
    pwm = constrain(pwm, AUTODEPTH_MIN_PWM, AUTODEPTH_MAX_PWM);

    if (autoDepthLastPwm < 0 ||
        moveUp != autoDepthLastUp ||
        abs(pwm - autoDepthLastPwm) >= 5) {
        runVerticalMotors(moveUp, static_cast<uint8_t>(pwm));
        autoDepthLastUp = moveUp;
        autoDepthLastPwm = pwm;
    }

    Serial.printf("DATA autodepth target_mm=%u reading_mm=%u filtered_mm=%.1f error_mm=%.1f direction=%s pwm=%d state=adjusting\n",
                  autoDepthTargetMm,
                  autoDepthReadingMm,
                  autoDepthFilteredMm,
                  errorMm,
                  moveUp ? "up" : "down",
                  pwm);
}

void printStatus() {
    const char* autoDepthName = "idle";

    if (autoDepthState == AUTODEPTH_WAITING_FOR_WATER) {
        autoDepthName = "waiting_for_water";
    } else if (autoDepthState == AUTODEPTH_HOLDING) {
        autoDepthName = "holding";
    }

    Serial.printf("DATA status uptime_ms=%lu motion=%s speed=%u motor_watchdog=%s sensor_stream=%s imu_stream=%s autodepth=%s autodepth_target_mm=%u last_command=%s\n",
                  (unsigned long)millis(),
                  currentMotion.c_str(),
                  currentSpeed,
                  motorWatchdogActive ? "on" : "off",
                  sensorStreamActive ? "on" : "off",
                  imuStreamActive ? "on" : "off",
                  autoDepthName,
                  autoDepthTargetMm,
                  lastCommand.c_str());
}

void readOneSensor(uint8_t number) {
    if (number < 1 || number > 3) {
        printError("SENSOR", "sensor_must_be_1_to_3");
        return;
    }

    uint16_t distance = 0;
    bool success = sensors[number - 1]->readSensor(distance, 0);

    if (success) {
        Serial.printf("DATA sensor number=%u distance_mm=%u\n", number, distance);
    } else {
        Serial.printf("ERR SENSOR_READ sensor=%u message=read_failed\n", number);
    }
}

void readAllSensors() {
    for (uint8_t number = 1; number <= 3; number++) {
        readOneSensor(number);
    }
}

void startSensorStream(uint8_t number) {
    if (number > 3) {
        printError("SENSOR", "sensor_must_be_1_to_3_or_0_for_all");
        return;
    }

    sensorStreamNumber = number;
    sensorStreamActive = true;
    nextSensorStreamMs = 0;

    Serial.printf("OK command=sensor_stream state=on sensor=%u interval_ms=%lu\n",
                  sensorStreamNumber,
                  (unsigned long)SENSOR_STREAM_INTERVAL_MS);
}

void stopSensorStream() {
    sensorStreamActive = false;
    sensorStreamNumber = 0;
}

void updateSensorStream() {
    if (!sensorStreamActive) return;

    uint32_t now = millis();
    if ((int32_t)(now - nextSensorStreamMs) < 0) return;

    nextSensorStreamMs = now + SENSOR_STREAM_INTERVAL_MS;

    if (sensorStreamNumber == 0) {
        readAllSensors();
    } else {
        readOneSensor(sensorStreamNumber);
    }
}

void printImuSample() {
    imu.read_angles(angles);
    imu.read_raw_angles(rawImuValues);

    Serial.printf("DATA imu yaw=%.5f pitch=%.5f roll=%.5f accel_x=%d accel_y=%d accel_z=%d gyro_x=%d gyro_y=%d gyro_z=%d\n",
                  angles[0], angles[1], angles[2],
                  rawImuValues[0], rawImuValues[1], rawImuValues[2],
                  rawImuValues[3], rawImuValues[4], rawImuValues[5]);
}

void startImuStream() {
    imuStreamActive = true;
    nextImuStreamMs = 0;

    Serial.printf("OK command=imu_stream state=on interval_ms=%lu fields=yaw_pitch_roll_accelerometer_gyro\n",
                  (unsigned long)IMU_STREAM_INTERVAL_MS);
}

void stopImuStream() {
    imuStreamActive = false;
}

void updateImuStream() {
    if (!imuStreamActive) return;

    uint32_t now = millis();
    if ((int32_t)(now - nextImuStreamMs) < 0) return;

    nextImuStreamMs = now + IMU_STREAM_INTERVAL_MS;
    printImuSample();
}

void printOk(const String& command, const String& details) {
    Serial.print("OK command=");
    Serial.print(command);

    if (details.length() > 0) {
        Serial.print(" ");
        Serial.print(details);
    }

    Serial.println();
}

void printError(const String& code, const String& message) {
    Serial.print("ERR code=");
    Serial.print(code);
    Serial.print(" message=");
    Serial.println(message);
}

void printHelp() {
    Serial.println("HELP protocol=line-v1 responses=OK_ERR_DATA_INFO_HELP");
    Serial.println("HELP input                         commands_run_when_Enter_is_pressed");
    Serial.println("HELP editing                       Backspace_and_Delete_supported");
    Serial.println("HELP help                          show_this_help");
    Serial.println("HELP status                        show_motion_and_stream_status");
    Serial.println("HELP ping                          check_connection_and_uptime");
    Serial.println("HELP stop                          stop_motors_and_all_streams");
    Serial.println("HELP move DIRECTION [SPEED]        forward_backward_left_right_up_down");
    Serial.println("HELP all on [SPEED]                run_all_motors_forward_max_10_seconds");
    Serial.println("HELP all off                       stop_all_motors");
    Serial.println("HELP motor N DIRECTION [SPEED]     N=1..4_forward_backward_stop");
    Serial.println("HELP motorN [DIRECTION] [SPEED]    legacy_compact_form_motor1_to_motor4");
    Serial.println("HELP sensor N                      stream_sensor_N_until_sensor_off");
    Serial.println("HELP sensor off                    stop_sensor_stream");
    Serial.println("HELP sensors                       stream_all_distance_sensors");
    Serial.println("HELP sensors off                   stop_sensor_stream");
    Serial.println("HELP imu                           stream_angles_raw_accelerometer_and_gyro");
    Serial.println("HELP imu off                       stop_imu_stream");
    Serial.println("HELP led on|off                    control_status_LED");
    Serial.println("HELP aliases                       f_b_l_r_u_d_s_1_2_3_4_allon_ds1_ds2_ds3");
    Serial.println("HELP speed                         PWM_range_0_to_255_default_180");
    Serial.println("HELP motor_safety                  every_motor_command_stops_after_10_seconds");
    Serial.println("HELP autodepth                     wait_for_nonzero_depth_then_hold_detected_reading");
    Serial.println("HELP autodepth_behavior             stop_cancels;lost_readings_stop_vertical_motors");
    Serial.println("HELP acoustic on|off               stream_live_demod_bits_SYNC_PACKET_OK_BAD_CHECKSUM");
    Serial.println("HELP acoustic_protocol             preamble=0xAA dir_byte+speed_byte+checksum_byte over FSK tones");
}

void dance() {
    printOk("DANCE", "put_in_the_water_now");

    delay(7000);

    motor1.backward(250);
    delay(100);
    motor3.backward(250);
    delay(5000);

    motor1.stop();
    motor3.stop();
    delay(5000);

    motor1.forward(DEFAULT_SPEED);
    delay(100);
    motor3.forward(DEFAULT_SPEED);
    delay(1000);

    motor1.stop();
    motor3.stop();

    Serial.println("OK command=dance state=complete");
}
