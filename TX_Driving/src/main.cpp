#include <Arduino.h>

// =====================================================================
// ACOUSTIC FSK TRANSMITTER (topside / control box)
//
// Drives a piezo/transducer on TONE_PIN with square-wave tones to send
// packets the sub's receiver understands. Matches the receiver exactly:
//
//   Tone layer : BITS_PER_SYMBOL-bit Gray-coded symbols, one of NUM_TONES
//                frequencies from TONE_FREQ_HZ[], SYMBOL_RATE_HZ symbols/sec,
//                MSB-first bit order per symbol, no gaps between symbols.
//   Packet     : [PREAMBLE 0xAA][DIRECTION][SPEED][CHECKSUM]
//                DIRECTION: 0=stop 1=forward 2=backward 3=left 4=right
//                           5=up 6=down
//                SPEED    : raw PWM 0-255
//                CHECKSUM : DIRECTION ^ SPEED ^ 0xA5
//
// Serial commands:
//   send <direction> <speed>   send the packet REPEAT_COUNT times, then idle
//   loop <direction> <speed>   send the packet continuously until "stop"
//   stop                       stop continuous transmission
//   h or ?                     help
// =====================================================================

#define TONE_PIN 17              // piezo / transducer drive pin
#define BITS_PER_SYMBOL 2        // must match receiver
#define SYMBOL_RATE_HZ 10        // must match receiver
#define SYMBOL_PERIOD_US (1000000UL / SYMBOL_RATE_HZ)
#define REPEAT_COUNT 5           // copies sent by "send"; "loop" ignores this

constexpr int NUM_TONES = 1 << BITS_PER_SYMBOL;

// Must exactly match the receiver's TONE_FREQ_HZ, in the same order.
static const float TONE_FREQ_HZ[16] = {
    18164.0f, 20833.0f, 22917.0f, 25000.0f, 27000.0f, 29000.0f, 31000.0f,
    33000.0f, 35000.0f, 37000.0f, 39000.0f, 41000.0f, 43000.0f, 45000.0f,
    47000.0f, 49000.0f
};

#define ACOUSTIC_PREAMBLE_BYTE 0xAA
#define ACOUSTIC_CHECKSUM_SALT 0xA5

bool loopActive = false;
uint8_t loopDirection = 0;
uint8_t loopSpeed = 0;

// Gray-to-binary decode: inverse of the receiver's gray_value() encode.
// Needed because the receiver interprets each received tone_slot as
// gray_value(tone_slot); we must pick the tone_slot whose gray code equals
// the symbol value we want to send.
static uint8_t gray_decode(uint8_t gray, int bits) {
    uint8_t binary = gray;
    for (int shift = 1; shift < bits; shift <<= 1) {
        binary ^= (binary >> shift);
    }
    return binary;
}

static void playTone(float freqHz, uint32_t durationUs) {
    ledcWriteTone(TONE_PIN, freqHz);
    delayMicroseconds(durationUs);
}

static void silence() {
    ledcWriteTone(TONE_PIN, 0);
}

// Sends one symbol's worth of bits (MSB first) as a single tone burst.
static void sendSymbol(uint8_t symbolValue) {
    uint8_t toneSlot = gray_decode(symbolValue, BITS_PER_SYMBOL);
    playTone(TONE_FREQ_HZ[toneSlot], SYMBOL_PERIOD_US);
}

// Packs the 32-bit packet (preamble+direction+speed+checksum) into
// BITS_PER_SYMBOL-wide symbols, MSB first overall, and transmits them.
static void sendPacket(uint8_t direction, uint8_t speed) {
    uint8_t checksum = direction ^ speed ^ ACOUSTIC_CHECKSUM_SALT;

    uint32_t packet = ((uint32_t)ACOUSTIC_PREAMBLE_BYTE << 24) |
                       ((uint32_t)direction << 16) |
                       ((uint32_t)speed << 8) |
                       checksum;
    const int totalBits = 32;

    int bitIndex = totalBits - 1;
    while (bitIndex >= 0) {
        uint8_t symbol = 0;
        for (int i = 0; i < BITS_PER_SYMBOL; i++) {
            symbol = (symbol << 1) | ((packet >> bitIndex) & 1U);
            bitIndex--;
        }
        sendSymbol(symbol);
    }

    Serial.printf("TX dir=%u speed=%u checksum=0x%02X\n",
                  direction, speed, checksum);
}

static bool parseDirection(const String& word, uint8_t& code) {
    String w = word;
    w.toLowerCase();
    if (w == "stop")     { code = 0; return true; }
    if (w == "forward")  { code = 1; return true; }
    if (w == "backward") { code = 2; return true; }
    if (w == "left")     { code = 3; return true; }
    if (w == "right")    { code = 4; return true; }
    if (w == "up")       { code = 5; return true; }
    if (w == "down")     { code = 6; return true; }
    return false;
}

static void printHelp() {
    Serial.println("Acoustic FSK transmitter");
    Serial.println("  send <direction> <speed>   send packet x" + String(REPEAT_COUNT) + " then idle");
    Serial.println("  loop <direction> <speed>   send packet continuously until 'stop'");
    Serial.println("  stop                       stop continuous transmission");
    Serial.println("  directions: stop forward backward left right up down");
    Serial.println("  speed: 0-255");
}

static void handleLine(String line) {
    line.trim();
    if (line.length() == 0) return;

    int firstSpace = line.indexOf(' ');
    String command = (firstSpace < 0) ? line : line.substring(0, firstSpace);
    command.toLowerCase();

    if (command == "h" || command == "?" || command == "help") {
        printHelp();
        return;
    }

    if (command == "stop") {
        loopActive = false;
        silence();
        Serial.println("OK stopped");
        return;
    }

    if (command == "send" || command == "loop") {
        if (firstSpace < 0) {
            Serial.println("ERR usage: " + command + " <direction> <speed>");
            return;
        }

        String rest = line.substring(firstSpace + 1);
        rest.trim();
        int secondSpace = rest.indexOf(' ');
        if (secondSpace < 0) {
            Serial.println("ERR usage: " + command + " <direction> <speed>");
            return;
        }

        String directionWord = rest.substring(0, secondSpace);
        String speedWord = rest.substring(secondSpace + 1);
        speedWord.trim();

        uint8_t direction;
        if (!parseDirection(directionWord, direction)) {
            Serial.println("ERR unknown direction: " + directionWord);
            return;
        }

        long speedParsed = speedWord.toInt();
        if (speedWord.length() == 0 || speedParsed < 0 || speedParsed > 255) {
            Serial.println("ERR speed must be 0-255");
            return;
        }
        uint8_t speed = (uint8_t)speedParsed;

        if (command == "send") {
            loopActive = false;
            Serial.printf("OK sending direction=%s speed=%u x%d\n",
                          directionWord.c_str(), speed, REPEAT_COUNT);
            for (int i = 0; i < REPEAT_COUNT; i++) {
                sendPacket(direction, speed);
            }
            silence();
        } else {
            loopActive = true;
            loopDirection = direction;
            loopSpeed = speed;
            Serial.printf("OK looping direction=%s speed=%u (send 'stop' to end)\n",
                          directionWord.c_str(), speed);
        }
        return;
    }

    Serial.println("ERR unknown command, type h for help");
}

void setup() {
    Serial.begin(115200);
    delay(300);

    ledcAttach(TONE_PIN, 20000, 10); // initial freq/resolution, overwritten per-tone
    silence();

    printHelp();
}

void loop() {
    static String line;

    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (line.length() > 0) handleLine(line);
            line = "";
        } else {
            line += c;
        }
    }

    if (loopActive) {
        sendPacket(loopDirection, loopSpeed);
        // Re-check for a "stop" between packets so it isn't stuck mid-burst.
    } else {
        silence();
    }
}
