/*
 * Standalone LED matrix test - NO Bridge, NO EMG, nothing else.
 *
 * Deliberately isolated from effort_assist_firmware_unoq.ino after the
 * matrix code, combined into that sketch, ended up coupled with a (since
 * fixed) Bridge thread-safety bug and made debugging confusing. This proves
 * the matrix API works on its own before it's ever touched again from the
 * production sketch.
 *
 * IMPORTANT: must be deployed via `arduino-app-cli app start <path>`, not a
 * plain `arduino-cli upload`. A plain upload compiled/flashed fine but
 * produced zero visible activity (no matrix, nothing) - app-cli's deploy
 * path is the one confirmed, repeatedly, to leave the MCU actually running.
 *
 * What it does, repeating every ~10s:
 *   1. Flash all 104 pixels at max brightness for 1s (proves draw() + the
 *      framebuffer format work at all - easiest possible thing to see)
 *   2. Scroll a message across the matrix using a small hand-rolled 5x7 font
 *   3. Slow 2-pixel "breathing" blink for 2s (the idle-state pattern from
 *      the production sketch)
 */

#include <Arduino_LED_Matrix.h>

Arduino_LED_Matrix matrix;
uint8_t matrix_frame[104];

inline void setPixel(int row, int col, uint8_t value) {
    if (row < 0 || row >= 8 || col < 0 || col >= 13) return;
    matrix_frame[row * 13 + col] = value;
}

// ============ 5x7 FONT ============
// Each glyph is 7 rows; each row's 5 columns are bits 4 (leftmost) down to 0
// (rightmost). Blocky/approximate, not a canonical font - just needs to be
// legible scrolling across an 8x13 matrix. getGlyph() falls back to a blank
// glyph (effectively a space) for any character not defined below.
const uint8_t GLYPH_SPACE[7] = {0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000};
const uint8_t GLYPH_DASH[7]  = {0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000};
const uint8_t GLYPH_S[7] = {0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110};
const uint8_t GLYPH_t[7] = {0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00100, 0b00011};
const uint8_t GLYPH_a[7] = {0b00000, 0b00000, 0b01110, 0b00001, 0b01111, 0b10001, 0b01111};
const uint8_t GLYPH_r[7] = {0b00000, 0b00000, 0b10110, 0b11001, 0b10000, 0b10000, 0b10000};
const uint8_t GLYPH_k[7] = {0b10000, 0b10000, 0b10110, 0b11000, 0b10100, 0b10010, 0b10001};
const uint8_t GLYPH_E[7] = {0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111};
const uint8_t GLYPH_x[7] = {0b00000, 0b00000, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001};
const uint8_t GLYPH_o[7] = {0b00000, 0b00000, 0b01110, 0b10001, 0b10001, 0b10001, 0b01110};
const uint8_t GLYPH_b[7] = {0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b11110};
const uint8_t GLYPH_y[7] = {0b00000, 0b00000, 0b10001, 0b10001, 0b01111, 0b00001, 0b01110};
const uint8_t GLYPH_A[7] = {0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001};
const uint8_t GLYPH_h[7] = {0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b10001};
const uint8_t GLYPH_e[7] = {0b00000, 0b00000, 0b01110, 0b10001, 0b11111, 0b10000, 0b01111};
const uint8_t GLYPH_j[7] = {0b00010, 0b00000, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100};
const uint8_t GLYPH_i[7] = {0b00100, 0b00000, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100};

const uint8_t* getGlyph(char c) {
    switch (c) {
        case ' ': return GLYPH_SPACE;
        case '-': return GLYPH_DASH;
        case 'S': return GLYPH_S;
        case 't': return GLYPH_t;
        case 'a': return GLYPH_a;
        case 'r': return GLYPH_r;
        case 'k': return GLYPH_k;
        case 'E': return GLYPH_E;
        case 'x': return GLYPH_x;
        case 'o': return GLYPH_o;
        case 'b': return GLYPH_b;
        case 'y': return GLYPH_y;
        case 'A': return GLYPH_A;
        case 'h': return GLYPH_h;
        case 'e': return GLYPH_e;
        case 'j': return GLYPH_j;
        case 'i': return GLYPH_i;
        default:  return GLYPH_SPACE;  // unknown chars render blank rather than failing
    }
}

#define GLYPH_WIDTH 5
#define GLYPH_SPACING 1
#define MAX_MESSAGE_LEN 32
#define STRIP_MAX_WIDTH (MAX_MESSAGE_LEN * (GLYPH_WIDTH + GLYPH_SPACING))

const char* MESSAGE = "Stark-Exo by Abheejit";
bool strip[7][STRIP_MAX_WIDTH];
int strip_width = 0;

void buildStrip(const char* text) {
    int len = strlen(text);
    if (len > MAX_MESSAGE_LEN) len = MAX_MESSAGE_LEN;
    strip_width = len * (GLYPH_WIDTH + GLYPH_SPACING);

    for (int i = 0; i < len; i++) {
        const uint8_t* glyph = getGlyph(text[i]);
        int col_base = i * (GLYPH_WIDTH + GLYPH_SPACING);
        for (int row = 0; row < 7; row++) {
            for (int col = 0; col < GLYPH_WIDTH; col++) {
                strip[row][col_base + col] = (glyph[row] >> (GLYPH_WIDTH - 1 - col)) & 1;
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    matrix.begin();
    matrix.setGrayscaleBits(3);
    buildStrip(MESSAGE);
    Serial.println("# Matrix test ready");
}

void allOn() {
    for (int i = 0; i < 104; i++) matrix_frame[i] = 7;
    matrix.draw(matrix_frame);
}

void allOff() {
    memset(matrix_frame, 0, sizeof(matrix_frame));
    matrix.draw(matrix_frame);
}

void scrollMessage() {
    for (int offset = 13; offset >= -strip_width; offset--) {
        memset(matrix_frame, 0, sizeof(matrix_frame));
        for (int col = 0; col < 13; col++) {
            int src_col = col - offset;
            if (src_col >= 0 && src_col < strip_width) {
                for (int row = 0; row < 7; row++) {
                    setPixel(row + 1, col, strip[row][src_col] ? 7 : 0);
                }
            }
        }
        matrix.draw(matrix_frame);
        delay(70);
    }
    allOff();
}

void breathe(int durationMs) {
    unsigned long start = millis();
    while (millis() - start < (unsigned long)durationMs) {
        bool on = ((millis() / 600) % 2) == 0;
        memset(matrix_frame, 0, sizeof(matrix_frame));
        if (on) {
            setPixel(3, 6, 7);
            setPixel(4, 6, 7);
        }
        matrix.draw(matrix_frame);
        delay(50);
    }
}

void loop() {
    Serial.println("# allOn");
    allOn();
    delay(1000);

    Serial.println("# scrollMessage");
    scrollMessage();

    Serial.println("# breathe");
    breathe(2000);

    allOff();
    delay(500);
}
