#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "globals.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"

/*
 * DIY Bruce: plain ESP32-S3 N16R8 devkit + 2.4" ILI9341 + KY-023 analog joystick
 * (based on the Smoochiee board files)
 *
 * Controls:
 *   Joystick left/right/up/down -> navigate
 *   Joystick press (SW)         -> select / OK
 *   Onboard BOOT button         -> back / escape
 *   Hold joystick press + BOOT  -> power off (3 s countdown)
 */

// ---------- Joystick wiring ----------
#define JOY_X_PIN 4   // VRx
#define JOY_Y_PIN 5   // VRy
#define JOY_SW_PIN 9  // SW (press)
#define ESC_BTN 0     // onboard BOOT button
#define BTN_ACT LOW

// ---------- Joystick orientation ----------
// The stick is mounted sideways, so directions may come out wrong at first.
// Fix them here, then rebuild:
//   up/down and left/right swapped  -> JOY_SWAP_XY 1
//   left and right reversed         -> JOY_INVERT_X 1
//   up and down reversed            -> JOY_INVERT_Y 1
#define JOY_SWAP_XY 0
#define JOY_INVERT_X 0
#define JOY_INVERT_Y 0

// How far from the resting position the stick must move to count (0-4095 scale).
// Raise it if the menu scrolls by itself, lower it if you have to push very hard.
#define JOY_DEADZONE 1100

static int joyCenterX = 2048;
static int joyCenterY = 2048;

/***************************************************************************************
** Function name: _setup_gpio()
** Location: main.cpp
** Description:   initial setup for the device
***************************************************************************************/
void _setup_gpio() {
    bruceConfigPins.buzzer = 44;
    bruceConfigPins.i2c_bus = {(gpio_num_t)42, (gpio_num_t)47}; // sda, scl (external I2C modules)
    bruceConfigPins.rfTx = 40;
    bruceConfigPins.rfRx = 41;
    bruceConfigPins.irTx = 1;
    bruceConfigPins.irRx = 2;
    bruceConfigPins.rotation = 1;
    bruceConfigPins.uart_bus = {(gpio_num_t)2, (gpio_num_t)1};   // rx, tx
    bruceConfigPins.gps_bus = {(gpio_num_t)2, (gpio_num_t)1};    // rx, tx
    bruceConfigPins.badusb_bus = {(gpio_num_t)2, (gpio_num_t)1}; // rx, tx
    // Shared SPI bus for add-on radios (sck=13, miso=11, mosi=12)
    bruceConfigPins.outer_bus = {(gpio_num_t)13, (gpio_num_t)11, (gpio_num_t)12, (gpio_num_t)43};
    bruceConfigPins.PN532_bus = {(gpio_num_t)13, (gpio_num_t)11, (gpio_num_t)12, (gpio_num_t)43};
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)13, (gpio_num_t)11, (gpio_num_t)12, (gpio_num_t)46, (gpio_num_t)10, (gpio_num_t)38
    }; // sck,miso,mosi,cs,gdo0,gdo2
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)13, (gpio_num_t)11, (gpio_num_t)12, (gpio_num_t)14, (gpio_num_t)16
    }; // sck,miso,mosi,cs(ss),ce
    // SD card slot on the back of the screen (shares the screen's SPI lines)
    bruceConfigPins.SDCARD_bus = {
        (gpio_num_t)18, (gpio_num_t)8, (gpio_num_t)17, (gpio_num_t)3
    }; // sck,miso,mosi,cs

    // Joystick + back button
    pinMode(JOY_SW_PIN, INPUT_PULLUP);
    pinMode(ESC_BTN, INPUT_PULLUP);
    analogReadResolution(12);
    // Learn the resting position at boot: don't touch the stick while it powers on
    long sx = 0, sy = 0;
    for (int i = 0; i < 16; i++) {
        sx += analogRead(JOY_X_PIN);
        sy += analogRead(JOY_Y_PIN);
        delay(2);
    }
    joyCenterX = sx / 16;
    joyCenterY = sy / 16;

    pinMode(bruceConfigPins.CC1101_bus.cs, OUTPUT);
    pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
    pinMode(bruceConfigPins.SDCARD_bus.cs, OUTPUT);

    digitalWrite(bruceConfigPins.CC1101_bus.cs, HIGH);
    digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    digitalWrite(bruceConfigPins.SDCARD_bus.cs, HIGH);

    bruceConfigPins.rfModule = CC1101_SPI_MODULE;
}

/***************************************************************************************
** Function name: _post_setup_gpio()
** Description:   second stage gpio setup after TFT is initialized
***************************************************************************************/
void _post_setup_gpio() {
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);
}

// No battery/charger chip on this build
bool isCharging() { return false; }

int getBattery() { return 0; }

/*********************************************************************
** Function: setBrightness
**********************************************************************/
void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

/*********************************************************************
** Function: InputHandler
** Joystick version of hal_buttons_poll_5 (same flags, same timing)
**********************************************************************/
void InputHandler(void) {
    static unsigned long tm = 0;
    if (millis() - tm < 200 && !LongPress) return;

    int dx = analogRead(JOY_X_PIN) - joyCenterX;
    int dy = analogRead(JOY_Y_PIN) - joyCenterY;
#if JOY_SWAP_XY
    int t = dx;
    dx = dy;
    dy = t;
#endif
#if JOY_INVERT_X
    dx = -dx;
#endif
#if JOY_INVERT_Y
    dy = -dy;
#endif

    bool prev = false, next = false, up = false, down = false;
    // Only the strongest direction counts, so diagonals don't trigger two moves
    if (abs(dx) > JOY_DEADZONE || abs(dy) > JOY_DEADZONE) {
        if (abs(dx) >= abs(dy)) {
            if (dx < 0) prev = true;
            else next = true;
        } else {
            if (dy < 0) up = true;
            else down = true;
        }
    }
    bool sel = digitalRead(JOY_SW_PIN) == BTN_ACT;
    bool esc = digitalRead(ESC_BTN) == BTN_ACT;

    if (!(prev || next || up || down || sel || esc)) return;
    tm = millis();
    if (!wakeUpScreen()) AnyKeyPress = true;
    else return;

    if (esc) {
        EscPress = true;
        return;
    }
    if (prev) PrevPress = true;
    if (next) NextPress = true;
    if (up) {
        UpPress = true;
        PrevPagePress = true;
    }
    if (down) {
        DownPress = true;
        NextPagePress = true;
    }
    if (sel) SelPress = true;
}

/*********************************************************************
** Function: powerOff
** Deep sleep; press BOOT to wake
**********************************************************************/
void powerOff() {
    esp_sleep_enable_ext0_wakeup((gpio_num_t)ESC_BTN, BTN_ACT);
    esp_deep_sleep_start();
}

/*********************************************************************
** Function: checkReboot
** Hold joystick press + BOOT for 3 s to power off
**********************************************************************/
void checkReboot() {
    int countDown = 0;
    if (digitalRead(JOY_SW_PIN) == BTN_ACT && digitalRead(ESC_BTN) == BTN_ACT) {
        uint32_t time_count = millis();
        while (digitalRead(JOY_SW_PIN) == BTN_ACT && digitalRead(ESC_BTN) == BTN_ACT) {
            if (millis() - time_count > 500) {
                if (countDown == 0) {
                    int textWidth = tft.textWidth("PWR OFF IN 3/3", 1);
                    tft.fillRect(tftWidth / 2 - textWidth / 2, 7, textWidth, 18, bruceConfig.bgColor);
                }
                tft.setTextSize(1);
                tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
                countDown = (millis() - time_count) / 1000 + 1;
                if (countDown < 4)
                    tft.drawCentreString("PWR OFF IN " + String(countDown) + "/3", tftWidth / 2, 12, 1);
                else {
                    tft.fillScreen(bruceConfig.bgColor);
                    while (digitalRead(JOY_SW_PIN) == BTN_ACT || digitalRead(ESC_BTN) == BTN_ACT);
                    delay(200);
                    powerOff();
                }
                delay(10);
            }
        }

        delay(30);
        if (millis() - time_count > 500) {
            tft.fillRect(60, 12, tftWidth - 60, tft.fontHeight(1), bruceConfig.bgColor);
            drawStatusBar();
        }
    }
}
