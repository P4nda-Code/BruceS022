#include "core/bus_HAL.h"
#include "core/powerSave.h"
#include "core/utils.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/touch.h"
#include <Arduino.h>
#include <Wire.h>
#include <interface.h>

#if defined(TOUCH_CTRL_CST8XX)
// Match the raw CST820 coordinate path used by the known-working S022C
// Marauder build. SensorLib's scaling/mirror transform offsets hitboxes here.
static bool readS022CCST820(uint16_t &x, uint16_t &y) {
    Wire.beginTransmission(0x15);
    Wire.write(0x01); // GestureID, FingerNum, XH, XL, YH, YL
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<uint8_t>(0x15), static_cast<uint8_t>(6)) != 6) return false;

    const uint8_t gesture = Wire.read();
    const uint8_t fingers = Wire.read();
    const uint8_t xHigh = Wire.read();
    const uint8_t xLow = Wire.read();
    const uint8_t yHigh = Wire.read();
    const uint8_t yLow = Wire.read();
    (void)gesture;

    if ((fingers & 0x0F) == 0) return false;
    x = ((xHigh & 0x0F) << 8) | xLow;
    y = ((yHigh & 0x0F) << 8) | yLow;
    return x < 240 && y < 320;
}

static DeviceTouch touchCfg() {
    DeviceTouch cfg;
    cfg.pin_sda = CST816S_I2C_CONFIG_SDA_IO_NUM;
    cfg.pin_scl = CST816S_I2C_CONFIG_SCL_IO_NUM;
    cfg.pin_rst = CST816S_TOUCH_CONFIG_RST_GPIO_NUM;
    cfg.pin_irq = CST816S_TOUCH_CONFIG_INT_GPIO_NUM;
    // This board is specifically fitted with a CST820. Skip SensorLib's
    // multi-family auto-probe: failed probes can leave CST8XX controllers
    // reporting phantom/stuck touches. Model 1 is the CST8XX family.
    cfg.cst8xx_model = 1;

    // Native portrait coordinates at rotation 0; preserve correct mapping
    // if the user rotates the display later.
    const bool swapXY[4] = {false, true, false, true};
    const bool mirrorX[4] = {false, false, true, true};
    const bool mirrorY[4] = {false, true, true, false};
    for (int i = 0; i < 4; i++) {
        cfg.SwapXY[i] = swapXY[i];
        cfg.MirrorX[i] = mirrorX[i];
        cfg.MirrorY[i] = mirrorY[i];
    }
    return cfg;
}
#endif

void _setup_gpio() {
    // Native portrait orientation; the S022C panel is 240x320.
    bruceConfigPins.rotation = 0;

    // The only native I2C connection on this board is the CST820 touch bus.
    bruceConfigPins.i2c_bus = {(gpio_num_t)21, (gpio_num_t)22};
    bruceConfigPins.sys_i2c = {(gpio_num_t)21, (gpio_num_t)22};

    // microSD uses the standard VSPI wiring. Generic SPI peripherals can share
    // the bus, but must use their own chip-select pin.
    bruceConfigPins.SDCARD_bus = {
        (gpio_num_t)18, (gpio_num_t)19, (gpio_num_t)23, (gpio_num_t)5
    };
    bruceConfigPins.outer_bus = {
        (gpio_num_t)18, (gpio_num_t)19, (gpio_num_t)23, (gpio_num_t)5
    };
    bruceConfigPins.PN532_bus = {
        (gpio_num_t)18, (gpio_num_t)19, (gpio_num_t)23, (gpio_num_t)5
    };

    // UART is shared with the onboard USB-UART bridge.
    bruceConfigPins.uart_bus = {(gpio_num_t)3, (gpio_num_t)1};
    bruceConfigPins.gps_bus = {(gpio_num_t)3, (gpio_num_t)1};
    bruceConfigPins.badusb_bus = {(gpio_num_t)3, (gpio_num_t)1};

    // Do not assign RF/IR defaults to pins already occupied by the display,
    // touch controller, SD card, or onboard speaker amplifier.
    bruceConfigPins.irTx = -1;
    bruceConfigPins.irRx = -1;
    bruceConfigPins.rfTx = -1;
    bruceConfigPins.rfRx = -1;

    bruceConfig.colorInverted = 0;
}

void _post_setup_gpio() {
#if defined(TOUCH_CTRL_CST8XX)
    if (!hal_touch_init(touchCfg(), 0x15)) {
        Serial.println("[TOUCH] CST820 not detected at 0x15; check I2C SDA=21/SCL=22");
    } else {
        Serial.println("[TOUCH] CST820 started OK");
        // Keep the controller awake while Bruce polls touch input.
        hal_touch_disable_auto_sleep();
    }
#endif

    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);

    // The S022C panel profile specifies inversion OFF.
    bruceConfig.colorInverted = 0;
    bruceConfigPins.gpsBaudrate = 9600;
}

void _setBrightness(uint8_t brightval) {
    hal_bright_set(TFT_BL, brightval);
}

void InputHandler(void) {
    static unsigned long lastTouchPoll = 0;
    static unsigned long touchReleaseSince = 0;
    static bool touchWasDown = false;
    constexpr unsigned long kTouchReleaseDebounceMs = 60;

    if (millis() - lastTouchPoll >= 20 || LongPress) {
        lastTouchPoll = millis();
        BruceTouchPoint point;
        uint16_t rawX = 0, rawY = 0;
        if (readS022CCST820(rawX, rawY)) {
            // Native portrait panel at rotation 0: pass panel coordinates
            // directly, without a second scale, swap, or mirror transform.
            point.x = rawX;
            point.y = rawY;
            point.pressed = true;
            // CST820 reports the same contact on successive polls. Bruce's
            // global input task clears navigation flags between polls, so
            // applying every sample turns one physical touch into repeated
            // presses (and can make a tap behave like a hold).
            touchReleaseSince = 0;
            if (!touchWasDown) {
                touchWasDown = true;
                hal_touch_apply(point);
            }
        } else if (touchWasDown) {
            // Require a stable release before accepting another touch. This
            // filters brief empty samples from the capacitive controller.
            if (touchReleaseSince == 0) touchReleaseSince = millis();
            else if (millis() - touchReleaseSince >= kTouchReleaseDebounceMs) {
                touchWasDown = false;
                touchReleaseSince = 0;
            }
        }
    }
    checkPowerSaveTime();
}

void powerOff() {
    esp_deep_sleep_start();
}

void goToDeepSleep() {
    esp_deep_sleep_start();
}

void checkReboot() {}

// Keep this board-specific source change visible to the PR CI path filter.
