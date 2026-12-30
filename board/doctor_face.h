#pragma once
// Mouth OLED (on the heart sensor bus) + keeps the conversation running.
#include <cstdint>
#include <cstring>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"

class DoctorFace {
public:
    void Start(i2c_master_bus_handle_t bus) {
        if (bus) {
            i2c_device_config_t dev = {};
            dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            dev.device_address = 0x3C;
            dev.scl_speed_hz = 400000;
            if (i2c_master_bus_add_device(bus, &dev, &oled_) == ESP_OK) {
                static const uint8_t init[] = {0x00, 0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,0x8D,0x14,0x20,0x00,
                    0xA1,0xC8,0xDA,0x12,0x81,0xCF,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
                i2c_master_transmit(oled_, init, sizeof(init), 100);
            }
        }
        xTaskCreate([](void* self) { static_cast<DoctorFace*>(self)->Run(); }, "doctor_face", 4096, this, 1, nullptr);
    }

    // BOOT button: idle -> start and stay on, listening -> stop, speaking -> interrupt
    void OnButton() {
        auto& app = Application::GetInstance();
        auto state = app.GetDeviceState();
        if (state == kDeviceStateIdle) keep_ = true;
        else if (state == kDeviceStateListening) keep_ = false;
        app.ToggleChatState();
    }

private:
    enum Mouth { SMILE, FLAT, OPEN_BIG, OPEN_SMALL, NONE };
    i2c_master_dev_handle_t oled_ = nullptr;
    volatile bool keep_ = false;
    uint8_t fb_[1025];

    void Box(int x, int y, int w, int h) {
        for (int i = x; i < x + w; i++)
            for (int j = y; j < y + h; j++)
                if (i >= 0 && i < 128 && j >= 0 && j < 64) fb_[1 + i + (j / 8) * 128] |= 1 << (j % 8);
    }
    void Draw(Mouth m) {
        if (!oled_) return;
        memset(fb_, 0, sizeof(fb_));
        fb_[0] = 0x40;
        if (m == SMILE) {
            for (int x = -36; x <= 36; x++) Box(64 + x, 22 + 20 * (36 * 36 - x * x) / (36 * 36), 5, 5);
        } else if (m == FLAT) {
            Box(40, 28, 48, 9);
        } else {
            int h = m == OPEN_BIG ? 34 : 12;
            Box(36, 32 - h / 2, 56, h);
        }
        static const uint8_t area[] = {0x00, 0x21, 0, 127, 0x22, 0, 7};
        i2c_master_transmit(oled_, area, sizeof(area), 100);
        i2c_master_transmit(oled_, fb_, sizeof(fb_), 100);
    }
    void Run() {
        Mouth shown = NONE;
        int idle = 0;
        bool big = false;
        while (true) {
            auto& app = Application::GetInstance();
            auto state = app.GetDeviceState();
            Mouth m = SMILE;
            if (state == kDeviceStateSpeaking) { big = !big; m = big ? OPEN_BIG : OPEN_SMALL; }
            else if (state == kDeviceStateListening) m = FLAT;
            if (m != shown) { Draw(m); shown = m; }
            // server closed the conversation after silence: open it again after 3 s
            idle = state == kDeviceStateIdle ? idle + 1 : 0;
            if (keep_ && idle >= 12) { idle = 0; app.ToggleChatState(); }
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
};
