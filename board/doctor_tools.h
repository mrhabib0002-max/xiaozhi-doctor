#pragma once
// Personal doctor robot: DS18B20 temperature + MAX30100 heart rate as MCP tools.
#include <cstdio>
#include <string>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "config.h"
#include "mcp_server.h"

class DoctorTools {
public:
    DoctorTools() {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << TEMP_PIN;
        io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
        io.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&io);
        gpio_set_level(TEMP_PIN, 1);
        InitHeart();

        auto& mcp = McpServer::GetInstance();
        mcp.AddTool("self.doctor.measure_temperature",
            "Measure the user's body temperature with the sensor. Use when the user asks about fever or temperature. "
            "Tell the user to hold the sensor first. This is a school project, not a medical device.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { return Temperature(); });
        mcp.AddTool("self.doctor.measure_heart_rate",
            "Measure the user's heart rate. Use when the user asks about heart rate or pulse. "
            "The user must keep a finger still on the sensor for about 15 seconds.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue { return HeartRate(); });
    }

    i2c_master_bus_handle_t bus() const { return bus_; }

private:
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t heart_ = nullptr;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    // ---- DS18B20 ----
    bool OwReset() {
        gpio_set_level(TEMP_PIN, 0); esp_rom_delay_us(480);
        portENTER_CRITICAL(&mux_);
        gpio_set_level(TEMP_PIN, 1); esp_rom_delay_us(70);
        bool found = gpio_get_level(TEMP_PIN) == 0;
        portEXIT_CRITICAL(&mux_);
        esp_rom_delay_us(410);
        return found;
    }
    void OwWrite(uint8_t v) {
        for (int i = 0; i < 8; i++) {
            bool b = (v >> i) & 1;
            portENTER_CRITICAL(&mux_);
            gpio_set_level(TEMP_PIN, 0); esp_rom_delay_us(b ? 4 : 65);
            gpio_set_level(TEMP_PIN, 1); esp_rom_delay_us(b ? 65 : 5);
            portEXIT_CRITICAL(&mux_);
        }
    }
    uint8_t OwRead() {
        uint8_t v = 0;
        for (int i = 0; i < 8; i++) {
            portENTER_CRITICAL(&mux_);
            gpio_set_level(TEMP_PIN, 0); esp_rom_delay_us(2);
            gpio_set_level(TEMP_PIN, 1); esp_rom_delay_us(8);
            v |= gpio_get_level(TEMP_PIN) << i;
            portEXIT_CRITICAL(&mux_);
            esp_rom_delay_us(60);
        }
        return v;
    }
    float ReadCelsius() {
        if (!OwReset()) return -100;
        OwWrite(0xCC); OwWrite(0x44);
        vTaskDelay(pdMS_TO_TICKS(800));
        if (!OwReset()) return -100;
        OwWrite(0xCC); OwWrite(0xBE);
        uint8_t lo = OwRead();
        uint8_t hi = OwRead();
        if (lo == 0xFF && hi == 0xFF) return -100;
        return static_cast<int16_t>((hi << 8) | lo) / 16.0f;
    }
    std::string Temperature() {
        float best = -100;
        for (int i = 0; i < 5; i++) {
            float t = ReadCelsius();
            if (t > best) best = t;
        }
        if (best < -50) return "Temperature sensor not found. Ask the user to check the wires.";
        if (best < 30) return "Reading is too low. Ask the user to hold the sensor firmly and try again.";
        float f = best * 9 / 5 + 32;
        char out[128];
        snprintf(out, sizeof(out), "Temperature %.1f degrees Fahrenheit. %s", f,
                 f >= 100.4f ? "Possible fever, advise seeing a doctor." : "No fever detected.");
        return out;
    }

    // ---- MAX30100 ----
    void Write(uint8_t reg, uint8_t val) {
        uint8_t data[2] = {reg, val};
        i2c_master_transmit(heart_, data, 2, 50);
    }
    bool Read(uint8_t reg, uint8_t* out, int n) {
        return i2c_master_transmit_receive(heart_, &reg, 1, out, n, 50) == ESP_OK;
    }
    void InitHeart() {
        i2c_master_bus_config_t bus = {};
        bus.i2c_port = static_cast<i2c_port_t>(1);
        bus.sda_io_num = HEART_SDA_PIN;
        bus.scl_io_num = HEART_SCL_PIN;
        bus.clk_source = I2C_CLK_SRC_DEFAULT;
        bus.glitch_ignore_cnt = 7;
        bus.flags.enable_internal_pullup = 1;
        if (i2c_new_master_bus(&bus, &bus_) != ESP_OK) return;
        i2c_device_config_t dev = {};
        dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev.device_address = 0x57;
        dev.scl_speed_hz = 400000;
        if (i2c_master_bus_add_device(bus_, &dev, &heart_) != ESP_OK) return;
        Write(0x06, 0x40); vTaskDelay(pdMS_TO_TICKS(100));
        Write(0x06, 0x02);
        Write(0x07, 0x47);
        Write(0x09, 0x88);
    }
    std::string HeartRate() {
        uint8_t id = 0;
        if (!heart_ || !Read(0xFF, &id, 1) || id != 0x11)
            return "Heart sensor not found. Ask the user to check the wires.";
        float dc = 0, smooth = 0, amp = 0;
        bool armed = true;
        int64_t last = 0, start = esp_timer_get_time() / 1000, sum = 0;
        int beats = 0;
        Write(0x02, 0); Write(0x03, 0); Write(0x04, 0);
        while (esp_timer_get_time() / 1000 - start < 15000 && beats < 8) {
            uint8_t wr = 0, rd = 0;
            Read(0x02, &wr, 1); Read(0x04, &rd, 1);
            int count = (wr - rd) & 0x0F;
            while (count-- > 0) {
                uint8_t d[4];
                if (!Read(0x05, d, 4)) break;
                int ir = (d[0] << 8) | d[1];
                if (ir < 10000) { beats = 0; sum = 0; last = 0; dc = ir; smooth = 0; amp = 0; continue; }
                if (dc < 10000) dc = ir;
                dc += (ir - dc) * 0.05f;
                smooth += ((ir - dc) - smooth) * 0.2f;
                amp *= 0.99f;
                if (-smooth > amp) amp = -smooth;
                if (armed && smooth < -20 && -smooth > amp * 0.5f) {
                    armed = false;
                    int64_t now = esp_timer_get_time() / 1000;
                    int64_t gap = now - last;
                    if (last && gap > 330 && gap < 1500 && beats < 8) { sum += gap; beats++; }
                    last = now;
                }
                if (smooth > 0) armed = true;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (beats < 5) return "Could not measure. Ask the user to rest a finger lightly and keep still.";
        return "Heart rate " + std::to_string(static_cast<int>(60000LL * beats / sum)) + " beats per minute.";
    }
};
