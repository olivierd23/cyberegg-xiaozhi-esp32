#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "assets/lang_config.h"

#include <esp_log.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <mutex>

#ifdef SH1106
#include <esp_lcd_panel_sh1106.h>
#endif

#define TAG "CompactWifiBoard"

class CompactWifiBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;

    // V1.7 扩展板电量监测（GPIO11=ADC2_CH0 分压 ADC: 实测 R4=1.50kΩ / R5=4.64kΩ, GPIO12 TP4054 CHGR 低电平充电）
    adc_oneshot_unit_handle_t battery_adc_handle_ = nullptr;
    adc_cali_handle_t battery_cali_handle_ = nullptr;
    adc_unit_t battery_adc_unit_ = ADC_UNIT_2;
    adc_channel_t battery_adc_channel_ = ADC_CHANNEL_0;
    esp_timer_handle_t battery_timer_ = nullptr;
    std::mutex battery_mutex_;
    static constexpr int kBatteryFilterSize = 30;
    static constexpr int kBatteryMinReadySamples = 3;
    static constexpr int kBatteryInvalidResetStreak = 10;
    int battery_mv_buf_[kBatteryFilterSize] = {0};
    int battery_mv_count_ = 0;
    int battery_mv_idx_ = 0;
    int battery_invalid_streak_ = 0;
    int battery_adc_timeout_cnt_ = 0;
    int battery_level_ = 0;
    bool battery_charging_ = false;
    bool battery_ready_ = false;
    bool last_stable_charging_ = false;
    int level_before_charge_ = 100;
    int low_bat_hold_ticks_ = 0;
    int charge_debounce_cnt_ = 0;
    bool plugged_in_reported_ = false;
    int battery_ticks_ = 0;

    static int VoltageToPercent(int bat_mv) {
        // 单节锂电池带载兼容保守放电曲线分段线性插值（mV -> %）
        struct Point { int mv; int pct; };
        static constexpr Point kCurve[] = {
            {4150, 100}, {4040, 90}, {3950, 80}, {3880, 70},
            {3820, 60},  {3760, 50}, {3700, 40}, {3630, 30},
            {3550, 20},  {3480, 15}, {3400, 10}, {3320, 5},
            {3220, 0},
        };
        if (bat_mv >= kCurve[0].mv) return 100;
        constexpr int n = sizeof(kCurve) / sizeof(kCurve[0]);
        if (bat_mv <= kCurve[n - 1].mv) return 0;
        for (int i = 0; i < n - 1; ++i) {
            if (bat_mv <= kCurve[i].mv && bat_mv >= kCurve[i + 1].mv) {
                int span_mv = kCurve[i].mv - kCurve[i + 1].mv;
                int span_pct = kCurve[i].pct - kCurve[i + 1].pct;
                return kCurve[i + 1].pct + (bat_mv - kCurve[i + 1].mv) * span_pct / span_mv;
            }
        }
        return 0;
    }

    int ReadBatteryMillivolts(int* out_raw = nullptr, int* out_adc_mv = nullptr,
                              int* out_timeouts = nullptr, bool* out_saturated = nullptr) {
        if (out_saturated) *out_saturated = false;
        if (!battery_adc_handle_) {
            return -1;
        }
        constexpr int kMaxSamples = 16;
        constexpr int kMinValidSamples = 6;
        int samples[kMaxSamples] = {0};
        int valid_cnt = 0;
        int timeouts = 0;

        for (int i = 0; i < kMaxSamples; ++i) {
            int s = 0;
            esp_err_t err = adc_oneshot_read(battery_adc_handle_, battery_adc_channel_, &s);
            if (err == ESP_OK) {
                samples[valid_cnt++] = s;
            } else {
                // ADC2 与 Wi-Fi 共用时偶发 ESP_ERR_TIMEOUT，累计计数并跳过（不喂 0、不崩溃）
                timeouts++;
            }
        }
        if (out_timeouts) *out_timeouts = timeouts;

        if (valid_cnt < kMinValidSamples) {
            return -1;
        }

        std::sort(samples, samples + valid_cnt);
        int trim = (valid_cnt == kMaxSamples) ? 4 : (valid_cnt / 4);
        int sum = 0;
        int kept = valid_cnt - 2 * trim;
        for (int i = trim; i < valid_cnt - trim; ++i) {
            sum += samples[i];
        }
        int raw = sum / kept;

        int adc_mv = 0;
        if (battery_cali_handle_) {
            if (adc_cali_raw_to_voltage(battery_cali_handle_, raw, &adc_mv) != ESP_OK) {
                adc_mv = raw * 3100 / 4095;
            }
        } else {
            adc_mv = raw * 3100 / 4095;
        }
        if (out_raw) *out_raw = raw;
        if (out_adc_mv) *out_adc_mv = adc_mv;

        // 顶部饱和钳位：ESP-IDF curve_fitting 在 raw 逼近 4095 时多项式外推会飙升至异常高值（如 5003mV），
        // 命中顶部饱和（raw >= 4085 或 adc_mv >= 3100）直接钳位为满电 4200mV，避免被 <=5200mV 过滤器误丢弃
        bool saturated = (raw >= 4085 || adc_mv >= 3100);
        if (out_saturated) *out_saturated = saturated;
        if (saturated) {
            return 4200;
        }

        // 万用表实测分压电阻 R4=1.50kΩ、R5=4.64kΩ -> 分压比 R5/(R4+R5) = 4.64 / 6.14
        return static_cast<int>(adc_mv * 6.14f / 4.64f + 0.5f);
    }

    void SampleBatteryOnce(bool init_phase) {
        int gpio12_lvl = gpio_get_level(BATTERY_CHGR_GPIO);
        bool raw_charging = (gpio12_lvl == 0);
        auto& app = Application::GetInstance();
        auto dev_state = app.GetDeviceState();
        bool is_speaking = !init_phase && (dev_state == kDeviceStateSpeaking);
        bool is_busy_load = !init_phase && (dev_state == kDeviceStateSpeaking ||
                                            dev_state == kDeviceStateConnecting ||
                                            dev_state == kDeviceStateListening);

        int new_level = battery_level_;
        bool new_ready = battery_ready_;
        int raw = -1;
        int adc_mv = -1;
        int bat_mv = -1;
        int avg_mv = -1;
        int sample_timeouts = 0;
        bool saturated = false;

        if (!is_busy_load) {
            bat_mv = ReadBatteryMillivolts(&raw, &adc_mv, &sample_timeouts, &saturated);
            battery_adc_timeout_cnt_ += sample_timeouts;
            if (bat_mv > 2000 && bat_mv <= 5200) {
                battery_invalid_streak_ = 0;
                battery_mv_buf_[battery_mv_idx_] = bat_mv;
                battery_mv_idx_ = (battery_mv_idx_ + 1) % kBatteryFilterSize;
                if (battery_mv_count_ < kBatteryFilterSize) {
                    battery_mv_count_++;
                }
                int sum = 0;
                for (int i = 0; i < battery_mv_count_; ++i) {
                    sum += battery_mv_buf_[i];
                }
                avg_mv = sum / battery_mv_count_;
                new_level = saturated ? 100 : VoltageToPercent(avg_mv);
                if (battery_mv_count_ >= kBatteryMinReadySamples) {
                    new_ready = true;
                }
            } else if (bat_mv >= 0) {
                // 真实读到异常电压（如 <2000mV 浮空/断路）：连续超限则置未就绪，绝不拿默认 100% 伪装
                battery_invalid_streak_++;
                if (battery_invalid_streak_ >= kBatteryInvalidResetStreak) {
                    new_ready = false;
                    battery_mv_count_ = 0;
                    battery_mv_idx_ = 0;
                }
            }
        }

        bool trigger_plugged_in = false;
        int report_level = new_level;

        {
            std::lock_guard<std::mutex> lock(battery_mutex_);
            battery_level_ = new_level;
            battery_charging_ = raw_charging;
            battery_ready_ = new_ready;
            report_level = battery_level_;
        }

        if (init_phase) {
            last_stable_charging_ = raw_charging;
            level_before_charge_ = report_level;
            ESP_LOGI(TAG, "[BAT_DIAG][INIT] raw=%d adc_mv=%d vbat_mv=%d avg_mv=%d level=%d%% ready=%d sat=%d timeout_cnt=%d gpio12=%d charging=%d cali=%d",
                     raw, adc_mv, bat_mv, avg_mv, report_level, new_ready ? 1 : 0, saturated ? 1 : 0,
                     battery_adc_timeout_cnt_, gpio12_lvl, raw_charging ? 1 : 0, battery_cali_handle_ ? 1 : 0);
            return;
        }

        battery_ticks_++;
        if (battery_ticks_ % 10 == 0) {
            ESP_LOGI(TAG, "[BAT_DIAG] tick=%d raw=%d adc_mv=%d vbat_mv=%d avg_mv=%d level=%d%% ready=%d sat=%d timeout_cnt=%d gpio12=%d charging=%d cali=%d speaking=%d",
                     battery_ticks_, raw, adc_mv, bat_mv, avg_mv, report_level, new_ready ? 1 : 0,
                     saturated ? 1 : 0, battery_adc_timeout_cnt_, gpio12_lvl, raw_charging ? 1 : 0,
                     battery_cali_handle_ ? 1 : 0, is_speaking ? 1 : 0);
        }

        // 1) 充电状态防抖（约 2 秒确认从“未充电”变为“正在充电”）
        if (raw_charging != last_stable_charging_) {
            charge_debounce_cnt_++;
            if (charge_debounce_cnt_ >= 2) {
                bool was_charging = last_stable_charging_;
                last_stable_charging_ = raw_charging;
                charge_debounce_cnt_ = 0;
                if (!was_charging && raw_charging) {
                    // 低电插电彩蛋：仅在读数已就绪且插电前连续离电低电（<=20%）满 30 秒时上报
                    if (new_ready && level_before_charge_ <= 20 && low_bat_hold_ticks_ >= 30 && !plugged_in_reported_) {
                        plugged_in_reported_ = true;
                        trigger_plugged_in = true;
                    }
                    low_bat_hold_ticks_ = 0;
                } else if (was_charging && !raw_charging) {
                    // 拔电后重置插电播报标记
                    plugged_in_reported_ = false;
                }
            }
        } else {
            charge_debounce_cnt_ = 0;
            if (!raw_charging && new_ready) {
                level_before_charge_ = report_level;
                if (report_level <= 20) {
                    if (low_bat_hold_ticks_ < 3600) {
                        low_bat_hold_ticks_++;
                    }
                } else if (report_level > 25) {
                    low_bat_hold_ticks_ = 0;
                }
            }
        }

        // 2) 永久移除 <10% 主动休眠（low_battery_sleep），彻底放空交给电池保护板自然断电

        if (trigger_plugged_in) {
            ESP_LOGI(TAG, "Low-battery plugged-in detected (level=%d%%), reporting to server", report_level);
            app.ReportBatteryEvent("plugged_in", report_level, true);
        }
    }

    void InitializeBatteryMonitor() {
        // 配置 TP4054 CHGR 引脚（开漏低电平有效，开启内部上拉）
        gpio_config_t chgr_cfg = {};
        chgr_cfg.pin_bit_mask = (1ULL << BATTERY_CHGR_GPIO);
        chgr_cfg.mode = GPIO_MODE_INPUT;
        chgr_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
        chgr_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        chgr_cfg.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&chgr_cfg);

        adc_unit_t unit = ADC_UNIT_2;
        adc_channel_t chan = ADC_CHANNEL_0;
        if (adc_oneshot_io_to_channel(BATTERY_ADC_GPIO, &unit, &chan) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to map BATTERY_ADC_GPIO to ADC channel");
            return;
        }
        battery_adc_unit_ = unit;
        battery_adc_channel_ = chan;

        adc_oneshot_unit_init_cfg_t unit_cfg = {};
        unit_cfg.unit_id = battery_adc_unit_;
        if (adc_oneshot_new_unit(&unit_cfg, &battery_adc_handle_) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to init battery ADC unit (unit=%d)", static_cast<int>(battery_adc_unit_));
            return;
        }

        adc_oneshot_chan_cfg_t chan_cfg = {};
        chan_cfg.atten = ADC_ATTEN_DB_12;
        chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
        adc_oneshot_config_channel(battery_adc_handle_, battery_adc_channel_, &chan_cfg);

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t cali_cfg = {};
        cali_cfg.unit_id = battery_adc_unit_;
        cali_cfg.chan = battery_adc_channel_;
        cali_cfg.atten = ADC_ATTEN_DB_12;
        cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
        if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &battery_cali_handle_) != ESP_OK) {
            battery_cali_handle_ = nullptr;
        }
#endif

        // 开机初始采样 4 次建立基线（在 Wi-Fi 启动前完成，快速就绪）
        for (int i = 0; i < 4; ++i) {
            SampleBatteryOnce(true);
        }
        if (battery_cali_handle_) {
            static constexpr int kTestRaws[] = {2000, 2500, 3000, 3400, 3700, 4000, 4085, 4095};
            int mvs[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
            for (int i = 0; i < 8; ++i) {
                if (adc_cali_raw_to_voltage(battery_cali_handle_, kTestRaws[i], &mvs[i]) != ESP_OK) {
                    mvs[i] = -1;
                }
            }
            ESP_LOGI(TAG, "[BAT_DIAG][CALI_MAP] 2000=%d 2500=%d 3000=%d 3400=%d 3700=%d 4000=%d 4085=%d 4095=%d (mV)",
                     mvs[0], mvs[1], mvs[2], mvs[3], mvs[4], mvs[5], mvs[6], mvs[7]);
        }
        ESP_LOGI(TAG, "Battery monitor initialized: unit=%d chan=%d level=%d%% ready=%d charging=%d",
                 static_cast<int>(battery_adc_unit_), static_cast<int>(battery_adc_channel_),
                 battery_level_, battery_ready_ ? 1 : 0, battery_charging_ ? 1 : 0);

        esp_timer_create_args_t timer_args = {};
        timer_args.callback = [](void* arg) {
            static_cast<CompactWifiBoard*>(arg)->SampleBatteryOnce(false);
        };
        timer_args.arg = this;
        timer_args.name = "battery_mon";
        if (esp_timer_create(&timer_args, &battery_timer_) == ESP_OK) {
            esp_timer_start_periodic(battery_timer_, 1000000);  // 1s 周期
        }
    }

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        // SSD1306 config
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };

        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        ESP_LOGI(TAG, "Install SSD1306 driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

#ifdef SH1106
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif
        ESP_LOGI(TAG, "SSD1306 driver installed");

        // Reset the display
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize display");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));

        // Set the display to on
        ESP_LOGI(TAG, "Turning display on");
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        touch_button_.OnPressDown([this]() {
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            Application::GetInstance().StopListening();
        });

        volume_up_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() + 10;
            if (volume > 100) {
                volume = 100;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_up_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(100);
            GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME);
        });

        volume_down_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() - 10;
            if (volume < 0) {
                volume = 0;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_down_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });
    }

    // 物联网初始化，逐步迁移到 MCP 协议
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
    }

public:
    CompactWifiBoard() :
        boot_button_(BOOT_BUTTON_GPIO),
        touch_button_(TOUCH_BUTTON_GPIO),
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeTools();
        InitializeBatteryMonitor();
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        std::lock_guard<std::mutex> lock(battery_mutex_);
        if (!battery_ready_) {
            return false;
        }
        level = battery_level_;
        charging = battery_charging_;
        discharging = !battery_charging_;
        return true;
    }

    virtual void EnterDeepSleep() override {
        ESP_LOGW(TAG, "Entering Deep Sleep due to critical low battery...");
        if (battery_timer_) {
            esp_timer_stop(battery_timer_);
        }
        if (auto codec = GetAudioCodec()) {
            codec->EnableOutput(false);
            codec->EnableInput(false);
        }
        if (panel_) {
            esp_lcd_panel_disp_on_off(panel_, false);
        }
        esp_wifi_stop();
        // 支持按 BOOT 键唤醒，或插电重启
        esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_deep_sleep_start();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(CompactWifiBoard);
