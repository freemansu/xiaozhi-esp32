#include "imu_chart.h"

#include <math.h>
#include <stdio.h>
#include <driver/spi_common.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lvgl_port.h>
#include <lvgl.h>

#include "config.h"
#include "i2c_device.h"

namespace imu_sync {

namespace {
constexpr int kPointCount = 160;
constexpr int kRefreshMs = 100;
constexpr int kGScale = 1000;  // chart values are mg
constexpr int kMicDbMin = -70;
constexpr int kMicDbMax = 0;

class Xl9555 : public I2cDevice {
public:
    Xl9555(i2c_master_bus_handle_t bus, uint8_t addr) : I2cDevice(bus, addr) {
        WriteReg(0x06, 0x03);
        WriteReg(0x07, 0xF0);
    }

    void SetOutputState(uint8_t bit, uint8_t level) {
        uint8_t reg = bit < 8 ? 0x02 : 0x03;
        uint8_t index = bit < 8 ? bit : bit - 8;
        uint8_t data = ReadReg(reg);
        data = (data & ~(1 << index)) | (level << index);
        WriteReg(reg, data);
    }
};

struct ChartContext {
    ImuCapture* imu = nullptr;
    AudioRecorder* recorder = nullptr;
    lv_obj_t* chart = nullptr;
    lv_chart_series_t* x = nullptr;
    lv_chart_series_t* y = nullptr;
    lv_chart_series_t* z = nullptr;
    lv_obj_t* value_label = nullptr;
    lv_obj_t* mic_chart = nullptr;
    lv_chart_series_t* mic_wave = nullptr;
    lv_obj_t* mic_bar = nullptr;
    lv_obj_t* mic_label = nullptr;
    lv_obj_t* clip_label = nullptr;
    uint16_t last_seq = 0;
    bool have_seq = false;
};

static ChartContext* g_ctx = nullptr;
static Xl9555* g_io = nullptr;

int32_t CountToMg(int16_t count) {
    return static_cast<int32_t>(count) * kGScale / 4096;
}

void FormatG(int16_t count, char* out, size_t out_size) {
    int32_t mg = CountToMg(count);
    const bool neg = mg < 0;
    if (neg) {
        mg = -mg;
    }
    snprintf(out, out_size, "%s%d.%03u",
             neg ? "-" : "",
             static_cast<int>(mg / 1000),
             static_cast<unsigned>(mg % 1000));
}

int32_t RmsToDbfs(uint32_t rms) {
    if (rms == 0) {
        return kMicDbMin;
    }
    int32_t db = static_cast<int32_t>(20.0 * log10(static_cast<double>(rms) / 32768.0));
    if (db < kMicDbMin) {
        return kMicDbMin;
    }
    if (db > kMicDbMax) {
        return kMicDbMax;
    }
    return db;
}

int DbToPercent(int32_t db) {
    if (db <= kMicDbMin) {
        return 0;
    }
    if (db >= kMicDbMax) {
        return 100;
    }
    return static_cast<int>((db - kMicDbMin) * 100 / (kMicDbMax - kMicDbMin));
}

int16_t AmpToChartValue(int16_t amp) {
    return static_cast<int16_t>(static_cast<int32_t>(amp) * 100 / 32767);
}

void ChartTimerCb(lv_timer_t* timer) {
    auto* ctx = static_cast<ChartContext*>(lv_timer_get_user_data(timer));
    ImuCapture::Frame f{};
    if (!ctx || !ctx->imu || !ctx->imu->Latest(&f)) {
        return;
    }
    if (ctx->have_seq && f.seq == ctx->last_seq) {
        return;
    }
    ctx->last_seq = f.seq;
    ctx->have_seq = true;

    lv_chart_set_next_value(ctx->chart, ctx->x, CountToMg(f.ax));
    lv_chart_set_next_value(ctx->chart, ctx->y, CountToMg(f.ay));
    lv_chart_set_next_value(ctx->chart, ctx->z, CountToMg(f.az));

    char x[12], y[12], z[12], text[72];
    FormatG(f.ax, x, sizeof(x));
    FormatG(f.ay, y, sizeof(y));
    FormatG(f.az, z, sizeof(z));
    snprintf(text, sizeof(text), "X %sg   Y %sg   Z %sg", x, y, z);
    lv_label_set_text(ctx->value_label, text);

    if (!ctx->recorder || !ctx->recorder->IsRunning()) {
        // Recorder failed to start (most commonly SD mount failure). Surface
        // the reason on the LCD so the missing mic data isn't ambiguous.
        if (ctx->mic_label) {
            lv_label_set_text(ctx->mic_label, "MIC offline");
        }
        if (ctx->clip_label) {
            char buf[80];
            snprintf(buf, sizeof(buf), "REC fail: %s",
                     ctx->recorder ? ctx->recorder->LastError() : "no recorder");
            lv_label_set_text(ctx->clip_label, buf);
            lv_obj_set_style_text_color(ctx->clip_label, lv_color_hex(0xF05A5A), 0);
        }
        return;
    }

    if (ctx->mic_chart && ctx->mic_wave) {
        AudioRecorder::DisplaySnapshot s{};
        if (!ctx->recorder->GetDisplaySnapshot(&s)) {
            return;
        }
        lv_chart_set_all_value(ctx->mic_chart, ctx->mic_wave, 0);
        for (int idx = 0; idx < AudioRecorder::kDisplayPointCount; ++idx) {
            lv_chart_set_next_value(ctx->mic_chart, ctx->mic_wave,
                                    AmpToChartValue(s.waveform[idx]));
        }

        const int32_t db = RmsToDbfs(s.rms);
        lv_bar_set_value(ctx->mic_bar, DbToPercent(db), LV_ANIM_OFF);

        char mic_text[80];
        snprintf(mic_text, sizeof(mic_text), "MIC %ld dBFS  RMS %lu  Peak %lu",
                 static_cast<long>(db),
                 static_cast<unsigned long>(s.rms),
                 static_cast<unsigned long>(s.peak));
        lv_label_set_text(ctx->mic_label, mic_text);

        char clip_text[64];
        snprintf(clip_text, sizeof(clip_text),
                 "REC %s %lus  Clip %lu  Drop %lu",
                 s.recording ? "rec" : "idle",
                 static_cast<unsigned long>(s.seconds),
                 static_cast<unsigned long>(s.clipped),
                 static_cast<unsigned long>(s.dropped));
        lv_label_set_text(ctx->clip_label, clip_text);
        lv_obj_set_style_text_color(
            ctx->clip_label,
            s.clipped ? lv_color_hex(0xF05A5A)
                      : (s.recording ? lv_color_hex(0x47B86B) : lv_color_hex(0xE6C04C)),
            0);
    }
}

void CreateChartUi(ChartContext* ctx) {
    lv_obj_t* screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x111418), 0);

    // Layout budget (DISPLAY_HEIGHT = 240):
    //   y=  4..18    header row (title left, legend right)
    //   y= 22..94    IMU chart                   height 72
    //   y= 98..112   IMU value text
    //   y=116..130   MIC text (own row)
    //   y=134..148   REC status text (own row, prevents overlap)
    //   y=152..160   MIC level bar               height  8
    //   y=164..236   MIC waveform chart          height 72   (1:1 with IMU)

    lv_obj_t* title = lv_label_create(screen);
    lv_label_set_text(title, "IMU XYZ + MIC");
    lv_obj_set_style_text_color(title, lv_color_hex(0xE8EDF2), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 10, 4);

    lv_obj_t* legend = lv_label_create(screen);
    lv_label_set_text(legend, "X red  Y green  Z blue");
    lv_obj_set_style_text_color(legend, lv_color_hex(0xB8C1CC), 0);
    lv_obj_align(legend, LV_ALIGN_TOP_RIGHT, -10, 4);

    ctx->chart = lv_chart_create(screen);
    lv_obj_set_size(ctx->chart, DISPLAY_WIDTH - 20, 72);
    lv_obj_align(ctx->chart, LV_ALIGN_TOP_MID, 0, 22);
    lv_obj_set_style_bg_color(ctx->chart, lv_color_hex(0x151A20), 0);
    lv_obj_set_style_border_color(ctx->chart, lv_color_hex(0x3A424C), 0);
    lv_obj_set_style_line_color(ctx->chart, lv_color_hex(0x34404A), LV_PART_MAIN);
    lv_chart_set_type(ctx->chart, LV_CHART_TYPE_LINE);
    lv_chart_set_update_mode(ctx->chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_point_count(ctx->chart, kPointCount);
    lv_chart_set_axis_range(ctx->chart, LV_CHART_AXIS_PRIMARY_Y, -2000, 2000);
    lv_chart_set_div_line_count(ctx->chart, 5, 8);

    ctx->x = lv_chart_add_series(ctx->chart, lv_color_hex(0xE04444), LV_CHART_AXIS_PRIMARY_Y);
    ctx->y = lv_chart_add_series(ctx->chart, lv_color_hex(0x48B86A), LV_CHART_AXIS_PRIMARY_Y);
    ctx->z = lv_chart_add_series(ctx->chart, lv_color_hex(0x3E82F7), LV_CHART_AXIS_PRIMARY_Y);
    for (int i = 0; i < kPointCount; ++i) {
        lv_chart_set_next_value(ctx->chart, ctx->x, 0);
        lv_chart_set_next_value(ctx->chart, ctx->y, 0);
        lv_chart_set_next_value(ctx->chart, ctx->z, 0);
    }

    ctx->value_label = lv_label_create(screen);
    lv_obj_set_style_text_color(ctx->value_label, lv_color_hex(0xE8EDF2), 0);
    lv_obj_align(ctx->value_label, LV_ALIGN_TOP_MID, 0, 98);
    lv_label_set_text(ctx->value_label, "X 0.000g   Y 0.000g   Z 0.000g");

    ctx->mic_label = lv_label_create(screen);
    lv_obj_set_style_text_color(ctx->mic_label, lv_color_hex(0xE8EDF2), 0);
    lv_obj_align(ctx->mic_label, LV_ALIGN_TOP_LEFT, 10, 116);
    lv_label_set_text(ctx->mic_label, "MIC -- dBFS  RMS 0  Peak 0");

    ctx->clip_label = lv_label_create(screen);
    lv_obj_set_style_text_color(ctx->clip_label, lv_color_hex(0xB8C1CC), 0);
    lv_obj_align(ctx->clip_label, LV_ALIGN_TOP_LEFT, 10, 134);
    lv_label_set_text(ctx->clip_label, "REC --");

    ctx->mic_bar = lv_bar_create(screen);
    lv_obj_set_size(ctx->mic_bar, DISPLAY_WIDTH - 20, 8);
    lv_obj_align(ctx->mic_bar, LV_ALIGN_TOP_MID, 0, 152);
    lv_bar_set_range(ctx->mic_bar, 0, 100);
    lv_bar_set_value(ctx->mic_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(ctx->mic_bar, lv_color_hex(0x29313A), LV_PART_MAIN);
    lv_obj_set_style_bg_color(ctx->mic_bar, lv_color_hex(0x47B86B), LV_PART_INDICATOR);

    ctx->mic_chart = lv_chart_create(screen);
    lv_obj_set_size(ctx->mic_chart, DISPLAY_WIDTH - 20, 72);
    lv_obj_align(ctx->mic_chart, LV_ALIGN_TOP_MID, 0, 164);
    lv_obj_set_style_bg_color(ctx->mic_chart, lv_color_hex(0x151A20), 0);
    lv_obj_set_style_border_color(ctx->mic_chart, lv_color_hex(0x3A424C), 0);
    lv_obj_set_style_line_color(ctx->mic_chart, lv_color_hex(0x34404A), LV_PART_MAIN);
    lv_chart_set_type(ctx->mic_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_update_mode(ctx->mic_chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_point_count(ctx->mic_chart, AudioRecorder::kDisplayPointCount);
    lv_chart_set_axis_range(ctx->mic_chart, LV_CHART_AXIS_PRIMARY_Y, 0, 100);
    lv_chart_set_div_line_count(ctx->mic_chart, 3, 8);
    ctx->mic_wave = lv_chart_add_series(ctx->mic_chart, lv_color_hex(0xE6C04C),
                                        LV_CHART_AXIS_PRIMARY_Y);
    for (int i = 0; i < AudioRecorder::kDisplayPointCount; ++i) {
        lv_chart_set_next_value(ctx->mic_chart, ctx->mic_wave, 0);
    }

    lv_timer_create(ChartTimerCb, kRefreshMs, ctx);
}

bool InitDisplay(i2c_master_bus_handle_t i2c_bus) {
    g_io = new Xl9555(i2c_bus, XL9555_I2C_ADDR);

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = LCD_MOSI_PIN;
    buscfg.miso_io_num = LCD_MISO_PIN;
    buscfg.sclk_io_num = LCD_SCLK_PIN;
    buscfg.quadwp_io_num = GPIO_NUM_NC;
    buscfg.quadhd_io_num = GPIO_NUM_NC;
    buscfg.max_transfer_sz = DISPLAY_WIDTH * 20 * sizeof(uint16_t);
    if (spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    esp_lcd_panel_io_handle_t panel_io = nullptr;
    esp_lcd_panel_io_spi_config_t io_config = {};
    io_config.cs_gpio_num = LCD_CS_PIN;
    io_config.dc_gpio_num = LCD_DC_PIN;
    io_config.spi_mode = 0;
    io_config.pclk_hz = 20 * 1000 * 1000;
    io_config.trans_queue_depth = 7;
    io_config.lcd_cmd_bits = 8;
    io_config.lcd_param_bits = 8;
    if (esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &panel_io) != ESP_OK) {
        return false;
    }

    esp_lcd_panel_handle_t panel = nullptr;
    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = GPIO_NUM_NC;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_config.bits_per_pixel = 16;
    panel_config.data_endian = LCD_RGB_DATA_ENDIAN_BIG;
    if (esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel) != ESP_OK) {
        return false;
    }

    esp_lcd_panel_reset(panel);
    g_io->SetOutputState(8, 1);
    g_io->SetOutputState(2, 0);
    esp_lcd_panel_init(panel);
    esp_lcd_panel_invert_color(panel, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
    esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
    esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    esp_lcd_panel_disp_on_off(panel, true);

    lv_init();
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 1;
#if CONFIG_SOC_CPU_CORES_NUM > 1
    port_cfg.task_affinity = 1;
#endif
    if (lvgl_port_init(&port_cfg) != ESP_OK) {
        return false;
    }

    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle = panel_io,
        .panel_handle = panel,
        .control_handle = nullptr,
        .buffer_size = static_cast<uint32_t>(DISPLAY_WIDTH * 20),
        .double_buffer = false,
        .trans_size = 0,
        .hres = DISPLAY_WIDTH,
        .vres = DISPLAY_HEIGHT,
        .monochrome = false,
        .rotation = {
            .swap_xy = DISPLAY_SWAP_XY,
            .mirror_x = DISPLAY_MIRROR_X,
            .mirror_y = DISPLAY_MIRROR_Y,
        },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .buff_dma = 1,
            .buff_spiram = 0,
            .sw_rotate = 0,
            .swap_bytes = 1,
            .full_refresh = 0,
            .direct_mode = 0,
        },
    };
    lv_display_t* disp = lvgl_port_add_disp(&display_cfg);
    if (disp == nullptr) {
        return false;
    }
    lv_display_set_offset(disp, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y);
    return true;
}

}  // namespace

bool StartImuChart(i2c_master_bus_handle_t i2c_bus, ImuCapture* imu, AudioRecorder* recorder) {
    if (!imu || !InitDisplay(i2c_bus)) {
        return false;
    }
    g_ctx = new ChartContext();
    g_ctx->imu = imu;
    g_ctx->recorder = recorder;

    if (lvgl_port_lock(1000)) {
        CreateChartUi(g_ctx);
        lvgl_port_unlock();
        return true;
    }
    return false;
}

void SetImuChartRecorder(AudioRecorder* recorder) {
    if (g_ctx) {
        g_ctx->recorder = recorder;
    }
}

}  // namespace imu_sync
