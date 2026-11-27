#include "lcd.h"
#include <Arduino.h>
#include <lvgl.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include "boards/board.h"

static esp_lcd_panel_handle_t panel = nullptr;
static lv_disp_draw_buf_t drawBuf;
static lv_disp_drv_t dispDrv;

// Called from the SPI ISR when a DMA transfer is done: LVGL may reuse the buffer.
static bool IRAM_ATTR onTransferDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t*, void* ctx) {
    lv_disp_flush_ready((lv_disp_drv_t*)ctx);
    return false;
}

static void flush(lv_disp_drv_t*, const lv_area_t* area, lv_color_t* pixels) {
    esp_lcd_panel_draw_bitmap(panel, area->x1, area->y1, area->x2 + 1, area->y2 + 1, pixels);
}

void lcd_init() {
    // Backlight off until the first frame is drawn
    ledcAttach(PIN_LCD_BL, 4000, 8);
    ledcWrite(PIN_LCD_BL, 0);

    lv_init();

    const size_t bufPixels = LCD_WIDTH * LCD_BUF_LINES;

    spi_bus_config_t bus = {};
    bus.mosi_io_num = PIN_LCD_MOSI;
    bus.miso_io_num = -1;
    bus.sclk_io_num = PIN_LCD_CLK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = bufPixels * sizeof(lv_color_t);
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_io_spi_config_t ioCfg = {};
    ioCfg.cs_gpio_num = PIN_LCD_CS;
    ioCfg.dc_gpio_num = PIN_LCD_DC;
    ioCfg.spi_mode = 0;
    ioCfg.pclk_hz = LCD_SPI_HZ;
    ioCfg.trans_queue_depth = 10;
    ioCfg.on_color_trans_done = onTransferDone;
    ioCfg.user_ctx = &dispDrv;
    ioCfg.lcd_cmd_bits = 8;
    ioCfg.lcd_param_bits = 8;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &ioCfg, &io));

    esp_lcd_panel_dev_config_t panelCfg = {};
    panelCfg.reset_gpio_num = PIN_LCD_RST;
    panelCfg.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panelCfg.bits_per_pixel = 16;
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &panelCfg, &panel));

    esp_lcd_panel_reset(panel);
    esp_lcd_panel_init(panel);
    esp_lcd_panel_invert_color(panel, LCD_INVERT_COLORS);
    esp_lcd_panel_swap_xy(panel, LCD_SWAP_XY);
    esp_lcd_panel_mirror(panel, LCD_MIRROR_X, LCD_MIRROR_Y);
    esp_lcd_panel_set_gap(panel, LCD_GAP_X, LCD_GAP_Y);
    esp_lcd_panel_disp_on_off(panel, true);

    // Two DMA buffers: LVGL renders into one while the other is being sent
    lv_color_t* buf1 = (lv_color_t*)heap_caps_malloc(bufPixels * sizeof(lv_color_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    lv_color_t* buf2 = (lv_color_t*)heap_caps_malloc(bufPixels * sizeof(lv_color_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    assert(buf1 && buf2);
    lv_disp_draw_buf_init(&drawBuf, buf1, buf2, bufPixels);

    lv_disp_drv_init(&dispDrv);
    dispDrv.hor_res = LCD_WIDTH;
    dispDrv.ver_res = LCD_HEIGHT;
    dispDrv.flush_cb = flush;
    dispDrv.draw_buf = &drawBuf;
    lv_disp_drv_register(&dispDrv);
}

void lcd_backlight(uint8_t level) {
    ledcWrite(PIN_LCD_BL, level);
}

void lcd_sleep() {
    lcd_backlight(0);
    if(panel) {
        esp_lcd_panel_disp_on_off(panel, false);
        esp_lcd_panel_disp_sleep(panel, true);
    }
}
