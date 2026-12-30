// drv_hdmisync.c
// LSC / Eurodomest "HDMI Sync Box" 1st generation (BK7231N + ESP32 video coprocessor)
// Local OpenBeken driver — no Tuya cloud involved.
//
// The ESP32 of the box samples the HDMI picture and sends a 16x16 RGB thumbnail
// (768 bytes) to the BK7231N over SPI: mode 1, 1 MHz, CS delimits the frames (~10 fps).
// This driver receives those frames, maps them onto the WS2811 strip sections
// (default 7 / 14 / 7 = 28 sections: left bottom->top, top left->right,
// right top->bottom), applies gamma/smoothing, interpolates frames with a fade
// engine (60 ms default, ~66 strip refreshes per second) and bit-bangs the
// WS2811 data line from ITCM.  P0 = data (through the board's NOR gate, idle
// level HIGH on the pin = data line LOW), P8 = strip enable (LOW = on).
// Wire order per IC is B, R, G.  Bit timing defaults are calibrated for this
// box: n0h=4 n0l=11 n1h=11 n1l=4  (~1250 ns/bit).
//
// startDriver HDMISync [left] [top] [right]
// Commands: HDMISync_Bright <0..100>, HDMISync_Gamma <x100>, HDMISync_Smooth <0..7>,
//   HDMISync_ZoneSet <l> <t> <r>, HDMISync_Fade <ms>, HDMISync_BlackSum <n>,
//   HDMISync_Test r g b, HDMISync_TestOff, HDMISync_TestIdx <i>, HDMISync_Walk <ms>,
//   HDMISync_Timing <n0h n0l n1h n1l>, HDMISync_Calib, HDMISync_Status
// Web UI: GET /hdmisync (settings page) and GET /hdmisync/state (JSON).

#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../cmnds/cmd_public.h"
#include "../mqtt/new_mqtt.h"
#include "../logging/logging.h"
#include "drv_local.h"
#include "../httpserver/new_http.h"
#include "../hal/hal_pins.h"

#include "drv_hdmisync.h"

#if PLATFORM_BK7231N && PLATFORM_BEKEN_NEW

#include "rtos_pub.h"
#include "spi_pub.h"
#include "BkDriverUart.h"
#include "arm_arch.h"
#include <math.h>
#include <easyflash.h>

extern void InitEasyFlashIfNeeded(void);

#define HDMISYNC_CFG_KEY "HDMISYNC"
#define HDMISYNC_CFG_MAGIC 0x48535931u

typedef struct
{
    uint32_t magic;
    int32_t left;
    int32_t top;
    int32_t right;
    int32_t bright;
    int32_t gamma;
    int32_t smooth;
} hdmisync_cfg_t;

#define SYNC_GRID_W 16
#define SYNC_GRID_H 16
#define SYNC_FRAME_BYTES (SYNC_GRID_W * SYNC_GRID_H * 3)
#define SYNC_LEDS_MAX 40

// BK7231N UART2 registers (from SDK uart.h, UART2_BASE_ADDR = 0x0802200)
#define SYNC_UART2_FIFO_STATUS_REG (0x0802200 + 4 * 2)
#define SYNC_UART2_FIFO_PORT_REG (0x0802200 + 4 * 3)
#define SYNC_TX_FIFO_FULL (1 << 16)
#define SYNC_TX_FIFO_EMPTY (1 << 17)

#define SYNC_UART_BIT1 0x20 // WS2811 '1' (pin level; board NOR inverts the line)
#define SYNC_UART_BIT0 0x3E // WS2811 '0' (pin level; board NOR inverts the line)

static xTaskHandle g_sync_task = NULL;
static volatile uint32_t g_sync_inited = 0;
static volatile uint32_t g_strip_inited = 0;
static volatile uint32_t g_frames = 0;
static volatile uint32_t g_zero_frames = 0;
static volatile uint32_t g_last_len = 0;
static volatile uint32_t g_last_sum = 0;
static volatile uint32_t g_strip_sent = 0;
static volatile uint8_t g_last_frame[SYNC_FRAME_BYTES];
static volatile uint8_t g_strip_rgb[SYNC_LEDS_MAX * 3];
static uint8_t g_out_rgb[SYNC_LEDS_MAX * 3];
static uint8_t g_smooth_rgb[SYNC_LEDS_MAX * 3];

static int g_leds_left = 7;
static int g_leds_top = 14;
static int g_leds_right = 7;

static int g_bright = 100;     // 0..100
static int g_gamma_x100 = 200; // 200 = gamma 2.0
static int g_smooth = 0;       // 0 = off, 1..7 = temporal smoothing strength
static uint8_t g_lut[256];
static int g_test_rgb[3] = { -1, -1, -1 };
static int g_test_idx = -1;
static int g_walk_ms = 0;
static int g_walk_pos = 0;
static uint32_t g_walk_last = 0;
static int g_n0h = 4, g_n0l = 11, g_n1h = 11, g_n1l = 4; // calibrated: 1250 ns/bit on this box
static int g_cal_zero_ns = 0, g_cal_one_ns = 0, g_cal_iter_ps = 0;
static int g_fade_ms = 60;
static uint32_t g_black_sum = 512; // frames whose byte sum is below this are treated as black (no-signal / idle junk) // 0 = instant (legacy); >0 = fade time constant in ms (user-tuned)
static uint8_t g_target_rgb[SYNC_LEDS_MAX * 3];
static uint8_t g_cur_rgb[SYNC_LEDS_MAX * 3];
static volatile int g_target_leds = 0;
static xTaskHandle g_fade_task = NULL; // >=0: force this colour on all leds (bring-up test)

static uint8_t g_rx_buf[SYNC_FRAME_BYTES] __attribute__((aligned(16)));

static void HDMISync_SaveConfig(void)
{
    hdmisync_cfg_t c;
    c.magic = HDMISYNC_CFG_MAGIC;
    c.left = g_leds_left;
    c.top = g_leds_top;
    c.right = g_leds_right;
    c.bright = g_bright;
    c.gamma = g_gamma_x100;
    c.smooth = g_smooth;
    InitEasyFlashIfNeeded();
    ef_set_env_blob(HDMISYNC_CFG_KEY, &c, sizeof(c));
    ef_save_env();
}

static bool HDMISync_LoadConfig(void)
{
    hdmisync_cfg_t c;
    size_t rd;

    memset(&c, 0, sizeof(c));
    InitEasyFlashIfNeeded();
    rd = ef_get_env_blob(HDMISYNC_CFG_KEY, &c, sizeof(c), NULL);
    if (rd != sizeof(c) || c.magic != HDMISYNC_CFG_MAGIC)
        return false;
    if (c.left < 0 || c.top < 0 || c.right < 0 || (c.left + c.top + c.right) <= 0 ||
        (c.left + c.top + c.right) > SYNC_LEDS_MAX)
        return false;
    if (c.bright < 0 || c.bright > 100 || c.gamma < 10 || c.gamma > 500 || c.smooth < 0 || c.smooth > 7)
        return false;

    g_leds_left = c.left;
    g_leds_top = c.top;
    g_leds_right = c.right;
    g_bright = c.bright;
    g_gamma_x100 = c.gamma;
    g_smooth = c.smooth;
    return true;
}

static void HDMISync_RebuildLut(void)
{
    float gamma = (float)g_gamma_x100 / 100.0f;
    float gain = (float)g_bright / 100.0f;
    int i;

    if (gamma < 0.1f)
        gamma = 0.1f;
    if (gain < 0.0f)
        gain = 0.0f;
    if (gain > 1.0f)
        gain = 1.0f;

    for (i = 0; i < 256; i++)
    {
        float v = (float)i / 255.0f;
        v = powf(v, gamma) * gain;
        if (v < 0.0f)
            v = 0.0f;
        if (v > 1.0f)
            v = 1.0f;
        g_lut[i] = (uint8_t)(v * 255.0f + 0.5f);
    }
}

// Map the 16x16 picture thumbnail to the strip sections.
static void HDMISync_MapFrame(const uint8_t *frame, uint8_t *out, int leds)
{
    int i;
    int idx = 0;
    int col;
    int row;
    const uint8_t *p;

    // Left edge: bottom -> top, column 0
    for (i = 0; i < g_leds_left && idx < leds; i++)
    {
        row = SYNC_GRID_H - 1 - (i * SYNC_GRID_H) / g_leds_left;
        p = &frame[(row * SYNC_GRID_W + 0) * 3];
        out[idx * 3 + 0] = p[0];
        out[idx * 3 + 1] = p[1];
        out[idx * 3 + 2] = p[2];
        idx++;
    }
    // Top edge: left -> right, row 0
    for (i = 0; i < g_leds_top && idx < leds; i++)
    {
        col = (i * SYNC_GRID_W) / g_leds_top;
        p = &frame[(0 * SYNC_GRID_W + col) * 3];
        out[idx * 3 + 0] = p[0];
        out[idx * 3 + 1] = p[1];
        out[idx * 3 + 2] = p[2];
        idx++;
    }
    // Right edge: top -> bottom, column 15
    for (i = 0; i < g_leds_right && idx < leds; i++)
    {
        row = (i * SYNC_GRID_H) / g_leds_right;
        p = &frame[(row * SYNC_GRID_W + (SYNC_GRID_W - 1)) * 3];
        out[idx * 3 + 0] = p[0];
        out[idx * 3 + 1] = p[1];
        out[idx * 3 + 2] = p[2];
        idx++;
    }
}

static void HDMISync_ProcessColors(const uint8_t *in, uint8_t *out, int leds)
{
    int i;
    int n = leds * 3;

    for (i = 0; i < n; i++)
    {
        int v = in[i];
        if (g_smooth > 0)
        {
            v = (v + g_smooth_rgb[i] * g_smooth) / (g_smooth + 1);
            g_smooth_rgb[i] = (uint8_t)v;
        }
        out[i] = g_lut[v];
    }
}

#define HDMISYNC_GPIO_CFG_BASE 0x00802800
#define HDMISYNC_GPIO_OUT_BIT (1u << 1)

static volatile uint32_t *g_strip_reg = 0;
static uint32_t g_strip_hi = 0, g_strip_lo = 0;
static uint8_t g_tx_buf[SYNC_LEDS_MAX * 3];

typedef struct hdmisync_job_s {
    volatile uint32_t *reg;
    uint32_t pulse; // pin level that puts a HIGH pulse on the (inverted) LED data line
    uint32_t idle;  // pin level while idle => data line LOW (reset/latch)
    const uint8_t *buf;
    int bytes;
    int n0h, n0l, n1h, n1l;
} hdmisync_job_t;

static inline __attribute__((always_inline)) void HDMISync_DelayIter(int n)
{
    if (n <= 0)
        return;
    __asm__ volatile(
        ".syntax unified\n"
        "1:\n"
        "subs %0, %0, #1\n"
        "bne 1b\n"
        ".syntax divided\n"
        : "+l"(n)
        :
        : "cc");
}

// Time critical part: lives in ITCM (linker script) so instruction fetch time is
// constant and the pulse widths stay exact. Must not call any other function.
static void __attribute__((noinline, section(".text.HDMISync_SendRam"))) HDMISync_SendRam(const hdmisync_job_t *job)
{
    int i;
    int mask;
    uint8_t b;
    int n0h = job->n0h, n0l = job->n0l, n1h = job->n1h, n1l = job->n1l;
    volatile uint32_t *reg = job->reg;
    uint32_t pulse = job->pulse;
    uint32_t idle = job->idle;
    const uint8_t *buf = job->buf;
    int bytes = job->bytes;

    for (i = 0; i < bytes; i++)
    {
        b = buf[i];
        for (mask = 0x80; mask != 0; mask >>= 1)
        {
            if (b & mask)
            {
                *reg = pulse;
                HDMISync_DelayIter(n1h);
                *reg = idle;
                HDMISync_DelayIter(n1l);
            }
            else
            {
                *reg = pulse;
                HDMISync_DelayIter(n0h);
                *reg = idle;
                HDMISync_DelayIter(n0l);
            }
        }
    }
}

// called through a pointer so the compiler uses a register call (ITCM is far from flash)
static void (*volatile g_hdmisync_sendRam)(const hdmisync_job_t *job) = HDMISync_SendRam;

static void HDMISync_StripSend(const uint8_t *rgb, int leds)
{
    static const uint8_t wire_order[3] = { 2, 0, 1 }; // B, R, G on the wire
    hdmisync_job_t job;
    int i, k;

    if (g_strip_reg == 0 || leds <= 0)
        return;

    for (i = 0; i < leds; i++)
    {
        for (k = 0; k < 3; k++)
        {
            g_tx_buf[i * 3 + k] = rgb[i * 3 + wire_order[k]];
        }
    }

    job.reg = g_strip_reg;
    job.pulse = g_strip_lo; // pin LOW => data line HIGH
    job.idle = g_strip_hi;  // pin HIGH => data line LOW (reset)
    job.buf = g_tx_buf;
    job.bytes = leds * 3;
    job.n0h = g_n0h;
    job.n0l = g_n0l;
    job.n1h = g_n1h;
    job.n1l = g_n1l;

    GLOBAL_INT_DECLARATION();
    GLOBAL_INT_DISABLE();
    g_hdmisync_sendRam(&job);
    GLOBAL_INT_RESTORE();
}

static int HDMISync_StripInit(void)
{
    uint32_t cur;

    // P0 = strip data, fast GPIO bit-bang. The board has a NOR gate fed by P0/P8
    // whose output is the WS2811 data line (inverted): idle pin HIGH => data LOW.
    HAL_PIN_Setup_Output(0);
    g_strip_reg = (volatile uint32_t *)(HDMISYNC_GPIO_CFG_BASE + 0 * 4);
    cur = *g_strip_reg;
    g_strip_hi = cur | HDMISYNC_GPIO_OUT_BIT;
    g_strip_lo = cur & ~HDMISYNC_GPIO_OUT_BIT;
    *g_strip_reg = g_strip_hi;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: strip bitbang reg=%08x hi=%08x lo=%08x", (unsigned int)*g_strip_reg, (unsigned int)g_strip_hi, (unsigned int)g_strip_lo);

    // P8 = strip power enable, LOW = strip on
    HAL_PIN_Setup_Output(8);
    HAL_PIN_SetOutputValue(8, 0);

    return 0;
}

static void HDMISync_PublishTarget(const uint8_t *rgb, int leds)
{
    GLOBAL_INT_DECLARATION();
    GLOBAL_INT_DISABLE();
    memcpy(g_target_rgb, rgb, leds * 3);
    g_target_leds = leds;
    GLOBAL_INT_RESTORE();

    if (g_fade_ms <= 0 && g_strip_inited)
    {
        memcpy(g_cur_rgb, rgb, leds * 3);
        HDMISync_StripSend(g_cur_rgb, leds);
        g_strip_sent++;
    }
}

static void HDMISync_SPI_Task(void *param)
{
    struct spi_message msg;
    int ret;
    int i;
    uint32_t sum;
    int leds;

    extern void spi_4_line_gpio_configuration(void);
    // The slave DMA init path (spi_ctrl) does not configure the SPI pin mux: do it here
    // (GPIO14..17 = GFUNC_MODE_SPI + CS pull-up), like the master path does.
    spi_4_line_gpio_configuration();

    ret = bk_spi_slave_dma_init(1000000, SPI_MODE_1);
    g_sync_inited = (ret == 0) ? 1 : 0;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: spi slave dma init -> %i", ret);
    if (ret != 0)
        return;

    if (HDMISync_StripInit() == 0)
        g_strip_inited = 1;

    HDMISync_RebuildLut();

    while (1)
    {
        memset(g_rx_buf, 0, sizeof(g_rx_buf));
        msg.send_buf = NULL;
        msg.send_len = 0;
        msg.recv_buf = g_rx_buf;
        msg.recv_len = sizeof(g_rx_buf);
        ret = bk_spi_slave_dma_xfer(&msg);
        g_last_len = ret;
        if (ret <= 0)
            continue;

        sum = 0;
        for (i = 0; i < ret && i < SYNC_FRAME_BYTES; i++)
            sum += g_rx_buf[i];
        g_last_sum = sum;

        leds = g_leds_left + g_leds_top + g_leds_right;
        if (leds > SYNC_LEDS_MAX)
            leds = SYNC_LEDS_MAX;
        if (g_test_rgb[0] >= 0)
        {
            continue; // test/walk rendering done in fade task
        }
        if (sum <= g_black_sum)
        {
            g_zero_frames++;
            memset(g_out_rgb, 0, leds * 3);
            HDMISync_PublishTarget(g_out_rgb, leds);
            continue;
        }

        memcpy((void *)g_last_frame, g_rx_buf, ret < SYNC_FRAME_BYTES ? ret : SYNC_FRAME_BYTES);
        g_frames++;

        leds = g_leds_left + g_leds_top + g_leds_right;
        if (leds > SYNC_LEDS_MAX)
            leds = SYNC_LEDS_MAX;
        HDMISync_MapFrame(g_rx_buf, (uint8_t *)g_strip_rgb, leds);
        HDMISync_ProcessColors((const uint8_t *)g_strip_rgb, g_out_rgb, leds);
        HDMISync_PublishTarget(g_out_rgb, leds);
    }
}

static void HDMISync_Fade_Task(void *param)
{
    uint8_t target[SYNC_LEDS_MAX * 3];
    uint8_t tbuf[SYNC_LEDS_MAX * 3];
    int leds, i;

    while (1)
    {
        rtos_delay_milliseconds(15);
        if (!g_strip_inited)
            continue;

        if (g_test_rgb[0] >= 0)
        {
            leds = g_leds_left + g_leds_top + g_leds_right;
            if (leds > SYNC_LEDS_MAX)
                leds = SYNC_LEDS_MAX;
            if (g_walk_ms > 0)
            {
                uint32_t now = (uint32_t)rtos_get_time();
                if ((uint32_t)(now - g_walk_last) >= (uint32_t)g_walk_ms)
                {
                    g_walk_last = now;
                    g_walk_pos++;
                    if (g_walk_pos >= leds)
                        g_walk_pos = 0;
                    g_test_idx = g_walk_pos;
                }
            }
            for (i = 0; i < leds; i++)
            {
                int on = (g_test_idx < 0 || i == g_test_idx) ? 1 : 0;
                tbuf[i * 3 + 0] = on ? (uint8_t)g_test_rgb[0] : 0;
                tbuf[i * 3 + 1] = on ? (uint8_t)g_test_rgb[1] : 0;
                tbuf[i * 3 + 2] = on ? (uint8_t)g_test_rgb[2] : 0;
            }
            HDMISync_PublishTarget(tbuf, leds);
        }

        if (g_fade_ms <= 0)
            continue;

        GLOBAL_INT_DECLARATION();
        GLOBAL_INT_DISABLE();
        leds = g_target_leds;
        if (leds > SYNC_LEDS_MAX)
            leds = SYNC_LEDS_MAX;
        if (leds > 0)
            memcpy(target, (const void *)g_target_rgb, leds * 3);
        GLOBAL_INT_RESTORE();

        if (leds <= 0)
            continue;

        {
            int changed = 0;
            int n = leds * 3;
            for (i = 0; i < n; i++)
            {
                int c = g_cur_rgb[i];
                int t = target[i];
                int d = t - c;
                if (d != 0)
                {
                    int step = (d * 15) / g_fade_ms;
                    if (step == 0)
                        step = (d > 0) ? 1 : -1;
                    c += step;
                    if ((d > 0 && c > t) || (d < 0 && c < t))
                        c = t;
                    g_cur_rgb[i] = (uint8_t)c;
                    changed = 1;
                }
            }
            if (changed)
            {
                HDMISync_StripSend(g_cur_rgb, leds);
                g_strip_sent++;
            }
        }
    }
}

// ---------- commands ----------

static commandResult_t HDMISync_CmdBright(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 0)
        v = 0;
    if (v > 100)
        v = 100;
    g_bright = v;
    HDMISync_RebuildLut();
    HDMISync_SaveConfig();
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: bright %i", g_bright);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdGamma(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 10)
        v = 10;
    if (v > 500)
        v = 500;
    g_gamma_x100 = v;
    HDMISync_RebuildLut();
    HDMISync_SaveConfig();
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: gamma x100 %i", g_gamma_x100);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdSmooth(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 0)
        v = 0;
    if (v > 7)
        v = 7;
    g_smooth = v;
    memset(g_smooth_rgb, 0, sizeof(g_smooth_rgb));
    HDMISync_SaveConfig();
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: smooth %i", g_smooth);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdZoneSet(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() < 3)
        return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    int l = Tokenizer_GetArgInteger(0);
    int t = Tokenizer_GetArgInteger(1);
    int r = Tokenizer_GetArgInteger(2);
    if (l < 0 || t < 0 || r < 0 || (l + t + r) > SYNC_LEDS_MAX || (l + t + r) == 0)
        return CMD_RES_BAD_ARGUMENT;
    g_leds_left = l;
    g_leds_top = t;
    g_leds_right = r;
    memset(g_smooth_rgb, 0, sizeof(g_smooth_rgb));
    HDMISync_SaveConfig();
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: zones %i/%i/%i", g_leds_left, g_leds_top, g_leds_right);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdStatus(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: spi %i uart %i frames %i zero %i strip %i lastlen %i sum %i (zones %i/%i/%i bright %i gamma %i smooth %i)",
                (int)g_sync_inited, (int)g_strip_inited, (int)g_frames, (int)g_zero_frames, (int)g_strip_sent,
                (int)g_last_len, (int)g_last_sum, g_leds_left, g_leds_top, g_leds_right, g_bright, g_gamma_x100, g_smooth);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdTest(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int r = 0, g = 0, b = 0;
    sscanf(args, "%d %d %d", &r, &g, &b);
    if (r < 0) r = 0;
    if (r > 255) r = 255;
    if (g < 0) g = 0;
    if (g > 255) g = 255;
    if (b < 0) b = 0;
    if (b > 255) b = 255;
    g_test_rgb[0] = r; g_test_rgb[1] = g; g_test_rgb[2] = b;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: test %i %i %i", r, g, b);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdBlackSum(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 0) v = 0;
    if (v > 100000) v = 100000;
    g_black_sum = (uint32_t)v;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: black_sum %i", (int)g_black_sum);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdFade(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 0) v = 0;
    if (v > 2000) v = 2000;
    g_fade_ms = v;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: fade %i ms", g_fade_ms);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdTestOff(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    g_test_rgb[0] = -1;
    g_test_idx = -1;
    g_walk_ms = 0;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: test off");
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdTestIdx(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (g_test_rgb[0] < 0)
    {
        g_test_rgb[0] = 255; g_test_rgb[1] = 255; g_test_rgb[2] = 255;
    }
    g_walk_ms = 0;
    g_test_idx = v;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: test idx %i", v);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdWalk(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int v = atoi(args);
    if (v < 0) v = 0;
    if (v > 0 && v < 50) v = 50;
    if (v > 5000) v = 5000;
    if (v > 0 && g_test_rgb[0] < 0)
    {
        g_test_rgb[0] = 255; g_test_rgb[1] = 255; g_test_rgb[2] = 255;
    }
    g_walk_ms = v;
    g_walk_pos = 0;
    g_test_idx = (v > 0) ? 0 : -1;
    g_walk_last = (uint32_t)rtos_get_time();
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: walk %i ms", g_walk_ms);
    return CMD_RES_OK;
}

static unsigned long HDMISync_MeasureFill(uint8_t fill, int sends)
{
    hdmisync_job_t job;
    int i;
    unsigned long t0, t1;

    memset(g_tx_buf, fill, sizeof(g_tx_buf));
    job.reg = g_strip_reg;
    job.pulse = g_strip_lo;
    job.idle = g_strip_hi;
    job.buf = g_tx_buf;
    job.bytes = (int)sizeof(g_tx_buf);
    job.n0h = g_n0h;
    job.n0l = g_n0l;
    job.n1h = g_n1h;
    job.n1l = g_n1l;

    t0 = (unsigned long)rtos_get_time();
    for (i = 0; i < sends; i++)
    {
        GLOBAL_INT_DECLARATION();
        GLOBAL_INT_DISABLE();
        g_hdmisync_sendRam(&job);
        GLOBAL_INT_RESTORE();
    }
    t1 = (unsigned long)rtos_get_time();
    return t1 - t0;
}

static commandResult_t HDMISync_CmdTiming(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    int a = 0, b = 0, c = 0, d = 0;
    sscanf(args, "%d %d %d %d", &a, &b, &c, &d);
    if (a < 0) a = 0; if (a > 2000) a = 2000;
    if (b < 0) b = 0; if (b > 2000) b = 2000;
    if (c < 0) c = 0; if (c > 2000) c = 2000;
    if (d < 0) d = 0; if (d > 2000) d = 2000;
    g_n0h = a; g_n0l = b; g_n1h = c; g_n1l = d;
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: timing %i/%i/%i/%i", a, b, c, d);
    return CMD_RES_OK;
}

static commandResult_t HDMISync_CmdCalib(const void *context, const char *cmd, const char *args, int cmdFlags)
{
    unsigned long ms0, ms1, ms2;
    unsigned long bits;
    int sends = 40;
    int save;

    if (g_strip_reg == 0)
        return CMD_RES_ERROR;
    bits = (unsigned long)sends * (unsigned long)sizeof(g_tx_buf) * 8UL;

    ms0 = HDMISync_MeasureFill(0x00, sends);
    save = g_n0h;
    g_n0h = save + 50;
    ms1 = HDMISync_MeasureFill(0x00, sends);
    g_n0h = save;
    ms2 = HDMISync_MeasureFill(0xFF, sends);

    g_cal_zero_ns = (int)((ms0 * 1000000UL) / bits);
    g_cal_one_ns = (int)((ms2 * 1000000UL) / bits);
    g_cal_iter_ps = (int)(((unsigned long long)(ms1 - ms0) * 1000000000ULL) / ((unsigned long long)bits * 50ULL));
    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: calib zero %i ns, one %i ns, iter %i ps", g_cal_zero_ns, g_cal_one_ns, g_cal_iter_ps);
    return CMD_RES_OK;
}

static int HDMISync_HTTPState(http_request_t *request)
{
    http_setup(request, httpMimeTypeJson);
    hprintf255(request, "{\"bright\":%i,\"gamma\":%i,\"fade\":%i,\"blk\":%i,\"left\":%i,\"top\":%i,\"right\":%i,\"frames\":%i,\"zero\":%i,\"sent\":%i,\"test\":%i}",
               g_bright, g_gamma_x100, g_fade_ms, (int)g_black_sum,
               g_leds_left, g_leds_top, g_leds_right,
               (int)g_frames, (int)g_zero_frames, (int)g_strip_sent, (g_test_rgb[0] >= 0) ? 1 : 0);
    poststr(request, NULL);
    return 0;
}

static int HDMISync_HTTPConfig(http_request_t *request)
{
    http_setup(request, httpMimeTypeHTML);
    http_html_start(request, "HDMI Sync");
    poststr(request, "<style>#hcl td{padding:3px 6px}#hcl input[type=range]{width:220px;vertical-align:middle}"
                     "#hcl button{margin:2px;padding:5px 10px}#hcl div{margin:3px 0}</style>");
    poststr(request, "<div id=hcl><h2>HDMI Sync - reglages</h2>"
                     "<div id=hst style='font:12px monospace;color:#6c6'>...</div>"
                     "<div id=hctl></div>"
                     "<div>Test: <button onclick=\"hsend('HDMISync_Test 255 0 0')\">Rouge</button>"
                     "<button onclick=\"hsend('HDMISync_Test 0 255 0')\">Vert</button>"
                     "<button onclick=\"hsend('HDMISync_Test 0 0 255')\">Bleu</button>"
                     "<button onclick=\"hsend('HDMISync_Test 0 0 0')\">Noir</button>"
                     "<button onclick=\"hsend('HDMISync_TestOff')\">Stop test</button><button onclick=\"hsend('HDMISync_Walk 800')\">Chenillard</button></div></div>");
    poststr(request,
        "<script>\n"
        "var HC={bright:'HDMISync_Bright',gamma:'HDMISync_Gamma',fade:'HDMISync_Fade',blk:'HDMISync_BlackSum'};\n"
        "var HJ={};\n"
        "function hsend(c){fetch('/api/cmnd',{method:'POST',body:c});}\n"
        "function hmk(n,lab,mn,mx,st){var d=document.createElement('div');"
        "d.innerHTML=lab+' <input type=range min='+mn+' max='+mx+' step='+st+' id=s_'+n+'> <b id=v_'+n+'></b>';"
        "var c=document.getElementById('hctl');c.appendChild(d);"
        "var e=document.getElementById('s_'+n);e.value=HJ[n];document.getElementById('v_'+n).textContent=HJ[n];"
        "e.oninput=function(){document.getElementById('v_'+n).textContent=e.value;hsend(HC[n]+' '+e.value);};}\n"
        "function hzon(){hsend('HDMISync_ZoneSet '+document.getElementById('z_l').value+' '+document.getElementById('z_t').value+' '+document.getElementById('z_r').value);}\n"
        "async function htick(){try{HJ=await(await fetch('/hdmisync/state')).json();"
        "document.getElementById('hst').textContent='frames '+HJ.frames+' zero '+HJ.zero+' sent '+HJ.sent+(HJ.test?' [TEST]':'');}catch(e){}}\n"
        "htick().then(function(){hmk('bright','Luminosite',0,100,1);hmk('gamma','Gamma x100',10,500,5);"
        "hmk('fade','Fondu ms',0,1000,5);hmk('blk','Seuil noir',0,3000,10);"
        "var d=document.createElement('div');"
        "d.innerHTML='Zones G/H/D: <input id=z_l type=number min=0 max=40 style=width:55px> <input id=z_t type=number min=0 max=40 style=width:55px> <input id=z_r type=number min=0 max=40 style=width:55px> <button onclick=hzon()>OK</button>';"
        "document.getElementById('hctl').appendChild(d);"
        "document.getElementById('z_l').value=HJ.left;document.getElementById('z_t').value=HJ.top;document.getElementById('z_r').value=HJ.right;"
        "setInterval(htick,2000);});\n"
        "</script>");
    poststr(request, htmlFooterReturnToCfgOrMainPage);
    http_html_end(request);
    poststr(request, NULL);
    return 0;
}

void HDMISync_Init()
{
    int l, t, r;

    if (g_sync_task != NULL)
        return;

    // stored settings first, then startDriver arguments override them
    HDMISync_LoadConfig();
    l = Tokenizer_GetArgIntegerDefault(1, -1);
    t = Tokenizer_GetArgIntegerDefault(2, -1);
    r = Tokenizer_GetArgIntegerDefault(3, -1);
    if (l >= 0 && t >= 0 && r >= 0 && (l + t + r) > 0 && (l + t + r) <= SYNC_LEDS_MAX)
    {
        g_leds_left = l;
        g_leds_top = t;
        g_leds_right = r;
        HDMISync_SaveConfig();
    }
    if (g_leds_left + g_leds_top + g_leds_right > SYNC_LEDS_MAX || g_leds_left + g_leds_top + g_leds_right <= 0)
    {
        ADDLOG_ERROR(LOG_FEATURE_DRV, "HDMISync: bad led counts (%i+%i+%i), fallback 7/14/7",
                     g_leds_left, g_leds_top, g_leds_right);
        g_leds_left = 7;
        g_leds_top = 14;
        g_leds_right = 7;
    }

    CMD_RegisterCommand("HDMISync_Bright", HDMISync_CmdBright, NULL);
    CMD_RegisterCommand("HDMISync_Gamma", HDMISync_CmdGamma, NULL);
    CMD_RegisterCommand("HDMISync_Smooth", HDMISync_CmdSmooth, NULL);
    CMD_RegisterCommand("HDMISync_ZoneSet", HDMISync_CmdZoneSet, NULL);
    CMD_RegisterCommand("HDMISync_Status", HDMISync_CmdStatus, NULL);
    CMD_RegisterCommand("HDMISync_Test", HDMISync_CmdTest, NULL);
    CMD_RegisterCommand("HDMISync_TestOff", HDMISync_CmdTestOff, NULL);
    CMD_RegisterCommand("HDMISync_TestIdx", HDMISync_CmdTestIdx, NULL);
    CMD_RegisterCommand("HDMISync_Walk", HDMISync_CmdWalk, NULL);
    CMD_RegisterCommand("HDMISync_Timing", HDMISync_CmdTiming, NULL);
    CMD_RegisterCommand("HDMISync_Calib", HDMISync_CmdCalib, NULL);
    CMD_RegisterCommand("HDMISync_Fade", HDMISync_CmdFade, NULL);
    CMD_RegisterCommand("HDMISync_BlackSum", HDMISync_CmdBlackSum, NULL);
    HTTP_RegisterCallback("/hdmisync/state", HTTP_GET, HDMISync_HTTPState, 0);
    HTTP_RegisterCallback("/hdmisync", HTTP_GET, HDMISync_HTTPConfig, 0);

    ADDLOG_INFO(LOG_FEATURE_DRV, "HDMISync: start (left %i, top %i, right %i)",
                g_leds_left, g_leds_top, g_leds_right);
    rtos_create_thread(&g_sync_task, BEKEN_APPLICATION_PRIORITY, "hdmisync",
                       (beken_thread_function_t)HDMISync_SPI_Task, 4096, (beken_thread_arg_t)0);
    rtos_create_thread(&g_fade_task, BEKEN_APPLICATION_PRIORITY, "hdmifade",
                       (beken_thread_function_t)HDMISync_Fade_Task, 2048, (beken_thread_arg_t)0);
}

void HDMISync_RunEverySecond()
{
    static int tick = 0;
    char buf[64];

    tick++;
    if (tick < 5)
        return;
    tick = 0;
    if (!MQTT_IsReady())
        return;

    snprintf(buf, sizeof(buf), "%i", (int)g_frames);
    MQTT_PublishMain_StringString("HDMISync_frames", buf, 0);
    snprintf(buf, sizeof(buf), "%i/%i/%i", g_leds_left, g_leds_top, g_leds_right);
    MQTT_PublishMain_StringString("HDMISync_zones", buf, 0);
    snprintf(buf, sizeof(buf), "%i", g_bright);
    MQTT_PublishMain_StringString("HDMISync_bright", buf, 0);
    snprintf(buf, sizeof(buf), "%i", g_gamma_x100);
    MQTT_PublishMain_StringString("HDMISync_gamma", buf, 0);
    snprintf(buf, sizeof(buf), "%i", g_smooth);
    MQTT_PublishMain_StringString("HDMISync_smooth", buf, 0);
}

void HDMISync_AppendInformationToHTTPIndexPage(http_request_t *request, int bPreState)
{
    if (bPreState)
        return;
    hprintf255(request, "<h2>HDMI Sync: spi %lu uart %lu, %lu frames (%lu zero), strip %lu sent, zones %i/%i/%i, bright %i, gamma %i/100, smooth %i, fade %i, blk %i, len %i sum %i, tim %i/%i/%i/%i cal %i/%i/%i</h2>",
               (unsigned long)g_sync_inited, (unsigned long)g_strip_inited, (unsigned long)g_frames,
               (unsigned long)g_zero_frames, (unsigned long)g_strip_sent, g_leds_left, g_leds_top, g_leds_right,
               g_bright, g_gamma_x100, g_smooth, g_fade_ms, (int)g_black_sum, (int)g_last_len, (int)g_last_sum, g_n0h, g_n0l, g_n1h, g_n1l, g_cal_zero_ns, g_cal_one_ns, g_cal_iter_ps);
}

void HDMISync_Shutdown()
{
    if (g_fade_task)
    {
        rtos_delete_thread(&g_fade_task);
        g_fade_task = NULL;
    }
    if (g_sync_task)
    {
        rtos_delete_thread(&g_sync_task);
        g_sync_task = NULL;
    }
    bk_spi_slave_dma_deinit();
}
#endif
