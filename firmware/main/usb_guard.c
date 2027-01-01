// The USB controller can freeze without any error when a channel is started close to the
// boundary between two 1 ms frames. Others have seen it on the ESP32-S3, mostly with 1000 Hz
// mice (esp-idf issue #14996, esp-usb issue #627); there is no official fix. So the start waits
// until the boundary has passed. The window is the one used by esp-ipusb, whose narrower one,
// for interrupt channels only, was not enough with two devices behind a hub.
//
// Building with -DUSB_GUARD_PROVOKE=1 does the opposite, to test the theory: every eighth start of
// an interrupt channel is held until the boundary. On 2027-01-01 that froze the controller after
// a handful of starts, with the same register values as a freeze in normal use. With
// -DUSB_GUARD_PROVOKE=2 the starts are held the same way, but then also guarded.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "hal/usb_dwc_hal.h"
#include "hal/usb_dwc_ll.h"
#include "soc/usb_dwc_struct.h"
#include "usb_guard.h"

static const char *TAG = "GUARD";

#define CHANNELS 8
#define CYCLES_PER_US CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ
#define MAX_WAIT_US 140 // the whole window takes 108 us
#define PROVOKE_AFTER_US (30 * 1000000LL) // let the receivers be recognized first
#define PROVOKE_WAIT_US 1100

typedef struct {
    uint32_t us, before, after; // before, after: HFNUM (time left << 16 | frame) around the start
    uint16_t waited;            // us
    uint8_t chan, type;
} start_t;

// Written with the USB driver's lock held.
#define STARTS 48
static DRAM_ATTR start_t s_starts[STARTS], s_last[CHANNELS];
static DRAM_ATTR volatile uint32_t s_count, s_waits, s_timeouts, s_crossed, s_max_wait;

static inline uint32_t left(uint32_t hfnum)
{
    return hfnum >> 16; // counts down from HFIR (48000) to 0 during a frame
}

static inline bool crossed(const start_t *s)
{
    return (s->before ^ s->after) & 0xFFFF;
}

void __wrap_usb_dwc_hal_chan_activate(usb_dwc_hal_chan_t *chan, void *list, int len, int index);

// Replaces the function of the same name (ESP-IDF 5.5.6): the check must come right before the
// write that starts the channel. Called with interrupts disabled on this core.
void IRAM_ATTR __wrap_usb_dwc_hal_chan_activate(usb_dwc_hal_chan_t *chan, void *list, int len, int index)
{
    HAL_ASSERT(!chan->flags.active);
    usb_dwc_ll_hctsiz_set_dopng(chan->regs, false);
    usb_dwc_ll_hcdma_set_qtd_list_addr(chan->regs, list, index);
    usb_dwc_ll_hctsiz_set_qtd_list_len(chan->regs, len);
    usb_dwc_hcchar_reg_t start = {.val = chan->regs->hcchar_reg.val};
    start.chena = 1;

    const uint32_t now = esp_timer_get_time();
    const uint32_t frame = USB_DWC.hfir_reg.val & 0xFFFF;
    const bool running = USB_DWC.hprt_reg.prtena; // or no frames are counted
    const uint32_t t0 = esp_cpu_get_cycle_count();
    uint32_t cycles = 0;
    uint32_t hfnum = USB_DWC.hfnum_reg.val;
    bool timeout = false;
#if USB_GUARD_PROVOKE
    static DRAM_ATTR uint32_t s_step, s_turn;
    if (running && chan->type == USB_DWC_XFER_TYPE_INTR && esp_timer_get_time() > PROVOKE_AFTER_US
            && ++s_turn % 8 == 0) { // not every time: interrupts wait meanwhile
        const uint32_t target = s_step++ * 7 % 240; // within the last 5 us, a different point each time
        const uint32_t this_frame = hfnum & 0xFFFF;
        while (left(hfnum) > target && (hfnum & 0xFFFF) == this_frame && cycles < PROVOKE_WAIT_US * CYCLES_PER_US) {
            hfnum = USB_DWC.hfnum_reg.val;
            cycles = esp_cpu_get_cycle_count() - t0;
        }
    }
#endif
#if USB_GUARD_PROVOKE != 1
    const uint32_t too_late = frame / 12, too_early = frame - frame / 40; // 83 us before, 25 us after
    const uint32_t limit = cycles + MAX_WAIT_US * CYCLES_PER_US;
    while (running && (left(hfnum) < too_late || left(hfnum) > too_early)) {
        if (cycles >= limit) {
            timeout = true;
            break;
        }
        hfnum = USB_DWC.hfnum_reg.val;
        cycles = esp_cpu_get_cycle_count() - t0;
    }
#endif
    chan->regs->hcchar_reg.val = start.val;
    const uint32_t after = USB_DWC.hfnum_reg.val;
    chan->flags.active = 1;

    const uint32_t n = chan->flags.chan_idx % CHANNELS;
    const start_t rec = {.us = now, .before = hfnum, .after = after, .waited = cycles / CYCLES_PER_US,
                         .chan = n, .type = chan->type};
    s_starts[s_count % STARTS] = rec;
    s_last[n] = rec;
    s_count = s_count + 1;
    s_waits = s_waits + (cycles > 0);
    s_timeouts = s_timeouts + timeout;
    s_crossed = s_crossed + crossed(&rec);
    if (rec.waited > s_max_wait) {
        s_max_wait = rec.waited;
    }
}

void usb_guard_log_health(void)
{
    static uint32_t last;
    const uint32_t count = s_count;
    ESP_LOGI(TAG, "health: %schannel starts %u (+%u), waited %u, longest %u us, timeouts %u, on a boundary %u",
#if USB_GUARD_PROVOKE
             USB_GUARD_PROVOKE == 1 ? "PROVOKING, " : "PROVOKING WITH GUARD, ",
#else
             "",
#endif
             (unsigned)count, (unsigned)(count - last), (unsigned)s_waits, (unsigned)s_max_wait,
             (unsigned)s_timeouts, (unsigned)s_crossed);
    last = count;
}

// ---------------------------------------------------------------- state of the controller
// Only reads: nothing here clears an interrupt or takes data out of the FIFO (GRXSTSP would).

#define SAMPLES 4
typedef struct {
    int64_t us;
    uint32_t hfnum, hprt, gintsts, haint, grstctl, grxstsr, gnptxsts, hptxsts;
    uint32_t ch[CHANNELS][6];
} sample_t;
static sample_t s_samples[SAMPLES];

void usb_guard_sample(int i)
{
    sample_t *s = &s_samples[i];
    s->us = esp_timer_get_time();
    s->hfnum = USB_DWC.hfnum_reg.val;
    s->hprt = USB_DWC.hprt_reg.val;
    s->gintsts = USB_DWC.gintsts_reg.val;
    s->haint = USB_DWC.haint_reg.val;
    s->grstctl = USB_DWC.grstctl_reg.val;
    s->grxstsr = USB_DWC.grxstsr_reg.val;
    s->gnptxsts = USB_DWC.gnptxsts_reg.val;
    s->hptxsts = USB_DWC.hptxsts_reg.val;
    for (int c = 0; c < CHANNELS; c++) {
        const usb_dwc_host_chan_regs_t *r = &USB_DWC.host_chans[c];
        const uint32_t v[6] = {r->hcchar_reg.val, r->hcint_reg.val, r->hcintmsk_reg.val,
                               r->hctsiz_reg.val, r->hcdma_reg.val, r->hcdmab_reg.val};
        memcpy(s->ch[c], v, sizeof(v));
    }
}

usb_guard_state_t usb_guard_capture(void)
{
    usb_guard_sample(1);
    vTaskDelay(pdMS_TO_TICKS(5));
    usb_guard_sample(2);
    vTaskDelay(pdMS_TO_TICKS(15));
    usb_guard_sample(3);
    usb_guard_state_t state = {
        .port = s_samples[1].hprt,
        .counting = (s_samples[1].hfnum ^ s_samples[3].hfnum) & 0xFFFF,
    };
    for (int c = 0; c < CHANNELS; c++) {
        const usb_dwc_hcchar_reg_t hcchar = {.val = s_samples[3].ch[c][0]};
        state.enabled |= hcchar.chena << c;
        state.last_crossed |= crossed(&s_last[c]) << c;
    }
    return state;
}

static void dump_start(const char *what, const start_t *s)
{
    ESP_LOGE(TAG, "%s ch%u type %u at %u us: left %u frame %u -> left %u frame %u, waited %u us%s", what, s->chan,
             s->type, (unsigned)s->us, (unsigned)left(s->before), (unsigned)(s->before & 0xFFFF),
             (unsigned)left(s->after), (unsigned)(s->after & 0xFFFF), s->waited, crossed(s) ? " CROSSED" : "");
}

// Addresses and lengths of the transfers, never their data: that could be typed keys.
void usb_guard_dump(void)
{
    ESP_LOGE(TAG, "gahbcfg %08x hcfg %08x hfir %08x haintmsk %08x gintmsk %08x", (unsigned)USB_DWC.gahbcfg_reg.val,
             (unsigned)USB_DWC.hcfg_reg.val, (unsigned)USB_DWC.hfir_reg.val, (unsigned)USB_DWC.haintmsk_reg.val,
             (unsigned)USB_DWC.gintmsk_reg.val);
    for (int i = 0; i < SAMPLES; i++) {
        const sample_t *s = &s_samples[i];
        ESP_LOGE(TAG, "S%d %lld us: hfnum %08x hprt %08x gintsts %08x haint %08x grstctl %08x grxstsr %08x "
                 "gnptxsts %08x hptxsts %08x", i, s->us, (unsigned)s->hfnum, (unsigned)s->hprt, (unsigned)s->gintsts,
                 (unsigned)s->haint, (unsigned)s->grstctl, (unsigned)s->grxstsr, (unsigned)s->gnptxsts,
                 (unsigned)s->hptxsts);
        for (int c = 0; c < CHANNELS; c++) {
            const uint32_t *v = s->ch[c];
            if (i != 2 || memcmp(v, s_samples[1].ch[c], sizeof(s->ch[c]))) {
                ESP_LOGE(TAG, "S%d ch%d char %08x int %08x msk %08x tsiz %08x dma %08x dmab %08x", i, c, (unsigned)v[0],
                         (unsigned)v[1], (unsigned)v[2], (unsigned)v[3], (unsigned)v[4], (unsigned)v[5]);
            }
        }
    }
    for (int c = 0; c < CHANNELS; c++) { // the transfer descriptors (QTD): status and length only
        const uint32_t *list = (const uint32_t *)(s_samples[3].ch[c][4] & 0xFFFFFE00);
        if (esp_ptr_dma_capable(list) && esp_ptr_dma_capable(list + 7)) {
            ESP_LOGE(TAG, "ch%d descriptors %08x %08x %08x", c, (unsigned)list[0], (unsigned)list[2], (unsigned)list[4]);
        }
    }
    const uint32_t *frames = (const uint32_t *)USB_DWC.hflbaddr_reg.val;
    if (esp_ptr_dma_capable(frames) && esp_ptr_dma_capable(frames + 31)) {
        for (int i = 0; i < 32; i += 8) {
            ESP_LOGE(TAG, "frame list %2d: %02x %02x %02x %02x %02x %02x %02x %02x", i, (unsigned)frames[i],
                     (unsigned)frames[i + 1], (unsigned)frames[i + 2], (unsigned)frames[i + 3], (unsigned)frames[i + 4],
                     (unsigned)frames[i + 5], (unsigned)frames[i + 6], (unsigned)frames[i + 7]);
        }
    }
    for (int c = 0; c < CHANNELS; c++) {
        dump_start("last", &s_last[c]);
    }
    const uint32_t count = s_count;
    for (uint32_t i = count > 24 ? count - 24 : 0; i < count; i++) {
        dump_start("start", &s_starts[i % STARTS]);
    }
}
