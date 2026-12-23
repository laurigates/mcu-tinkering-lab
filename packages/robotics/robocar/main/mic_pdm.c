/**
 * @file mic_pdm.c
 * @brief PDM RX driver implementation. See mic_pdm.h for the design.
 */

#include "mic_pdm.h"

#include "driver/i2s_pdm.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "mic_pdm";

/** RX DMA sizing: 8 descriptors x 512 frames = 256 ms at 16 kHz, which is what
 *  MIC_PDM_BACKLOG_MS states. It only has to outlast whatever holds up the
 *  capture task; the readers' slack is the ring. One descriptor is one ring
 *  chunk. */
#define MIC_DMA_DESC_NUM 8
#define MIC_DMA_FRAME_NUM 512
_Static_assert(MIC_DMA_DESC_NUM * MIC_DMA_FRAME_NUM * 1000 / MIC_SAMPLE_RATE_HZ ==
                   MIC_PDM_BACKLOG_MS,
               "MIC_PDM_BACKLOG_MS must state the RX DMA depth as time");

_Static_assert(MIC_DMA_FRAME_NUM == MIC_RING_CHUNK_SAMPLES, "one descriptor per ring chunk");
_Static_assert(MIC_SAMPLE_RATE_HZ == 16000, "mic_ring_core.c stamps at 16 samples per ms");

#define MIC_RING_CHUNKS (MIC_PDM_RING_MS * (MIC_SAMPLE_RATE_HZ / 1000) / MIC_RING_CHUNK_SAMPLES)

/** Bound on the capture task's wait for one descriptor (32 ms of audio). */
#define MIC_CAPTURE_TIMEOUT_MS 1000

static i2s_chan_handle_t s_rx_chan = NULL;
/** Who may read (mic_pdm_lock()); held for whole recordings. */
static SemaphoreHandle_t s_lock = NULL;
/** Guards s_ring for the length of one copy. A mutex, so a reader preempted
 *  inside it inherits the capture task's priority. */
static SemaphoreHandle_t s_ring_lock = NULL;
/** Given after every push. */
static SemaphoreHandle_t s_pushed = NULL;
static mic_ring_t s_ring;
static EXT_RAM_BSS_ATTR mic_stamp_t s_stamps[MIC_RING_CHUNKS];
static EXT_RAM_BSS_ATTR int16_t s_chunk[MIC_RING_CHUNK_SAMPLES]; /* capture task only */
static mic_pdm_probe_fn volatile s_probe = NULL;
static volatile uint32_t s_rx_overflows = 0;

static IRAM_ATTR bool on_rx_overflow(i2s_chan_handle_t handle, i2s_event_data_t *event,
                                     void *user_ctx)
{
    (void)handle;
    (void)event;
    (void)user_ctx;
    s_rx_overflows++;
    return false;
}

uint32_t mic_pdm_overflows(void)
{
    return s_rx_overflows;
}

uint32_t mic_pdm_lost_ms(void)
{
    return s_ring.lost / (MIC_SAMPLE_RATE_HZ / 1000);
}

void mic_pdm_set_probe(mic_pdm_probe_fn probe)
{
    s_probe = probe;
}

/** Move each finished DMA buffer into the ring, stamped. Never touches flash. */
static void capture_task(void *arg)
{
    (void)arg;
    size_t filled = 0;
    bool failing = false;
    for (;;) {
        size_t bytes = 0;
        const esp_err_t err = i2s_channel_read(s_rx_chan, s_chunk + filled,
                                               sizeof(s_chunk) - filled * sizeof(int16_t), &bytes,
                                               MIC_CAPTURE_TIMEOUT_MS);
        filled += bytes / sizeof(int16_t);
        if (err != ESP_OK) {
            /* Once per outage: a dead microphone fails every second. */
            if (!failing) {
                ESP_LOGW(TAG, "i2s_channel_read failed: %s", esp_err_to_name(err));
            }
            failing = true;
            vTaskDelay(pdMS_TO_TICKS(100)); /* an error can return at once */
            continue;
        }
        if (filled < MIC_RING_CHUNK_SAMPLES) {
            continue;
        }
        filled = 0;
        if (failing) {
            ESP_LOGI(TAG, "microphone delivering again");
            failing = false;
        }

        mic_stamp_t stamp = {0};
        const mic_pdm_probe_fn probe = s_probe;
        if (probe != NULL) {
            probe(&stamp);
        }
        /* After the probe, so a servo move it saw is not later than the stamp. */
        stamp.end_ms = (uint32_t)(esp_timer_get_time() / 1000);

        xSemaphoreTake(s_ring_lock, portMAX_DELAY);
        mic_ring_push(&s_ring, s_chunk, &stamp);
        xSemaphoreGive(s_ring_lock);
        xSemaphoreGive(s_pushed);
    }
}

/** The ring, its locks and storage. Kept across a failed init, so a retry
 *  reuses them. */
static esp_err_t ring_setup(void)
{
    if (s_ring.pcm != NULL) {
        return ESP_OK;
    }
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_ring_lock == NULL) {
        s_ring_lock = xSemaphoreCreateMutex();
    }
    if (s_pushed == NULL) {
        s_pushed = xSemaphoreCreateBinary();
    }
    int16_t *pcm = heap_caps_malloc(MIC_RING_CHUNKS * MIC_RING_CHUNK_SAMPLES * sizeof(int16_t),
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_lock == NULL || s_ring_lock == NULL || s_pushed == NULL || pcm == NULL) {
        ESP_LOGE(TAG, "no memory for the capture ring");
        heap_caps_free(pcm);
        return ESP_ERR_NO_MEM;
    }
    mic_ring_init(&s_ring, pcm, s_stamps, MIC_RING_CHUNKS);
    return ESP_OK;
}

esp_err_t mic_pdm_init(void)
{
    if (s_rx_chan != NULL) {
        return ESP_OK;
    }

    esp_err_t err = ring_setup();
    if (err != ESP_OK) {
        return err;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = MIC_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = MIC_DMA_FRAME_NUM;

    /* ================================================================== *
     * DO NOT MERGE THIS CALL WITH audio_player.c's TX ALLOCATION.
     * ================================================================== *
     *
     * This is a SEPARATE, RX-ONLY i2s_new_channel() on a controller that
     * audio_player.c has already acquired for the amplifier. It looks like an
     * obvious candidate for "simplification" into one call requesting both
     * handles. That change would silently break the microphone, and the
     * mechanism is entirely invisible from this file:
     *
     *   - i2s_common.c:998 sets `controller->full_duplex = true` IF AND ONLY IF
     *     a SINGLE i2s_new_channel() call asks for both a TX and an RX handle.
     *     Two separate one-direction calls leave it false.
     *   - i2s_pdm.c:389 then calls i2s_ll_share_bck_ws(dev, true) when
     *     full_duplex is set, and :397 computes
     *         is_slave = (role == I2S_ROLE_SLAVE) | full_duplex
     *     So a "full duplex" PDM RX channel is SLAVED to the transmitter's
     *     clocks — this 16 kHz microphone would be clocked by the MAX98357A's
     *     24 kHz BCLK/WS and return garbage.
     *   - Worse, it would die intermittently rather than outright: the player
     *     calls channel_set_active(false) to power the amp down after its
     *     300 ms idle grace, at which point the mic's borrowed clock stops
     *     altogether. The symptom would be a mic that works only while the
     *     robot is talking, which is precisely backwards.
     *
     * With full_duplex false, i2s_take_available_channel() simply grabs the
     * free RX slot on the already-acquired controller. ESP32-S3 is
     * SOC_I2S_HW_VERSION_2, where TX and RX have independent clock dividers, so
     * 24 kHz TX and 16 kHz RX coexist with no interaction.
     *
     * One controller-wide register IS shared and this init does write it:
     * i2s_pdm_rx_set_gpio() unconditionally calls i2s_ll_mclk_bind_to_rx_clk()
     * under SOC_I2S_HW_VERSION_2, setting rx_clkm_conf.mclk_sel for the whole
     * controller. That is harmless here only because audio_player's STD master
     * path never binds MCLK and its .mclk is I2S_GPIO_UNUSED, so nothing
     * consumes the MCLK output. If the amplifier ever needs a real MCLK, this
     * is the line that will fight it.
     * ================================================================== */
    err = i2s_new_channel(&chan_cfg, NULL, &s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel (rx) failed: %s", esp_err_to_name(err));
        s_rx_chan = NULL;
        return err;
    }

    i2s_pdm_rx_config_t pdm_cfg = {
        .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE_HZ),
        // PDM is 16-bit only; the onboard mic is mono.
        .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg =
            {
                .clk = MIC_PDM_CLK_PIN,
                // .din aliases dins[0] in the driver's union; the default mono
                // slot mask selects line 0 only, so dins[1..3] are never read.
                .din = MIC_PDM_DATA_PIN,
                .invert_flags = {false},
            },
    };
    /* The default clock config is the correct one: it sets
     * dn_sample_mode = I2S_PDM_DSR_8S and mclk_multiple = I2S_MCLK_MULTIPLE_256,
     * so the delivered rate really is MIC_SAMPLE_RATE_HZ. Do not hand-fill this
     * struct — a wrong downsampling ratio halves the rate with no error. */

    err = i2s_channel_init_pdm_rx_mode(s_rx_chan, &pdm_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_channel_init_pdm_rx_mode failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        return err;
    }

    /* Count DMA buffers the driver dropped because the capture task did not take
     * them in time: that loses audio with no other sign. */
    const i2s_event_callbacks_t cbs = {.on_recv_q_ovf = on_rx_overflow};
    err = i2s_channel_register_event_callback(s_rx_chan, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "overflow callback not registered: %s", esp_err_to_name(err));
    }

    err = i2s_channel_enable(s_rx_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_channel_enable (rx) failed: %s", esp_err_to_name(err));
        i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        return err;
    }

    if (xTaskCreatePinnedToCoreWithCaps(capture_task, "mic_capture", MIC_CAPTURE_TASK_STACK_SIZE,
                                        NULL, MIC_CAPTURE_TASK_PRIORITY, NULL,
                                        MIC_CAPTURE_TASK_CORE,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "failed to create the capture task");
        i2s_channel_disable(s_rx_chan);
        i2s_del_channel(s_rx_chan);
        s_rx_chan = NULL;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "PDM mic ready: clk=%d data=%d %d Hz mono 16-bit, %d ms DMA, %d ms ring",
             (int)MIC_PDM_CLK_PIN, (int)MIC_PDM_DATA_PIN, (int)MIC_SAMPLE_RATE_HZ,
             (int)MIC_PDM_BACKLOG_MS, (int)MIC_PDM_RING_MS);
    return ESP_OK;
}

bool mic_pdm_is_ready(void)
{
    return s_rx_chan != NULL;
}

esp_err_t mic_pdm_lock(uint32_t timeout_ms)
{
    if (s_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

void mic_pdm_unlock(void)
{
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

esp_err_t mic_pdm_read_stamped(int16_t *dst, size_t max_samples, size_t *out_samples,
                               mic_stamp_t *stamp, uint32_t timeout_ms)
{
    if (out_samples != NULL) {
        *out_samples = 0;
    }
    if (stamp != NULL) {
        *stamp = (mic_stamp_t){0};
    }
    if (dst == NULL || max_samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_rx_chan == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    static uint32_t s_lost_seen; /* guarded by the microphone lock */
    esp_err_t err = ESP_OK;
    size_t filled = 0;
    uint32_t lost;
    for (;;) {
        xSemaphoreTake(s_ring_lock, portMAX_DELAY);
        filled += mic_ring_pop(&s_ring, dst + filled, max_samples - filled, stamp);
        lost = s_ring.lost;
        xSemaphoreGive(s_ring_lock);
        if (filled == max_samples) {
            break;
        }
        /* A give left over from a chunk already popped only costs one turn of
         * this loop. */
        if (xSemaphoreTake(s_pushed, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            err = ESP_ERR_TIMEOUT;
            break;
        }
    }
    if (out_samples != NULL) {
        *out_samples = filled;
    }
    if (lost != s_lost_seen) {
        ESP_LOGW(TAG, "reader fell more than %d ms behind: %u ms of audio lost", MIC_PDM_RING_MS,
                 (unsigned)((lost - s_lost_seen) / (MIC_SAMPLE_RATE_HZ / 1000)));
        s_lost_seen = lost;
    }
    return err;
}

esp_err_t mic_pdm_read(int16_t *dst, size_t max_samples, size_t *out_samples, uint32_t timeout_ms)
{
    return mic_pdm_read_stamped(dst, max_samples, out_samples, NULL, timeout_ms);
}

void mic_pdm_flush(void)
{
    if (s_rx_chan == NULL) {
        return;
    }
    xSemaphoreTake(s_ring_lock, portMAX_DELAY);
    mic_ring_flush(&s_ring);
    xSemaphoreGive(s_ring_lock);
}
