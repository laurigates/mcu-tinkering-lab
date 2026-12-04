/**
 * @file feature_flags.c
 * @brief OFREP client setup, the flag consumers and the `flags` command
 *        (see feature_flags.h).
 */
#include "feature_flags.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "feature_flags_core.h"
#include "live_session.h"
#include "nvs.h"
#include "ofrep_client.h"
#include "sdkconfig.h"
#include "self_report.h"

static const char *TAG = "flags";

#define FLAGS_NVS_NAMESPACE "flags"
#define FLAGS_NVS_KEY_URL "url"

/* The build's boot default (ADR-032), the same one live_session.c starts
 * from; a bool Kconfig symbol set to n is left undefined. */
#ifdef CONFIG_ROBOCAR_VOICE_LIVE_AT_BOOT
#define VOICE_LIVE_AT_BOOT_DEFAULT true
#else
#define VOICE_LIVE_AT_BOOT_DEFAULT false
#endif

#ifdef CONFIG_ROBOCAR_SELF_REPORT_SPEECH
#define SELF_REPORT_SPEECH_DEFAULT true
#else
#define SELF_REPORT_SPEECH_DEFAULT false
#endif

static char s_url[FEATURE_FLAGS_URL_MAX];
static const char *s_url_source = "none";
static char s_targeting_key[24];
static bool s_started;
static feature_flag_latch_t s_voice_live_latch;
static feature_flag_latch_t s_self_report_latch;

/* ------------------------------------------------------------- consumers */

/* On the ofrep task (and once from ofrep_client_start()). */
static void apply_flags(void *ctx)
{
    (void)ctx;
    const bool live =
        ofrep_client_get_bool(FEATURE_FLAG_VOICE_LIVE_AT_BOOT, VOICE_LIVE_AT_BOOT_DEFAULT);
    if (feature_flag_latch_update(&s_voice_live_latch, live)) {
        live_session_set_enabled(live);
        ESP_LOGI(TAG, "%s=%s — hands-free turns %s", FEATURE_FLAG_VOICE_LIVE_AT_BOOT,
                 live ? "true" : "false", live ? "open Live sessions" : "use the voice turn");
    }
    const bool speech =
        ofrep_client_get_bool(FEATURE_FLAG_SELF_REPORT_SPEECH, SELF_REPORT_SPEECH_DEFAULT);
    if (feature_flag_latch_update(&s_self_report_latch, speech)) {
        self_report_set_speech(speech);
        ESP_LOGI(TAG, "%s=%s — self-report %s", FEATURE_FLAG_SELF_REPORT_SPEECH,
                 speech ? "true" : "false", speech ? "speaks" : "stays quiet");
    }
}

/* ------------------------------------------------------------------ setup */

static void load_url(void)
{
    nvs_handle_t h;
    if (nvs_open(FLAGS_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_url);
        if (nvs_get_str(h, FLAGS_NVS_KEY_URL, s_url, &len) == ESP_OK &&
            feature_flags_url_valid(s_url)) {
            s_url_source = "nvs";
        } else {
            s_url[0] = '\0';
        }
        nvs_close(h);
    }
    if (s_url[0] == '\0' && feature_flags_url_valid(CONFIG_ROBOCAR_FLAGS_URL)) {
        snprintf(s_url, sizeof(s_url), "%s", CONFIG_ROBOCAR_FLAGS_URL);
        s_url_source = "build";
    }
}

esp_err_t feature_flags_init(void)
{
    /* The build default holds when no client runs; a cached or served value
     * replaces it through apply_flags(). */
    self_report_set_speech(SELF_REPORT_SPEECH_DEFAULT);
    load_url();
    if (s_url[0] == '\0') {
        ESP_LOGI(TAG, "no flagd URL (`flags url <uri>`) — Kconfig defaults");
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_targeting_key, sizeof(s_targeting_key), "robocar-%02x%02x%02x", mac[3], mac[4],
             mac[5]);
    /* Part of the cache identity: an OTA to another version re-evaluates
     * before trusting the cache, since targeting may key on it. */
    const ofrep_attr_t attrs[] = {
        {"device", "robocar"},
        {"version", esp_app_get_description()->version},
    };
    const ofrep_client_config_t cfg = {
        .base_url = s_url,
        .targeting_key = s_targeting_key,
        .attrs = attrs,
        .attr_count = sizeof(attrs) / sizeof(attrs[0]),
        .poll_interval_ms = (uint32_t)CONFIG_ROBOCAR_FLAGS_POLL_S * 1000u,
        .on_change = apply_flags,
    };
    const esp_err_t err = ofrep_client_start(&cfg);
    s_started = err == ESP_OK;
    return err;
}

void feature_flags_link_up(void)
{
    if (s_started) {
        ofrep_client_refresh();
    }
}

/* ---------------------------------------------------------------- console */

static void print_status(void)
{
    printf("flags: url %s (%s), targetingKey %s\n", s_url[0] ? s_url : "-", s_url_source,
           s_targeting_key[0] ? s_targeting_key : "-");
    if (!s_started) {
        printf("  client not running — every flag at its Kconfig default\n");
        return;
    }
    ofrep_client_status_t st;
    ofrep_client_get_status(&st);
    const int64_t now = esp_timer_get_time() / 1000;
    printf("  source %s, last HTTP %d, %u failures in a row, next fetch in %u s\n",
           ofrep_client_source_name(st.source), st.last_status, (unsigned)st.failures,
           (unsigned)(st.next_fetch_in_ms / 1000));
    if (st.last_success_ms > 0) {
        printf("  last success %" PRId64 " s ago, etag %s\n", (now - st.last_success_ms) / 1000,
               st.etag[0] ? st.etag : "-");
    }
    printf("  %u flags (%u left out):\n", (unsigned)st.flag_count, (unsigned)st.skipped);
    ofrep_flag_t f;
    for (size_t i = 0; ofrep_client_flag_at(i, &f); i++) {
        switch (f.type) {
            case OFREP_TYPE_BOOL:
                printf("    %s = %s", f.key, f.b ? "true" : "false");
                break;
            case OFREP_TYPE_INT:
                printf("    %s = %" PRId64, f.key, f.i);
                break;
            case OFREP_TYPE_FLOAT:
                printf("    %s = %g", f.key, f.f);
                break;
            case OFREP_TYPE_STRING:
            default:
                printf("    %s = \"%s\"", f.key, f.s);
                break;
        }
        if (f.variant[0] != '\0') {
            printf(" (%s)", f.variant);
        }
        printf("\n");
    }
}

static esp_err_t save_url(const char *url)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(FLAGS_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err =
        url != NULL ? nvs_set_str(h, FLAGS_NVS_KEY_URL, url) : nvs_erase_key(h, FLAGS_NVS_KEY_URL);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK; /* clearing what was never set */
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

void feature_flags_console(const char *line)
{
    char op[8] = {0};
    char arg[FEATURE_FLAGS_URL_MAX] = {0};
    char extra[2] = {0};
    const int n = sscanf(line, "flags %7s %127s %1s", op, arg, extra);

    if (n <= 0) {
        print_status();
        return;
    }
    if (strcmp(op, "refresh") == 0 && n == 1) {
        if (s_started) {
            ofrep_client_refresh();
            printf("flags: fetching now (a server's Retry-After still applies)\n");
        } else {
            printf("flags: client not running — set `flags url <uri>` and reboot\n");
        }
        return;
    }
    if (strcmp(op, "url") == 0 && n == 2) {
        const bool clear = strcmp(arg, "clear") == 0;
        if (!clear && !feature_flags_url_valid(arg)) {
            printf("flags: not an http(s) origin: %s (e.g. http://flagd.lan:8016)\n", arg);
            return;
        }
        const esp_err_t err = save_url(clear ? NULL : arg);
        if (err == ESP_OK) {
            printf("flags: url %s — reboot to apply\n",
                   clear ? "cleared from NVS" : "saved to NVS");
        } else {
            printf("flags: saving FAILED (%s)\n", esp_err_to_name(err));
        }
        return;
    }
    printf(
        "flags: usage: flags | flags refresh | flags url <http://host:8016> | flags url clear\n");
}
