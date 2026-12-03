# ofrep-client

Thin [OpenFeature Remote Evaluation Protocol](https://github.com/open-feature/protocol)
(OFREP) client for ESP-IDF. Bulk-evaluates every flag from an OFREP server
(flagd: port 8016), caches the last good response in NVS, and serves typed
getters with caller defaults. Design: [ADR-042](../../../docs/decisions/ADR-042-ofrep-feature-flags.md).

```c
#include "ofrep_client.h"

static void on_flags(void *ctx)
{
    my_feature_set(ofrep_client_get_bool("my-feature", CONFIG_MY_FEATURE_DEFAULT));
}

const ofrep_attr_t attrs[] = {{"version", esp_app_get_description()->version}};
const ofrep_client_config_t cfg = {
    .base_url = "http://flagd.lan:8016",
    .targeting_key = "device-a1b2c3",
    .attrs = attrs,
    .attr_count = 1,
    .on_change = on_flags,
};
ESP_ERROR_CHECK(nvs_flash_init());
ofrep_client_start(&cfg);   /* loads the cache, calls on_flags once, starts polling */
/* on link-up: */
ofrep_client_refresh();
```

| Behaviour | |
|---|---|
| Endpoint | `POST <base>/ofrep/v1/evaluate/flags`, body `{"context":{"targetingKey":…,<attrs>}}` |
| Lookup order | server's latest evaluation → NVS cache (same URL and context) → caller default |
| Change detection | ETag sent back as `If-None-Match`; 304 keeps the set |
| 429 | waits `Retry-After` (seconds, RFC 3339 or IMF-fixdate), at most an hour |
| Other failures | backoff 5 s, doubling, up to the poll interval; 400/401/403/404 wait the full interval |
| Types | bool, integer (exact within ±2^53), float, string up to 63 bytes. Object flags, code-default results and failures fall back to the default |
| Auth | optional `X-API-Key` or `Authorization: Bearer` |
| Memory | one task (`CONFIG_OFREP_TASK_STACK_SIZE`, 4096; 8192 for https), two flag sets and a body buffer on the heap, PSRAM first |

Not for safety: a flag can be stale or wrong, so a code path whose failure
hurts someone never reads one.

Kconfig: `OFREP_MAX_FLAGS`, `OFREP_MAX_BODY_BYTES`, `OFREP_POLL_INTERVAL_S`,
`OFREP_TIMEOUT_MS`, `OFREP_TASK_STACK_SIZE`, `OFREP_TASK_PRIORITY`,
`OFREP_TASK_CORE`.

## Tests

`ofrep_core.c` (parser, lookups, request body, Retry-After, schedule) has no
ESP-IDF dependency and runs on the host under ASan/UBSan against the system
cJSON (`libcjson-dev`, or `brew install cjson`):

```sh
make -C packages/components/ofrep-client/test   # or: just components::test
```
