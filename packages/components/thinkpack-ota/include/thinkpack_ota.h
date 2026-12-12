/**
 * @file thinkpack_ota.h
 * @brief OTA firmware relay over ThinkPack ESP-NOW mesh.
 *
 * The Brainbox downloads one box's app image from a GitHub Release into
 * PSRAM, then broadcasts it as a carousel: MSG_OTA_MANIFEST followed by
 * every MSG_OTA_CHUNK, repeated for @ref THINKPACK_OTA_DEFAULT_PASSES
 * passes, then MSG_OTA_COMPLETE. ESP-NOW broadcast has no retransmit, so a
 * chunk a follower missed in one pass is filled in by a later pass.
 *
 * Followers (glowbug, boombox, chatterbox, finderbox) register a receiver
 * via @ref thinkpack_ota_receiver_init. Chunks are written straight to the
 * next OTA partition at their offset (esp_ota_write_with_offset), so no
 * follower holds the image in RAM; only a bitmap of
 * ceil(chunk_count / 32) words is allocated. On MSG_OTA_COMPLETE the
 * receiver reads the image back from flash, checks its SHA256 against the
 * manifest, and boots it.
 *
 * ### Module boundaries
 *  - `chunk_state.c`       — pure-logic chunk assembly through a write/read
 *                            sink (host-testable with a RAM sink).
 *  - `manifest_parser.c`   — pure-logic manifest validator.
 *  - `sender.c`            — pure-logic manifest/chunk builders, the push
 *                            command parser and release URL builder.
 *  - `sha256_verify.c`     — thin wrapper over mbedtls (ESP) / vendored
 *                            single-file SHA256 (host tests).
 *  - `apply.c`             — esp_ota_* flash sink (ESP-only, guarded).
 *  - `ota_receiver.c`      — mesh event hook + worker task that drives the
 *                            state machine and applies on success.
 *
 * ### Broadcast-rate limiter (Brainbox side)
 *
 * The Brainbox inserts @ref THINKPACK_OTA_DEFAULT_CHUNK_DELAY_MS between
 * MSG_OTA_CHUNK packets. At 180 bytes per chunk and 10 ms spacing that is
 * ≈18 kB/s, so one pass of an 830 KB image takes ≈46 s and the default
 * three passes ≈2.5 min. After each manifest the sender waits
 * @ref THINKPACK_OTA_MANIFEST_SETTLE_MS so followers can erase the slot.
 */

#ifndef THINKPACK_OTA_H
#define THINKPACK_OTA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "thinkpack_protocol.h"

#ifdef ESP_PLATFORM
#include "esp_err.h"
#else
typedef int esp_err_t;
#ifndef ESP_OK
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_INVALID_SIZE 0x104
#define ESP_ERR_NO_MEM 0x101
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Constants                                                           */
/* ------------------------------------------------------------------ */

/** Default inter-chunk spacing in milliseconds. */
#define THINKPACK_OTA_DEFAULT_CHUNK_DELAY_MS 10

/** Number of failed boots after which the follower rolls back. */
#define THINKPACK_OTA_ROLLBACK_THRESHOLD 3

/** Carousel passes the Brainbox broadcasts per push. */
#define THINKPACK_OTA_DEFAULT_PASSES 3

/** Pause after each MSG_OTA_MANIFEST, long enough for a follower to erase
 *  an 830 KB slot (esp_ota_begin) before the first chunk arrives. */
#define THINKPACK_OTA_MANIFEST_SETTLE_MS 3000

/** Block size used to read the image back from the sink for the SHA256. */
#define THINKPACK_OTA_VERIFY_BLOCK 1024

/* ------------------------------------------------------------------ */
/* Error codes reported via MSG_OTA_ERROR                              */
/* ------------------------------------------------------------------ */

typedef enum {
    THINKPACK_OTA_ERR_NONE = 0,
    THINKPACK_OTA_ERR_MANIFEST_INVALID = 1,
    THINKPACK_OTA_ERR_CHUNK_OVERFLOW = 2,
    THINKPACK_OTA_ERR_CHUNK_MISSING = 3,
    THINKPACK_OTA_ERR_SIZE_MISMATCH = 4,
    THINKPACK_OTA_ERR_SHA_MISMATCH = 5,
    THINKPACK_OTA_ERR_APPLY_FAILED = 6,
    THINKPACK_OTA_ERR_OUT_OF_MEMORY = 7,
    THINKPACK_OTA_ERR_WRITE_FAILED = 8, /**< Sink write or read-back failed. */
} thinkpack_ota_error_t;

/* ------------------------------------------------------------------ */
/* Manifest validation (pure logic)                                    */
/* ------------------------------------------------------------------ */

/**
 * @brief Validate a manifest payload for internal consistency.
 *
 * Checks: non-zero version, total_size non-zero and ≤ chunk_count ×
 * THINKPACK_OTA_CHUNK_DATA_MAX, chunk_count ≤ THINKPACK_OTA_MAX_CHUNKS,
 * reserved byte = 0.
 *
 * @return THINKPACK_OTA_ERR_NONE on success, or a specific error code.
 */
thinkpack_ota_error_t thinkpack_ota_manifest_validate(const ota_manifest_payload_t *m);

/**
 * @brief Whether this node should accept an update for @p target_mask.
 *
 * @param target_mask  manifest's target_box_mask.
 * @param my_box_type  this node's thinkpack_box_type_t.
 * @return true if the node should participate in the update.
 */
bool thinkpack_ota_manifest_targets_box(uint8_t target_mask, uint8_t my_box_type);

/* ------------------------------------------------------------------ */
/* Chunk assembly state machine (pure logic)                           */
/* ------------------------------------------------------------------ */

/**
 * @brief Where assembled chunks go.
 *
 * On the device `write` is esp_ota_write_with_offset into the next OTA
 * partition (erased up front by esp_ota_begin, so chunks may arrive in any
 * order) and `read` is esp_partition_read from it. Host tests use a RAM
 * buffer. Both return ESP_OK on success.
 */
typedef struct {
    esp_err_t (*write)(void *ctx, uint32_t offset, const uint8_t *data, size_t len);
    esp_err_t (*read)(void *ctx, uint32_t offset, uint8_t *data, size_t len);
    void *ctx;
} thinkpack_ota_sink_t;

/**
 * @brief Accumulating state for a single OTA session.
 *
 * The caller allocates a uint32_t bitmap of
 * `(chunk_count + 31) / 32` words and supplies a sink; the state machine
 * never holds the image, so it stays allocation-free and host-testable.
 */
typedef struct {
    uint32_t version;          /**< From manifest.           */
    uint32_t total_size;       /**< From manifest.           */
    uint16_t chunk_count;      /**< From manifest.           */
    uint16_t chunks_received;  /**< Running tally.           */
    thinkpack_ota_sink_t sink; /**< Copied at init.          */
    uint32_t *received_bitmap; /**< Caller-owned bitmap.     */
    size_t bitmap_words;       /**< Bitmap length in u32s.   */
    uint8_t expected_sha[32];  /**< Copied from manifest.    */
} thinkpack_ota_chunk_state_t;

/**
 * @brief Initialise a chunk-state from a validated manifest.
 *
 * @return ESP_OK, ESP_ERR_INVALID_ARG on NULL input or a sink without
 *         write/read, ESP_ERR_INVALID_SIZE when the bitmap is too small.
 */
esp_err_t thinkpack_ota_chunk_state_init(thinkpack_ota_chunk_state_t *s,
                                         const ota_manifest_payload_t *m,
                                         const thinkpack_ota_sink_t *sink, uint32_t *bitmap_buf,
                                         size_t bitmap_buf_words);

/**
 * @brief Whether @p m announces the session @p s is already assembling
 *        (same version, size, chunk count and SHA256).
 *
 * The sender repeats the manifest at the start of every carousel pass; a
 * receiver keeps its bitmap and partial image when this returns true.
 */
bool thinkpack_ota_chunk_state_matches(const thinkpack_ota_chunk_state_t *s,
                                       const ota_manifest_payload_t *m);

/**
 * @brief Integrate a single chunk into the state.
 *
 * Ignores duplicates (no second sink write), rejects out-of-range or
 * oversized chunks. A failed sink write leaves the chunk unmarked.
 *
 * @return THINKPACK_OTA_ERR_NONE if the chunk was accepted (including
 *         duplicates), THINKPACK_OTA_ERR_WRITE_FAILED if the sink write
 *         failed, or another specific error code.
 */
thinkpack_ota_error_t thinkpack_ota_chunk_state_update(thinkpack_ota_chunk_state_t *s,
                                                       const ota_chunk_payload_t *c);

/** True when every chunk has been received exactly once. */
bool thinkpack_ota_chunk_state_is_complete(const thinkpack_ota_chunk_state_t *s);

/**
 * @brief After completion, read the image back through the sink in
 *        @ref THINKPACK_OTA_VERIFY_BLOCK pieces and verify its SHA256.
 *
 * @return THINKPACK_OTA_ERR_NONE if SHA256 matches the manifest,
 *         THINKPACK_OTA_ERR_CHUNK_MISSING if incomplete,
 *         THINKPACK_OTA_ERR_WRITE_FAILED if a read failed, else
 *         THINKPACK_OTA_ERR_SHA_MISMATCH.
 */
thinkpack_ota_error_t thinkpack_ota_chunk_state_finalize(const thinkpack_ota_chunk_state_t *s);

/* ------------------------------------------------------------------ */
/* SHA256 helper                                                       */
/* ------------------------------------------------------------------ */

/**
 * @brief Compute SHA256 of @p data into @p out.
 *
 * @param data Input buffer (may be NULL iff len == 0).
 * @param len  Input length in bytes.
 * @param out  32-byte output buffer.
 */
void thinkpack_ota_sha256(const uint8_t *data, size_t len, uint8_t out[32]);

/**
 * @brief Compare SHA256(@p data, @p len) against @p expected.
 *
 * @return true if the digest matches.
 */
bool thinkpack_ota_sha256_verify(const uint8_t *data, size_t len, const uint8_t expected[32]);

/**
 * @brief Opaque incremental SHA256 context. Large enough for either
 *        backend; sha256_verify.c static-asserts that it fits.
 */
typedef struct {
    uint64_t opaque[32];
} thinkpack_ota_sha256_ctx_t;

void thinkpack_ota_sha256_begin(thinkpack_ota_sha256_ctx_t *ctx);
void thinkpack_ota_sha256_update(thinkpack_ota_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void thinkpack_ota_sha256_finish(thinkpack_ota_sha256_ctx_t *ctx, uint8_t out[32]);

/* ------------------------------------------------------------------ */
/* Sender helpers (pure logic)                                         */
/* ------------------------------------------------------------------ */

/** ceil(@p total_size / THINKPACK_OTA_CHUNK_DATA_MAX); 0 for 0 bytes or
 *  when the image needs more than THINKPACK_OTA_MAX_CHUNKS chunks. */
uint16_t thinkpack_ota_chunk_count(uint32_t total_size);

/**
 * @brief Fill a manifest for @p image (SHA256 computed here).
 *
 * @return THINKPACK_OTA_ERR_NONE, or THINKPACK_OTA_ERR_MANIFEST_INVALID
 *         for NULL/empty input, version 0 or an oversize image. The result
 *         passes @ref thinkpack_ota_manifest_validate.
 */
thinkpack_ota_error_t thinkpack_ota_build_manifest(const uint8_t *image, size_t len,
                                                   uint32_t version, uint8_t target_box_mask,
                                                   ota_manifest_payload_t *out);

/**
 * @brief Fill chunk @p idx of @p image.
 *
 * @return bytes of @p out to send (offsetof(data) + data_len), or 0 when
 *         @p idx is past the end or an argument is NULL.
 */
size_t thinkpack_ota_build_chunk(const uint8_t *image, size_t len, uint16_t idx,
                                 ota_chunk_payload_t *out);

/**
 * @brief "MAJOR.MINOR.PATCH" (optional leading 'v', optional "-suffix")
 *        to (MAJOR << 16) | (MINOR << 8) | PATCH.
 *
 * @return 0 when unparsable, a field exceeds 255 (MAJOR 65535), or all
 *         fields are zero (version 0 is invalid in a manifest).
 */
uint32_t thinkpack_ota_semver_to_u32(const char *semver);

/**
 * @brief Box type for a follower's short name ("glowbug", "boombox",
 *        "chatterbox", "finderbox"); BOX_UNKNOWN for anything else,
 *        including "brainbox".
 */
uint8_t thinkpack_ota_box_type_from_name(const char *name);

/** Parsed `OTA-PUSH <box> <version>` console command. */
typedef struct {
    uint8_t box_type; /**< thinkpack_box_type_t of the target. */
    char box_name[THINKPACK_BOX_NAME_LEN];
    char version[16]; /**< "MAJOR.MINOR.PATCH" without a leading 'v'. */
} thinkpack_ota_push_cmd_t;

/**
 * @brief Parse one console line `OTA-PUSH <box> <version>` (trailing CR/LF
 *        and surrounding spaces ignored).
 *
 * @return true when the line is a well-formed push for a follower box with
 *         a version @ref thinkpack_ota_semver_to_u32 accepts.
 */
bool thinkpack_ota_parse_push_command(const char *line, thinkpack_ota_push_cmd_t *out);

/**
 * @brief Release asset URL for @p cmd:
 *        `https://github.com/{org}/{repo}/releases/download/thinkpack-{box}-v{version}/thinkpack-{box}.bin`
 *
 * @return ESP_OK, ESP_ERR_INVALID_ARG on NULL input, ESP_ERR_INVALID_SIZE
 *         when @p buf is too small.
 */
esp_err_t thinkpack_ota_release_url(const char *org, const char *repo,
                                    const thinkpack_ota_push_cmd_t *cmd, char *buf, size_t buf_len);

/* ------------------------------------------------------------------ */
/* ESP-only apply wrapper                                              */
/* ------------------------------------------------------------------ */

#ifdef ESP_PLATFORM
/**
 * @brief Open the next OTA partition for an image of @p total_size bytes
 *        and return a sink that writes into it at any offset.
 *
 * Erases the slot up front (esp_ota_begin with the size), which blocks for
 * seconds: call it from the receiver's worker task, never the mesh rx path.
 *
 * @return ESP_OK, ESP_ERR_INVALID_STATE if a session is already open,
 *         ESP_ERR_INVALID_SIZE if the image does not fit the slot, or the
 *         esp_ota_begin error.
 */
esp_err_t thinkpack_ota_flash_begin(uint32_t total_size, thinkpack_ota_sink_t *out_sink);

/**
 * @brief esp_ota_end, set the boot partition and reboot. Call only after
 *        @ref thinkpack_ota_chunk_state_finalize returned NONE.
 *
 * @return the failing esp_ota_* error; does not return on success.
 */
esp_err_t thinkpack_ota_flash_commit(void);

/** Abort an open session (esp_ota_abort); safe when none is open. */
void thinkpack_ota_flash_abort(void);
#endif

/* ------------------------------------------------------------------ */
/* Receiver (ESP-only)                                                 */
/* ------------------------------------------------------------------ */

#ifdef ESP_PLATFORM
/**
 * @brief Initialise the OTA receiver.
 *
 * Registers a mesh event observer that copies MSG_OTA_MANIFEST / CHUNK /
 * COMPLETE frames onto a queue, and starts a worker task that drives the
 * chunk state machine and the flash sink. A manifest whose version equals
 * the running app's (semver of esp_app_desc_t.version) is ignored; a
 * repeated manifest for the open session keeps its progress. On
 * MSG_OTA_COMPLETE with a valid SHA256 it calls
 * @ref thinkpack_ota_flash_commit, which reboots into the new image.
 *
 * @param my_box_type  thinkpack_box_type_t of this follower; used to
 *                     filter manifests by target_box_mask.
 */
esp_err_t thinkpack_ota_receiver_init(uint8_t my_box_type);

/* Forward-declare the mesh callback type without pulling the mesh
 * header into pure-logic consumers. Declaring the struct as opaque. */
struct thinkpack_mesh_event_data_s;

typedef void (*thinkpack_ota_chained_cb_t)(const struct thinkpack_mesh_event_data_s *ev,
                                           void *user_ctx);

/**
 * @brief Install a callback that will be forwarded BEFORE the OTA
 *        receiver inspects each mesh event. Must be called before
 *        @ref thinkpack_ota_receiver_init.
 */
esp_err_t thinkpack_ota_receiver_chain_callback(thinkpack_ota_chained_cb_t cb, void *ctx);
#endif

#ifdef __cplusplus
}
#endif

#endif /* THINKPACK_OTA_H */
