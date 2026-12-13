/**
 * @file sha256_verify.c
 * @brief SHA256 helper for the OTA chunk state machine.
 *
 * On ESP-IDF this forwards to mbedtls. On the host unit-test build we
 * use a small public-domain single-file SHA256 implementation so
 * tests remain hermetic. Both back the opaque thinkpack_ota_sha256_ctx_t
 * of the incremental API; the one-shot calls are built on it.
 */

#include <string.h>

#include "thinkpack_ota.h"

#ifdef ESP_PLATFORM

#include "mbedtls/sha256.h"

_Static_assert(sizeof(mbedtls_sha256_context) <= sizeof(thinkpack_ota_sha256_ctx_t),
               "thinkpack_ota_sha256_ctx_t too small for mbedtls_sha256_context");
_Static_assert(_Alignof(mbedtls_sha256_context) <= _Alignof(thinkpack_ota_sha256_ctx_t),
               "thinkpack_ota_sha256_ctx_t under-aligned for mbedtls_sha256_context");

void thinkpack_ota_sha256_begin(thinkpack_ota_sha256_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    mbedtls_sha256_context *c = (mbedtls_sha256_context *)ctx;
    mbedtls_sha256_init(c);
    mbedtls_sha256_starts(c, 0 /* is224 = false */);
}

void thinkpack_ota_sha256_update(thinkpack_ota_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (ctx == NULL || data == NULL || len == 0) {
        return;
    }
    mbedtls_sha256_update((mbedtls_sha256_context *)ctx, data, len);
}

void thinkpack_ota_sha256_finish(thinkpack_ota_sha256_ctx_t *ctx, uint8_t out[32])
{
    if (ctx == NULL) {
        return;
    }
    mbedtls_sha256_context *c = (mbedtls_sha256_context *)ctx;
    if (out != NULL) {
        mbedtls_sha256_finish(c, out);
    }
    mbedtls_sha256_free(c);
}

#else /* ! ESP_PLATFORM — host build, vendored SHA256 ------------------- */

/*
 * Minimal public-domain SHA256. Adapted from the Brad Conte reference
 * implementation. Suitable for host tests only (no performance tuning,
 * no side-channel hardening).
 */

#include <stdint.h>

static const uint32_t K[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

#define ROTR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))
#define CH(x, y, z) (((x) & (y)) ^ (~(x) & (z)))
#define MAJ(x, y, z) (((x) & (y)) ^ ((x) & (z)) ^ ((y) & (z)))
#define EP0(x) (ROTR(x, 2) ^ ROTR(x, 13) ^ ROTR(x, 22))
#define EP1(x) (ROTR(x, 6) ^ ROTR(x, 11) ^ ROTR(x, 25))
#define SIG0(x) (ROTR(x, 7) ^ ROTR(x, 18) ^ ((x) >> 3))
#define SIG1(x) (ROTR(x, 17) ^ ROTR(x, 19) ^ ((x) >> 10))

typedef struct {
    uint8_t data[64];
    uint32_t datalen;
    uint64_t bitlen;
    uint32_t state[8];
} sha256_ctx_t;

static void sha256_transform(sha256_ctx_t *ctx, const uint8_t data[64])
{
    uint32_t m[64];
    for (int i = 0, j = 0; i < 16; ++i, j += 4) {
        m[i] = ((uint32_t)data[j] << 24) | ((uint32_t)data[j + 1] << 16) |
               ((uint32_t)data[j + 2] << 8) | ((uint32_t)data[j + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        m[i] = SIG1(m[i - 2]) + m[i - 7] + SIG0(m[i - 15]) + m[i - 16];
    }

    uint32_t a = ctx->state[0], b = ctx->state[1], c = ctx->state[2], d = ctx->state[3];
    uint32_t e = ctx->state[4], f = ctx->state[5], g = ctx->state[6], h = ctx->state[7];

    for (int i = 0; i < 64; ++i) {
        uint32_t t1 = h + EP1(e) + CH(e, f, g) + K[i] + m[i];
        uint32_t t2 = EP0(a) + MAJ(a, b, c);
        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }

    ctx->state[0] += a;
    ctx->state[1] += b;
    ctx->state[2] += c;
    ctx->state[3] += d;
    ctx->state[4] += e;
    ctx->state[5] += f;
    ctx->state[6] += g;
    ctx->state[7] += h;
}

static void sha256_init(sha256_ctx_t *ctx)
{
    ctx->datalen = 0;
    ctx->bitlen = 0;
    ctx->state[0] = 0x6a09e667;
    ctx->state[1] = 0xbb67ae85;
    ctx->state[2] = 0x3c6ef372;
    ctx->state[3] = 0xa54ff53a;
    ctx->state[4] = 0x510e527f;
    ctx->state[5] = 0x9b05688c;
    ctx->state[6] = 0x1f83d9ab;
    ctx->state[7] = 0x5be0cd19;
}

static void sha256_update(sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        ctx->data[ctx->datalen++] = data[i];
        if (ctx->datalen == 64) {
            sha256_transform(ctx, ctx->data);
            ctx->bitlen += 512;
            ctx->datalen = 0;
        }
    }
}

static void sha256_final(sha256_ctx_t *ctx, uint8_t out[32])
{
    uint32_t i = ctx->datalen;
    if (ctx->datalen < 56) {
        ctx->data[i++] = 0x80;
        while (i < 56) {
            ctx->data[i++] = 0;
        }
    } else {
        ctx->data[i++] = 0x80;
        while (i < 64) {
            ctx->data[i++] = 0;
        }
        sha256_transform(ctx, ctx->data);
        memset(ctx->data, 0, 56);
    }

    ctx->bitlen += (uint64_t)ctx->datalen * 8;
    for (int j = 0; j < 8; ++j) {
        ctx->data[63 - j] = (uint8_t)(ctx->bitlen >> (8 * j));
    }
    sha256_transform(ctx, ctx->data);

    for (int j = 0; j < 4; ++j) {
        for (int k = 0; k < 8; ++k) {
            out[j + k * 4] = (uint8_t)((ctx->state[k] >> (24 - j * 8)) & 0xff);
        }
    }
}

_Static_assert(sizeof(sha256_ctx_t) <= sizeof(thinkpack_ota_sha256_ctx_t),
               "thinkpack_ota_sha256_ctx_t too small for the host sha256_ctx_t");
_Static_assert(_Alignof(sha256_ctx_t) <= _Alignof(thinkpack_ota_sha256_ctx_t),
               "thinkpack_ota_sha256_ctx_t under-aligned for the host sha256_ctx_t");

void thinkpack_ota_sha256_begin(thinkpack_ota_sha256_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    sha256_init((sha256_ctx_t *)ctx);
}

void thinkpack_ota_sha256_update(thinkpack_ota_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (ctx == NULL || data == NULL || len == 0) {
        return;
    }
    sha256_update((sha256_ctx_t *)ctx, data, len);
}

void thinkpack_ota_sha256_finish(thinkpack_ota_sha256_ctx_t *ctx, uint8_t out[32])
{
    if (ctx == NULL || out == NULL) {
        return;
    }
    sha256_final((sha256_ctx_t *)ctx, out);
}

#endif /* ESP_PLATFORM */

void thinkpack_ota_sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    if (out == NULL) {
        return;
    }
    thinkpack_ota_sha256_ctx_t ctx;
    thinkpack_ota_sha256_begin(&ctx);
    thinkpack_ota_sha256_update(&ctx, data, len);
    thinkpack_ota_sha256_finish(&ctx, out);
}

bool thinkpack_ota_sha256_verify(const uint8_t *data, size_t len, const uint8_t expected[32])
{
    if (expected == NULL) {
        return false;
    }
    uint8_t digest[32];
    thinkpack_ota_sha256(data, len, digest);
    /* Constant-time compare is not required here — the expected value
     * travelled over the same link as the data. */
    return memcmp(digest, expected, 32) == 0;
}
