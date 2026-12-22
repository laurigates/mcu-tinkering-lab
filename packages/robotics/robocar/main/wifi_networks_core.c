/**
 * @file wifi_networks_core.c
 * @brief Known WiFi networks and the choice between them (wifi_networks_core.h).
 */

#include "wifi_networks_core.h"

#include <string.h>

static bool is_valid(const char *ssid, const char *password)
{
    return ssid && password && ssid[0] != '\0' && strlen(ssid) < WIFI_NETWORK_SSID_SIZE &&
           strlen(password) < WIFI_NETWORK_PASSWORD_SIZE;
}

static void set_entry(wifi_network_t *n, const char *ssid, const char *password)
{
    memset(n, 0, sizeof(*n));
    memcpy(n->ssid, ssid, strlen(ssid));
    memcpy(n->password, password, strlen(password));
}

int wifi_networks_find(const wifi_networks_t *list, const char *ssid)
{
    if (!list || !ssid) {
        return -1;
    }
    for (size_t i = 0; i < list->count; i++) {
        if (strcmp(list->net[i].ssid, ssid) == 0) {
            return (int)i;
        }
    }
    return -1;
}

bool wifi_networks_append(wifi_networks_t *list, const char *ssid, const char *password)
{
    if (!list || !is_valid(ssid, password) || list->count >= WIFI_NETWORKS_MAX ||
        wifi_networks_find(list, ssid) >= 0) {
        return false;
    }
    set_entry(&list->net[list->count++], ssid, password);
    return true;
}

bool wifi_networks_forget(wifi_networks_t *list, const char *ssid)
{
    const int i = wifi_networks_find(list, ssid);
    if (i < 0) {
        return false;
    }
    list->count--;
    memmove(&list->net[i], &list->net[i + 1], (list->count - (size_t)i) * sizeof(list->net[0]));
    memset(&list->net[list->count], 0, sizeof(list->net[0]));
    return true;
}

bool wifi_networks_remember(wifi_networks_t *list, const char *ssid, const char *password)
{
    if (!list || !is_valid(ssid, password)) {
        return false;
    }
    (void)wifi_networks_forget(list, ssid);
    if (list->count == WIFI_NETWORKS_MAX) {
        list->count--;
    }
    memmove(&list->net[1], &list->net[0], list->count * sizeof(list->net[0]));
    set_entry(&list->net[0], ssid, password);
    list->count++;
    return true;
}

/* ---- one string per list: "05house08password..." ------------------------- */

static bool put(char *out, size_t out_size, size_t *pos, const char *value)
{
    const size_t len = strlen(value);
    if (*pos + 2 + len + 1 > out_size) {
        return false;
    }
    out[(*pos)++] = (char)('0' + len / 10);
    out[(*pos)++] = (char)('0' + len % 10);
    memcpy(&out[*pos], value, len + 1);
    *pos += len;
    return true;
}

static bool take(const char **text, char *value, size_t value_size)
{
    const char *p = *text;
    if (p[0] < '0' || p[0] > '9' || p[1] < '0' || p[1] > '9') {
        return false;
    }
    const size_t len = (size_t)(p[0] - '0') * 10 + (size_t)(p[1] - '0');
    p += 2;
    if (len >= value_size || strnlen(p, len) != len) {
        return false;
    }
    memcpy(value, p, len);
    value[len] = '\0';
    *text = p + len;
    return true;
}

bool wifi_networks_encode(const wifi_networks_t *list, size_t first, char *out, size_t out_size)
{
    if (!list || !out || out_size == 0) {
        return false;
    }
    size_t pos = 0;
    out[0] = '\0';
    for (size_t i = first; i < list->count; i++) {
        if (!put(out, out_size, &pos, list->net[i].ssid) ||
            !put(out, out_size, &pos, list->net[i].password)) {
            return false;
        }
    }
    return true;
}

bool wifi_networks_decode(const char *text, wifi_networks_t *list)
{
    if (!text || !list) {
        return false;
    }
    while (*text != '\0') {
        char ssid[WIFI_NETWORK_SSID_SIZE];
        char password[WIFI_NETWORK_PASSWORD_SIZE];
        if (!take(&text, ssid, sizeof(ssid)) || !take(&text, password, sizeof(password))) {
            return false;
        }
        /* A repeated SSID is what a power cut between two NVS writes leaves:
         * the entry already in the list is the newer one. */
        (void)wifi_networks_append(list, ssid, password);
    }
    return true;
}

/* ---- which one to join --------------------------------------------------- */

void wifi_join_reset(wifi_join_t *j, size_t count)
{
    memset(j, 0, sizeof(*j));
    j->count = count > WIFI_NETWORKS_MAX ? WIFI_NETWORKS_MAX : count;
    j->state = j->count > 0 ? WIFI_JOIN_START : WIFI_JOIN_IDLE;
    for (size_t i = 0; i < WIFI_NETWORKS_MAX; i++) {
        j->order[i] = (uint8_t)i;
    }
}

void wifi_join_note_up(wifi_join_t *j, size_t count)
{
    wifi_join_reset(j, count);
    j->state = WIFI_JOIN_UP;
}

/** Strongest first. The sort is stable, so equal and unseen networks keep the
 *  list's order, and unseen ones (INT8_MIN) come last by themselves. */
static void sort_by_signal(wifi_join_t *j, const int8_t *rssi)
{
    for (size_t i = 0; i < j->count; i++) {
        size_t at = i;
        while (at > 0 && rssi[j->order[at - 1]] < rssi[i]) {
            j->order[at] = j->order[at - 1];
            at--;
        }
        j->order[at] = (uint8_t)i;
    }
}

static wifi_join_action_t try_from(wifi_join_t *j, size_t position)
{
    j->next = position;
    j->state = WIFI_JOIN_JOINING;
    return WIFI_JOIN_DO_CONNECT;
}

static wifi_join_action_t start(wifi_join_t *j, uint32_t now_ms)
{
    if (j->count == 1) {
        return try_from(j, 0);
    }
    j->state = WIFI_JOIN_SCANNING;
    j->since_ms = now_ms;
    return WIFI_JOIN_DO_SCAN;
}

wifi_join_action_t wifi_join_step(wifi_join_t *j, const wifi_join_input_t *in, uint32_t now_ms)
{
    if (in->link_up) {
        j->state = WIFI_JOIN_UP;
        j->wait_ms = 0;
        return WIFI_JOIN_DO_NOTHING;
    }
    switch (j->state) {
        case WIFI_JOIN_IDLE:
            break;
        case WIFI_JOIN_START:
            return start(j, now_ms);
        case WIFI_JOIN_SCANNING: {
            static const int8_t k_unseen[WIFI_NETWORKS_MAX] = {WIFI_RSSI_UNSEEN, WIFI_RSSI_UNSEEN,
                                                               WIFI_RSSI_UNSEEN, WIFI_RSSI_UNSEEN,
                                                               WIFI_RSSI_UNSEEN};
            const bool timed_out = now_ms - j->since_ms >= WIFI_JOIN_SCAN_TIMEOUT_MS;
            if (in->scan_done || timed_out) {
                sort_by_signal(j, in->scan_done && in->rssi ? in->rssi : k_unseen);
                return try_from(j, 0);
            }
            break;
        }
        case WIFI_JOIN_JOINING:
            /* With one network there is nothing else to try: wifi_manager goes
             * on retrying it. */
            if (!in->connect_failed || j->count <= 1) {
                break;
            }
            if (j->next + 1 < j->count) {
                return try_from(j, j->next + 1);
            }
            j->wait_ms = j->wait_ms == 0                          ? WIFI_JOIN_WAIT_MIN_MS
                         : j->wait_ms > WIFI_JOIN_WAIT_MAX_MS / 2 ? WIFI_JOIN_WAIT_MAX_MS
                                                                  : j->wait_ms * 2;
            j->since_ms = now_ms;
            j->state = WIFI_JOIN_WAITING;
            break;
        case WIFI_JOIN_UP:
            if (in->connect_failed && j->count > 1) {
                return start(j, now_ms);
            }
            break;
        case WIFI_JOIN_WAITING:
            if (now_ms - j->since_ms >= j->wait_ms) {
                return start(j, now_ms);
            }
            break;
    }
    return WIFI_JOIN_DO_NOTHING;
}

size_t wifi_join_target(const wifi_join_t *j)
{
    return j->order[j->next];
}
