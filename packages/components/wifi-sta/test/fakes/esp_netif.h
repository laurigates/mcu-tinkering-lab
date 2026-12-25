/** @file esp_netif.h
 *  @brief Faked for the wifi-sta suite; see fakes.h. */
#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef struct esp_netif_obj esp_netif_t;
typedef struct {
    uint32_t addr;
} esp_ip4_addr_t;
typedef struct {
    esp_ip4_addr_t ip;
    esp_ip4_addr_t netmask;
    esp_ip4_addr_t gw;
} esp_netif_ip_info_t;
typedef struct {
    esp_netif_t *esp_netif;
    esp_netif_ip_info_t ip_info;
} ip_event_got_ip_t;
typedef struct {
    struct {
        union {
            esp_ip4_addr_t ip4;
        } u_addr;
    } ip;
} esp_netif_dns_info_t;
typedef enum { ESP_NETIF_DNS_MAIN, ESP_NETIF_DNS_BACKUP } esp_netif_dns_type_t;
#define IP_EVENT_STA_GOT_IP 0
#define IPSTR "%u"
#define IP2STR(ip) ((unsigned)(ip)->addr)
esp_err_t esp_netif_init(void);
esp_err_t esp_netif_set_hostname(esp_netif_t *netif, const char *hostname);
esp_err_t esp_netif_get_dns_info(esp_netif_t *netif, esp_netif_dns_type_t type,
                                 esp_netif_dns_info_t *dns);
esp_netif_t *esp_netif_create_default_wifi_sta(void);
