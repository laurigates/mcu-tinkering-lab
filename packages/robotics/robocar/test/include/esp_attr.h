/**
 * @file esp_attr.h — host-test shim.
 *
 * Firmware sources place large static buffers in PSRAM with EXT_RAM_BSS_ATTR.
 * On the host there is one memory, so the attribute expands to nothing.
 */

#ifndef ROBOCAR_HOST_TEST_ESP_ATTR_H
#define ROBOCAR_HOST_TEST_ESP_ATTR_H

#define EXT_RAM_BSS_ATTR

#endif /* ROBOCAR_HOST_TEST_ESP_ATTR_H */
