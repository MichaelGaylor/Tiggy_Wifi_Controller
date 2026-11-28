/*
 * WiFi CNC Controller - Ethernet (W5500 module on SPI)
 *
 * A W5500 module, if one is fitted, is found at start-up and kept from then
 * on: a cable plugged in later, or a computer switched on later, is noticed.
 * See eth_manager.c for the wiring, the address the controller takes and
 * what becomes of WiFi.
 *
 * The pins can be changed in the saved settings.  As the boards come:
 *   MOSI = GPIO 45, MISO = GPIO 46, clock = GPIO 0, chip select = GPIO 47
 *   The module's reset to 3.3 V; its interrupt output is not connected.
 */

#ifndef ETH_MANAGER_H
#define ETH_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    ETH_NONE = 0,       /* no module answers: the network is WiFi */
    ETH_NO_CABLE,       /* a module, but nothing on its cable yet: WiFi is to be started as well */
    ETH_IN_USE,         /* a module and a link: Ethernet alone, WiFi stays off */
} eth_found_t;

/* Look for the module and start it.  Returns within a few seconds. */
eth_found_t eth_manager_init(void);

/* True while Ethernet has a link and an address */
bool eth_is_connected(void);

/* The Ethernet address as text, "0.0.0.0" if there is none */
void eth_get_ip_string(char *buf, size_t buf_len);

#endif /* ETH_MANAGER_H */
