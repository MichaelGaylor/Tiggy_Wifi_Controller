/*
 * WiFi CNC Controller - Ethernet (W5500 module on SPI)
 *
 * WiFi and Ethernet use the same lwIP stack, so everything above this - UDP
 * motion, the TCP control channel, telnet - works over either.
 *
 * Wiring.  Four signals: MOSI, MISO, clock and chip select.  Chip select
 * has to be a pin of the controller, because the W5500 takes the beginning
 * and the end of every transfer from it.  (Before firmware 1.2 the module's
 * chip select was to be tied to 0 V, and its interrupt output took the pin.
 * Tied low, the chip understands the first transfer after power-on and none
 * after it: the module was found, then failed its first check, and the
 * controller went to WiFi.)  The interrupt output is not connected; the chip
 * is asked every millisecond whether a packet has come.  A W5500 has no
 * hardware address of its own either: it is given the Ethernet address the
 * ESP32 was made with.
 *
 * Address.
 *   - A fixed address, if one is stored (ip_mode 1): used at once.
 *   - Otherwise a DHCP server is asked.  If none answers within a few
 *     seconds - a cable straight to the computer, a switch without a
 *     router - the controller takes an address of its own in 169.254.x.x
 *     (RFC 3927, what Windows does in the same place).  It is made from the
 *     hardware address, so it is the same every time.  DHCP goes on being
 *     asked, and should a server answer later, its address replaces that one.
 *   lwIP does both by itself (CONFIG_LWIP_AUTOIP) but only reports a DHCP
 *   lease, so the address is looked at four times a second instead.
 *
 * WiFi.  A live cable means Ethernet.  With a link at start-up WiFi is never
 * started.  Without one - no cable, or the computer at the other end still
 * switched off - WiFi starts as it does on a controller without a module,
 * and Ethernet waits: once it has a link and an address, WiFi is switched
 * off for the rest of this power-on (a host that is connected over WiFi at
 * that moment is not cut off: WiFi goes when it has left).  So a machine
 * wired by Ethernet works whichever of controller and computer is switched
 * on first, and a controller with its cable out is still reached by WiFi.
 */

#include "eth_manager.h"
#include "wifi_manager.h"
#include "tcp_server.h"
#include "../motion/motion_control.h"
#include "../config.h"
#include "../pin_config.h"
#include "../persist/nvs_config.h"

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_eth.h"
#include "esp_eth_mac_spi.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "sdkconfig.h"

static esp_netif_t       *s_netif     = NULL;
static volatile bool      s_connected = false;

#if HAS_ETHERNET        /* boards without the W5500 option compile none of the driver code */

/* Without it a controller on a cable with no DHCP server never has an
 * address.  (sdkconfig.defaults sets it; an sdkconfig.<environment> file
 * left over from an older build does not have it - delete it.) */
#ifndef CONFIG_LWIP_AUTOIP
#error "sdkconfig is stale: CONFIG_LWIP_AUTOIP of sdkconfig.defaults is missing (delete firmware/sdkconfig.*, not the .defaults)"
#endif

static const char *TAG = "eth_mgr";

#define LINK_BIT        BIT0
#define SPI_HZ          (12 * 1000 * 1000)
#define POLL_MS         1       /* the chip is asked for packets this often: it has no interrupt line */
#define LINK_CHECK_MS   500     /* ... and whether its cable is live this often */
#define WATCH_MS        250     /* the address is looked at this often */

static EventGroupHandle_t   s_events = NULL;
static esp_eth_handle_t     s_eth    = NULL;
static esp_eth_netif_glue_handle_t s_glue = NULL;
static esp_timer_handle_t   s_watch  = NULL;
static esp_event_handler_instance_t s_handler = NULL;
static volatile bool        s_link   = false;
static uint32_t             s_ip     = 0;       /* the address now, in network byte order; 0 = none */
static bool                 s_fixed  = false;   /* it is the stored, fixed one */

/* ===================================================================
 * Link and address
 * =================================================================== */

static void on_eth_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id == ETHERNET_EVENT_CONNECTED) {
        ESP_LOGW(TAG, "Ethernet link up");
        s_link = true;
        if (s_events) xEventGroupSetBits(s_events, LINK_BIT);
    } else if (id == ETHERNET_EVENT_DISCONNECTED) {
        ESP_LOGW(TAG, "Ethernet link down");
        s_link = false;
        s_connected = false;
    }
}

/* Every WATCH_MS, in the timer task */
static void watch(void *arg)
{
    (void)arg;
    esp_netif_ip_info_t info;
    memset(&info, 0, sizeof(info));
    uint32_t ip = 0;
    if (s_link && esp_netif_is_netif_up(s_netif) && esp_netif_get_ip_info(s_netif, &info) == ESP_OK) ip = info.ip.addr;

    if (ip != s_ip) {
        s_ip = ip;
        if (ip) {
            bool own = esp_ip4_addr1(&info.ip) == 169 && esp_ip4_addr2(&info.ip) == 254;
            ESP_LOGW(TAG, "Ethernet address " IPSTR " (%s)", IP2STR(&info.ip),
                     s_fixed ? "the fixed one" : own ? "its own: no DHCP server answers" : "from DHCP");
        } else if (s_link) {
            ESP_LOGW(TAG, "Ethernet address given up");
        }
    }
    s_connected = ip != 0;

    /* A live cable means Ethernet (see the head of this file) */
    if (s_connected && wifi_manager_running() && !tcp_client_connected() && !motion_host_active()) {
        ESP_LOGW(TAG, "Ethernet is in use: WiFi is switched off until the next power-on");
        wifi_manager_stop();
    }
}

/* The stored fixed address, if one is to be used */
static bool fixed_address(esp_netif_ip_info_t *info)
{
    memset(info, 0, sizeof(*info));
    if (nvs_config_get_u8("ip_mode", CFG_DEFAULT_IP_MODE) != 1) return false;
    /* Stored in network byte order, as inet_addr() gives them */
    info->ip.addr = nvs_config_get_u32("ip_addr", 0);
    info->gw.addr = nvs_config_get_u32("ip_gw", 0);
    info->netmask.addr = nvs_config_get_u32("ip_mask", 0);
    if (info->ip.addr == 0 || info->netmask.addr == 0) {
        ESP_LOGW(TAG, "A fixed address is asked for but none is stored: DHCP is asked");
        return false;
    }
    return true;
}

/* ===================================================================
 * The module
 * =================================================================== */

static bool usable(int pin)
{
    return pin >= 0 && pin < GPIO_NUM_MAX && GPIO_IS_VALID_GPIO(pin);
}

/* Is there a W5500 on the bus?  Its version register reads 4.  Asked before
 * the driver is brought up, which with no module there would take long
 * enough to trip the watchdog. */
static bool module_answers(int spi_host, int cs_pin)
{
    spi_device_interface_config_t cfg = {
        .command_bits   = 16,       /* the W5500's address ... */
        .address_bits   = 8,        /* ... and its control byte */
        .mode           = 0,
        .clock_speed_hz = 1000000,
        .spics_io_num   = cs_pin,
        .queue_size     = 1,
    };
    spi_device_handle_t dev = NULL;
    if (spi_bus_add_device(spi_host, &cfg, &dev) != ESP_OK) return false;
    spi_transaction_t t = { .flags = SPI_TRANS_USE_RXDATA, .cmd = 0x0039, .addr = 0x00, .length = 8 };
    uint8_t version = spi_device_transmit(dev, &t) == ESP_OK ? t.rx_data[0] : 0;
    spi_bus_remove_device(dev);
    if (version != 0x04) {
        ESP_LOGW(TAG, "No Ethernet module (version register reads 0x%02X, a W5500's reads 0x04)", version);
        return false;
    }
    return true;
}

eth_found_t eth_manager_init(void)
{
    int mosi_pin = (int)nvs_config_get_u8("p_emosi", (uint8_t)PIN_ETH_MOSI);
    int miso_pin = (int)nvs_config_get_u8("p_emiso", (uint8_t)PIN_ETH_MISO);
    int sclk_pin = (int)nvs_config_get_u8("p_esclk", (uint8_t)PIN_ETH_SCLK);
    int cs_pin   = (int)nvs_config_get_u8("p_eint",  (uint8_t)PIN_ETH_CS);     /* (the key's name: see nvs_config.c) */
    int spi_host = (int)nvs_config_get_u8("p_espi",  PIN_ETH_SPI_HOST);

    if (!usable(mosi_pin) || !usable(miso_pin) || !usable(sclk_pin) || !usable(cs_pin)) {
        ESP_LOGW(TAG, "Ethernet has no pins (MOSI %d, MISO %d, clock %d, chip select %d)", mosi_pin, miso_pin, sclk_pin, cs_pin);
        return ETH_NONE;
    }
    if (spi_host <= SPI1_HOST || spi_host >= SPI_HOST_MAX) {
        ESP_LOGW(TAG, "SPI host %d cannot be used for Ethernet: %d is used", spi_host, PIN_ETH_SPI_HOST);
        spi_host = PIN_ETH_SPI_HOST;
    }

    spi_bus_config_t buscfg = {
        .mosi_io_num   = mosi_pin,
        .miso_io_num   = miso_pin,
        .sclk_io_num   = sclk_pin,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    esp_err_t err = spi_bus_initialize(spi_host, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "The SPI bus for Ethernet could not be set up: %s", esp_err_to_name(err));
        return ETH_NONE;
    }
    if (!module_answers(spi_host, cs_pin)) {
        spi_bus_free(spi_host);
        return ETH_NONE;
    }

    /* The driver.  Its task stays on this core, the network's: the other
     * is the motion core. */
    spi_device_interface_config_t devcfg = {
        .command_bits   = 16,
        .address_bits   = 8,
        .mode           = 0,
        .clock_speed_hz = SPI_HZ,
        .spics_io_num   = cs_pin,
        .queue_size     = 20,
    };
    eth_w5500_config_t w5500_config = ETH_W5500_DEFAULT_CONFIG(spi_host, &devcfg);
    w5500_config.int_gpio_num = -1;
    w5500_config.poll_period_ms = POLL_MS;
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    mac_config.flags |= ETH_MAC_FLAG_PIN_TO_CORE;
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num = -1;         /* the module's reset is wired to 3.3 V */

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    esp_eth_phy_t *phy = mac ? esp_eth_phy_new_w5500(&phy_config) : NULL;
    if (mac && phy) {
        esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
        eth_config.check_link_period_ms = LINK_CHECK_MS;
        err = esp_eth_driver_install(&eth_config, &s_eth);
    } else {
        err = ESP_FAIL;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "The Ethernet module answers but its driver did not start: %s", esp_err_to_name(err));
        if (mac) mac->del(mac);
        if (phy) phy->del(phy);
        s_eth = NULL;
        spi_bus_free(spi_host);
        return ETH_NONE;
    }

    uint8_t address[6];
    if (esp_read_mac(address, ESP_MAC_ETH) != ESP_OK || esp_eth_ioctl(s_eth, ETH_CMD_S_MAC_ADDR, address) != ESP_OK)
        ESP_LOGE(TAG, "The Ethernet module could not be given its hardware address");

    esp_netif_inherent_config_t netif_cfg = ESP_NETIF_INHERENT_DEFAULT_ETH();
    esp_netif_config_t cfg = {
        .base  = &netif_cfg,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    s_netif = esp_netif_new(&cfg);
    s_glue = esp_eth_new_netif_glue(s_eth);
    esp_netif_attach(s_netif, s_glue);

    esp_netif_ip_info_t fixed;
    if (fixed_address(&fixed)) {
        esp_netif_dhcpc_stop(s_netif);
        if (esp_netif_set_ip_info(s_netif, &fixed) == ESP_OK) {
            s_fixed = true;
        } else {
            ESP_LOGW(TAG, "The fixed address could not be set: DHCP is asked");
            esp_netif_dhcpc_start(s_netif);
        }
    }

    s_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_event_handler_instance_register(ETH_EVENT, ESP_EVENT_ANY_ID, &on_eth_event, NULL, &s_handler));
    const esp_timer_create_args_t watch_args = { .callback = watch, .name = "eth_watch" };
    ESP_ERROR_CHECK(esp_timer_create(&watch_args, &s_watch));

    err = esp_eth_start(s_eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet did not start: %s", esp_err_to_name(err));
        esp_event_handler_instance_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, s_handler);
        esp_timer_delete(s_watch);
        s_watch = NULL;
        esp_eth_del_netif_glue(s_glue);
        s_glue = NULL;
        esp_netif_destroy(s_netif);
        s_netif = NULL;
        esp_eth_driver_uninstall(s_eth);
        s_eth = NULL;
        mac->del(mac);
        phy->del(phy);
        spi_bus_free(spi_host);
        return ETH_NONE;
    }
    esp_timer_start_periodic(s_watch, (uint64_t)WATCH_MS * 1000);

    /* A cable that is live shows it within a few seconds of the chip's reset */
    bool link = (xEventGroupWaitBits(s_events, LINK_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(CFG_ETH_LINK_WAIT_MS)) & LINK_BIT) != 0;
    if (link) ESP_LOGW(TAG, "Ethernet module found, cable live: the controller is on Ethernet");
    else ESP_LOGW(TAG, "Ethernet module found, no link yet: WiFi is started as well until there is one");
    return link ? ETH_IN_USE : ETH_NO_CABLE;
}

#else /* !HAS_ETHERNET */

eth_found_t eth_manager_init(void)
{
    return ETH_NONE;
}

#endif /* HAS_ETHERNET */

/* ===================================================================
 * Status Queries
 * =================================================================== */

bool eth_is_connected(void)
{
    return s_connected;
}

void eth_get_ip_string(char *buf, size_t buf_len)
{
    if (s_netif) {
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(s_netif, &ip_info) == ESP_OK) {
            snprintf(buf, buf_len, IPSTR, IP2STR(&ip_info.ip));
            return;
        }
    }
    strlcpy(buf, "0.0.0.0", buf_len);
}
