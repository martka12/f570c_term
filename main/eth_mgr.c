#include "eth_mgr.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_eth.h"
#include "esp_eth_mac_esp.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"

static const char *TAG = "ETH_MGR";

/* JC1060F570C onboard Ethernet (IP101 10/100 Mbps RMII PHY) */
#define ETH_RMII_CLK_GPIO      13
#define ETH_RMII_TX_EN_GPIO    12
#define ETH_RMII_TXD0_GPIO     8
#define ETH_RMII_TXD1_GPIO     9
#define ETH_RMII_CRS_DV_GPIO   15
#define ETH_RMII_RXD0_GPIO     19
#define ETH_RMII_RXD1_GPIO     18
#define ETH_MDC_GPIO           53
#define ETH_MDIO_GPIO          10
#define ETH_PHY_RST_GPIO       17
#define ETH_PHY_ADDR           (-1) /* Auto-detect PHY address */
#define ETH_DISC_GRACE_US      (30LL * 1000LL * 1000LL)

static eth_mgr_status_cb_t s_status_cb = NULL;
static esp_netif_t *s_eth_netif = NULL;
static esp_eth_handle_t s_eth_handle = NULL;
static esp_timer_handle_t s_disc_timer = NULL;
static volatile bool s_connected = false;
static volatile bool s_has_ip = false;
static char s_ip_str[16] = {0};

static void notify(bool connected, const char *msg)
{
    if (s_status_cb != NULL) {
        s_status_cb(connected, msg ? msg : "");
    }
}

/* Custom L2 glue callbacks so we control when esp_netif tears down IP on unplug. */
static esp_err_t eth_l2_transmit(void *h, void *buffer, size_t len)
{
    return esp_eth_transmit((esp_eth_handle_t)h, buffer, len);
}

static void eth_l2_free(void *h, void *buffer)
{
    (void)h;
    free(buffer);
}

static esp_err_t eth_input_cb(esp_eth_handle_t eth_handle, uint8_t *buffer, uint32_t length, void *priv)
{
    (void)eth_handle;
    return esp_netif_receive((esp_netif_t *)priv, buffer, length, NULL);
}

static void disc_timer_cb(void *arg)
{
    (void)arg;
    if (!s_has_ip) {
        return;
    }
    ESP_LOGW(TAG, "Ethernet grace period expired, releasing IP");
    s_has_ip = false;
    s_connected = false;
    s_ip_str[0] = '\0';
    if (s_eth_netif != NULL) {
        esp_netif_action_disconnected(s_eth_netif, ETH_EVENT, ETHERNET_EVENT_DISCONNECTED, &s_eth_handle);
    }
    notify(false, "Link down (IP released)");
}

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == ETH_EVENT) {
        switch (event_id) {
        case ETHERNET_EVENT_START:
            ESP_LOGI(TAG, "Ethernet started");
            if (s_eth_netif != NULL) {
                esp_netif_action_start(s_eth_netif, event_base, event_id, event_data);
            }
            break;
        case ETHERNET_EVENT_STOP:
            if (s_disc_timer != NULL) {
                esp_timer_stop(s_disc_timer);
            }
            s_has_ip = false;
            s_connected = false;
            s_ip_str[0] = '\0';
            ESP_LOGI(TAG, "Ethernet stopped");
            if (s_eth_netif != NULL) {
                esp_netif_action_stop(s_eth_netif, event_base, event_id, event_data);
            }
            notify(false, "Stopped");
            break;
        case ETHERNET_EVENT_CONNECTED: {
            if (s_disc_timer != NULL) {
                esp_timer_stop(s_disc_timer);
            }
            if (s_has_ip) {
                /* Replugged within grace window: keep existing IP & TCP/SSH sockets alive! */
                s_connected = true;
                ESP_LOGI(TAG, "Ethernet link restored (kept IP %s)", s_ip_str);
                char msg[64];
                snprintf(msg, sizeof(msg), "Link restored (kept IP %s)", s_ip_str);
                notify(true, msg);
            } else {
                ESP_LOGI(TAG, "Ethernet link up");
                if (s_eth_netif != NULL) {
                    esp_netif_action_connected(s_eth_netif, event_base, event_id, event_data);
                }
                notify(false, "Link up (getting IP...)");
            }
            break;
        }
        case ETHERNET_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "Ethernet link down");
            if (s_has_ip && s_disc_timer != NULL) {
                /* Keep IP & TCP PCB alive for 30s so brief unplug/replug won't drop SSH. */
                esp_timer_stop(s_disc_timer);
                esp_timer_start_once(s_disc_timer, ETH_DISC_GRACE_US);
                notify(true, "Link down (keeping IP 30s...)");
            } else {
                s_connected = false;
                s_ip_str[0] = '\0';
                if (s_eth_netif != NULL) {
                    esp_netif_action_disconnected(s_eth_netif, event_base, event_id, event_data);
                }
                notify(false, "Link down");
            }
            break;
        default:
            break;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        if (s_disc_timer != NULL) {
            esp_timer_stop(s_disc_timer);
        }
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        s_has_ip = true;
        s_connected = true;
        if (s_eth_netif != NULL) {
            esp_netif_action_got_ip(s_eth_netif, event_base, event_id, event_data);
            esp_netif_set_default_netif(s_eth_netif);
        }
        char msg[64];
        snprintf(msg, sizeof(msg), "Connected (IP %s)", s_ip_str);
        ESP_LOGI(TAG, "%s", msg);
        notify(true, msg);
    }
}

esp_err_t eth_mgr_init(eth_mgr_status_cb_t status_cb)
{
    s_status_cb = status_cb;

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    const esp_timer_create_args_t targs = {
        .callback = disc_timer_cb,
        .name = "eth_disc_grace",
    };
    ret = esp_timer_create(&targs, &s_disc_timer);
    if (ret != ESP_OK) {
        return ret;
    }

    /* guition_boards 0.1.4 misconfigures GPIO 17 as backlight; real use is ETH PHY reset. */
    gpio_reset_pin(ETH_PHY_RST_GPIO);

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);
    if (s_eth_netif == NULL) {
        return ESP_ERR_NO_MEM;
    }

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp32_emac_config.interface = EMAC_DATA_INTERFACE_RMII;
    esp32_emac_config.smi_gpio.mdc_num = ETH_MDC_GPIO;
    esp32_emac_config.smi_gpio.mdio_num = ETH_MDIO_GPIO;
    esp32_emac_config.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    esp32_emac_config.clock_config.rmii.clock_gpio = ETH_RMII_CLK_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.tx_en_num = ETH_RMII_TX_EN_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.txd0_num = ETH_RMII_TXD0_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.txd1_num = ETH_RMII_TXD1_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.crs_dv_num = ETH_RMII_CRS_DV_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.rxd0_num = ETH_RMII_RXD0_GPIO;
    esp32_emac_config.emac_dataif_gpio.rmii.rxd1_num = ETH_RMII_RXD1_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);
    if (mac == NULL) {
        ESP_LOGE(TAG, "esp_eth_mac_new_esp32 failed");
        return ESP_FAIL;
    }

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = ETH_PHY_ADDR;
    phy_config.reset_gpio_num = ETH_PHY_RST_GPIO;

    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phy_config);
    if (phy == NULL) {
        ESP_LOGE(TAG, "esp_eth_phy_new_generic failed");
        mac->del(mac);
        return ESP_FAIL;
    }

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    ret = esp_eth_driver_install(&eth_config, &s_eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_driver_install failed: %s", esp_err_to_name(ret));
        phy->del(phy);
        mac->del(mac);
        return ret;
    }

    /* Wire driver directly to netif without default glue's immediate disconnect teardown. */
    esp_netif_driver_ifconfig_t driver_ifconfig = {
        .handle = s_eth_handle,
        .transmit = eth_l2_transmit,
        .driver_free_rx_buffer = eth_l2_free,
    };
    ret = esp_netif_set_driver_config(s_eth_netif, &driver_ifconfig);
    if (ret != ESP_OK) {
        return ret;
    }
    uint8_t eth_mac[6] = {0};
    esp_eth_ioctl(s_eth_handle, ETH_CMD_G_MAC_ADDR, eth_mac);
    esp_netif_set_mac(s_eth_netif, eth_mac);
    esp_eth_update_input_path(s_eth_handle, eth_input_cb, s_eth_netif);

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &eth_event_handler, NULL));

    ret = esp_eth_start(s_eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Ethernet initialized (IP101 RMII, RST=GPIO%d, MDC=GPIO%d, MDIO=GPIO%d)",
             ETH_PHY_RST_GPIO, ETH_MDC_GPIO, ETH_MDIO_GPIO);
    return ESP_OK;
}

bool eth_mgr_is_connected(void)
{
    return s_connected;
}

bool eth_mgr_set_default(void)
{
    if (!s_connected || s_eth_netif == NULL) {
        return false;
    }
    esp_netif_set_default_netif(s_eth_netif);
    return true;
}

const char *eth_mgr_get_ip(void)
{
    return s_ip_str;
}
