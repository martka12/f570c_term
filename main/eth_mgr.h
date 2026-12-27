#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*eth_mgr_status_cb_t)(bool connected, const char *msg);

esp_err_t eth_mgr_init(eth_mgr_status_cb_t status_cb);
bool eth_mgr_is_connected(void);
bool eth_mgr_set_default(void);
const char *eth_mgr_get_ip(void);

#ifdef __cplusplus
}
#endif
