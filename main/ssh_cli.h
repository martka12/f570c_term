#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SSH_MAX_PROFILES 6

typedef struct {
    char user[32];
    char host[64];
    int port;
    bool use_key;
    char password[64];
    char key_path[64];
} ssh_cli_profile_t;

typedef void (*ssh_cli_data_cb_t)(const char *text, size_t len);
typedef void (*ssh_cli_status_cb_t)(bool connected, const char *msg);

void ssh_cli_init(ssh_cli_data_cb_t data_cb, ssh_cli_status_cb_t status_cb);
void ssh_cli_set_verbose(bool verbose);

esp_err_t ssh_cli_connect(const char *host, int port, const char *user, const char *password);
esp_err_t ssh_cli_connect_key(const char *host, int port, const char *user,
                              const char *key_path, const char *passphrase);
esp_err_t ssh_cli_connect_profile(const ssh_cli_profile_t *profile);

typedef enum {
    SSH_PROBE_OK = 0,
    SSH_PROBE_RESOLVE_FAILED = -2,
    SSH_PROBE_CONNECT_FAILED = -1,
} ssh_probe_result_t;

ssh_probe_result_t ssh_cli_probe_host(const char *host, int port,
                                      char *ip_out, size_t ip_out_len, int *err_out);
void ssh_cli_format_probe_error(ssh_probe_result_t res, const char *host, int port,
                                int err, char *buf, size_t buf_len);

esp_err_t ssh_cli_send(const char *data, size_t len);
void ssh_cli_disconnect(void);
bool ssh_cli_is_connected(void);
const char *ssh_cli_get_host(void);
const char *ssh_cli_find_default_key(void);
bool ssh_cli_needs_passphrase(const char *key_path);

/* Saved profile management (NVS) */
int ssh_cli_get_profiles(ssh_cli_profile_t *out, int max_count);
esp_err_t ssh_cli_delete_profile(int index);

#ifdef __cplusplus
}
#endif
