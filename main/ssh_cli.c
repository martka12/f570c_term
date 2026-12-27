#include "ssh_cli.h"
#include "vt100.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "eth_mgr.h"
#include "wifi_mgr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "libssh/libssh.h"
#include "lwip/netdb.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/sockets.h"
#include "lwip/tcpip.h"
#include "nvs.h"

static const char *TAG = "SSH_CLI";
#define SSH_NVS_NAMESPACE "ssh_cfg"

typedef struct {
    char host[64];
    int port;
    char user[32];
    bool use_key;
    char password[64];
    char key_path[64];
} ssh_conn_params_t;

static ssh_cli_data_cb_t s_data_cb = NULL;
static ssh_cli_status_cb_t s_status_cb = NULL;
static QueueHandle_t s_tx_queue = NULL;
static volatile bool s_running = false;
static volatile bool s_stop_req = false;
static volatile bool s_connected = false;
static volatile bool s_verbose = false;
static char s_cur_host[64] = {0};
static portMUX_TYPE s_pending_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_has_pending_profile = false;
static ssh_cli_profile_t s_pending_profile;

void ssh_cli_set_verbose(bool verbose)
{
    s_verbose = verbose;
}

static void notify_status(bool connected, const char *msg)
{
    if (s_status_cb != NULL) {
        s_status_cb(connected, msg ? msg : "");
    }
}

static void notify_verbose(const char *msg)
{
    if (s_verbose && msg != NULL) {
        ESP_LOGI(TAG, "%s", msg);
        notify_status(s_connected, msg);
    }
}

static bool file_exists(const char *path)
{
    struct stat st;
    return (path != NULL && path[0] != '\0' && stat(path, &st) == 0);
}

const char *ssh_cli_find_default_key(void)
{
    static const char *candidates[] = {
        "/sdcard/.ssh/id_ed25519",
        "/sdcard/.ssh/id_ecdsa",
        "/sdcard/.ssh/id_rsa",
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        if (file_exists(candidates[i])) {
            return candidates[i];
        }
    }
    return NULL;
}

bool ssh_cli_needs_passphrase(const char *key_path)
{
    if (key_path == NULL || key_path[0] == '\0') {
        return false;
    }
    FILE *f = fopen(key_path, "rb");
    if (f == NULL) {
        return false;
    }
    fseek(f, 0, SEEK_END);
    long len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len <= 0 || len > 32768) {
        fclose(f);
        return false;
    }
    char *buf = malloc((size_t)len + 1);
    if (buf == NULL) {
        fclose(f);
        return false;
    }
    size_t n = fread(buf, 1, (size_t)len, f);
    fclose(f);
    buf[n] = '\0';

    bool need_pw = false;
    ssh_key tmp = NULL;
    if (ssh_pki_import_privkey_base64(buf, NULL, NULL, NULL, &tmp) != SSH_OK || tmp == NULL) {
        if (strstr(buf, "PRIVATE KEY") != NULL) {
            need_pw = true;
        }
    } else {
        ssh_key_free(tmp);
    }
    memset(buf, 0, n);
    free(buf);
    return need_pw;
}

static void save_profile_nvs(const ssh_conn_params_t *p)
{
    ssh_cli_profile_t list[SSH_MAX_PROFILES];
    memset(list, 0, sizeof(list));
    int count = ssh_cli_get_profiles(list, SSH_MAX_PROFILES);

    int match = -1;
    for (int i = 0; i < count; i++) {
        if (strcmp(list[i].user, p->user) == 0 &&
            strcmp(list[i].host, p->host) == 0 &&
            list[i].port == p->port) {
            match = i;
            break;
        }
    }

    ssh_cli_profile_t new_p = {0};
    snprintf(new_p.user, sizeof(new_p.user), "%s", p->user);
    snprintf(new_p.host, sizeof(new_p.host), "%s", p->host);
    new_p.port = p->port;
    new_p.use_key = p->use_key;
    /* Do not persist private key passphrases in plaintext NVS (C-13). */
    if (!p->use_key) {
        snprintf(new_p.password, sizeof(new_p.password), "%s", p->password);
    }
    snprintf(new_p.key_path, sizeof(new_p.key_path), "%s", p->key_path);

    if (match >= 0) {
        /* Move updated profile to slot 0 */
        for (int i = match; i > 0; i--) {
            list[i] = list[i - 1];
        }
        list[0] = new_p;
    } else {
        int new_count = (count < SSH_MAX_PROFILES) ? (count + 1) : SSH_MAX_PROFILES;
        for (int i = new_count - 1; i > 0; i--) {
            list[i] = list[i - 1];
        }
        list[0] = new_p;
        count = new_count;
    }

    nvs_handle_t h;
    if (nvs_open(SSH_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_i32(h, "count", count);
    nvs_set_blob(h, "profiles", list, (size_t)count * sizeof(ssh_cli_profile_t));
    nvs_commit(h);
    nvs_close(h);
}

int ssh_cli_get_profiles(ssh_cli_profile_t *out, int max_count)
{
    if (out == NULL || max_count <= 0) {
        return 0;
    }
    nvs_handle_t h;
    if (nvs_open(SSH_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return 0;
    }
    int32_t count = 0;
    if (nvs_get_i32(h, "count", &count) != ESP_OK || count <= 0) {
        nvs_close(h);
        return 0;
    }
    if (count > SSH_MAX_PROFILES) {
        count = SSH_MAX_PROFILES;
    }
    ssh_cli_profile_t tmp[SSH_MAX_PROFILES];
    size_t sz = (size_t)count * sizeof(ssh_cli_profile_t);
    esp_err_t ret = nvs_get_blob(h, "profiles", tmp, &sz);
    nvs_close(h);
    if (ret != ESP_OK) {
        return 0;
    }
    int n = (count < max_count) ? (int)count : max_count;
    memcpy(out, tmp, (size_t)n * sizeof(ssh_cli_profile_t));
    return n;
}

esp_err_t ssh_cli_delete_profile(int index)
{
    ssh_cli_profile_t list[SSH_MAX_PROFILES];
    int count = ssh_cli_get_profiles(list, SSH_MAX_PROFILES);
    if (index < 0 || index >= count) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = index; i + 1 < count; i++) {
        list[i] = list[i + 1];
    }
    count--;
    nvs_handle_t h;
    esp_err_t ret = nvs_open(SSH_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    nvs_set_i32(h, "count", count);
    if (count > 0) {
        nvs_set_blob(h, "profiles", list, (size_t)count * sizeof(ssh_cli_profile_t));
    } else {
        nvs_erase_key(h, "profiles");
    }
    nvs_commit(h);
    nvs_close(h);
    return ESP_OK;
}

static bool ends_with_ci(const char *s, const char *suffix)
{
    size_t slen = strlen(s);
    size_t xlen = strlen(suffix);
    if (slen < xlen) {
        return false;
    }
    return (strcasecmp(s + slen - xlen, suffix) == 0);
}

static size_t dns_read_name(const uint8_t *pkt, size_t pkt_len, size_t off,
                            char *out, size_t out_cap)
{
    size_t pos = off;
    size_t end_off = 0;
    bool jumped = false;
    size_t w = 0;
    size_t jumps = 0;
    if (out != NULL && out_cap > 0) {
        out[0] = '\0';
    }
    while (pos < pkt_len && jumps < 16) {
        uint8_t len = pkt[pos];
        if (len == 0) {
            if (!jumped) {
                end_off = pos + 1;
            }
            break;
        }
        if ((len & 0xC0) == 0xC0) {
            if (pos + 1 >= pkt_len) {
                return pkt_len;
            }
            if (!jumped) {
                end_off = pos + 2;
                jumped = true;
            }
            pos = (size_t)(((len & 0x3F) << 8) | pkt[pos + 1]);
            jumps++;
            continue;
        }
        if (pos + 1 + len > pkt_len) {
            return pkt_len;
        }
        if (out != NULL && out_cap > 0) {
            if (w > 0 && w + 1 < out_cap) {
                out[w++] = '.';
            }
            for (uint8_t k = 0; k < len && w + 1 < out_cap; k++) {
                out[w++] = (char)pkt[pos + 1 + k];
            }
            out[w] = '\0';
        }
        pos += 1 + len;
    }
    return jumped ? end_off : (end_off ? end_off : pkt_len);
}

static bool mdns_resolve_ipv4(const char *hostname, char *ip_out, size_t ip_out_len)
{
    if (hostname == NULL || hostname[0] == '\0' || ip_out == NULL || ip_out_len < 16) {
        return false;
    }

    uint8_t query[256];
    memset(query, 0, 12);
    /* Header: ID=0, Flags=0, QDCOUNT=1 */
    query[5] = 1;
    size_t qlen = 12;

    const char *p = hostname;
    while (*p != '\0') {
        const char *dot = strchr(p, '.');
        size_t l = dot ? (size_t)(dot - p) : strlen(p);
        if (l == 0 || l > 63 || qlen + 1 + l + 5 >= sizeof(query)) {
            return false;
        }
        query[qlen++] = (uint8_t)l;
        memcpy(&query[qlen], p, l);
        qlen += l;
        p = dot ? (dot + 1) : (p + l);
    }
    query[qlen++] = 0;
    /* QTYPE = A (1) */
    query[qlen++] = 0x00;
    query[qlen++] = 0x01;
    /* QCLASS = IN (1) | QU unicast-response bit (0x8000) */
    query[qlen++] = 0x80;
    query[qlen++] = 0x01;

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        return false;
    }

    struct sockaddr_in mcast = {
        .sin_family = AF_INET,
        .sin_port = htons(5353),
    };
    inet_pton(AF_INET, "224.0.0.251", &mcast.sin_addr);

    bool found = false;
    uint8_t resp[512];
    for (int attempt = 0; attempt < 2 && !found; attempt++) {
        sendto(sock, query, qlen, 0, (struct sockaddr *)&mcast, sizeof(mcast));

        int64_t deadline = esp_timer_get_time() + 1000000LL;
        while (!found) {
            int64_t rem_us = deadline - esp_timer_get_time();
            if (rem_us <= 0) {
                break;
            }
            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock, &rfds);
            struct timeval tv = {
                .tv_sec = (long)(rem_us / 1000000LL),
                .tv_usec = (long)(rem_us % 1000000LL),
            };
            int sr = select(sock + 1, &rfds, NULL, NULL, &tv);
            if (sr <= 0) {
                break;
            }
            ssize_t n = recv(sock, resp, sizeof(resp), 0);
            if (n < 12) {
                continue;
            }
            uint16_t qdcount = (uint16_t)((resp[4] << 8) | resp[5]);
            uint16_t ancount = (uint16_t)((resp[6] << 8) | resp[7]);
            size_t off = 12;
            for (uint16_t i = 0; i < qdcount && off < (size_t)n; i++) {
                off = dns_read_name(resp, (size_t)n, off, NULL, 0);
                off += 4;
            }
            for (uint16_t i = 0; i < ancount && off + 10 <= (size_t)n; i++) {
                char ans_name[128];
                off = dns_read_name(resp, (size_t)n, off, ans_name, sizeof(ans_name));
                if (off + 10 > (size_t)n) {
                    break;
                }
                uint16_t type = (uint16_t)((resp[off] << 8) | resp[off + 1]);
                uint16_t cls  = (uint16_t)((resp[off + 2] << 8) | resp[off + 3]) & 0x7FFF;
                uint16_t rdlen = (uint16_t)((resp[off + 8] << 8) | resp[off + 9]);
                off += 10;
                if (off + rdlen > (size_t)n) {
                    break;
                }
                if (type == 1 && cls == 1 && rdlen == 4 &&
                    strcasecmp(ans_name, hostname) == 0) {
                    snprintf(ip_out, ip_out_len, "%u.%u.%u.%u",
                             resp[off], resp[off + 1], resp[off + 2], resp[off + 3]);
                    found = true;
                    break;
                }
                off += rdlen;
            }
        }
    }

    close(sock);
    if (found) {
        ESP_LOGI(TAG, "mDNS resolved %s -> %s", hostname, ip_out);
    }
    return found;
}

void ssh_cli_format_probe_error(ssh_probe_result_t res, const char *host, int port,
                                int err, char *buf, size_t buf_len)
{
    if (buf == NULL || buf_len == 0) {
        return;
    }
    if (res == SSH_PROBE_RESOLVE_FAILED) {
        snprintf(buf, buf_len, "Error: Host not found: %s", host);
    } else if (err == ECONNREFUSED) {
        snprintf(buf, buf_len, "Error: Cannot connect to %s:%d (connection refused)", host, port);
    } else if (err == ETIMEDOUT) {
        snprintf(buf, buf_len, "Error: Cannot connect to %s:%d (timeout)", host, port);
    } else {
        snprintf(buf, buf_len, "Error: Cannot connect to %s:%d (errno=%d)", host, port, err);
    }
}

static int tcp_connect_host(const char *host, int port, char *peer_ip, size_t peer_ip_len, int *err_out)
{
    char port_str[12];
    snprintf(port_str, sizeof(port_str), "%d", port);
    if (err_out != NULL) {
        *err_out = 0;
    }

    char resolved_host[96];
    const char *connect_host = host;

    if (ends_with_ci(host, ".local")) {
        char mdns_ip[32];
        if (mdns_resolve_ipv4(host, mdns_ip, sizeof(mdns_ip))) {
            snprintf(resolved_host, sizeof(resolved_host), "%s", mdns_ip);
            connect_host = resolved_host;
            if (s_verbose) {
                char vmsg[96];
                snprintf(vmsg, sizeof(vmsg), "v: mDNS %s -> %s", host, mdns_ip);
                notify_verbose(vmsg);
            }
        }
    }

    struct addrinfo hints = {
        .ai_family = AF_INET,
        .ai_socktype = SOCK_STREAM,
    };
    struct addrinfo *res = NULL;
    if (getaddrinfo(connect_host, port_str, &hints, &res) != 0 || res == NULL) {
        if (strchr(host, '.') == NULL) {
            char local_name[96];
            char mdns_ip[32];
            snprintf(local_name, sizeof(local_name), "%s.local", host);
            if (mdns_resolve_ipv4(local_name, mdns_ip, sizeof(mdns_ip))) {
                snprintf(resolved_host, sizeof(resolved_host), "%s", mdns_ip);
                connect_host = resolved_host;
                if (getaddrinfo(connect_host, port_str, &hints, &res) != 0 || res == NULL) {
                    return SSH_PROBE_RESOLVE_FAILED;
                }
            } else {
                return SSH_PROBE_RESOLVE_FAILED;
            }
        } else {
            return SSH_PROBE_RESOLVE_FAILED;
        }
    }

    int sock = -1;
    int last_err = 0;
    for (struct addrinfo *ai = res; ai != NULL; ai = ai->ai_next) {
        sock = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (sock < 0) {
            last_err = errno;
            continue;
        }
        int nodelay = 1;
        int nd_rc = setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        if (s_verbose && nd_rc != 0) {
            ESP_LOGW(TAG, "TCP_NODELAY failed: errno=%d", errno);
        }
        int flags = fcntl(sock, F_GETFL, 0);
        if (flags >= 0) {
            fcntl(sock, F_SETFL, flags | O_NONBLOCK);
        }
        int crc = connect(sock, ai->ai_addr, ai->ai_addrlen);
        if (crc < 0 && errno == EINPROGRESS) {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(sock, &wfds);
            struct timeval tv = { .tv_sec = 4, .tv_usec = 0 };
            int sr = select(sock + 1, NULL, &wfds, NULL, &tv);
            if (sr > 0) {
                int so_err = 0;
                socklen_t slen = sizeof(so_err);
                if (getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &slen) == 0 && so_err == 0) {
                    crc = 0;
                } else {
                    last_err = (so_err != 0) ? so_err : errno;
                }
            } else if (sr == 0) {
                last_err = ETIMEDOUT;
            } else {
                last_err = errno;
            }
        } else if (crc < 0) {
            last_err = errno;
        }
        if (crc == 0) {
            if (flags >= 0) {
                fcntl(sock, F_SETFL, flags);
            }
            setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
            if (peer_ip != NULL && peer_ip_len > 0 && ai->ai_family == AF_INET) {
                struct sockaddr_in *sin = (struct sockaddr_in *)ai->ai_addr;
                inet_ntoa_r(sin->sin_addr, peer_ip, peer_ip_len);
            }
            break;
        }
        close(sock);
        sock = -1;
    }
    freeaddrinfo(res);
    if (sock < 0 && err_out != NULL) {
        *err_out = last_err;
    }
    return sock;
}

ssh_probe_result_t ssh_cli_probe_host(const char *host, int port,
                                      char *ip_out, size_t ip_out_len, int *err_out)
{
    if (host == NULL || host[0] == '\0' || port <= 0 || port > 65535) {
        if (err_out != NULL) {
            *err_out = EINVAL;
        }
        return SSH_PROBE_RESOLVE_FAILED;
    }
    int sock = tcp_connect_host(host, port, ip_out, ip_out_len, err_out);
    if (sock >= 0) {
        close(sock);
        return SSH_PROBE_OK;
    }
    return (sock == SSH_PROBE_RESOLVE_FAILED) ? SSH_PROBE_RESOLVE_FAILED : SSH_PROBE_CONNECT_FAILED;
}

typedef struct {
    int remote_port;
    char report[128];
} pcb_dump_arg_t;

static void dump_pcb_cb(void *ctx)
{
    pcb_dump_arg_t *arg = (pcb_dump_arg_t *)ctx;
    snprintf(arg->report, sizeof(arg->report), "pcb not found for port %d", arg->remote_port);
    for (struct tcp_pcb *pcb = tcp_active_pcbs; pcb != NULL; pcb = pcb->next) {
        if (pcb->remote_port == (u16_t)arg->remote_port) {
            err_t oerr = tcp_output(pcb);
            snprintf(arg->report, sizeof(arg->report),
                     "flags=0x%x unack=%d unsent=%d len=%u out=%d int=%u blk=%u",
                     (unsigned)pcb->flags,
                     pcb->unacked != NULL ? 1 : 0,
                     pcb->unsent != NULL ? 1 : 0,
                     pcb->unsent != NULL ? (unsigned)pcb->unsent->len : 0U,
                     (int)oerr,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
            return;
        }
    }
}

static void ssh_task(void *param)
{
    ssh_conn_params_t *p = (ssh_conn_params_t *)param;
    char msg[160];

    snprintf(msg, sizeof(msg), "Connecting to %s@%s:%d (%s)...",
             p->user, p->host, p->port, p->use_key ? "key" : "password");
    notify_status(false, msg);

    /* Load & decrypt private key BEFORE opening TCP/SSH session so more fast internal SRAM
     * is available for bcrypt_pbkdf and sshd doesn't time out during decryption. */
    ssh_key preloaded_key = NULL;
    if (p->use_key) {
        const char *kpath = (p->key_path[0] != '\0') ? p->key_path : ssh_cli_find_default_key();
        if (kpath == NULL || !file_exists(kpath)) {
            snprintf(msg, sizeof(msg), "Key file not found: %s",
                     kpath ? kpath : "/sdcard/.ssh/id_ed25519");
            notify_status(false, msg);
            goto done;
        }
        snprintf(p->key_path, sizeof(p->key_path), "%s", kpath);

        const char *passphrase = (p->password[0] != '\0') ? p->password : NULL;
        FILE *kf = fopen(kpath, "rb");
        if (kf == NULL) {
            snprintf(msg, sizeof(msg), "Cannot open key '%s' (errno=%d)", kpath, errno);
            ESP_LOGE(TAG, "%s", msg);
            notify_status(false, msg);
            goto done;
        }
        fseek(kf, 0, SEEK_END);
        long klen = ftell(kf);
        fseek(kf, 0, SEEK_SET);
        if (klen <= 0 || klen > 32768) {
            fclose(kf);
            snprintf(msg, sizeof(msg), "Invalid key size '%s': %ld bytes", kpath, klen);
            ESP_LOGE(TAG, "%s", msg);
            notify_status(false, msg);
            goto done;
        }
        char *kbuf = heap_caps_malloc((size_t)klen + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (kbuf == NULL) {
            kbuf = malloc((size_t)klen + 1);
        }
        if (kbuf == NULL) {
            fclose(kf);
            notify_status(false, "Out of memory reading key file");
            goto done;
        }
        size_t nread = fread(kbuf, 1, (size_t)klen, kf);
        fclose(kf);
        kbuf[nread] = '\0';

        if (passphrase != NULL) {
            notify_status(false, "Decrypting key...");
            vTaskPrioritySet(NULL, tskIDLE_PRIORITY);
        }
        int krc = ssh_pki_import_privkey_base64(kbuf, passphrase, NULL, NULL, &preloaded_key);
        if (passphrase != NULL) {
            vTaskPrioritySet(NULL, 3);
        }
        if (krc != SSH_OK || preloaded_key == NULL) {
            char hdr[48];
            size_t hlen = 0;
            while (hlen < nread && hlen < sizeof(hdr) - 1 &&
                   kbuf[hlen] != '\r' && kbuf[hlen] != '\n') {
                hdr[hlen] = kbuf[hlen];
                hlen++;
            }
            hdr[hlen] = '\0';
            if (passphrase != NULL && strstr(hdr, "PRIVATE KEY") != NULL) {
                snprintf(msg, sizeof(msg), "Error: Wrong passphrase");
                ESP_LOGE(TAG, "Wrong passphrase for key '%s' (rc=%d, %uB, hdr=%s)",
                         kpath, krc, (unsigned)nread, hdr);
            } else {
                snprintf(msg, sizeof(msg), "Failed to load key '%s' (rc=%d, %uB, hdr=%s)",
                         kpath, krc, (unsigned)nread, hdr[0] ? hdr : "<empty>");
                ESP_LOGE(TAG, "%s", msg);
            }
            memset(kbuf, 0, nread);
            free(kbuf);
            notify_status(false, msg);
            goto done;
        }
        memset(kbuf, 0, nread);
        free(kbuf);
    }

    char peer_ip[32] = "";
    int conn_err = 0;
    int sock = tcp_connect_host(p->host, p->port, peer_ip, sizeof(peer_ip), &conn_err);
    if (sock < 0) {
        if (preloaded_key != NULL) {
            ssh_key_free(preloaded_key);
            preloaded_key = NULL;
        }
        ssh_cli_format_probe_error((sock == SSH_PROBE_RESOLVE_FAILED) ? SSH_PROBE_RESOLVE_FAILED : SSH_PROBE_CONNECT_FAILED,
                                   p->host, p->port, conn_err, msg, sizeof(msg));
        ESP_LOGE(TAG, "%s", msg);
        notify_status(false, msg);
        goto done;
    }
    if (s_verbose) {
        snprintf(msg, sizeof(msg), "v: TCP OK -> %s:%d",
                 peer_ip[0] ? peer_ip : p->host, p->port);
        notify_verbose(msg);

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sock, &rfds);
        struct timeval ptv = { .tv_sec = 3, .tv_usec = 0 };
        int sr = select(sock + 1, &rfds, NULL, NULL, &ptv);
        if (sr > 0) {
            char bbuf[64];
            ssize_t bn = recv(sock, bbuf, sizeof(bbuf) - 1, MSG_PEEK);
            if (bn > 0) {
                bbuf[bn] = '\0';
                for (ssize_t k = 0; k < bn; k++) {
                    if (bbuf[k] == '\r' || bbuf[k] == '\n') {
                        bbuf[k] = '\0';
                        break;
                    }
                }
                snprintf(msg, sizeof(msg), "v: Banner: %s", bbuf);
                notify_verbose(msg);
            } else {
                snprintf(msg, sizeof(msg), "v: Banner recv=%d errno=%d", (int)bn, errno);
                notify_verbose(msg);
            }
        } else if (sr == 0) {
            notify_verbose("v: Banner timeout (3s, 0 bytes from server)");
        } else {
            snprintf(msg, sizeof(msg), "v: Banner select err=%d", errno);
            notify_verbose(msg);
        }
    }

    ssh_session sess = ssh_new();
    if (sess == NULL) {
        close(sock);
        notify_status(false, "ssh_new failed");
        goto done;
    }

    setenv("HOME", "/sdcard", 1);
    int log_verb = s_verbose ? SSH_LOG_FUNCTIONS : SSH_LOG_WARNING;
    long timeout_s = 15;
    bool process_cfg = false;
    ssh_options_set(sess, SSH_OPTIONS_PROCESS_CONFIG, &process_cfg);
    ssh_options_set(sess, SSH_OPTIONS_SSH_DIR, "/sdcard/.ssh");
    ssh_options_set(sess, SSH_OPTIONS_KNOWNHOSTS, "/sdcard/.ssh/known_hosts");
    ssh_options_set(sess, SSH_OPTIONS_GLOBAL_KNOWNHOSTS, "/sdcard/.ssh/known_hosts");
    ssh_options_set(sess, SSH_OPTIONS_HOST, p->host);
    ssh_options_set(sess, SSH_OPTIONS_PORT, &p->port);
    ssh_options_set(sess, SSH_OPTIONS_USER, p->user);
    ssh_options_set(sess, SSH_OPTIONS_LOG_VERBOSITY, &log_verb);
    ssh_options_set(sess, SSH_OPTIONS_TIMEOUT, &timeout_s);
    /* Pass pre-connected socket to bypass libssh's getnameinfo() call (unimplemented stub on ESP-IDF). */
    ssh_options_set(sess, SSH_OPTIONS_FD, &sock);

    notify_verbose("v: Starting SSH handshake...");
    int rc = ssh_connect(sess);
    if (rc != SSH_OK) {
        if (s_verbose) {
            pcb_dump_arg_t dump = { .remote_port = p->port };
            tcpip_callback_with_block(dump_pcb_cb, &dump, 1);
            snprintf(msg, sizeof(msg), "v: PCB %s", dump.report);
            notify_verbose(msg);

            fd_set rfds;
            FD_ZERO(&rfds);
            FD_SET(sock, &rfds);
            struct timeval ztv = { .tv_sec = 0, .tv_usec = 0 };
            int sr = select(sock + 1, &rfds, NULL, NULL, &ztv);
            char peek[16];
            ssize_t pn = (sr > 0) ? recv(sock, peek, sizeof(peek), MSG_PEEK) : 0;
            snprintf(msg, sizeof(msg), "v: On timeout select=%d peek=%d errno=%d",
                     sr, (int)pn, errno);
            notify_verbose(msg);
        }
        snprintf(msg, sizeof(msg), "SSH connect failed: %s", ssh_get_error(sess));
        ESP_LOGE(TAG, "%s", msg);
        notify_status(false, msg);
        goto cleanup_session;
    }
    notify_verbose("v: SSH handshake OK");

    if (p->use_key) {
        notify_verbose("v: Authenticating with key...");
        rc = ssh_userauth_publickey(sess, NULL, preloaded_key);
        ssh_key_free(preloaded_key);
        preloaded_key = NULL;
        if (rc != SSH_AUTH_SUCCESS) {
            snprintf(msg, sizeof(msg), "SSH key auth failed: %s", ssh_get_error(sess));
            ESP_LOGE(TAG, "%s", msg);
            notify_status(false, msg);
            goto cleanup_disconnect;
        }
    } else {
        notify_verbose("v: Authenticating with password...");
        rc = ssh_userauth_password(sess, NULL, p->password);
        if (rc != SSH_AUTH_SUCCESS) {
            snprintf(msg, sizeof(msg), "SSH auth failed: %s", ssh_get_error(sess));
            ESP_LOGE(TAG, "%s", msg);
            notify_status(false, msg);
            goto cleanup_disconnect;
        }
    }
    notify_verbose("v: Auth OK, opening channel...");

    ssh_channel ch = ssh_channel_new(sess);
    if (ch == NULL) {
        notify_status(false, "ssh_channel_new failed");
        goto cleanup_disconnect;
    }

    rc = ssh_channel_open_session(ch);
    if (rc != SSH_OK) {
        snprintf(msg, sizeof(msg), "SSH open session failed: %s", ssh_get_error(sess));
        notify_status(false, msg);
        goto cleanup_channel;
    }
    notify_verbose("v: Channel open, requesting PTY (xterm-256color)...");

    /* Explicitly specify RFC 4254 PTY modes instead of inheriting ESP32 console ttyopts. */
    static const unsigned char pty_modes[] = {
        1,  0, 0, 0, 0x03, /* VINTR  = ^C */
        3,  0, 0, 0, 0x7F, /* VERASE = DEL */
        4,  0, 0, 0, 0x04, /* VEOF   = ^D */
        36, 0, 0, 0, 1,    /* ICRNL  = 1 */
        50, 0, 0, 0, 1,    /* ISIG   = 1 */
        51, 0, 0, 0, 1,    /* ICANON = 1 */
        53, 0, 0, 0, 1,    /* ECHO   = 1 */
        54, 0, 0, 0, 1,    /* ECHOE  = 1 */
        55, 0, 0, 0, 1,    /* ECHOK  = 1 */
        70, 0, 0, 0, 1,    /* OPOST  = 1 */
        72, 0, 0, 0, 1,    /* ONLCR  = 1 */
        0                  /* TTY_OP_END */
    };
    rc = ssh_channel_request_pty_size_modes(ch, "xterm-256color", VT100_COLS, VT100_ROWS, pty_modes, sizeof(pty_modes));
    if (rc != SSH_OK) {
        ESP_LOGW(TAG, "request_pty failed: %s", ssh_get_error(sess));
        notify_verbose("v: request_pty FAILED");
    } else {
        notify_verbose("v: PTY OK, requesting shell...");
    }

    rc = ssh_channel_request_shell(ch);
    if (rc != SSH_OK) {
        snprintf(msg, sizeof(msg), "SSH shell request failed: %s", ssh_get_error(sess));
        notify_status(false, msg);
        goto cleanup_channel;
    }
    notify_verbose("v: Shell OK");

    save_profile_nvs(p);
    snprintf(s_cur_host, sizeof(s_cur_host), "%s", p->host);
    s_connected = true;

    snprintf(msg, sizeof(msg), "Connected: %s@%s:%d (%s)",
             p->user, p->host, p->port, p->use_key ? "key" : "pw");
    notify_status(true, msg);

    if (s_tx_queue != NULL) {
        xQueueReset(s_tx_queue);
    }

    char raw_buf[512];
    char tx_buf[64];
    int64_t err_since_us = 0;
    bool link_wait_notified = false;
    const int64_t grace_us = 30LL * 1000LL * 1000LL; /* Hold session up to 30s on link drop */

    while (!s_stop_req) {
        if (!ssh_channel_is_open(ch) || ssh_channel_is_eof(ch)) {
            if (!eth_mgr_is_connected() && !wifi_mgr_is_connected()) {
                if (err_since_us == 0) {
                    err_since_us = esp_timer_get_time();
                }
                if (!link_wait_notified) {
                    notify_status(true, "Link lost - holding SSH up to 30s...");
                    link_wait_notified = true;
                }
                if ((esp_timer_get_time() - err_since_us) < grace_us) {
                    vTaskDelay(pdMS_TO_TICKS(200));
                    continue;
                }
            }
            break;
        }

        size_t tx_len = 0;
        while (s_tx_queue != NULL && tx_len < sizeof(tx_buf)) {
            char b;
            if (xQueueReceive(s_tx_queue, &b, 0) == pdTRUE) {
                tx_buf[tx_len++] = b;
            } else {
                break;
            }
        }
        if (tx_len > 0) {
            int written = ssh_channel_write(ch, tx_buf, (uint32_t)tx_len);
            if (written == SSH_ERROR) {
                if (!eth_mgr_is_connected() && !wifi_mgr_is_connected()) {
                    if (err_since_us == 0) {
                        err_since_us = esp_timer_get_time();
                    }
                    if (!link_wait_notified) {
                        notify_status(true, "Link lost - holding SSH up to 30s...");
                        link_wait_notified = true;
                    }
                    if ((esp_timer_get_time() - err_since_us) < grace_us) {
                        vTaskDelay(pdMS_TO_TICKS(200));
                        continue;
                    }
                }
                break;
            }
        }

        int n = ssh_channel_read_nonblocking(ch, raw_buf, sizeof(raw_buf) - 1, 0);
        if (n > 0) {
            err_since_us = 0;
            link_wait_notified = false;
            raw_buf[n] = '\0';
            if (s_data_cb != NULL) {
                s_data_cb(raw_buf, (size_t)n);
            }
        } else if (n == SSH_EOF) {
            break;
        } else if (n == SSH_ERROR) {
            if (!eth_mgr_is_connected() && !wifi_mgr_is_connected()) {
                if (err_since_us == 0) {
                    err_since_us = esp_timer_get_time();
                }
                if (!link_wait_notified) {
                    notify_status(true, "Link lost - holding SSH up to 30s...");
                    link_wait_notified = true;
                }
                if ((esp_timer_get_time() - err_since_us) < grace_us) {
                    vTaskDelay(pdMS_TO_TICKS(200));
                    continue;
                }
            }
            break;
        }

        int ne = ssh_channel_read_nonblocking(ch, raw_buf, sizeof(raw_buf) - 1, 1);
        if (ne > 0) {
            raw_buf[ne] = '\0';
            if (s_data_cb != NULL) {
                s_data_cb(raw_buf, (size_t)ne);
            }
        }

        if (n == 0 && ne == 0 && tx_len == 0) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }

cleanup_channel:
    s_connected = false;
    s_cur_host[0] = '\0';
    ssh_channel_close(ch);
    ssh_channel_free(ch);
cleanup_disconnect:
    ssh_disconnect(sess);
cleanup_session:
    if (preloaded_key != NULL) {
        ssh_key_free(preloaded_key);
        preloaded_key = NULL;
    }
    ssh_free(sess);
    notify_status(false, "SSH session closed");
done:
    memset(p->password, 0, sizeof(p->password));
    free(p);
    ssh_cli_profile_t next_profile;
    bool start_next = false;
    portENTER_CRITICAL(&s_pending_mux);
    s_stop_req = false;
    if (s_has_pending_profile) {
        next_profile = s_pending_profile;
        s_has_pending_profile = false;
        start_next = true;
    }
    s_running = false;
    portEXIT_CRITICAL(&s_pending_mux);
    if (start_next) {
        ssh_cli_connect_profile(&next_profile);
    }
    vTaskDelete(NULL);
}

static esp_err_t start_ssh_task(ssh_conn_params_t *p)
{
    portENTER_CRITICAL(&s_pending_mux);
    if (s_running) {
        portEXIT_CRITICAL(&s_pending_mux);
        memset(p->password, 0, sizeof(p->password));
        free(p);
        return ESP_ERR_INVALID_STATE;
    }
    s_stop_req = false;
    s_running = true;
    portEXIT_CRITICAL(&s_pending_mux);

    BaseType_t ok = xTaskCreate(ssh_task, "ssh_cli", 24 * 1024, p, 3, NULL);
    if (ok != pdPASS) {
        memset(p->password, 0, sizeof(p->password));
        free(p);
        portENTER_CRITICAL(&s_pending_mux);
        s_running = false;
        portEXIT_CRITICAL(&s_pending_mux);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void ssh_cli_init(ssh_cli_data_cb_t data_cb, ssh_cli_status_cb_t status_cb)
{
    s_data_cb = data_cb;
    s_status_cb = status_cb;
    if (s_tx_queue == NULL) {
        s_tx_queue = xQueueCreate(256, sizeof(char));
    }
    ssh_init();
}

esp_err_t ssh_cli_connect(const char *host, int port, const char *user, const char *password)
{
    if (host == NULL || host[0] == '\0' || user == NULL || user[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    ssh_conn_params_t *p = calloc(1, sizeof(ssh_conn_params_t));
    if (p == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(p->host, sizeof(p->host), "%s", host);
    p->port = (port > 0) ? port : 22;
    snprintf(p->user, sizeof(p->user), "%s", user);
    p->use_key = false;
    snprintf(p->password, sizeof(p->password), "%s", password ? password : "");
    return start_ssh_task(p);
}

esp_err_t ssh_cli_connect_key(const char *host, int port, const char *user,
                              const char *key_path, const char *passphrase)
{
    if (host == NULL || host[0] == '\0' || user == NULL || user[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    ssh_conn_params_t *p = calloc(1, sizeof(ssh_conn_params_t));
    if (p == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(p->host, sizeof(p->host), "%s", host);
    p->port = (port > 0) ? port : 22;
    snprintf(p->user, sizeof(p->user), "%s", user);
    p->use_key = true;
    snprintf(p->key_path, sizeof(p->key_path), "%s", key_path ? key_path : "");
    snprintf(p->password, sizeof(p->password), "%s", passphrase ? passphrase : "");
    return start_ssh_task(p);
}

esp_err_t ssh_cli_connect_profile(const ssh_cli_profile_t *profile)
{
    if (profile == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_pending_mux);
    if (s_running) {
        s_pending_profile = *profile;
        s_has_pending_profile = true;
        s_stop_req = true;
        portEXIT_CRITICAL(&s_pending_mux);
        return ESP_OK;
    }
    portEXIT_CRITICAL(&s_pending_mux);
    if (profile->use_key) {
        return ssh_cli_connect_key(profile->host, profile->port, profile->user,
                                   profile->key_path, profile->password);
    }
    return ssh_cli_connect(profile->host, profile->port, profile->user, profile->password);
}

esp_err_t ssh_cli_send(const char *data, size_t len)
{
    if (!s_connected || s_tx_queue == NULL || data == NULL || len == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t pushed = 0;
    for (size_t i = 0; i < len; i++) {
        if (xQueueSend(s_tx_queue, &data[i], 0) == pdTRUE) {
            pushed++;
        } else {
            break;
        }
    }
    return (pushed == len) ? ESP_OK : ESP_ERR_NO_MEM;
}

void ssh_cli_disconnect(void)
{
    portENTER_CRITICAL(&s_pending_mux);
    s_has_pending_profile = false;
    s_stop_req = true;
    portEXIT_CRITICAL(&s_pending_mux);
}

bool ssh_cli_is_connected(void)
{
    return s_connected;
}

const char *ssh_cli_get_host(void)
{
    return s_cur_host;
}
