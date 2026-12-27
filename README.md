# f570c_term — JC1060F570C Standalone SSH Terminal

A standalone local CLI and SSH terminal firmware for the **GUITION JC1060F570C** (ESP32-S31NRV16, 7" 1024×600 RGB LCD, GT911 capacitive touch, 16 MB Flash, 16 MB PSRAM, microSD, onboard IP101 10/100 Mbps Ethernet), built with **ESP-IDF v6.1.1** and **LVGL 9**.

## Features

- **VT100 / xterm-256color Terminal Emulator**
  - **120 × 30** character grid with `6×16 px` cell geometry (`font_cjk_mono_12` metrics) and direct cell rendering (full `#` character support)
  - Built-in unified CJK monospace bitmap font (`font_cjk_mono_12`, based on `Noto Sans Mono CJK SC`, 12 px, 1 bpp): ASCII, box-drawing characters, Hiragana, Katakana, Bopomofo, Hangul Compatibility Jamo, Hangul Syllables (`U+AC00–D7A3`), CJK Unified Ideographs (`U+4E00–9FFF`), and fullwidth forms
  - 256-color foreground/background support (mapped to 16 ANSI colors), reverse video (`SGR 7/27`), `ECH`, reverse scroll / insert & delete line (`ESC M`, `CSI L/M/S/T`), and alternate screen buffer (`CSI ? 1049/47/1047`) for smooth `less` / `htop` / TUI rendering
  - 120-row PSRAM scrollback buffer with touch scrolling and always-on scrollbar
- **SSH Client (`libssh`)**
  - Supports `ssh [-v] user@host[:port] [password]` and `sshkey user@host[:port] [key_path]` (space-separated port syntax is also accepted)
  - Automatic key authentication when `/sdcard/.ssh/id_ed25519`, `id_ecdsa`, or `id_rsa` is present
  - Passphrase-protected OpenSSH private key support (decrypted in fast internal SRAM prior to TCP/SSH handshake; passphrases are never saved to NVS)
  - Host/port reachability pre-check before prompting for a passphrase or password, with clear error messages (`Host not found`, `connection refused`, `timeout`)
  - Masked passphrase input dialog (touch keyboard and BLE keyboard supported) when connecting from the header **SSH** saved-hosts menu
  - Hidden interactive password/passphrase prompt in CLI mode (no echo, zeroed after use, never stored in command history)
  - Lightweight built-in UDP **mDNS (`.local`)** resolver for hostnames such as `host.local` (single-label hostnames automatically fall back to `<host>.local`)
  - Up to 6 saved SSH host profiles persisted in NVS, accessible via the header **SSH** button (can switch hosts even while connected)
  - 30-second link-drop grace period to preserve active SSH sessions across brief Ethernet cable unplugs
- **Networking (Ethernet + Wi-Fi)**
  - Onboard **IP101 10/100 Mbps RMII Ethernet** with custom L2 netif glue and a 30-second IP/socket keep-alive grace period on link loss
  - **Wi-Fi STA** with power-save disabled (`WIFI_PS_NONE`) for lower latency, AP scanner modal, and NVS credential persistence
  - Interactive header toggles to choose between Ethernet and Wi-Fi as the active route
- **BLE HID Keyboard Input**
  - NimBLE HID host with bonding (`sm_bonding`, Secure Connections, LTK/IRK persistence in NVS) for automatic reconnect on power-up
  - Selectable **US (ANSI 104, default)** and **JIS (106/109)** keyboard layouts via the header pill button or `kbd` command (saved in NVS)
  - Key repeat, Ctrl codes, VT100 arrow/navigation keys, and an optional 5-row on-screen touch keyboard with persistent number row
- **Local Shell & SD Card Utilities**
  - Line editing (`Left`/`Right`, `Home`/`Ctrl+A`, `End`/`Ctrl+E`, `Delete`, `Ctrl+C`, `Ctrl+L`), 16-entry command history (`Up`/`Down`), and **Tab filename completion** against `/sdcard`
  - Load custom LVGL `.bin` fonts from the SD card into PSRAM (`font load <path>`) with NVS auto-load on boot
- **Header UI**
  - Dynamic **SSH** host button (truncates long hostnames with `...`)
  - **LAN** status/route button with custom topology icon
  - Unified **Wi-Fi** split pill (route toggle + 4-char SSID with `...` truncation | AP list)
  - Unified **BT + Layout** split pill (BLE device picker + `US`/`JIS` layout selector)
  - **Brightness** icon with floating 5–100% PWM backlight slider
  - On-screen **Keyboard** toggle

## Hardware Notes (JC1060F570C)

- **Backlight PWM**: `GPIO 52` (Note: `guition_boards 0.1.4` incorrectly defines `GPIO 17` as the backlight pin; `GPIO 17` is actually the Ethernet PHY reset pin.)
- **Ethernet RMII Pinout**:

| Signal | GPIO |
| --- | --- |
| `REF_CLK` | `13` |
| `TX_EN` | `12` |
| `TXD0` / `TXD1` | `8` / `9` |
| `CRS_DV` | `15` |
| `RXD0` / `RXD1` | `19` / `18` |
| `MDC` | `53` |
| `MDIO` | `10` |
| `PHY_RST` | `17` |

- **Flash Partition Layout** (`partitions.csv`, 16 MB Flash):
  - `nvs`: `0x9000` (`0x6000`)
  - `phy_init`: `0xf000` (`0x1000`)
  - `factory`: `0x10000` (`0x800000` — 8 MB)
- **Compiler Optimization**: `CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`) is enabled for responsive rendering and significantly faster `bcrypt_pbkdf` decryption of passphrase-protected SSH keys.

## Build & Flash

Prerequisites: **ESP-IDF v6.1.1** installed for target `esp32s31`.

```bash
# Export your ESP-IDF environment first, e.g.:
. "$IDF_PATH/export.sh"

# Build
idf.py build

# Flash and monitor
idf.py -p /dev/ttyACM0 flash monitor
```

If flashing directly with `esptool`:

```bash
cmake --build build --target app
(cd build && python -m esptool --chip esp32s31 -p /dev/ttyACM0 -b 460800 \
    --before default-reset --after hard-reset write-flash @flash_args)
```

If flashing a pre-built merged release binary from GitHub Releases:

```bash
esptool --chip esp32s31 -p /dev/ttyACM0 -b 460800 write-flash 0x0 f570c_term-v1.0.0-merged.bin
```

## Local CLI Commands

| Command | Description |
| --- | --- |
| `help` | Show available commands |
| `clear` | Clear the terminal screen |
| `info` | Show chip, RAM/PSRAM, display, backlight, and uptime info |
| `bl <0-100>` | Set backlight brightness percentage |
| `ls [-l] [dir]` | List files in `/sdcard` or `/sdcard/<dir>` (`-l` shows permissions/size) |
| `cat <file>` | Print up to 4096 bytes of a file from `/sdcard` |
| `kbd [us\|jis]` | Show or switch BLE keyboard layout (saved to NVS) |
| `font [list\|load <file>\|reset]` | Manage external LVGL `.bin` fonts in `/sdcard/fonts/` |
| `bt scan` / `bt status` | Scan/connect BLE HID keyboard or show status |
| `wifi scan` / `wifi status` | Scan Wi-Fi APs or show connection status |
| `wifi connect <idx\|ssid> <pass>` | Connect to Wi-Fi by scan index or SSID |
| `wifi disconnect` | Disconnect Wi-Fi |
| `ping <host\|ip>` | Send 4 ICMP echo requests |
| `ssh [-v] <user@host[:port]> [pw]` | Connect via SSH (auto-uses `/sdcard/.ssh/id_*` if no password arg is given) |
| `sshkey <user@host[:port]> [key]` | Connect via SSH using a private key file |
| `ssh_exit` | Disconnect the active SSH session |

## Custom SD Card Fonts

You can place uncompressed LVGL binary fonts (`.bin`, 12 px, 1 bpp recommended) under `/sdcard/fonts/` and load them at runtime:

```bash
# Example using lv_font_conv
npx lv_font_conv --font YourFont.ttf --size 12 --bpp 1 --format bin --no-compress \
    --range 0x20-0x7E,0xAC00-0xD7A3 -o ko_mono_12.bin
```

Then run on the terminal:

```text
font list
font load fonts/ko_mono_12.bin
font reset   # Revert to built-in font_cjk_mono_12
```

## Project Layout

```text
.
├── CMakeLists.txt
├── version.txt             # Firmware version (embedded via PROJECT_VER)
├── partitions.csv          # 8 MB factory partition on 16 MB Flash
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml   # Managed dependencies (lvgl, libssh, guition_boards, etc.)
│   ├── terminal.c          # LVGL UI, modals, local shell, SD font loader, on-screen keyboard
│   ├── vt100.c / vt100.h   # VT100/xterm-256color parser and PSRAM scrollback buffer
│   ├── ssh_cli.c / ssh_cli.h # libssh client, key preload/decryption, mDNS resolver, NVS profiles
│   ├── ble_kbd.c / ble_kbd.h # NimBLE HID keyboard host, bonding, US/JIS keymaps, auto-reconnect
│   ├── esp_hid_gap.c / .h  # ESP HID GAP helper
│   ├── eth_mgr.c / eth_mgr.h # IP101 RMII Ethernet manager with 30s link-drop grace
│   ├── wifi_mgr.c / wifi_mgr.h # Wi-Fi STA manager (WIFI_PS_NONE) and ICMP ping
│   └── font_cjk_mono_12.c  # Built-in 12 px CJK monospace bitmap font
└── README.md
```

## Dependencies

Managed via ESP-IDF Component Manager (`main/idf_component.yml`):

- `guition-jc/guition_boards`
- `espressif/esp_board_manager`
- `espressif/esp_lvgl_port` (`~2.8.0`)
- `lvgl/lvgl` (`9.6.1`)
- `david-cermak/libssh` (`0.12.2`)
