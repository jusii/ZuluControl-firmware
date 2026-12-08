# ZuluControl on Seeed XIAO ESP32-S3, XIAO ESP32-C3, and ESP32-C3 SuperMini

ZuluControl-firmware for the XIAO ESP32-S3, XIAO ESP32-C3 and ESP32-C3 SuperMini
builds with ESP-IDF 5.5. It replaces the Pico W next to a ZuluSCSI, speaks the
same I2C protocol and serves the same web pages.

## Hardware

The ZuluSCSI is the I2C master, and this board is the slave at 0x45 (400 kHz,
with a 100 kHz fallback).

| ZuluSCSI Blaster header | XIAO ESP32-S3 | XIAO ESP32-C3 | ESP32-C3 SuperMini |
|---|---|---|---|
| GND (J307 square pad) | GND | GND | GND |
| SCL | D10 (GPIO9) | D10 (GPIO10) | GPIO4 |
| SDA | D9 (GPIO8) | D9 (GPIO9) | GPIO3 |

Both XIAO boards use the same pads on the XIAO footprint. On the XIAO C3, D9 also
connects to the BOOT button. Keep SDA high when the C3 comes out of reset
for normal boot. Check shared power-on and a C3-only reset with the ZuluSCSI
running.

The XIAO C3's onboard charge LED has no firmware control. Connect the supplied
antenna to its U.FL connector for WiFi.

Do not connect the XIAO's 3V3 pad: it is a regulator output. Power the board in
one of two ways:

- from its own USB-C, or
- through a diode into the 5V pad (anode at the supply).

The 5V pad is USB VBUS itself, so never feed it while USB is also plugged in.

Both chips use I2C port 0 as the slave. The S3 has a second port available
for a display bus.

## Build

For the default ESP32-S3 target:

```sh
. $IDF_PATH/export.sh
cd esp32
idf.py build uf2-app
```

For XIAO ESP32-C3, use a separate build directory and configuration:

```sh
IDF_TARGET=esp32c3 idf.py -B build-esp32c3 \
    -D SDKCONFIG=build-esp32c3/sdkconfig build uf2-app
```

For ESP32-C3 SuperMini, add the SuperMini defaults in a separate directory:

```sh
IDF_TARGET=esp32c3 idf.py -B build-esp32c3/supermini-profile \
    -D SDKCONFIG=build-esp32c3/supermini-profile/sdkconfig \
    -D 'SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.supermini' \
    build uf2-app
```

The XIAO S3 defaults to 8 MB of flash and both C3 builds default to 4 MB. All
use two OTA slots. The build produces two files in its build directory:

- `zulucontrol.bin`: the application image, for HTTP updates and
  `esptool`.
- `uf2-app.bin`: the same image as a UF2 for the selected chip. Copy it to the
  ZuluSCSI's SD card as `zulucontrol.uf2` for an update over I2C.

The web pages come from `../resources` and `../src/index_html.in`, which the
Pico build also uses. The ESP build reads them and leaves them untouched.

Wi-Fi modem sleep is on by default, which lowers the average current. For the
most prompt replies turn it off: `idf.py menuconfig`, then ZuluControl, then
"Wi-Fi modem sleep" (`CONFIG_ZC_WIFI_POWER_SAVE`). With `-B` builds, pass the
same `-B` and `-D SDKCONFIG=...` options to `menuconfig`.

## Flashing and updates

The first flash goes over USB:

```
idf.py -p /dev/ttyACM0 flash
```

For ESP32-C3, add `-B` with the build directory for your board. Use the
matching image for updates because both C3 variants share the same UF2 family.

This writes the bootloader, the partition table, the OTA data and the app.
After that, there are two ways to update:

- **HTTP:** POST the `.bin` or the UF2 to `/fw_upgrade.cgi`, which is the page
  at `/fw_upgrade.html`. For example:
  `curl --data-binary @build/zulucontrol.bin http://<board>/fw_upgrade.cgi`.
- **I2C:** at boot, the ZuluSCSI pushes any `zulucontrol*.uf2` on its card, as
  it does for the Pico.
  - A UF2 for another chip (a Pico build, say) is refused at its first chunk.
    The ZuluSCSI retries it three times, aborts, and leaves the file on the card.
  - The push only happens when the board answered the ZuluSCSI's first probe at
    its boot, so a board powered together with the ZuluSCSI misses it. A warm
    reboot of the ZuluSCSI (for example leaving USB mass-storage mode) pushes
    the file.

Every update is written to the inactive OTA slot. `esp_ota_end()` then checks
the image, including its appended SHA-256, before the slot is made the boot
slot.

The new image boots on probation (bootloader rollback is enabled). It is
confirmed once the ZuluSCSI acknowledges the board's IP address, which proves
that I2C, the handshake and WiFi all work. If the image reboots before that,
the bootloader goes back to the previous one.

The image's SHA-256, as `/health` reports it, is the last 32 bytes of
`zulucontrol.bin`:

```
tail -c 32 build/zulucontrol.bin | xxd -p -c 32
```

## Web interface

The Pico build's routes, unchanged:

- `/`
- `/version`
- `/status`
- `/filenames?scsiId=`
- `/images?scsiId=`
- `/image?scsiId=&imageName=`
- `/eject?scsiId=`
- `/insertMedia?scsiId=`
- `/nextImage?scsiId=`
- `/deviceList`
- `POST /fw_upgrade.cgi`

The JSON files those routes name (for example `/status.json`) are also served
directly.

Added for this port:

- `/rescan` asks the ZuluSCSI to rescan its SD card: images, `Create_` files
  and `zuluscsi.ini`.
  - On success it returns `{"status": "ok", "generation": N, "result": R}`. N is
    the generation of the last rescan the ZuluSCSI completed. The new rescan is
    done when `/status` shows a `rescanGeneration` above N.
  - A ZuluSCSI without the WebUI rescan command never acks the request. The
    route then answers 504 after 2 s.
- `/health` returns JSON with:
  - the handshake state, the device type and the IP-ack state;
  - the WiFi link and RSSI;
  - uptime, the reset reason, and free and minimum heap;
  - the running slot, its OTA state and the image and ELF SHA-256;
  - the I2C link counters.
- `/log` returns the first 8 KB logged since boot and the latest 16 KB, as text.
  - The WiFi credentials are never logged: the controller does not print them,
    and the WiFi driver's own log, which names the network, is limited to
    warnings.
  - The credentials arrive from the ZuluSCSI at every boot. They are held in
    RAM only (`WIFI_STORAGE_RAM`), never in flash.

## Layout

- `core/`: no ESP-IDF in it; it builds on the host too.
  - `zc_link`: the slave side of the protocol, run from the interrupt.
    - Receive: a stream parser. A message may span several write transactions;
      a read discards an incomplete one.
    - Reply: the queued packet's 3-byte header, then its payload in bursts of
      at most 8 bytes, or a NOOP when nothing is queued.
  - `zc_controller`: `src/main.cpp` of the Pico build, ported. It holds the
    state machine, the message handlers, the caches and the CGI logic.
  - `zc_fwimage`: the update stream, for a raw image or a UF2.
- `main/`: the ESP-IDF side.
  - `zc_i2c_slave`: the IDF slave driver (version 2) sets up the controller and
    collects writes. The reply is written to the TX FIFO from the request
    callback, in the interrupt. The interrupt path is IRAM-safe, so a flash
    write never stretches the bus.
  - The rest: WiFi, the web server, OTA, and the log buffers.
  - The slave starts before WiFi at boot. On the S3 its interrupt runs on core
    1 and the controller loop, WiFi and the web server run on core 0. All run
    on core 0 on the C3.
- `test/`: host tests. Run them with `make`.
  - They cover the link and the firmware stream on their own.
  - They also run the whole controller against the ZuluSCSI master's WebUI
    code, ported statement for statement where it touches the wire, over a
    simulated bus. The scenarios are:
    - the handshake and status JSON longer than one Wire buffer;
    - media control, filenames, images and the device list;
    - rescan with and without server support;
    - a server reboot and a lost subscription;
    - a cold boot together with the server;
    - WiFi loss;
    - firmware pushes, accepted and refused.
  - `make c3` runs the tests with C3 image validation. `make real` and
    `make real-c3` also check each target's UF2 against its `.bin`.

## Differences from the Pico build

- **Queue reset:** a reset keeps the packet whose header the master has already
  read, so the master never reads a payload that has no header. Outgoing
  payloads are cut at 512 bytes, the server's limit.
- **Credentials arriving late:** a WiFi SSID or password that arrives after WiFi
  is up is ignored. On the Pico such a late reply to a fetch sent the board
  back into the handshake, where it waited for a WIFI_CONNECT that never came.
- **WiFi retries:** the ESP32 retries an initial or lost connection after 5 s
  using the credentials from ZuluSCSI. Each attempt gives association up to
  20 s, then DHCP up to 15 s. WPA3 SAE supports both password element
  derivation methods.
- **Server reboot:** when the server reboots and sends the same network again,
  the board keeps its WiFi association instead of reconnecting.
- **Image iteration:** the `/nextImage` iteration holds every image the server
  sends. The Pico's one-entry queue dropped all but the first.
- **Log lines:** the network name is not in the log lines sent to the server
  ("Connecting to secured WiFi network.").
- **Version JSON:** `/version` reports `esp32s3` or `esp32c3` in
  `clientPlatform`.
