# Quick Start

## What you need
- AirBridge hardware: the PCB, or a hand-wired XIAO ESP32-S3 Plus with or
  without SD. See [hardware.md](hardware.md) for variants and which features
  need SD.
- AirSense 10 with edge connector access
- A computer with Chrome or Edge and a USB data cable

## Wiring

PCB: [hardware_pcb.md](hardware_pcb.md).
Hand-wired: [hardware_wiring.md](hardware_wiring.md).

## Flash firmware

Connect the board over USB. M5Stamp Pico needs a 3.3 V USB-to-serial adapter.
Open the [AirBridge USB installer](https://airbridge.empeka.pl/install/) in
Chrome or Edge, select your board and choose **Connect via USB**.

For manual installation, extract the `-initial.zip` for your board from the
[latest release](https://github.com/m-kozlowski/airbridge/releases/latest)
and flash the `-initial.bin` at address `0x0` with
[ESPWebTool](https://esptool.spacehuhn.com/).

### Build from source instead

Install PlatformIO and check out the matching release tag.

XIAO with SD (PCB or hand-wired):

```bash
pio run -e xiao-esp32s3-plus-sdmmc4 -t upload
```

XIAO without SD:

```bash
pio run -e xiao-esp32s3-plus -t upload
```

M5Stamp Pico (legacy):

```bash
pio run -e m5stamp-pico -t upload
```

## Configure WiFi

On a fresh installation, connect to the `airbridge_...` WiFi access point
(password `airbridge`) and open `http://192.168.4.1/`.

Log in with username `admin` and password `airbridge`. Follow the wizard to
set up WiFi, check the AirSense connection and set the time.

On boards with SD support, **Sync** lets you choose which destinations to
configure. Leave all unchecked to skip this step.

For each destination, select **Enabled** and enter the connection details.
You can use **Test connection** before choosing **Save & next**.

Set your Web UI credentials under **Access** and choose **Finish**. You can
reopen the wizard from **Config > Initial setup**.

When flashing with PlatformIO, you can instead copy `provision.env.example`
to `provision.env` and fill in your WiFi credentials before flashing. These
settings are applied automatically after the USB upload.

## Verify it works

Once connected to your WiFi, open `http://airbridge.local/` (mDNS). If you
changed `hostname`, use `http://<hostname>.local/` instead. `http://airbridge/`
also works if your router resolves DHCP hostnames. If the name does not
resolve, use the device IP from your router's DHCP leases.

The **Dashboard** should show the AirSense name and serial number. With the
AirSense powered on, connected, and not running therapy, its state is
`IDLE`.

See [Configuration](configuration.md) for available settings.
