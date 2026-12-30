# Quick Start

## What you need
- AirBridge hardware in any of the [supported variants](hardware.md#variants)
- AirSense 10 with edge connector access
- A computer with Chrome or Edge and a USB data cable

## Wiring

Follow the guide linked for your variant in [hardware.md](hardware.md#variants).

## Flash firmware

Connect the board over USB. A board without a USB port needs a 3.3 V
USB-to-serial adapter.
Open the [AirBridge USB installer](https://airbridge.empeka.pl/install/) in
Chrome or Edge, select your board and choose **Connect via USB**.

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

## Verify it works

Once connected to your WiFi, open `http://airbridge.local/` (mDNS). If you
changed `hostname`, use `http://<hostname>.local/` instead. `http://airbridge/`
also works if your router resolves DHCP hostnames. If the name does not
resolve, use the device IP from your router's DHCP leases.

The **Dashboard** should show the AirSense name and serial number, and
**Standby** when therapy is not running.

See [Configuration](configuration.md) for available settings.

## Without the web installer

**Release image:** extract the `-initial.zip` for your board from the
[latest release](https://github.com/m-kozlowski/airbridge/releases/latest)
and flash the `-initial.bin` at address `0x0`.

**From source:** with PlatformIO, use the build env listed for your variant in
[hardware.md](hardware.md#variants):

```bash
pio run -e <build-env> -t upload
```

To set up WiFi during the upload, copy `provision.env.example` to
`provision.env` and fill it in first.
