<h1 id="airbridge">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/branding/airbridge-logo-dark-bg.svg">
    <img src="docs/branding/airbridge-logo-light-bg.svg" alt="AirBridge" width="320">
  </picture>
</h1>

<!-- pages:home:start -->
ESP32 bridge for ResMed AirSense 10 CPAP.

Record therapy and oximetry on microSD, view sleep reports in your browser
and sync your data over WiFi.

Using an AirSense 11? See [AirCANnect](https://github.com/m-kozlowski/aircannect).

![AirBridge feeding oximetry](docs/screenshots/airbridge-demo.jpg)

## What it does

- **Web UI** - adjust therapy settings, view live pressure and flow waveforms, and manage oximeters.
- **Sleep reports** - review nightly summaries in your browser. With microSD, explore long-term trends or zoom in on a single breath. See events, flow, pressure, leaks, SpO2 and pulse on the same timeline.
- **SD recording** - save therapy sessions in Air10 EDF format on [SD-capable hardware](docs/hardware.md#what-needs-sd). Sync automatically after therapy or on demand.
- **Network sync** - copy recordings to a NAS or computer via **SMB** or **NFS**.
- **Cloud sync** - upload to **SleepHQ**, **Aerivue** and **Breathing Room**.
- **Oximetry** - feeds SpO2/pulse into AirSense for native SAD.edf recording. BLE (Nonin 3150, O2Ring, O2Ring-S, Checkme O2 / O2 Max, POD-1W, S5W, WS20A, generic PLX/HR sensors) and UDP for integrating unsupported devices.
- **WireGuard VPN** - sync with your home NAS while traveling. On ESP32-S3 boards, AirBridge can connect to the VPN automatically when away from home WiFi.
- **Time sync** - set the ResMed clock automatically from NTP while the machine is idle, or sync the AirBridge and ResMed clocks manually in either direction.
- **ResMed firmware** - upload and flash firmware over WiFi; keep images and save firmware dumps on SD-capable hardware.
- **TCP-UART bridge** - send commands to AirSense over WiFi.
<!-- pages:home:end -->

## First setup

Follow the [Quick Start](docs/quickstart.md) to wire your board and
[install AirBridge over USB](https://airbridge.empeka.pl/install/).
On a fresh installation, connect to its `airbridge_...` WiFi network
(password `airbridge`), open `http://192.168.4.1/`, and complete the setup wizard.
Default Web UI login: `admin` / `airbridge`.

For HTTP integrations, see the [HTTP API reference](docs/http_api.md).

## Related tools

[airbreak-plus](https://github.com/m-kozlowski/airbreak-plus/tree/master/python/) contains Python tools for direct serial/TCP interaction:

- `python/resmed_flash.py -p tcp:airbridge` - flash AirSense firmware
- `python/resmed_config.py -p tcp:airbridge` - read/write AirSense settings

Both support serial (`-p /dev/ttyUSB0`) and TCP (`-p tcp:hostname`) with `--tcp-mode=raw|transparent|text`.

## Screenshots

| Dashboard | Edf Sync | Charts |
|---|---|---|
| ![Dashboard](docs/screenshots/dashboard.png) | ![Sync](docs/screenshots/sync.png) | ![Charts](docs/screenshots/report_charts.png) |

| Sleep Report | Clinical Settings | Oximetry |
|---|---|---|
| ![Report](docs/screenshots/report.png) | ![Clinical](docs/screenshots/clinical.png) | ![Bluetooth](docs/screenshots/bluetooth.png) |


## License

GPL v3. See [LICENSE](LICENSE).
