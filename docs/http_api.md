# HTTP API

Read therapy data and control AirBridge from other software.

| Request | Use |
|---|---|
| [`GET /api/status`](#current-status) | Current state, SpO2 and pulse |
| [`GET /api/report?day=0`](#last-night) | AHI, usage, pressure and leak for the last night |
| [`GET /events`](#change-notifications) | Status changes as they happen |
| [`POST /api/cmd`](#actions) | Start or stop therapy |
| [`GET /api/sessions`](#recordings) | List and download EDF files |

## Access

Log in with the Web UI username and password, using HTTP Digest. To skip the
login, add the client's IP address to
[`auth_whitelist`](configuration.md).

```sh
curl --digest -u admin:airbridge http://airbridge/api/status
```

Responses are JSON. A failed request returns a 4xx or 5xx status, usually with
the reason in `error`. Ignore fields you do not recognize.

## Current status

`GET /api/status`

```json
{
  "version": "v2.3.1", "pna": "AirSense_10_AutoSet", "mode": "AutoSet",
  "rop": 1, "spo2": 96, "pulse": 58, "sd": "mounted",
  "smb_sync": "idle", "smb_error": ""
}
```

| Field | Value |
|---|---|
| `rop` | `1` therapy running, `0` standby, `-1` unknown |
| `mode` | Therapy mode |
| `pna`, `srn` | AirSense model and serial number |
| `mhr` | Blower run time in seconds, `-1` if unknown |
| `spo2`, `pulse` | Oximeter readings in % and beats per minute, `-1` if there is no reading |
| `oxi_name` | Connected oximeter |
| `sd` | `mounted`, `unavailable`, `unsupported` or, while shared over USB, `usb` |
| `smb_sync`, `smb_error` | `disabled`, `idle`, `pending`, `working` or `error`, and the last error. The same pair exists for `nfs`, `sleephq`, `aerivue` and `breathingroom`. |
| `version`, `uptime`, `rssi` | AirBridge version, seconds since boot and WiFi signal in dBm |

## Last night

`GET /api/report?day=0`

If the response is `202`, the summary is still being prepared. Repeat the same
request after a few seconds until it returns `200`.

```json
{
  "present": true, "partial": false, "day": 20815,
  "used_seconds": 19800, "session_count": 3, "ahi": 0.18,
  "counts": {"oa": 1, "ca": 0, "ua": 0, "h": 0, "rera": 0},
  "leak_high_seconds": 102,
  "channels": [
    {"id": "Press", "unit": "cmH2O", "mean": 10.4, "median": 10.3, "p95": 10.7, "max": 11.1},
    {"id": "Leak", "unit": "L/min", "mean": 2.6, "median": 0, "p95": 15.6, "max": 31.2}
  ]
}
```

| Field | Value |
|---|---|
| `present` | `false` if there is no recording |
| `partial` | `true` if some of the data is missing |
| `day` | Date of the evening, as days since 1970-01-01. A night runs from noon to noon. |
| `used_seconds` | Time on therapy |
| `ahi` | Apneas and hypopneas per hour |
| `counts` | Obstructive, central and unclassified apneas, hypopneas and RERAs |
| `leak_high_seconds` | Time with leak above 24 L/min |
| `channels` | `Press`, `EprPress` (expiratory pressure), `Leak`, `RespRate`, `TidVol`, `MinVent`, `SpO2`, `Pulse` and others |

Missing values are `null`.

Other nights and longer periods:

| Request | Result |
|---|---|
| `GET /api/report?day=20815` | One night |
| `GET /api/report?view=period&period=1` | Last 7 days combined, with one row per night in `nights`. Use `period` 2–5 for 30, 90, 180 or 365 days. Returns `409` during therapy. |

### Boards without an SD card

The summary comes from the AirSense and is available only in standby.
`GET /api/report?day=0` returns `202` with a job:

```json
{"job": "device:3"}
```

Request `/api/report?job=device:3` until it returns `200`:

```json
{
  "present": true, "day": 20815,
  "fields": [
    {"cmd": "THD", "label": "Usage", "raw": 332, "value": "5:32", "unit": ""},
    {"cmd": "AHI", "label": "AHI", "raw": 1, "value": "0.1", "unit": "/hr"}
  ]
}
```

## Change notifications

`GET /events` is a Server-Sent Events stream. It requires the
`Accept: text/event-stream` header.

```sh
curl --digest -u admin:airbridge -N -H 'Accept: text/event-stream' http://airbridge/events
```

The first `status` event has all current values. Later ones have only some of
them, so keep the previous values of the rest. Sync states are not included;
read them from `/api/status`.

When `report_data_revision` changes, there is new data for `/api/report`.

## Actions

| Request | Body | Action |
|---|---|---|
| `POST /api/cmd` | `{"cmd": "P S #ROP 0001"}` | Start therapy |
| `POST /api/cmd` | `{"cmd": "P S #ROP 0000"}` | Stop therapy |
| `POST /api/export/smb` | none | Upload new recordings now. Also `nfs`, `sleephq`, `aerivue` and `breathingroom`. |
| `POST /api/reboot` | none | Restart AirBridge |

```sh
curl --digest -u admin:airbridge -H 'Content-Type: application/json' \
  -d '{"cmd": "P S #ROP 0000"}' http://airbridge/api/cmd
```

Check `ok` in the response: `/api/cmd` returns `200` with `"ok": false` if the
AirSense did not accept the command.

## Recordings

`GET /api/sessions` lists recordings on the SD card, 32 at a time.

```json
{
  "sessions": [{
    "day": "20261228", "start": "2026-12-29T05:07:16", "end": "2026-12-29T09:29:16",
    "closed": true,
    "files": [{"path": "/DATALOG/20261228/20261229_050716_PLD.edf", "size": 272628}]
  }],
  "str": {"path": "/STR.edf", "size": 52780, "modified": 1798533032, "etag": "\"1a18b78e\""},
  "next_cursor": "20261228/20261229_050716"
}
```

| Parameter | Use |
|---|---|
| `since` | First date to list, as `YYYYMMDD` |
| `order` | `desc` for newest first |
| `limit` | Sessions per page, up to 64 |
| `cursor` | `next_cursor` from the previous page. It is `null` on the last page. |

Times are local. Skip sessions with `"closed": false`; they are still being
recorded. `str` is the AirSense daily summary file, and its `etag` changes
when the file does.

Download a file by its `path`:

```sh
curl --digest -u admin:airbridge -o STR.edf \
  'http://airbridge/api/storage/download?path=/STR.edf'
```

Downloads are refused during therapy and while the card is shared over USB.

## Live pressure and flow

`GET /events/live` streams 25 samples per second. It is also a Server-Sent Events
stream and needs the same header.

```json
{"seq": 123, "samples": [[500, 100, 0], [502, 96, 0]]}
```

Each sample is mask pressure, flow and leak. Multiply by 0.02 for cmH2O, and by
0.12 and 1.2 for L/min.
