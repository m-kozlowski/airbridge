# HTTP API

**Contents**

- [Errors](#errors)
- [Dates](#dates)
- [Status](#status)
- [Sessions and EDF files](#sessions-and-edf-files)
- [Configuration and actions](#configuration-and-actions)
- [Export](#export)
- [Clinical settings and reports](#clinical-settings-and-reports)
- [Events and live data](#events-and-live-data)
- [File uploads](#file-uploads)
- [Firmware](#firmware)
- [Crash diagnostics](#crash-diagnostics)

Base URL: `http://<hostname>:<http_port>` (default port: `80`). All routes
use the configured web credentials. The server challenges with HTTP Digest;
`curl --anyauth` handles it. Authentication is bypassed for `auth_whitelist`
clients, or when both credentials are empty. Traffic is unencrypted;
Digest avoids sending the password itself.

Examples use a POSIX shell and the default credentials:

```sh
BASE=http://airbridge
AUTH=admin:airbridge
curl --anyauth -u "$AUTH" "$BASE/api/status"
```

Parameters below are query parameters unless marked **JSON**, **form**
(`application/x-www-form-urlencoded`) or **multipart**. Responses are JSON
unless specified otherwise. `202` means accepted, not completed. Check the
response body as well as the HTTP status; some actions return `200` with
`ok: false`. Additional response fields may be added.

JSON request bodies are limited to 4096 bytes, or 2048 for `/api/settings`;
larger bodies return `413`. File uploads use separate limits below.

## Errors

JSON errors usually contain `error`, optionally with `ok: false`:

```json
{"error":"catalog_busy"}
```

| Status | Meaning |
|---|---|
| `400` | Invalid parameters or body |
| `401` | Authentication required or credentials rejected |
| `409` | Request conflicts with the current device/storage state |
| `413` | Request body too large |
| `503` | Data, storage or resources unavailable; may be temporary |

Endpoint-specific codes are listed below. Check `Content-Type` before
decoding errors: authentication and release-note errors may be plain text
or HTML. A failed write may have applied some changes; read back its state
before retrying.

## Dates

- **Therapy date**: `YYYYMMDD`, naming the local noon-to-noon recording
  day. Morning sessions belong to the preceding date. Used by
  `/api/sessions` and report artifacts.
- **Day number**: the integer day count from `1970-01-01` for a therapy
  date. Used by `/api/report`.

## Status

`GET /api/status` returns the current status object. Common fields:

| Fields | Meaning |
|---|---|
| `version`, `built`, `target` | AirBridge version, build timestamp and hardware build target |
| `pna`, `srn` | AirSense product name and serial number |
| `system` | AirBridge state, e.g. `IDLE`, `THERAPY`, `ERROR` |
| `rop` | Raw AirSense operating mode, e.g. `0` standby, `1` therapy, `5` upgrade; `-1` unknown |
| `mhr` | AirSense blower runtime in seconds; `-1` unknown |
| `mode` | Therapy mode label, e.g. `CPAP` or `AutoSet` |
| `uptime`, `heap`, `psram_free` | Uptime in seconds; free memory in bytes (`psram_free: -1` if absent) |
| `ssid`, `rssi`, `ip`, `ap_ip` | Network connection and addresses |
| `esp_time`, `resmed_time` | Local clock strings; `--` when unknown |
| `oxi`, `oxi_addr`, `oxi_name`, `feeding`, `spo2`, `pulse` | Oximetry; invalid readings are `-1`; `feeding` is `"yes"` or `"no"` |
| `sd`, `sd_error`, `sd_bus`, `sd_bus_clock_khz` | Storage state; all except `sd` require an SD build |
| `sd_upload_recovery` | SD only. Path awaiting upload recovery, or `/.upload-restore` if its destination cannot be verified. Empty if none or the card is not locally mounted. |
| `edf`, `edf_prefix`, `edf_errors` | Recording state; non-SD builds return only `edf: "unsupported"` |
| `clinical_revision`, `report_revision`, `config_revision` | Change counters; see below |
| `report_archive_id` | SD builds: verified oximetry archive ID as a decimal string, or `"0"` until verified. An unchanged archive retains its ID and version across ESP restarts. |
| `report_ready_jobs`, `report_pending_jobs`, `report_stale_jobs`, `report_last_job` | SD builds: retained EDF job IDs (numeric, at most 32 in total) by state, and the last ID admitted this boot (0 before the first job) |
| `file_upload`, `resmed` | Upload and AirSense firmware operation objects |

Use `/events` for subsequent updates rather than repeatedly fetching status.
Change counters restart after reboot; use them to detect changes within a
connection, and read current state after reconnecting.

## Sessions and EDF files

### GET /api/sessions

Lists sessions and metadata for the shared `STR.edf`. Requires an SD build.

| Parameter | Default | Values |
|---|---|---|
| `since` | All dates | Inclusive therapy date |
| `limit` | `32` | Integer `1`-`64` |
| `order` | `asc` | `asc` or `desc`, by `(day, file_prefix)` |
| `cursor` | First page | Value of `next_cursor` from the preceding response |

```sh
# Latest session, which may still be recording.
curl --anyauth -u "$AUTH" "$BASE/api/sessions?order=desc&limit=1"

# First page from a therapy date onwards.
curl --anyauth -u "$AUTH" "$BASE/api/sessions?since=20261001"

# Continue using the returned next_cursor, with the same since and order.
curl --anyauth -u "$AUTH" -G "$BASE/api/sessions" \
  --data-urlencode since=20261001 \
  --data-urlencode cursor=20261010/20261011_094849
```

Example response with `limit=1`:

```json
{
  "sessions": [{
    "day": "20261010",
    "start": "2026-10-11T09:48:49",
    "end": "2026-10-11T10:08:49",
    "closed": true,
    "files": [
      {"path":"/DATALOG/20261010/20261011_094849_BRP.edf","size":1922048},
      {"path":"/DATALOG/20261010/20261011_094849_PLD.edf","size":510720},
      {"path":"/DATALOG/20261010/20261011_094849_SAD.edf","size":6144},
      {"path":"/DATALOG/20261010/20261011_094849_EVE.edf","size":1024},
      {"path":"/DATALOG/20261010/20261011_094849_CSL.edf","size":1024}
    ]
  }],
  "str": {
    "path": "/STR.edf",
    "size": 36772,
    "modified": 1791709918,
    "etag": "\"32822c9b\""
  },
  "next_cursor": "20261010/20261011_094849"
}
```

- `day` is the therapy date.
- `start` and `end` are native EDF local times, without timezone or DST
  offset. `end` describes recorded coverage; it is `null` for an open
  session or when the remaining files cannot establish it.
- Download recordings only when `closed` is `true`. Closure does not require
  a matching STR record. `files` contains existing EDF files and byte sizes;
  an open recording may contain `.part` paths.
- `next_cursor: null` ends the listing. Otherwise, keep the same `since` and
  `order` and pass the cursor to the next request. It survives restarts;
  rescan relevant dates to see changes to earlier pages.
- `str` is independent of the date filter and is `null` if absent.
  `modified` is Unix seconds or `null`. The quoted ETag is a whole-file
  CRC32; compare it between listings to decide whether to download STR
  again.

Malformed/unknown/duplicate parameters return `400`. Busy responses return
`503 catalog_busy`; unavailable storage/catalog/metadata returns
`503 catalog_unavailable`. This includes USB sharing and metadata rebuilds
after startup, a remount or changes to `/DATALOG` files through Storage API.
Keep the cursor and retry the same GET later. At most two session listings
may be served concurrently.

### Storage

Requires an SD build. Paths are absolute, at most 255 bytes; URL-encode
them. USB sharing and active therapy block directory listings, downloads
and file changes. A closed session may be listed by `/api/sessions` while
its download is blocked by another recording. Files may change or disappear
between listing and download.

| Method and path | Parameters | Success |
|---|---|---|
| `GET /api/storage/list` | `path=/`, `offset=0` | Directory listing, up to 32 entries |
| `GET /api/storage/download` | `path` | Complete file, binary attachment |
| `GET /api/storage/archive` | `path=/`; optional repeated `item` child names | ZIP of selected files, recursively; empty directories are omitted |
| `POST /api/storage/rename` | **form**: `path`, `name` (new absolute path or path relative to the source parent) | `{"ok":true,"changed":1}` |
| `POST /api/storage/delete` | **form**: `path`; optional repeated `item` child names | `{"ok":true,"changed":N}`; directory deletion is recursive |
| `POST /api/storage/usb` | **form**: `enabled=1` or `enabled=0` | `202 {"ok":true}`; observe `sd` and `sd_error` in status. Enabling returns `409 device_not_idle` during therapy, OTA AirSense, bootloader or transparent mode. |

Directory listing:

```json
{"ok":true,"path":"/","offset":0,"entries":[{"name":"STR.edf","size":36772,"modified":1791709918,"directory":false}],"more":false}
```

If `more` is true, increase `offset` by the returned entry count. Entries
can be skipped or repeated if the directory changes between pages.
Mutations can report a nonzero `changed` count even if a later step fails.
Busy/missing-file requests can return `409`; unavailable storage or
resources can return `503`.

```sh
curl --anyauth -u "$AUTH" -G "$BASE/api/storage/download" \
  --data-urlencode path=/STR.edf -o STR.edf
curl --anyauth -u "$AUTH" -G "$BASE/api/storage/download" \
  --data-urlencode path=/DATALOG/20261010/20261011_094849_PLD.edf -o session_PLD.edf
```

General storage downloads do not support byte ranges or conditional GET.

## Configuration and actions

`GET /api/config` returns string-valued settings; sensitive values are empty
strings. Optional `section`: `network`, `access`, `time`, `oximetry`,
`uart`, `smb`, `sleephq`, `updates`, `logging`, and `vpn` in WireGuard-enabled
builds. Omit it for all settings.

`POST /api/config` accepts a **JSON object with string values** and returns
`{"ok":true,"saved":N}`. Invalid/unknown values may be ignored: inspect
`saved` and read back non-secret settings. Do not write the masked GET
response back wholesale. Keys and allowed values:
[Configuration](configuration.md).

VPN fields in one POST are validated together, regardless of key order.
An invalid VPN profile returns `400` with `ok:false` and an `error` such as
`incomplete`, `bad_address`, `bad_private_key`, `bad_peer_public_key`,
`bad_preshared_key`, `bad_endpoint`, `bad_allowed_ips`, `too_many_allowed_ips`,
`allowed_ips_too_long`, `home_ssids_too_long`, or `bad_dns`.
Invalid `wg_mode`/`wg_ka` values or unknown `wg_*` keys return
`invalid_wireguard_value`. Failed VPN edits leave the running profile
unchanged. NVS failures return `500` with `nvs_save_failed`.

WireGuard-enabled builds also expose these fields in `GET /api/status` and
the existing SSE `status` event:

| Field | Meaning |
|---|---|
| `vpn_mode` | Applied mode: `off`, `away`, `always` |
| `vpn_state` | `disabled`, `home`, `waiting_network`, `waiting_clock`, `connecting`, `up`, `backoff` |
| `vpn_default_route` | Whether an active tunnel route includes `/0` |
| `vpn_handshake_age` | Seconds since the last handshake; `-1` if none |
| `vpn_connects` | Number of transitions to an established tunnel since boot |
| `vpn_error` | Last tunnel error, or an empty string |

These fields never contain private or preshared keys. Config GETs return empty
strings for both secrets; omit unchanged secrets from POSTs.

```sh
curl --anyauth -u "$AUTH" -H 'Content-Type: application/json' \
  -d '{"ui_language":"pl"}' "$BASE/api/config"
```

| Method and path | Request | Response |
|---|---|---|
| `GET /api/wifi` | None | `state`, `ssid`, `rssi`, `ip`, `ap_ip`, `net_idx`, `networks[]`; passwords omitted |
| `POST /api/wifi` | **JSON strings**: `action=add` with `ssid`, `pass`; `remove` with `idx`; `update` with `idx` and optional `ssid`, `pass` | `{"ok":"true","result":"..."}`; `ok` is a string |
| `GET /api/ble` | None | Oximetry state/readings, discovered `devices[]`, remembered `known[]` |
| `POST /api/ble` | **JSON strings**: `action`; see below | `{"ok":true,"result":"..."}` |
| `POST /api/time` | **JSON strings**: `action=ntp_sync`, `sync_to_resmed` or `sync_from_resmed` | `{"ok":"true","result":"..."}`; `ok` is a string |
| `POST /api/cmd` | **JSON**: `{"cmd":"$VERSION"}` | `ok`, optional `response`/`error` |
| `POST /api/onboarding` | **JSON strings**: optional `http_user`, `http_pass`; `{}` keeps current credentials | `{"ok":true}`; marks setup complete |
| `POST /api/reboot` | No body | `{"ok":true}`, then reboots AirBridge |

BLE actions: `scan`, `stop_scan`, `connect` (optional `addr`), `disconnect`,
`enable`, `disable`, `start_feed`, `stop_feed`, `delete_bond` (`addr`),
`delete_all_bonds`, `autoconnect` and `recordings` (`addr`, `enabled: "true"`
or `"false"`). Only supported known sensors have a boolean `recordings` in
the GET response.
Scan completion changes `ble_revision` in status; then fetch `/api/ble`.

For `/api/cmd`, `$` commands target AirBridge; other commands target
AirSense UART. Inspect `response` text for errors even when `ok` is true.

## Export

| Method and path | Parameters | Response |
|---|---|---|
| `GET /api/export` | None | `supported`, `smb`, `sleephq` status objects; non-SD builds return `{"supported":false}` |
| `GET /api/export?sources=1` | None | On SD builds, `oximetry_sources`: remembered or archived devices as `{id,name}`. UDP is always selectable separately. |
| `POST /api/export/smb` | `action=sync` (default) or `action=check` | `202 {"ok":true,"state":"pending"}`, or `409` with `error` |
| `POST /api/export/sleephq` | Same | Same |

Common export fields include `state`, `activity` (`phase`, `wait`, `file`),
`last_run`, `last_sync_epoch`, `check_state`, `check_error`,
`backlog_state`, `backlog_files`, `backlog_sessions`, `sync_blocked` and
`error`. Follow changes through the `exports` SSE event.
If SleepHQ rejects processing for one or more CPAP dates, the pass continues
through the remaining dates and oximetry. Its result has
`sleephq.warning="import_failed"`, `first_failed_day` (YYYYMMDD) and
`failed_days` (count). A completed pass updates `last_sync_epoch` and the
backlog. AirBridge retries a rejected date when you run a repair or the
recordings for that date change. A previously timed-out date still processing
contributes to the backlog. Only rejected dates count towards `failed_days`.

```sh
curl --anyauth -u "$AUTH" -X POST "$BASE/api/export/sleephq"
```

## Clinical settings and reports

| Method and path | Request | Response |
|---|---|---|
| `GET /api/settings` | None | `202 {"job":N}`; completed result is an array of setting descriptors |
| `GET /api/settings` | `modes=1` | `202 {"job":N}`; result has `active_mode`, its `fields`, and `layouts` (ordered tag arrays indexed by mode; empty when unavailable) |
| `GET /api/settings` | `modes=1&profile_mode=9&fields=EPI,IBR` | Descriptors for the requested fields via the same job protocol. Does not change the active mode. |
| `POST /api/settings` | **JSON string values**, e.g. `{"LAN":"0"}` | `202 {"job":N}`; completed result is `{"saved":N}` with optional `errors` |
| `GET /api/settings` | `job=N` | `202 {"pending":true}` or the completed result; `410` if expired/unavailable |
| `GET /api/report` | `source=device&view=day&day=0` | Native AirSense daily report job |
| `POST /api/report` | `source=device&view=period&period=1`; no body | Native 7-day report job |
| `GET /api/report` | `source=edf`, optional `action`, `view`, `day`, `period`, `revision` | EDF result or job |
| `POST /api/report` | `source=edf&action=reindex`; no body | Rebuild job |
| `GET /api/report` | `job=edf:N` or `job=device:N` | Completed result, or `202` with `job` and `pending:true`; `410` if unavailable |
| `DELETE /api/report` | `job=edf:N` | `204`; device jobs cannot be cancelled (`405`) |

Settings descriptors include `cmd`, raw `value`, `editable` and type/range/
scaling metadata. For `MOP`, `options` contains objects such as
`{"value":9,"label":"iVAPS"}`: use the device index, not the array position.
The descriptor's `value` is the active index even if absent from `options`.
If stock mode discovery fails, `options` is empty and `editable` is false.
An unknown active mode returns only the read-only MOP descriptor.
With an editable height unit selector, the iVAPS layout includes both
`PHT` (cm) and `PHI` (inches). Their `visible_if` selects the active field;
`IHU.height_units` gives the two tags and the device conversion (2.5 cm per
inch). Without a selector the layout contains only the current unit.
With `snap_down:true`, use the lower multiple of `step` (5 cm or 2 inches).
The read-only `ZMV`, `ZTV` and `ZVK` fields advertised by custom firmware
include an `ivaps` rule: result (`mv`, `vt`, `vt_per_kg`), input tags,
height conversion, dead-space and ideal-weight coefficients. Their raw
`value` is the device reading; for a profile preview calculate from the
current inputs, since the device updates these readings only in iVAPS.
Accessory detection and mode determine which descriptors can occur.
`visible_if` is an optional predicate on another field's draft raw value:
for example `["CCO","=",1]` or `["RMA","!=",0]`. An unknown operand does
not satisfy either predicate. Visibility does not constrain write order.
If both fields change, the optional `write_after` names the switch to send first.

A numeric descriptor can specify a combined control, e.g.
`"combine":{"switch":"HMX","manual":1,"min":1,"max":8,"step":1}`.
The range is in raw units. It replaces the manual enum option; other
options write only the switch. Stock HTX lists Off, On and Auto when a
heated tube is detected. The two temperature ranges
also specify `per_c` (raw units per Celsius degree) and `zero_c` (raw
at 0 °C). For a temperature edit, submit `HTS` for a Celsius value or `HTF`
for a Fahrenheit value, not both. Neither write depends on `TMU`.

Writes use raw integers encoded as strings. A timed-out
POST may have saved some values; read the settings back before retrying.

After opening with `modes=1`, request only missing tags from the
selected layout. Use comma-separated, distinct three-character tags,
excluding MOP. An invalid field list returns 400; an unavailable profile
returns 409. Open the form again to obtain fresh layouts and values.

To detect intervening edits, POST e.g.
`{"base":{"MOP":0,"IPC":375},"changes":{"IPC":"400"}}`.
`base` contains the last observed raw value of MOP and of each changed tag.
A mismatch returns 409 with `{"error":"settings_changed","current":{...}}`
and no writes. An unreadable baseline also stops the write. After a successful
save, read the active settings again. The flat POST format remains supported.

Report defaults: `action=summary`, `view=day`; default source is `edf` on SD
builds, otherwise `device`. EDF actions: `days`, `summary`, `history`,
`prepare`, `window`, `oximetry`, `reindex`. `prepare` returns a day manifest with `tile_format=2`. Request the 14-day trend separately with `action=history`. After restart or USB,
an explicit `day` can return its trend as soon as the 14 dates have been checked.
Device reports
support only `summary`. Query `period=0..5` selects 1, 7, 30, 90, 180 or 365
days and requires `view=period`. `day` is a day number; use values returned
by the report API. With `day=0`, EDF selects the latest date with a
completed recording; device reports select the last day the device saved.
For EDF, `action=summary&view=period&period=1&day=D` returns the seven
days ending on D, inclusive. Device period requests do not accept `day`.
Optional EDF `revision` takes the returned `data_revision`.
To open a single night, `action=days&publications=night&day=D` returns the
selected date and its nearest recorded neighbors in each of `days` (EDF)
and `oximetry_days`. With D=0 each list contains its two newest dates when
available. Only the selected EDF date can carry a publication reference.
The response echoes D in `focus`. The `periods` array is empty.
For a day picker, `action=days&publications=selected&day=D` lists all dates
and session counts, all oximetry dates, and only the publication for D
(zero selects the latest EDF night). Its `periods` array is empty.
For a period, use `action=days&publications=period&view=period&period=1&day=D`
for the seven days ending on D. The same period selector supports 1–365 days.
The response gives the resolved end in `focus`, the span in `period`, EDF
dates and session counts, oximetry dates in that window, and the matching
period publication when available. With D=0 the end is the latest EDF or
oximetry date. `oldest` and `newest` bound navigation. `previous` is the
nearest recorded date before the window, or zero. `window_key`, when
available, identifies the EDF inputs for the selected period. During the
card scan, `source_audit_pending: true` identifies dates and counts from
the saved catalog. A request to prepare a night then checks its directory
before building the report. The default
`action=days` verifies the full set.

An EDF period response includes `nights`, ordered by therapy date. Each
entry contains `day`, `usage` (seconds), `ahi` (events/h), and sample means
`pressure` (cmH2O), `leak` (L/min), `vt` (mL) and `mv` (L/min). Unknown
values are null. Dates without EDF sessions have no entry; the day index
can still list oximetry for those dates. Older saved periods omit `nights`.

An EDF day summary lists sessions even when their numeric files cannot
be read or their chart bounds are null. Each session reports its
`used_seconds`, event `counts` (`oa`, `ca`, `ua`, `h`, `rera`),
`csr_seconds` and `leak_high_seconds`. A readable empty PLD contributes
zero time and zero CSR, even without CSL. Unavailable pressure coverage
gives null, not zero. No positive
therapy time means no displayed duration, event counts, AHI, RDI or CSR.
Leak time is null without coverage; sum only measured values with
compatible `leak_scale` (digital min/max, physical min/max in L/min).
Older day publications may omit session fields. Do not infer missing
measurements from chart bounds. Period summaries are unchanged.

When archived oximetry is available, `days` returns `archive_id`, `archive`
and `oximetry_days` (including nights without CPAP sessions). Request
`action=oximetry&day=D&archive_id=ID&archive=V` for that day's parts and
device IDs. Copy `archive_id` verbatim: it is a decimal **string**, not a
JavaScript number. Both the day index and individual parts require it;
a missing or malformed ID returns `400`, a mismatched ID returns
`409` when reports are available.
Add `part=N` for 5-second min/max cells and duration-weighted histograms,
or `part=N&level=raw` for individual samples. Times are EDF milliseconds;
raw row offsets are relative to the part start. For live parts, `hold_ms`
limits how long a reading covers before the next row or the part end.
For a part request, its own `version` can be used as `archive`. This remains
valid across changes to other nights. A stale version returns `409`; use
the current index after `report_oximetry_revision` changes. If the request
returns a job, pass the same `archive_id` when fetching or cancelling it
(e.g. `?source=edf&job=edf:7&archive_id=ID`). A mismatched ID returns
`409` without fetching or cancelling the job.

Scope cached oximetry to the EDF dataset **and** `archive_id`. After
reconnection, confirm the nonzero ID and index version against
`report_archive_id` and `report_oximetry_revision` in status before using
cached oximetry. Replacing an existing BIN invalidates the namespace even
when its path and byte length do not change.
Cached EDF artifacts themselves are not scoped to the oximetry archive.

```sh
curl --anyauth -u "$AUTH" "$BASE/api/settings"
curl --anyauth -u "$AUTH" "$BASE/api/report?source=edf&action=days"
curl --anyauth -u "$AUTH" "$BASE/api/report?source=edf&action=prepare"
# After the notification for {"job":"edf:7"}:
curl --anyauth -u "$AUTH" "$BASE/api/report?job=edf:7"
```

Subscribe to `/events` before submitting: `clinical_revision` changes signal
settings/native-report completion. For an EDF token such as `edf:7`, fetch the
result when `7` appears in `report_ready_jobs` (success or terminal error).
A full status on reconnect carries the same lists. A pending ID returns
`202`; a retained ID still on the ready list returns its completed response.
If the worker cannot satisfy the requested revision, the ID goes directly to
`report_stale_jobs`. A previously ready ID can also be withdrawn: a GET
after withdrawal returns `409 report_inputs_changed`. Request a fresh view,
not the old ID. An unknown or expired ID returns `410`. EDF and device job
numbers start at a random nonzero value each boot, not a persistent unique
ID. Changes to `report_revision` alone do not signal job completion.
Reports can return `409` (`stale_revision`, `not_idle`) or `503` (`no_sd`,
busy/unavailable worker).
Preparing a night with an unreadable EDF returns `503 source_read`.
A period containing that recording returns `partial: true` and includes its
readable sessions. Preserve `partial`, `events_known` and null measurements
in report results.

### Report artifacts

`GET` or `HEAD /api/report/artifact` takes `day` (therapy date), `hash` from
the manifest and `kind=document|tiles`. Index documents use `day=index`.
A day session sets `chart_partial: true` when chart source files are missing
or the session could not be read. The summary can also be partial when only
statistics are unavailable. Day and period statistics combine populated bins
on the same physical grid across sessions, including different signal ranges.

Day and period documents are JSON. Each session's `event_groups[].histogram`
reference also uses `kind=document` and returns binary `ABHIST02`. A day
manifest declares `histogram_format: 2`. The hash is a 64-character SHA-256
identity.

This route supports `ETag`, `If-None-Match` (`304`), `If-Range`, and
explicit closed byte ranges (`206`), e.g. `Range: bytes=0-255`. Up to eight
sorted, non-overlapping ranges and 256 KiB total are accepted; invalid
ranges return `416`. Full downloads return `200`. Artifacts are immutable
and may be cached.

Numeric packages use `ABTILE02` with reduced minimum, maximum and valid
counts. Clients that decode binary tiles must support version 2. Native
samples use `GET /api/report?source=edf&action=window&day=D&from_ms=A&to_ms=B&channels=M`.
A and B delimit a half-open interval on the EDF millisecond axis. M is a
16-bit mask with bit positions matching the package signal identifiers.
Each response block contains the session ordinal, signal identifier, first
sample ordinal and signed digital values or nulls. Apply the track's
calibration when displaying values. The response identity must match the
day manifest. A window exceeding 32768 samples returns 413.

#### Session histogram (`ABHIST02`)

All offsets and lengths are in bytes. Integers are little-endian. Floating
point fields are little-endian IEEE 754 binary64. The 16-byte header precedes
one block per channel.

| Header offset | Type | Field |
| --- | --- | --- |
| 0 | 8 bytes | ASCII `ABHIST02` |
| 8 | u16 | Version, 2 |
| 10 | u16 | Number of channel blocks |
| 12 | u32 | Total document length, including this header |

Each channel block starts with a 72-byte descriptor. Offsets below are
relative to the start of that descriptor.

| Descriptor offset | Type | Field |
| --- | --- | --- |
| 0 | u16 | Signal ID |
| 2 | u16 | Reserved, zero |
| 4 | u32 | Full number of digital bins, including bins with no samples |
| 8, 12 | i32 each | Digital minimum and maximum, inclusive |
| 16, 24 | f64 each | Physical values at the digital minimum and maximum |
| 32, 40 | u64 each | Valid sample count and missing sample count |
| 48 | f64 | Sum of valid samples in physical units |
| 56 | f64 | Coverage in seconds |
| 64 | u32 | Samples per EDF record |
| 68 | u32 | Number of occupied bins, equal to the number of pairs that follow |

Signal IDs 1 through 15 are `Press`, `EprPress`, `MaskPress`, `Leak`,
`MinVent`, `RespRate`, `TidVol`, `SpO2`, `Pulse`, `FlowLim`, `Snore`,
`TgtVent`, `Ti`, `IERatio` and `AlvMinVent`, respectively.

Read exactly the declared number of six-byte pairs immediately after each
descriptor. Each pair contains a `u16` global bin ordinal at offset 0 and a
positive `u32` sample count at offset 2. Ordinals increase strictly across
the document. Unlisted bins have zero samples.

Start with `base = 0`. Within a channel, the digital sample value for an
ordinal is `digital_min + (ordinal - base)`, where
`base <= ordinal < base + full_bin_count`. After each block, advance
`base` by its **full bin count**, even when it contains zero pairs. A missing
channel has zero bins and takes only its descriptor. The next descriptor
starts immediately after the final pair, with no padding. For example, after
a four-bin channel and a three-bin channel with zero pairs, the first bin
of the next channel has ordinal 7.

## Events and live data

Both streams use Server-Sent Events (`text/event-stream`) and the same HTTP
authentication. Events sent while disconnected are lost. The first `status`
event after reconnecting supplies the full event state; merge later updates.

| Stream | Event | Payload |
|---|---|---|
| `/events` | `status` | Initial state, then changed fields; merge into existing state |
| `/events` | `exports` | Initial export state, then patches to `smb`/`sleephq`; SD builds only |
| `/events` | `ota` | Dynamic OTA status |
| `/events` | `wifi` | `{"revision":N}`; fetch `/api/wifi` after a change |
| `/events/live` | `live` | `{"seq":N,"samples":[[mkp,rfl,lyk],...]}` |

Events may omit fields available in the corresponding GET response.

```sh
curl --anyauth -u "$AUTH" -N "$BASE/events"
```

Opening `/events/live` enables live acquisition. `GET /api/live?since=SEQ`
retrieves buffered samples but does not start acquisition by itself:

```json
{"seq":123,"rate":25,"active":"yes","spo2":97,"pulse":65,"samples":[[500,100,0]]}
```

Samples are raw `[mask pressure, respiratory flow, leak]` values. Multiply
pressure by 0.02 (cmH2O), flow by 0.12 (L/min) and leak by 1.2 (L/min).

`seq` wraps at 16 bits; history holds up to 128 samples. Use the last
sequence to backfill a short interruption. Invalid SpO2 or pulse is `-1`;
`active` is a string (`"yes"`/`"no"`).

## File uploads

`POST /api/upload` writes an SD file when `path` is supplied. Without
`path`, it stages an AirSense image for a later `/api/flash` request.

| Format | Content-Type | Success |
|---|---|---|
| Raw chunks | `application/octet-stream` | `202`: `ok`, `upload_id`, `written`, `chunk_bytes`, `complete` |

All options are query parameters. Multipart requests return `415`.

- Raw: first request sends `name` (staging) or absolute `path` (SD), total
  `size` in bytes, `offset=0`, and `final=0` or `1`. The body is the first
  chunk, at most 4096 bytes.
- Raw: wait for each response before sending the next chunk. Send `id`
  equal to `upload_id`, `offset` equal to `written`, and `final=1` on the
  last chunk. Follow the returned `chunk_bytes` limit (at most 65536).
- For SD, `overwrite=1` permits replacement; default is `0`.
- For SD, `bootloader=1` uploads a 16 KiB patched bootloader to
  `/airbridge/resmed-firmware/bootloaders/<BID>/patched.bin`, overriding
  the requested destination. Use `file_upload.path` for the stored path.

Maximum staging size is 1 MiB; SD files are limited to 4294967295 bytes.
Wait for the matching `file_upload.id` and `file_upload.ready` in status
before using the uploaded file. Follow `/events` for status changes.
SD uploads are refused immediately for `storage_unavailable` (no mounted card),
`usb_storage_active`, `sd_recording` or `device_not_idle` (therapy, transparent
UART, bootloader or OTA). Other SD contention returns
`storage_busy` if exclusive access is still unavailable after two seconds.
Other errors include
`invalid_chunk`, `unknown_id`, `busy` or `no_memory`.

```sh
# Single request for a file of at most 4096 bytes.
curl --anyauth -u "$AUTH" -H 'Content-Type: application/octet-stream' --data-binary @sample.txt \
  "$BASE/api/upload?path=/sample.txt&size=$(wc -c < sample.txt | tr -d ' ')&offset=0&final=1"
```

## Firmware

### AirBridge firmware

| Method and path | Request | Response |
|---|---|---|
| `GET /api/ota` | None | OTA status |
| `POST /api/ota/check` | No body | `202` with OTA status |
| `POST /api/ota/install` | Optional `url` | `202` with OTA status |
| `GET /api/ota/release-notes` | `id` from `release_notes_id` | Markdown text; `404` if unavailable |
| `POST /api/esp32/prepare` | JSON: required `wire_size` (positive bytes), optional `image_size` (uncompressed bytes; 0/omitted means unknown), `encoding` (`auto`, `plain`, `zlib`; default `auto`) | `202` with OTA status; `400` invalid parameters, `409` when blocked |
| `POST /api/esp32/upload` | **multipart**: one firmware file matching the preparation | `200`; inspect string-valued `ok`; `409 prepare_required` without an unexpired preparation |

`/api/ota/install` installs the checked release, or a direct HTTP(S) image
URL supplied in `url`. Check/install requests return `409` when blocked.

OTA status includes `state`, `version`, `update_version` (when known),
`release_target`, `version_comparable`, `release_installable`,
`release_notes_id`, `bytes`, `total_size`, `upload_preparing`,
`upload_prepared`, and optional `progress`,
`blocked`, `error`. `upload_blocked` is the reason a local image upload
cannot start, or an empty string. Follow the `ota` SSE event.

| Start refusal | Meaning |
|---|---|
| `ota_unavailable` | OTA is not initialized. |
| `ota_busy` | Another update operation owns OTA, or a reboot is pending. |
| `usb_storage_active` | The card is shared over USB or changing ownership. |
| `device_not_idle` | Therapy, bootloader, transparent UART or an OTA mode is active. An unresponsive AirSense (`ERROR`) does not block an ESP update. |
| `resmed_ota_active` | An AirSense firmware operation is active. |
| `background_work_active` | Oximetry is feeding the AirSense or an SMB/SleepHQ sync is running. A queued sync does not block ESP OTA. |
| `network_unavailable` | No Wi-Fi station connection. Applies to release checks and URL installs, not local file uploads. |

`release_installable` means a checked release image is available for the
build target, including a same-version or older release. `blocked` gives
the current reason installation cannot start, even when that flag is true.
`version_comparable` says whether the local version could be compared with
the release version. Missing, invalid or oversized release images cannot
be installed.

Before sending a local image, call `/api/esp32/prepare` and wait for
`upload_prepared: true` in the `ota` SSE event or `GET /api/ota` response.
Preparation expires after 60 seconds without starting the upload
(`prepare_expired`). An upload idle for 60 seconds is aborted
(`upload_timeout`). An expired transfer cannot be resumed: prepare again.
There is no unprepared-upload compatibility path.

Manual `/api/esp32/upload` accepts `.bin` or zlib-compressed firmware. Its
response contains `ok: "true"`, `size`, `wire_size`, `encoding`,
`partition`, or `ok: "false"` with `error`. After success, call
`POST /api/reboot` to run the uploaded firmware.

```sh
curl --anyauth -u "$AUTH" -X POST "$BASE/api/ota/check"
# NOTES_ID is release_notes_id from OTA status.
curl --anyauth -u "$AUTH" "$BASE/api/ota/release-notes?id=$NOTES_ID"
# WIRE_SIZE is the exact file size; for plain .bin it is also IMAGE_SIZE.
curl --anyauth -u "$AUTH" -H 'Content-Type: application/json' \
  -d "{\"wire_size\":$WIRE_SIZE,\"image_size\":$IMAGE_SIZE,\"encoding\":\"plain\"}" \
  "$BASE/api/esp32/prepare"
# Wait for upload_prepared=true through SSE or GET /api/ota before this POST.
curl --anyauth -u "$AUTH" -F firmware=@firmware.bin "$BASE/api/esp32/upload"
```

### AirSense firmware

| Method and path | Request | Response |
|---|---|---|
| `GET /api/resmed/repository` | Optional `path`, `offset=0` | Directory listing |
| `POST /api/resmed/repository` | **JSON**: `{"action":"refresh"}` | `202 {"ok":true}` |
| `GET /api/flash` | None | AirSense operation status |
| `POST /api/flash` | **JSON**: install or dump, below | `202 {"ok":true}`; `409` if blocked |
| `POST /api/flash/cancel` | No body | `200 {"ok":true}`; requests cancellation |

The repository defaults to `/airbridge/resmed-firmware`. Its directory
listing adds `root`, `supported`, `available`, `ready`; entries add `path`
and `bootloader`. Use Storage routes to download, rename or delete files.
Non-SD builds return `{"supported":false,"ready":false,"entries":[]}`.

To install, send exactly one of `upload_id` or repository `path`.
`upload_id` must refer to a ready staged image or an SD upload inside the
firmware repository. Optional fields:

| Field | Default | Effect |
|---|---|---|
| `block` | Autodetect | Select `FULL`, `CMX`, `CDX`, `CCX` or `BLX` |
| `flash_blx` | `false` | Include BLX when installing FULL |
| `force_blx` | `false` | Accept image integrity/compatibility warnings |
| `preserve_settings` | `true` | Enter upgrade mode before flashing |

`FULL` writes CMX only unless `flash_blx` is true. Explicit `block: "BLX"`
writes the bootloader regardless of `flash_blx`. `force_blx` accepts CRC
failure, a mismatched bootloader ID or an unsafe/partial integrity patch.
`preserve_settings` requests and confirms `ROP=5` to retain settings;
setting it to false skips this step.

To dump, send `{"action":"dump"}`. When a patched bootloader is needed,
confirmation requires `bootloaders/<BID>/patched.bin` to pass size, BID,
CRC and integrity checks. Upload this file with `bootloader=1`.
A missing file gives `matching_bootloader_missing`; size or validation
failures give `invalid_recovery_blx_size` or `invalid_recovery_blx`.

If status reports `confirmation_required`, send `action: "confirm_dump"`,
the operation `id`, and `confirm: "INSTALL_PATCHED_BOOTLOADER"`. This
permanently installs the patched bootloader before reading the firmware.
The dump includes the new bootloader. Restoring the original requires a
separate original image and an explicit BLX installation.

Operation status includes `id`, `active`, `phase`, `sent`, `total`, `error`,
`prepared`, `cancel_allowed`, `install_allowed`, `dump_allowed`, `blocked`,
`confirmation_required`. It also appears as `resmed` in status events and
`/api/status`.

## Crash diagnostics

| Method and path | Response |
|---|---|
| `GET /api/crash` | Crash status and available summary |
| `GET /api/crash/dump` | Binary `airbridge-coredump.bin` |

Status includes `state`, `size`, `stored_size`, `error`,
`summary_available`; available summaries add `task`, `reason`, `pc`,
`backtrace` and other diagnostics. The dump returns `404` if
empty/unsupported, or `409` if invalid or another download is active.
Byte ranges are unsupported.

```sh
curl --anyauth -u "$AUTH" "$BASE/api/crash/dump" -o airbridge-coredump.bin
```
