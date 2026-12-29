# HTTP API

**Contents**

- [Responses and dates](#responses-and-dates)
- [Status and change notifications](#status-and-change-notifications)
- [EDF summaries](#edf-summaries)
  - [Latest night](#latest-night)
  - [Seven days ending on the latest night](#seven-days-ending-on-the-latest-night)
  - [Retrieving a report job](#retrieving-a-report-job)
  - [Reports from AirSense](#reports-from-airsense)
- [Sessions and EDF downloads](#sessions-and-edf-downloads)
- [AirBridge configuration and device actions](#airbridge-configuration-and-device-actions)
- [Export](#export)
- [Live data](#live-data)
- [Therapy settings](#therapy-settings)
- [AirBridge updates and reboot](#airbridge-updates-and-reboot)

AirBridge serves JSON over HTTP and sends updates over Server-Sent Events (SSE).
The examples use the default hostname, port (80) and HTTP credentials. Set
these to the values from your [configuration](configuration.md).

```sh
BASE=http://airbridge
AUTH=admin:airbridge
curl --anyauth -u "$AUTH" "$BASE/api/status"
```

All routes use HTTP Digest authentication unless the client is in
`auth_whitelist` or both credentials are empty. HTTP traffic is unencrypted.

<a id="errors"></a>
<a id="dates"></a>

## Responses and dates

`200` returns the result. `202` accepts a request for later completion.
Errors usually have a JSON `error` field, for example `{"error":"catalog_busy"}`.
Parameters are query parameters unless a body is specified. Check the HTTP
status, content type and body. Some actions return `200` with `ok: false`.
Allow for additional fields in JSON responses.

| Status | Meaning |
|---|---|
| `400` | Invalid parameters or body |
| `401` | Authentication required or credentials rejected |
| `409` | Conflict with current data or device state |
| `410` | Job expired or unknown |
| `413` | Request body too large |
| `503` | Data, storage or service unavailable |

A **therapy date** runs from local noon to the following noon. A session
starting before noon belongs to the preceding date. `/api/sessions` uses
`YYYYMMDD`. `/api/report` uses the number of calendar days since
`1970-01-01` for that same date. For example, `20261001` is day `20727`.

<a id="status"></a>

## Status and change notifications

`GET /api/status` returns the current state. To follow changes, open
`GET /events` with the same credentials.

```sh
curl --anyauth -u "$AUTH" -N "$BASE/events"
```

The stream uses `text/event-stream`. Some fields are available only in the
corresponding GET response. The first `status` event contains a snapshot. Later `status` events contain
only changed fields. Merge them into the snapshot. On reconnect, replace
your snapshot with the new one. Events missed while disconnected are not replayed.

| Status fields | Meaning |
|---|---|
| `version`, `target`, `uptime` | AirBridge version, board and seconds since boot |
| `pna`, `srn`, `mode` | AirSense model, serial number and therapy mode |
| `system`, `rop` | AirBridge state (e.g. `IDLE` or `THERAPY`) and AirSense operating state (0 standby, 1 therapy, 5 upgrade, −1 unknown) |
| `mhr` | Blower runtime in seconds, or −1 if unknown |
| `esp_time`, `resmed_time` | Local clock strings, or `"--"` if unknown |
| `sd`, `edf` | Card and recording state. `edf` is `"unsupported"` on builds without SD |
| `oxi_name`, `spo2`, `pi_percent`, `pulse` | Oximeter name, oxygen saturation (%), perfusion index (%) and pulse (beats/min). An unavailable value is −1. PI can be available while SpO2 and pulse are acquiring. |
| `report_data_revision` | Revision of the data used for EDF summaries |
| `report_available`, `report_state`, `report_error` | Whether EDF reporting is available, its current state (`ready`, `building`, `waiting_storage`, `blocked`, `error`), and the reported error. A `ready` state does not identify a particular completed job. |
| `sd_total_mb`, `sd_used_mb`, `sd_error` | Card capacity and used space in whole MiB (1,048,576 bytes), and the reported storage error. On SD builds, check `sd` before using the sizes. |
| `smb_sync`, `smb_error`, `smb_files_uploaded` | SMB sync state, error and uploaded file count in `GET /api/status`. For push updates use the `exports` event. |
| `nfs_sync`, `nfs_error`, `nfs_files_uploaded` | Corresponding NFS fields in `GET /api/status`. |
| `sleephq_sync`, `sleephq_error`, `sleephq_files_uploaded` | Corresponding SleepHQ fields in `GET /api/status`. |
| `aerivue_sync`, `aerivue_error`, `aerivue_files_uploaded` | Corresponding Aerivue fields in `GET /api/status`. |
| `breathingroom_sync`, `breathingroom_error`, `breathingroom_files_uploaded` | Corresponding Breathing Room fields in `GET /api/status`. |
| `edf_prefix`, `edf_errors` | Recording prefix and error count in `GET /api/status` on SD builds. |
| `oxi`, `oxi_addr`, `feeding` | Oximeter state, source address and whether readings are being sent to AirSense (`"yes"` or `"no"`). |
| `built`, `heap`, `psram_free` | Build timestamp and free memory in bytes (−1 when PSRAM is absent). |
| `ssid`, `rssi`, `ip`, `ap_ip` | Wi-Fi network, signal strength and station/access point addresses. |
| `config_revision` | Changes when AirBridge configuration is updated. |

In `report_error`, `sync_blocked` and `activity.wait`, `usb_storage_active`
means USB has control of the card. `sd_unavailable` means the card is
missing or could not be mounted.

For a sensor based on the latest night or week, subscribe first and request
its summary on the initial snapshot. Request it again when
`report_data_revision` changes. If a change arrives during the request,
compare the response's `data_revision` with the latest status and refresh
if they differ. Revisions apply to one boot. `report_revision` also changes
as jobs progress, so using it to trigger a fresh summary can trigger further
requests without any new recording.

<a id="clinical-settings-and-reports"></a>
<a id="report-requests"></a>

## EDF summaries

On an SD build, `GET /api/report?source=edf&action=days` lists available
therapy dates. Pass a returned day number to fetch a particular night, or
use `day=0` for the latest completed recording. The defaults on SD builds are
`source=edf`, `action=summary` and `view=day`. The response fields `day`,
`first_day` and `last_day` use the same integer day numbers. To request a
specific EDF data revision, pass it as `revision`. A stale revision returns `409`.

During recording, `days` lists earlier nights and `day=0` selects the latest
of them. A request for the night being recorded or a period returns
`409 not_idle`. A change in the available dates can also change
`report_data_revision`.

### Latest night

```sh
curl --anyauth -u "$AUTH" "$BASE/api/report?source=edf&action=summary&view=day&day=0"
```

Selected fields from a completed response for a 40-minute synthetic night,
showing one pressure channel.

```json
{
  "source": "edf", "view": "day", "day": 20727, "data_revision": 2,
  "present": true, "partial": false, "session_count": 1, "used_seconds": 2400,
  "ahi": 1.5, "rdi": 1.5, "events_known": true,
  "counts": {"oa": 0, "ca": 0, "ua": 0, "h": 1, "rera": 0},
  "csr_seconds": 0, "leak_threshold": 24, "leak_high_seconds": 0,
  "sessions": [
    {"prefix": "20261001_130000", "start_ms": 1790859600000, "end_ms": 1790862000000,
     "used_seconds": 2400, "counts": {"oa": 0, "ca": 0, "ua": 0, "h": 1, "rera": 0}}
  ],
  "channels": [
    {"id": "Press", "label": "Pressure", "unit": "cmH2O", "count": 1200,
     "coverage_seconds": 2400, "min": 10, "mean": 10, "median": 10, "p95": 10, "max": 10, "source": "edf"}
  ]
}
```

| Field | How to interpret it |
|---|---|
| `present`, `partial` | `present` indicates report data exists. With `partial: true`, some data is missing or could not be used. A `null` measurement means unknown. A numeric zero is a measured value. |
| `session_count`, `used_seconds` | Number of sessions and total therapy time in seconds. The day response also lists individual recordings in `sessions`. |
| `ahi`, `rdi` | Events per hour of therapy. AHI counts obstructive, central and unclassified apneas plus hypopneas. RDI also counts RERAs. |
| `events_known`, `counts` | Whether event counts are available. The keys are `oa`, `ca`, `ua`, `h` and `rera`. |
| `csr_seconds`, `leak_high_seconds` | Seconds of Cheyne–Stokes respiration and seconds above `leak_threshold` (L/min). |
| `channels[]` | Select a signal by `id`. Read its `unit` and the statistic you need. `coverage_seconds` belongs to that channel. |

A session's `start_ms` and `end_ms` encode **local EDF clock time** as
milliseconds since 1970-01-01 on a clock with no timezone offset. Either
boundary can be null when timing is unknown. To display `1796396170000`,
decode the UTC calendar components and display **2026-12-04 14:56:10 local**.
Applying a timezone conversion to that number shifts the displayed session.
To derive an instant, interpret those calendar components in the recording's
local timezone. The response carries no UTC offset.

For a day, `settings.day`, `settings.available` and `settings.fields[]`
describe the therapy settings saved for that date. Each field has `tag`,
`label`, a string `value`, and `unit`. Enumerated settings can also include
the numeric `option`. A missing settings record yields an empty field list.
In `channels[]`, `source` is `"edf"` for measured samples, `"str"` for
saved summary statistics, or an empty string when neither is available.

### Seven days ending on the latest night

```sh
curl --anyauth -u "$AUTH" "$BASE/api/report?source=edf&action=summary&view=period&period=1&day=0"
```

Selected fields from the same recordings. The seven-day window contains two
recorded nights. Its AHI is one event in one hour of combined therapy.

```json
{
  "source": "edf", "view": "period", "first_day": 20721, "last_day": 20727,
  "data_revision": 2, "present": true, "partial": false,
  "session_count": 2, "used_seconds": 3600, "ahi": 1, "rdi": 1,
  "nights": [
    {"day": 20723, "usage": 1200, "ahi": 0, "pressure": 9, "leak": 0, "vt": 500, "mv": 10},
    {"day": 20727, "usage": 2400, "ahi": 1.5, "pressure": 10, "leak": 0, "vt": 500, "mv": 10}
  ]
}
```

`period=0..5` selects 1, 7, 30, 90, 180 or 365 days. Both dates are
inclusive. `nights` is ordered by therapy date and omits dates without EDF
sessions. Each row gives usage in seconds, AHI in events/h, and mean
pressure (cmH2O), leak (L/min), tidal volume (mL) and minute ventilation
(L/min). These are the units of the corresponding EDF `channels[]` entries.
A leak recorded in L/s is already converted to L/min, and a tidal volume
recorded in litres is already converted to mL. Missing measurements are
`null`. Historical therapy `settings` are returned only for the day view.

### Retrieving a report job

A summary request can return the document immediately or respond with
`202` and a token such as `{"job":"edf:7"}`. Use the returned token to
retrieve the result.

```sh
curl --anyauth -u "$AUTH" "$BASE/api/report?job=edf:7"
```

| Result | Next action |
|---|---|
| `202` | The job is pending. Fetch the same token again later. |
| `200` | Read the summary. |
| `409 report_inputs_changed` or `410 report_job_unavailable` | Resubmit the original request for current data. |

A pending result includes `pending: true`. To cancel an EDF job, send
`DELETE /api/report?job=edf:N` (`204`). Cancelling a native AirSense job
returns `405`. To request an EDF reindex, send
`POST /api/report?source=edf&action=reindex` with no body.

### Reports from AirSense

`source=device` reads the AirSense's saved summary while the machine is in
standby. It is the default source on builds without SD. Use GET for a night
and POST with no body for a period. `day=0` selects the last saved day.
For a period, omit `day` and use the same period codes as above.

```sh
curl --anyauth -u "$AUTH" "$BASE/api/report?source=device&view=day&day=0"
curl --anyauth -u "$AUTH" -X POST "$BASE/api/report?source=device&view=period&period=1"
```

Read a returned `device:N` job token through the same `GET /api/report?job=…`
route. A change to `clinical_revision` signals that a clinical job has
completed. `409 report_not_idle` means the request requires standby.

The native response gives `view`, `day`, `present` and a `fields` array.
If `present` is false, no data is available for that selection. Select a field
by `cmd`. Each field supplies a raw integer, a formatted
**string** and its unit. An unavailable field has `raw: -1` and
`value: "--"`. For example, a daily response can contain these fields.

```json
{
  "fields": [
    {"cmd": "THD", "label": "Usage", "raw": 40, "value": "0:40", "unit": ""},
    {"cmd": "AHI", "label": "AHI", "raw": 15, "value": "1.5", "unit": "/hr"}
  ]
}
```

For a day, `intervals[]` gives `on` and `off` in minutes from local noon
(−1 for a missing endpoint). For a period, `period` is the span in days and
`fields` includes days used (`DRD`) and average daily AHI (`ARD`).

<a id="sessions-and-edf-files"></a>
<a id="get-apisessions"></a>

## Sessions and EDF downloads

`GET /api/sessions` lists recordings on the card. Use `order=desc&limit=1`
for the latest session, which can still be open. For incremental downloads,
use the inclusive `since=YYYYMMDD` filter. The default order is `asc` and
the default page size is 32 (`limit=1..64`). Both orders sort by therapy
date and then file prefix. Unknown or repeated parameters return `400`.

```sh
curl --anyauth -u "$AUTH" "$BASE/api/sessions?since=20261001&limit=1"
```

Example page with one file shown.

```json
{
  "sessions": [{
    "day": "20261010", "start": "2026-10-11T09:48:49", "end": "2026-10-11T10:08:49",
    "closed": true, "files": [{"path": "/DATALOG/20261010/20261011_094849_PLD.edf", "size": 510720}]
  }],
  "str": {"path": "/STR.edf", "size": 36772, "modified": 1791709918, "etag": "\"32822c9b\""},
  "next_cursor": "20261010/20261011_094849"
}
```

- Download files from closed sessions. Closure is independent of the shared STR record. An open session can list `.part` files. `start` and `end` are local EDF times without a timezone offset. An open session or unknown end time has `end: null`.
- Pass `next_cursor` verbatim as `cursor` on the next request, with the same `since` and `order`. The cursor survives a restart. A null cursor ends the listing. Retry `503 catalog_busy` or `503 catalog_unavailable` with the same cursor. To discover changes to earlier sessions, revisit their dates.
- The shared `str` entry is independent of `since` and is null if absent. Compare its `etag` between listings to detect a changed `STR.edf`. `modified` is Unix seconds or null.

Continue the example listing using the returned cursor. Download a session
file or the shared STR using the absolute `path` from the listing.

```sh
curl --anyauth -u "$AUTH" -G "$BASE/api/sessions" \
  --data-urlencode since=20261001 --data-urlencode cursor=20261010/20261011_094849
curl --anyauth -u "$AUTH" -G "$BASE/api/storage/download" \
  --data-urlencode path=/STR.edf -o STR.edf
curl --anyauth -u "$AUTH" -G "$BASE/api/storage/download" \
  --data-urlencode path=/DATALOG/20261010/20261011_094849_PLD.edf -o session_PLD.edf
```

Therapy and USB sharing can temporarily block downloads even for a closed
session. The download route does not support byte ranges or conditional GET.

<a id="storage"></a>

Paths are URL-encoded absolute paths of up to 255 bytes. A file can change
or disappear between listing and download. A busy or missing file can
return `409`, and unavailable storage can return `503`.

| Request | Parameters and result |
|---|---|
| `GET /api/storage/list` | `path` (default `/`) and `offset` (default 0). Each entry has `name`, `size`, `modified` and `directory`. While `more` is true, advance by the number returned. Concurrent changes can repeat or skip entries. |
| `GET /api/storage/archive` | Download a ZIP of `path` (default `/`), optionally restricted to repeated `item` child names. Includes files recursively and omits empty directories. |
| `POST /api/storage/rename` | Form fields `path` and `name` (absolute or relative to the source parent). Returns `ok` and `changed`. |
| `POST /api/storage/delete` | Form field `path`, optionally with repeated `item` child names. Directory deletion is recursive. Check `changed` even after an error. |
| `POST /api/storage/usb` | Form field `enabled=1` or `0`. After `202`, follow `sd` and `sd_error`. A blocked request returns `409`. |

<a id="configuration-and-actions"></a>

## AirBridge configuration and device actions

`GET /api/config` returns string values and masks secrets as empty strings.
Omit `section` for all settings or pass a section such as `time`.
`POST /api/config` takes a JSON object of string values and returns
`{"ok":true,"saved":N}`. Send just the keys to change. Check `saved` and
read back non-secret settings because unknown or invalid values can be
ignored. See [Configuration](configuration.md) for keys and values.

`GET /api/ble` returns oximetry state and readings, discovered `devices`
and remembered sensors in `known`. `POST /api/time` accepts a JSON
`action` of `ntp_sync`, `sync_to_resmed` or `sync_from_resmed` and
returns a string-valued `ok` and a `result`.

## Export

`GET /api/export` returns `smb`, `nfs`, `sleephq`, `aerivue` and `breathingroom`
status objects on SD builds and `{"supported":false}` on builds without SD. On SD builds, the `exports` event on
`/events` gives the initial export state and then patches to each destination. Each destination reports `name`, `state`, `last_sync_epoch`,
`backlog_state`, `backlog_sessions`, `backlog_files` and `error`. Read backlog
counts when `backlog_state` is `"ready"`. For automatic destinations these
counts cover recordings up to 90 days old. Manual sync can upload older
recordings even when both counts are zero.
When `retry_pending` is true, `retry_at_epoch` is the scheduled retry time
in Unix seconds (zero if unavailable or already due). `retry_reason`
identifies the wait. The previous attempt's error is in `last_run.error`.

SleepHQ, Aerivue and Breathing Room can finish with dates pending.

| `warning` | Detail | First affected date (`YYYYMMDD`) or filename |
|---|---|---|
| `day_journal_invalid` | `invalid_journals` dates skipped because saved SleepHQ import progress is damaged | `first_invalid_day` |
| `import_failed` | `failed_days` rejected CPAP dates | `first_failed_day` |
| `root_file_failed` | `failed_root_files` rejected shared files (Aerivue or Breathing Room) | `first_failed_root` |
| `oximetry_requires_premium` | `oximetry_requires_premium: true` suspends Breathing Room oximetry uploads. CPAP uploads continue. | — |
| `oximetry_import_failed` | `failed_oximetry_files` rejected oximetry files | `first_failed_oximetry_day` |

When several warnings apply, `warning` reports the first match in table order.
Rejected oximetry files within the counted dates remain in `backlog_files` while other uploads continue.
SleepHQ REPAIR also skips dates with damaged import progress.

SleepHQ uses a numeric `import_id`. Aerivue and Breathing Room use a UUID
string (empty when unavailable). For Breathing Room this is the first
session ID in the upload. Both services report the first refusal of each
kind in `failed_reason`, `failed_root_reason` and `failed_oximetry_reason`.
They count a rejected shared file such as `STR.edf` once, independently of
`failed_days`. Their `files_uploaded` and `bytes_uploaded` totals include
only confirmed files.

The export error fields in `GET /api/status` contain up to 47 bytes each.
Use `error` in `GET /api/export` for the full message.

Read `activity.phase`, `activity.wait` and `activity.file` for progress,
`last_run` and `sync_blocked` for sync status, and `check_state` and
`check_error` for the outcome of a saved destination check. A nonempty
`check_blocked` gives the reason a check of the saved settings cannot start.
Connection checks work when the SD card is absent or in use by USB.
File transfers require local access to the card.

When `activity.wait` is nonempty and differs from `working`, the sync
is waiting at the indicated phase. For example, `foreground` means another
operation has priority, `not_idle` means AirSense must return to standby,
and `offline` means WiFi is disconnected.

Use `POST /api/export/{destination}` with `smb`, `nfs`, `sleephq`, `aerivue`
or `breathingroom`. Send an empty body for `action=sync` (the default)
to start a sync or `action=check` to check the saved settings.
Acceptance returns `202 {"ok":true,"state":"pending"}`. A refused operation
returns `409` with an `error`.

### Test unsaved export settings

On SD builds, `action=test` checks the supplied settings even for a disabled
destination. Send a JSON object of string values (up to 4096 bytes in total)
using that destination's [configuration keys](configuration.md).
An omitted SleepHQ client secret, Aerivue key or Breathing Room token
uses the saved value for that destination. An omitted SMB password uses
the saved password only when the server and port in `smb_endpoint` match
the saved endpoint. The comparison ignores case and excludes the share
and folder. A different server or port leaves the password empty.
An explicit empty string clears the credential for this test only.
All other omitted fields use their defaults.

```http
POST /api/export/smb?action=test
Content-Type: application/json

{"smb_endpoint":"//nas/cpap","smb_user":"airbridge","smb_password":"example"}
```

Acceptance returns `202 {"ok":true,"state":"pending","id":17}`. Match the
ID against the destination's `test` object in `GET /api/export` or the
`exports` event. For example, `smb.test` may become
`{"id":17,"state":"passed","error":""}`. States are `pending`, `working`,
`passed` and `failed`. A successful SleepHQ test includes the resolved
numeric `team_id`. The latest test remains available until the next test
for that destination or a reboot. Saved settings and their `check_state`
and `check_error` stay unchanged.

Both `check` and `test` require an existing directory on file shares. SMB
checks access to it. NFS creates and removes a temporary file and reports
`nfs_directory_missing` if the directory is absent.

Malformed settings, unknown keys or keys for another destination return
`400 invalid_test_settings`. Missing required fields or a blocked operation
return `409` with a reason such as `not_configured`, `offline`, `not_idle`
or `busy`. An oversized body returns `413`. If the device cannot allocate
the draft, it returns `503`. Starting therapy ends an accepted test with
`preempted`. Changing the saved connection settings during a test can
end it with `configuration_changed`.

<a id="events-and-live-data"></a>

## Live data

Open `GET /events/live` to start live acquisition. Each `live` event gives
`seq` and `samples`. To recover buffered samples after a short interruption,
use `GET /api/live?since=SEQ` with the last sequence number. That GET
reads the buffer only. Sequence numbers wrap at 16 bits and the buffer
holds up to 128 samples.

```json
{"seq":123,"rate":25,"active":"yes","spo2":97,"pulse":65,"samples":[[500,100,0]]}
```

Each sample is `[mask pressure, respiratory flow, leak]`. Multiply by
0.02 for pressure in cmH2O, 0.12 for flow in L/min and 1.2 for leak in
L/min. Invalid SpO2 and pulse values are −1.

## Therapy settings

`GET /api/settings` returns `202 {"job":N}`. Fetch `GET /api/settings?job=N`
for the result. A pending job returns `202 {"pending":true}`, an expired job `410`. The
completed read returns an array of descriptors. Each has a tag (`cmd`), a
raw integer `value` and an `editable` flag. For a setting with enumerated
options, use the device value advertised for the option. Numeric descriptors
can include the range and scale for converting between raw and display values.

To change an editable setting, include the last observed raw values of
`MOP` and every changed tag in `base`. Send the desired raw integers as
decimal strings in `changes`.

```sh
curl --anyauth -u "$AUTH" -H 'Content-Type: application/json' \
  --data '{"base":{"MOP":0,"IPC":375},"changes":{"IPC":"400"}}' "$BASE/api/settings"
```

Retrieve the returned job through `GET /api/settings?job=N`. A mismatch
returns `409 settings_changed` with the conflicting values in `current`.
An unreadable baseline returns `503 settings_baseline_unavailable`. In
either case no changes are written. A completed save reports `saved` and
may include `errors`. Read the settings back after saving or after a timeout,
when some writes may already have succeeded.

<a id="firmware"></a>
<a id="airbridge-firmware"></a>

## AirBridge updates and reboot

| Request | Result |
|---|---|
| `GET /api/ota` | Current update status and installed `version` |
| `GET /api/ota/release-notes?id=ID` | Use `release_notes_id` from update status. Returns Markdown, or `404` if unavailable. |
| `POST /api/ota/check` | Check the configured release source. Returns `202` with update status. |
| `POST /api/ota/install` | Install the checked release, or pass a direct image URL as `url`. Returns `202` with update status. |
| `POST /api/reboot` | Returns `{"ok":true}` and restarts AirBridge. |

Follow `ota` events for progress and errors. `check_blocked` gives the
reason a check cannot be requested, or an empty string. A check can
return `202` and wait for an export or report while installation remains
blocked. `release_installable` means
an image is available for `release_target`, including an older or equal version.
When `version_comparable` is true, compare `update_version` with
`version` to decide whether to offer an update. A blocked request returns
`409` with the reason. Status exposes `state`, `bytes`, `total_size` and,
when available, `progress`, `blocked` and `error`. Refusal codes include
`ota_unavailable`, `ota_busy`, `usb_storage_active`, `device_not_idle`,
`resmed_ota_active`, `background_work_active` and `network_unavailable`.
