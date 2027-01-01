# UDP oximetry

UDP lets you connect oximeters that AirBridge doesn't support directly.
Use v2 for new integrations. AirBridge still accepts v1 from existing senders.

Send all available channels in one datagram per sensor every second.
In [Auto mode](configuration.md#oximetry), AirBridge can select a UDP source
only when it receives valid SpO2 and pulse readings in the same datagram.

AirBridge listens on `udp_oxi_port` (default 8025, 0 disables reception)
and timestamps readings on arrival. Both versions use little-endian numbers.

## Version 2

Give each sensor a unique, stable ID, even if several share one IP address.
Each datagram is exactly 26 bytes.

| Offset | Type | Field | Value |
|---|---|---|---|
| 0–1 | bytes | Magic | `55 AC` (hex) |
| 2 | uint8 | Version | `02` |
| 3 | uint8 | `supported` | All channels the sensor supports |
| 4 | uint8 | `updated` | Channels addressed by this datagram |
| 5 | uint8 | `valid` | Updated channels with a measurement |
| 6–17 | ASCII | `source_id` | Match `[a-z0-9][a-z0-9_-]{0,11}` and pad on the right with zero bytes |
| 18 | uint8 | SpO2 | 1–100% |
| 19 | uint8 | Motion | 0–255 |
| 20–21 | uint16 | Pulse | 1–300 bpm except 255 |
| 22–25 | uint32 | Perfusion index (PI) | 0–100000 in thousandths of a percent, e.g. 2750 for 2.75% |

All three masks use `0x01` for SpO2, `0x02` for pulse, `0x04` for PI and
`0x08` for motion. Leave the other bits clear. Set at least one bit in
`supported`. Every valid channel must be updated, and every updated channel
must be supported.

| Supported | Updated | Valid | Meaning |
|---|---|---|---|
| 0 | 0 | 0 | The sensor does not support this channel. |
| 1 | 0 | 0 | Keep the previous reading and its original age. |
| 1 | 1 | 0 | Invalidate the previous reading immediately. |
| 1 | 1 | 1 | Supply a new measurement. |

Set the value of every channel outside `valid` to zero. A valid zero PI
or motion reading still needs its bit in `valid`.
AirBridge ignores the entire datagram if any field is malformed.

### Python examples

```python
import struct

frame = struct.Struct("<2sBBBB12sBBHI")
magic = bytes.fromhex("55 AC")

# Pulse only, followed by loss of contact
pulse = frame.pack(magic, 2, 0x02, 0x02, 0x02, b"polar-h10", 0, 0, 72, 0)
lost = frame.pack(magic, 2, 0x02, 0x02, 0x00, b"polar-h10", 0, 0, 0, 0)

# SpO2 97%, motion 5, pulse 64 bpm, PI 2.75%
ring = frame.pack(magic, 2, 0x0F, 0x0F, 0x0F, b"o2ring", 97, 5, 64, 2750)
```

## Version 1

A datagram is exactly 7 bytes. Both measurements use Bluetooth PLX SFLOAT.

| Offset | Field | Value |
|---|---|---|
| 0–1 | Magic | `55 AB` (hex) |
| 2 | Flags | `00` |
| 3–4 | SpO2 | e.g. `5F 00` for 95% |
| 5–6 | Pulse | e.g. `48 00` for 72 bpm |

Send `FF 07` in both fields to indicate loss of contact.
