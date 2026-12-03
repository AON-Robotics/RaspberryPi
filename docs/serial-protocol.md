# Pi and V5 USB serial protocol

The Pi and V5 Brain exchange newline-terminated ASCII packets over the Brain's
USB User Port. The shared link uses raw 115200 8N1 with flow control disabled.
The default device is `/dev/ttyACM1`. Confirm the interface using the
[USB serial testing guide](serial-testing.md).

Run one Pi program on the User Port at a time. The main `vexpi` program sends
pose packets and acknowledges commands on one connection. The optional vision
programs use the same packet builders and run separately.

## Packets

| Sender | Packet | Meaning |
| --- | --- | --- |
| V5 | `C,PING,<id>\n` | Request an acknowledgment. |
| `vexpi`, `vexpi_serial_diag` | `A,<id>,OK\n` | Acknowledge PING and echo its request ID. |
| `vexpi` | `O,<x>,<y>,<heading>\n` | OTOS pose: inches forward, inches right, degrees clockwise. Values have three decimal places. |
| `red_tracker` | `R,<inches>\n` | A red target is being tracked at the given integer distance. |
| `red_tracker` | `N,0\n` | No usable target this frame. |
| `depth_center_demo` | `<centimetres>,<offset>\n` | Legacy untagged center distance. The offset is currently zero. |

For example, `O,12.000,3.000,-90.000` means 12 inches forward, 3 inches
right, and a heading of -90 degrees. OTOS warnings pause pose packets until
readings recover. After an I²C outage, packets resume only if the tracking
reference is verified. Fatal sensor faults and lost references require an
operator restart as described in [deployment.md](deployment.md).

## Commands received by the Pi

Send `C,PING,42\n` to receive `A,42,OK\n`, including during OTOS calibration or
when the sensor is unavailable. The request ID is an unsigned 32-bit decimal
integer (0 through 4294967295) written with ASCII digits. The Pi echoes the
digits as sent, including any leading zeros.

Use a single LF byte as the terminator. The Pi ignores malformed and unsupported
commands. If a command line exceeds 64 bytes before its LF, the Pi drops the
line through the next LF and resumes parsing. Partial lines are cleared on
disconnect. The Pi automatically retries opening the configured port once per
second.

## Receiver behavior

Accumulate bytes until a newline, then parse one complete line. A serial read
may contain part of a line or multiple lines. Check the leading tag and the
expected number of fields before using the values. A V5 program sending commands
should match `A` packets by request ID and continue reading `O` packets. Treat
an old pose as stale when no fresh `O` packet arrives. AON Override currently
uses a 300 ms timeout.
The optional camera packets are ignored by that receiver.
