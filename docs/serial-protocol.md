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
line through the next LF and resumes parsing. Partial lines and unsent ACKs
cannot carry over to a reopened connection. The Pi retries opening the
configured port once per second.

## Adding a command

`SerialLink` owns the raw USB descriptor. `PacketSender` shares that connection
between readers and writers and associates a reply with the connection that
received its request. In `commands/v5_commands`, `CommandPoller` collects
complete lines and calls `CommandDispatcher` outside the serial lock. The
module also contains the PING handler. Packet parsing and ACK formatting live
in `protocol/command_packet`.

1. Define the wire contract and receiver behavior before registering the command.
   The parser reads `C,<name>,<id>` and can pass an optional comma and argument
   text to a handler. Names begin with an uppercase ASCII letter and use
   uppercase ASCII letters, digits, or underscores. Each handler validates its
   own argument fields. PING rejects any argument field, including an empty one.
2. Implement a handler that returns `CommandResult` and register it on a
   `CommandDispatcher` before moving the dispatcher into `CommandPoller`. Put
   runtime-specific registration in `apps/main.cpp`. The default dispatcher
   supplies PING for the production runtime and the standalone diagnostic.
   Registration rejects duplicate names. Request fields borrow the current line;
   copy any values a worker needs after the handler returns.
3. Return promptly on the polling thread. For a future sensor command, call a
   narrow thread-safe interface that reads a worker's status snapshot or submits
   validated work to a bounded queue the worker owns. Keep I²C access, tracking
   changes, and calibration on the worker's side of that interface. Apply the
   sensor lifecycle rules there, including operator intervention after a terminal
   OTOS fault.
4. Decide what the response means for that command. Currently `ok` emits
   `A,<id>,OK\n`; invalid arguments and unsupported commands are silent. Define
   any future acceptance, completion, or error response in the protocol and
   update the Brain receiver before exposing it. Cover argument validation and
   response behavior in the serial tests.

## Receiver behavior

Accumulate bytes until a newline, then parse one complete line. A serial read
may contain part of a line or multiple lines. Check the leading tag and the
expected number of fields before using the values. A V5 program sending commands
should match `A` packets by request ID and continue reading `O` packets. Treat
an old pose as stale when no fresh `O` packet arrives. AON Override currently
uses a 300 ms timeout. The optional camera packets are ignored by that receiver.
