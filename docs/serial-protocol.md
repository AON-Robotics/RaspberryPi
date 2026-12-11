# Pi and V5 USB serial protocol

The Pi and V5 Brain exchange newline-terminated ASCII packets over the Brain's
USB User Port. The shared link uses raw 115200 8N1 with flow control disabled.
The default device is `/dev/ttyACM1`. Confirm the interface using the
[USB serial testing guide](serial-testing.md).

Run one Pi program on the User Port at a time. The main `vexpi` program sends
OTOS poses and enabled TF-Luna readings, and acknowledges commands on one
connection. The optional vision programs use the same packet builders and run
separately.

## Packets

| Sender | Packet | Meaning |
| --- | --- | --- |
| V5 | `C,PING,<id>\n` | Request an acknowledgment. |
| V5 | `C,RESET_TRACKING,<id>\n` | Reset OTOS position and heading to the origin. |
| V5 | `C,SET_POSE,<id>,<x>,<y>,<heading>\n` | Set the OTOS tracking pose. |
| V5 | `C,GET_STATUS,<id>\n` | Read the current OTOS status snapshot. |
| `vexpi`, `vexpi_serial_diag` | `A,<id>,OK\n` | Successful PING or completed OTOS mutation. The diagnostic supports PING. |
| `vexpi` | `A,<id>,ERR,<code>\n` | OTOS command failed or was rejected. |
| `vexpi` | `A,<id>,OK,OTOS,<available>,<health>,<initialized>,<calibration>,<streaming>,<set_pose_supported>\n` | GET_STATUS result. |
| `vexpi` | `O,<x>,<y>,<heading>\n` | OTOS pose: inches forward, inches right, degrees clockwise. Values have three decimal places. |
| `vexpi` | `D,<sensor_id>,<distance_cm>,<status>\n` | TF-Luna measurement for one enabled sensor. |
| `red_tracker` | `R,<inches>\n` | A red target is being tracked at the given integer distance. |
| `red_tracker` | `N,0\n` | No usable target this frame. |
| `depth_center_demo` | `<centimetres>,<offset>\n` | Legacy untagged center distance. The offset is currently zero. |

For example, `O,12.000,3.000,-90.000` means 12 inches forward, 3 inches
right, and a heading of -90 degrees. OTOS warnings pause pose packets until
readings recover. After an I²C outage, packets resume only if the tracking
reference is verified. Fatal sensor faults and lost references require an
operator restart as described in [deployment.md](deployment.md).

`D,tfluna-1,125,VALID` reports a 125 cm distance. Sensor IDs contain 1 to 32
ASCII letters, digits, hyphens, or underscores. `WAITING` means the UART is open
and awaiting its first frame, `INVALID` means the frame carries an unreliable
measurement, `STALE` means no checksum-valid frame arrived for 250 ms, and
`UNAVAILABLE` means the UART could not be opened or disconnected. Distance is
zero in all four states. The Pi sends up to 20 packets per second per enabled
sensor and sends each valid sample at most once. Busy or stalled USB writes are
dropped. Receivers should invalidate the cached distance on any non-`VALID`
status or when no `D` packet has arrived for that sensor for 300 ms.

## Commands received by the Pi

Send `C,PING,42\n` to receive `A,42,OK\n`, including during OTOS calibration or
when the sensor is unavailable. The request ID is an unsigned 32-bit decimal
integer (0 through 4294967295) written with ASCII digits. The Pi echoes the
digits as sent, including any leading zeros.

Use a single LF byte as the terminator. The Pi ignores malformed command
envelopes, unknown command names and PING with arguments. For a recognized OTOS
command with a valid envelope, invalid arguments get an error response. If a
line exceeds 64 bytes before its LF, the Pi drops it through the next LF and
resumes parsing. Partial lines and unsent replies are discarded on reconnect.
The Pi retries opening the configured port once per second.

`RESET_TRACKING` and `GET_STATUS` take zero arguments. A tracking reset
preserves IMU calibration. `SET_POSE` takes exactly three decimal numbers
with the same axes and units as the `O` packet. Decimal points and scientific
notation are accepted. Use a minus sign for negatives and omit whitespace and
leading plus signs. X and Y are in `[-393.700, 393.700)` inches and heading is
in `[-180, 180]` degrees. The endpoints `-180` and `180` represent the same
heading and are encoded as `180` on the wire. The sensor quantizes the values
to about 0.012 inches and 0.0055 degrees. SET_POSE is enabled for the verified
SparkFun OTOS firmware 1.0. It sets the tracking origin using a burst write
to the six position registers. [SparkFun OTOS register map](https://github.com/sparkfun/SparkFun_Optical_Tracking_Odometry_Sensor/blob/main/Firmware/OTOS_Register_Map.pdf)

| Error code | Meaning |
| --- | --- |
| `INVALID_ARGUMENTS` | Wrong argument count, invalid decimal number, nonfinite value, or out-of-range pose. |
| `OTOS_UNAVAILABLE` | OTOS is absent, starting, stopped, or currently unreachable over I²C. |
| `OTOS_UNHEALTHY` | OTOS reported a warning, fatal fault, lost tracking reference, or invalid measurement, or its worker halted. |
| `UNSUPPORTED` | SET_POSE has no verified support on the detected firmware. |
| `BUSY` | An OTOS mutation is already queued or executing. |
| `DUPLICATE_REQUEST` | This mutation ID is at or below the last accepted mutation ID on this connection. The original operation may still be in progress. |
| `HARDWARE_FAILURE` | The sensor write did not report a complete I²C transfer. The resulting pose may be uncertain. |

The status fields follow `A,<id>,OK,OTOS` in the order below. GET_STATUS
also succeeds when OTOS is unavailable. It reads a snapshot without waiting
for I²C.

| Field | Values |
| --- | --- |
| `available` | `1` if the OTOS was detected and the latest observation indicates a reachable sensor, otherwise `0`. |
| `health` | `UNKNOWN`, `HEALTHY`, `WARNING`, `FATAL`, `I2C_FAILURE`, `REFERENCE_LOST`, or `INVALID_MEASUREMENT`. |
| `initialized` | `1` if device identification and the startup self-test succeeded, otherwise `0`. |
| `calibration` | Last startup calibration state, one of `NOT_STARTED`, `IN_PROGRESS`, `COMPLETE`, or `FAILED`. |
| `streaming` | `STOPPED` without a running worker, `WAITING` for the first sample, `ACTIVE` for healthy sampling, `PAUSED` during a mutation or degraded reads, or `HALTED` after a terminal fault. This field describes the sensor worker. |
| `set_pose_supported` | `1` if startup verified firmware 1.0, otherwise `0`. Mutations still require a healthy stream. |

For example, a healthy OTOS with verified SET_POSE support replies
`A,42,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n` to `C,GET_STATUS,42\n`.

Use increasing numeric IDs for mutations, as Override already does for its
command requests. A queued ID is consumed even if its hardware operation fails
or the serial peer leaves. A new USB connection starts a new ID lifecycle.
Send one mutation at a time and wait for its completion. The worker checks health
and the originating connection before accessing the sensor. The successful
reply follows the sensor write, and subsequent pose packets use newly sampled
coordinates. The Pi abandons queued work if it detects that the originating
connection closed. An in-flight I²C write can still complete, with its reply
discarded on disconnect. On a timeout or reconnect, inspect GET_STATUS and fresh
odometry before deciding whether to issue a new mutation. Never automatically
resend a mutation.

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
2. Register the handler on a `CommandDispatcher` before moving it into
   `CommandPoller`. The default dispatcher supplies PING for the production
   runtime and the standalone diagnostic. The production app registers the OTOS
   handlers. A reply handler can format an immediate response or defer the reply
   to the worker using the originating connection. Registration rejects duplicate
   names. Request fields borrow the current line. Copy fields the worker needs.
3. Return promptly on the polling thread. Read a worker's status snapshot or
   submit validated work to its bounded queue. Keep I²C on the worker thread.
   Document what completion means and cover it in the serial tests.

## Receiver behavior

Accumulate bytes until a newline, then parse one complete line. A serial read
may contain part of a line or multiple lines. Check the leading tag and the
expected number of fields before using the values. Match `A` packets by request
ID and continue reading `O` packets. On a successful mutation ACK, drop any
previously cached OTOS pose and use the next `O` packet as the new frame.
Override's current command encoder and acknowledgment parser support PING with
a 250 ms command timeout. To use these commands in Override, extend the encoder
and accept the status and error frames above alongside the existing ACK.
Keep the 300 ms pose staleness check for odometry. [Override coprocessor protocol](https://github.com/AON-Robotics/Override/blob/5b3cd7dfad40edb970e05ceba93fe22169127ecb/src/aon/coprocessor/protocol.cpp)
