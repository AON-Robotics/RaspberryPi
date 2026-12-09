# Test USB serial with the V5 Brain

## Run the automated checks

On the Raspberry Pi, from the repository root, run the following commands.
The tests use pseudo-terminals and can run with both the OTOS and Brain unplugged.

```sh
cmake -S . -B build -DBUILD_TESTING=ON &&
cmake --build build -j"$(nproc)" &&
ctest --test-dir build --output-on-failure
```

Expect `packet_format`, `serial_recovery`, `serial_commands`, and `otos_driver`
to pass. The serial tests cover handler registration, split and batched lines,
invalid input, overflow recovery, concurrent pose and ACK writes, and discarding
partial commands and stale replies on reconnect. The OTOS suite also checks
command replies, write ordering, and disconnects around I²C writes.

## Connect the Brain and run the diagnostic

1. Use a USB data cable to connect the powered V5 Brain directly to the Pi.
   Run `ls -l /dev/serial/by-id/` and look for the V5 User Port symlink, or
   compare `ls /dev/ttyACM*` before and after plugging the cable in. The User
   Port is usually `/dev/ttyACM1`. Use its persistent `/dev/serial/by-id/` path
   when available so the diagnostic can reopen it if Linux assigns a new number.
2. Stop the service and close any other program using the User Port. Start
   the diagnostic with the identified device path.

   ```sh
   sudo systemctl stop vexp.service
   ./build/vexpi_serial_diag /dev/ttyACM1
   ```

   The diagnostic logs `V5 User Port connected` on the Pi. It acknowledges
   PING with the OTOS unplugged and prints each sent ACK under `Sent to Brain`.
3. On the Brain, run a separate bench test program in its own slot. With
   PROS, disable COBS using `pros::c::serctl(SERCTL_DISABLE_COBS, nullptr)`,
   send the command bytes through `stdout` and flush, and read the Pi's bytes
   from `stdin`. Assemble received bytes into lines ending in LF, and display
   ACKs or counters on the Brain screen. [PROS serial streams](https://pros.cs.purdue.edu/v5/pros-4/filesystem.html#serial)

## Check both directions and reconnect

In the table, `\n` means one LF byte. Flush each write from the Brain, including
each part of the split command. Use fresh request IDs for new checks.

| Check | Send from the Brain | Expect on the Brain |
| --- | --- | --- |
| Basic PING | `C,PING,42\n` | `A,42,OK\n` |
| Split command | `C,PI`, wait briefly, then `NG,43\n` | No reply before the LF, then `A,43,OK\n` |
| Batched commands | `C,PING,44\nC,PING,45\n` in one write | `A,44,OK\n` followed by `A,45,OK\n` |
| Invalid ID | `C,PING,-1\nC,PING,46\n` | Only `A,46,OK\n` |
| Overlength line | At least 65 `X` bytes followed by `C,PING,47\nC,PING,48\n` | Only `A,48,OK\n` |

Stop the diagnostic with Ctrl-C and restart it as
`./build/vexpi_serial_diag --stream /dev/ttyACM1` to send synthetic
`O,1.000,2.000,3.000\n` packets at approximately 50 Hz. Send PINGs while the
Brain is reading continuously. Expect both complete pose lines and the
matching ACKs in the same stream.

With the diagnostic still running, send and flush `C,PING,` without LF, then
unplug and reconnect the USB cable. Wait for the Pi to log
`V5 User Port connected` again. Clear any partial line in the Brain's receive
buffer and send `49\nC,PING,50\n`. Expect `A,50,OK\n` and, with `--stream`,
resumed synthetic poses.

To verify with real OTOS data, stop the diagnostic and start
`sudo systemctl start vexp.service`. Keep the robot flat and still for
calibration. Send a PING during startup and another after pose packets begin.
Both should be acknowledged, and the Brain should continue receiving
`O,<x>,<y>,<heading>\n` packets while the sensor is healthy.

## Check OTOS commands on the bench

Stop the diagnostic and service, then run `./build/vexpi --debug /dev/ttyACM1 /dev/i2c-1`
with the confirmed device paths. Disable the drivetrain and keep the robot flat
and still during calibration. Send the LF-terminated frames from the Brain test
program and record receive lines in order.

| Send from the Brain | Verify |
| --- | --- |
| `C,GET_STATUS,100\n` | On healthy firmware 1.0, expect `A,100,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n`. |
| `C,RESET_TRACKING,101\n` from a nonzero pose | Expect `A,101,OK\n`, then a pose near zero. Check ACK ordering and confirm calibration does not restart. |
| `C,SET_POSE,102,12,-5,90\n` | Expect `A,102,OK\n`, then a pose near `O,12.000,-5.000,90.000\n`. Move the robot and verify tracking continues from there. Firmware without verified support returns `UNSUPPORTED`. |
| `C,SET_POSE,0102,0,0,0\n` after request 102 succeeds, then `C,SET_POSE,103,12,nan,90\n` | Expect `DUPLICATE_REQUEST` and `INVALID_ARGUMENTS`, with no pose jump. |

Disconnect USB just after sending a mutation. After reconnect, clear any partial
receive line and send a fresh PING and GET_STATUS. Check for their replies and
verify the interrupted request is neither acknowledged nor replayed. An I²C
write already underway can finish, so inspect fresh odometry before issuing
another mutation.

Restart with OTOS unplugged. GET_STATUS should report unavailable, a mutation
should return `OTOS_UNAVAILABLE`, and PING should still succeed. With a healthy
stream, power-cycle OTOS and check that streaming halts on a lost tracking
reference without recalibrating. [Full wire contract and error codes](serial-protocol.md)
