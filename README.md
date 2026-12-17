# Raspberry Pi VEX coprocessor

The team's Raspberry Pi is already set up. The project lives at
`/home/aonpi/RaspberryPi`, and `vexp.service` automatically runs
`build/vexpi` when the Pi boots.

The main runtime streams OTOS poses and answers V5 PING commands over the same
USB User Port. PING works while OTOS is calibrating or unavailable.
Keep the robot flat and still when starting it so OTOS can calibrate.

## Turn the runtime on or off

```bash
sudo systemctl start vexp.service    # On
sudo systemctl stop vexp.service     # Off until started again or the Pi reboots
sudo systemctl restart vexp.service  # Restart and recalibrate
```

Check whether it is running and view its logs:

```bash
systemctl status vexp.service
journalctl -u vexp.service -f
```

Press Ctrl-C to leave the log viewer; the runtime keeps running.
For boot on/off controls and updating code, see [deployment.md](docs/deployment.md).

## Where to put your code

| What you are adding | Where it belongs |
| --- | --- |
| A sensor or other component | Implementation in `src/<component>/`, headers in `include/vexpi/<component>/` |
| Startup and shutdown for a component that runs on the robot | `apps/main.cpp` |
| Robot OTOS offsets and scalars, TF-Luna UARTs | `apps/robot_config.hpp` |
| Camera processing | `src/vision/` and `include/vexpi/vision/` |
| Shared V5 serial communication | `src/serial/` and `include/vexpi/serial/` |
| Packet formats | `src/protocol/` and `include/vexpi/protocol/` |
| V5 command polling, handlers, and dispatch | `src/commands/v5_commands.cpp` and `include/vexpi/commands/v5_commands.hpp` |
| A standalone demo or diagnostic | `apps/` (camera demos go in `apps/vision/`) |
| Tests | `tests/<component>/` |
| Sources and libraries to build | `CMakeLists.txt` |

To run your component **alongside OTOS at boot**, wire its worker into
`apps/main.cpp` and include its sources/library in the `vexpi` build. Adding a
file or a standalone executable alone does not make it start automatically.
See [Adding a component to the boot runtime](docs/deployment.md#adding-a-component-to-the-boot-runtime)
for the steps.

Camera programs (`red_tracker` and `depth_center_demo`) are currently separate
diagnostics. They do not run inside `vexpi`. Components running together must
share the runtime's `PacketSender` instead of opening competing V5 connections.

## Apply your changes

```bash
cd /home/aonpi/RaspberryPi
sudo systemctl stop vexp.service
cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j"$(nproc)" && ctest --test-dir build --output-on-failure && sudo systemctl start vexp.service
```

If configure, build, or tests fail, fix the error and rerun the command. The
runtime stays stopped until all steps succeed. No service reinstall is needed
for normal C++ changes.

OTOS sends `O,<x inches>,<y inches>,<heading degrees>` packets. Packet formats
and guidance on the V5 receiver and adding commands are in
[serial-protocol.md](docs/serial-protocol.md).
For automated checks and a sensor-free test on the physical Brain, see the
[USB serial testing guide](docs/serial-testing.md).

## TF-Luna startup and testing

`apps/robot_config.hpp` determines which TF-Lunas start alongside OTOS at boot.
A normal `vexpi` launch starts every entry in `kTflunaDevices`. The current
config contains `tfluna-1` on `/dev/ttyAMA0`. An empty list starts zero TF-Luna
workers. Add a second entry after verifying its UART and separate physical pins.

Open the RaspberryPi checkout, then build and run the diagnostic.

```bash
cd /home/aonpi/RaspberryPi
cmake -S . -B build
cmake --build build --target luna-test
./build/luna-test --debug
```

The diagnostic defaults to `tfluna-1` on `/dev/ttyAMA0`. To select a different
sensor, use `./build/luna-test --debug <sensor-id> <uart-device>`.
Use the diagnostic while no TF-Luna worker is using that UART. Place a flat,
matte target 50, 100, and 200 cm from the sensor face. At each position, compare
the tape measurement with the reported `distance_cm` while `status=valid`.
The diagnostic reports five times per second. `--debug` includes sample age and
UART errors. It reports `waiting` while the UART is open and awaiting its first
checksum-valid frame, and `unavailable` if the UART cannot be opened or drops out.
It marks measurements outside 20–800 cm, below 100 signal strength, or above
32768 signal strength as `invalid` and shows their raw values.
A reading becomes `stale` after 250 ms without a checksum-valid frame, at which
point the diagnostic drops the distance and strength fields. Press Ctrl-C to stop.

To send the configured TF-Luna distances to the Brain alongside OTOS, run from the
checkout with the service inactive and the diagnostic closed.

```bash
cmake -S . -B build-tfluna
cmake --build build-tfluna --target vexpi
./build-tfluna/vexpi --debug /dev/ttyACM1
```

Debug output marks each packet `SENT` or `UNSENT`.
TF-Luna uses the `D` packet on the shared [USB serial link](docs/serial-protocol.md#packets).
Use `--tfluna ID` only to select a subset during manual testing. For example,
`./build-tfluna/vexpi --debug --tfluna tfluna-1 /dev/ttyACM1` starts just
`tfluna-1`. Repeat `--tfluna ID` for each sensor you want to run. Unknown IDs
are rejected.
