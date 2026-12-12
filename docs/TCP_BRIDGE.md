# Laptop–Raspberry Pi TCP bridge

## Data flow

```text
hitl_sim.py (laptop)                         rslk_tcp_client.py (Pi)          TI-RSLK
--------------------                         -----------------------          -------
command TCP server  :5000  === TCP commands ==> command receiver  === raw char ==> UART :115200
telemetry TCP server:5001  <== UART lines ===== UART reader        <=== lines ===== UART
```

The laptop is always the TCP listener. The Pi initiates two independent TCP client connections:

- **Command connection:** the laptop sends one raw ASCII character (`F`, `B`, `L`, `R`, `S`, `Z`, `P`, `D`, `C`, `Q`, `M`, or `H`). No newline is added, matching `Lab16_Tach_UART`.
- **Telemetry connection:** the Pi sends each UART line unchanged, including its newline. The laptop parses odometry and arm status from this stream.

Camera frames use a third connection (port 5002) from a separate Pi program, `tools/rslk_camera_client.py`, so a camera fault cannot affect the stop behaviour described here. See [VISION.md](VISION.md).

One command client and one telemetry client are active at a time. The command and telemetry loops reconnect independently. On initial command connection, command disconnection, and shutdown, the Pi writes `S` to the UART so previous motion is not resumed. This is a software safeguard, not a replacement for the robot's physical stop mechanisms.

## Same-system simulation

Terminal 1:

```sh
python3 hitl_sim.py --no-browser
```

Terminal 2:

```sh
python3 tools/rslk_tcp_client.py --demo
```

Then open `http://127.0.0.1:8765`. The client's demo transport simulates 50 Hz drive kinematics, 10 Hz odometry, and basic arm responses. It uses only the Python standard library. By contrast, `python3 hitl_sim.py --demo` uses the older built-in simulator and does not start TCP.

Non-default local ports can be selected explicitly; both programs must use matching values:

```sh
python3 hitl_sim.py --command-port 6000 --telemetry-port 6001
python3 tools/rslk_tcp_client.py --command-port 6000 --telemetry-port 6001 --demo
```

## Raspberry Pi setup

On the laptop:

```sh
python3 hitl_sim.py --tcp-host 0.0.0.0
```

Find the laptop's LAN IP, for example with `ipconfig getifaddr en0` on macOS or `hostname -I` on Linux. Copy only the standalone client to the Pi:

```sh
scp tools/rslk_tcp_client.py pi@raspberrypi.local:/home/pi/
ssh pi@raspberrypi.local
sudo apt update
sudo apt install -y python3-serial
```

On the Pi:

```sh
python3 /home/pi/rslk_tcp_client.py \
  --host LAPTOP_IP \
  --port /dev/ttyACM0 \
  --baud 115200
```

If the UART has another name, check `ls /dev/ttyACM* /dev/ttyUSB*` after connecting the TI board. The Pi user also needs permission to open that device (commonly membership in the `dialout` group). Do not run another program that owns the same UART.

## View forwarded data on the Pi

Run the client with `--verbose`:

```sh
python3 /home/pi/rslk_tcp_client.py \
  --host LAPTOP_IP \
  --port /dev/ttyACM0 \
  --verbose
```

It prints each command written to UART:

```text
UART TX (TCP/client -> TI-RSLK): b'F'
```

It also prints every available chunk of UART output immediately, before forwarding that same chunk to the laptop:

```text
UART RX (TI-RSLK -> TCP/client): b'X=0.0 cm, Y=1.6 cm, Th=90.0 deg, L=26, R=26\r'
```

The `b'...'` representation makes otherwise invisible `\r` and `\n` line endings visible. UART reads do not wait for a complete line. Stop the client with Ctrl-C to end the logging.

## Troubleshooting

- **“Raspberry Pi command client is not connected”**: start the Pi client and check the laptop address, firewall, and matching port numbers.
- **Telemetry stays at “waiting”**: the command and telemetry ports are separate; check port 5001 as well as 5000.
- **Connection refused**: start `hitl_sim.py` first, and use `--tcp-host 0.0.0.0` for a remote Pi. The default `127.0.0.1` intentionally accepts only same-computer clients.
- **Serial permission/device error**: confirm the UART path and Pi user permissions; `--demo` does not need a UART.
- **No mission motion**: telemetry must be flowing so the planner has a current pose, and the firmware's own arming/safety requirements still apply.

The protocol is intended for a trusted LAN. It does not provide authentication or encryption, so do not expose these ports to an untrusted network.

## Test

```sh
python3 -m unittest discover -s tests -p 'test_tcp_bridge.py' -v
```

The tests start the actual server and standalone client on ephemeral localhost ports, verify bidirectional command/telemetry traffic, arm responses, invalid/disconnected command handling, and stop-on-command-disconnect behavior.
