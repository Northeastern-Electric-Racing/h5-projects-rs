# Boards in Docker (Renode)

Each board runs in its own container from one shared image (`ner-renode`), which holds Renode plus `defmt-print`.
The container mounts the repo, so firmware ELFs, `renode/*.resc` scripts and the `.cs` models come from your
checkout. Rebuilding firmware or editing a model never needs an image rebuild; just restart the board.

## Quick start (cerberus-3)

```bash
./docker/sim build                                                      # once (or after changing the Dockerfile)
(cd cerberus-3 && cargo build --release --features renode)              # firmware, built on the host
./docker/sim up cerberus-3                                              # decoded defmt logs in the foreground; Ctrl-C stops it
```

Background instead: `./docker/sim up -d cerberus-3`, then `./docker/sim logs -f cerberus-3`, and `./docker/sim down`.
After rebuilding firmware: `./docker/sim restart cerberus-3`.

## Lightning (RulesBoards repo)

Lightning's firmware is in `../RulesBoards` (STM32H523). `./docker/sim` mounts that checkout too
(`RULES_ROOT`, default `../RulesBoards` next to this repo):

```bash
(cd ../RulesBoards/lightning && cargo build --release --features renode)   # defmt over USART2 instead of RTT
./docker/sim up lightning                                                   # logs 3458, monitor 1236
```

LED changes are printed in the container log (`gpioA.redLed: LED state changed to True`). See
`renode/README.md` for the CAN frames that drive it and the monitor commands.

## Talking to a running board

| What | How |
|---|---|
| Renode monitor | `nc localhost 1234` (or `telnet localhost 1234`), e.g. `sysbus.adc2 SetChannelVoltage 12 1.65` |
| defmt logs | in `docker logs`; or start with `DECODE_LOGS=0` and run `nc localhost 3456 \| defmt-print -e target/thumbv8m.main-none-eabihf/release/cerberus-3` yourself |
| CAN | the board's `canHub` is bridged to host `vcan0`, so use `candump vcan0` / `cansend vcan0 ...` on the host |
| Ethernet / Zenoh | `CERBERUS_TAP=renode-tap0 ./docker/sim up cerberus-3` bridges `ethSwitch` to a host TAP (setup in `renode/cerberus-3-tap.resc`) |

## Options (environment variables)

| Variable | Default | Meaning |
|---|---|---|
| `CAN_IF` | `vcan0` | Host CAN interface to bridge to. `CAN_IF=` disables the bridge. If it doesn't exist the board runs without it (with a warning). |
| `CERBERUS_TAP` | empty | Host TAP interface for cerberus-3 Ethernet. |
| `DECODE_LOGS` | `1` | `0` leaves the log port free for your own decoder. |
| `RENODE_LOG_LEVEL` | `3` | Renode's own messages: `2` shows peripheral warnings, `1` info, `0` debug. |

One-time host setup for CAN (lost on reboot):

```bash
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
```

## How it fits together

- **Host networking.** Every board container uses `network_mode: host`. All boards bridged to the same `vcan0`
  share one CAN bus with each other and with host tools. Log and monitor ports are plain localhost ports, so each
  board needs its own (cerberus-3: logs 3456, monitor 1234; shepherd-3: 3457/1235; lightning: 3458/1236).
- **Same path inside and outside.** The repo is mounted at its host path (`H5_ROOT`, set by `./docker/sim`)
  because the `.resc` scripts currently include files by absolute path. `entrypoint.sh` also adds `renode/` to
  Renode's search path, so once the scripts use relative includes (`include @STM32H5_FDCAN.cs`) this
  same-path mount can become any fixed path such as `/work`.
- **What each board's script must provide.** `entrypoint.sh` sets `$bin` and `$logport`, includes the board's
  `RESC`, then bridges the CAN hub named `canHub` and the Ethernet switch named `ethSwitch`. Keep those names when
  writing a new board script.

## Zenoh: decoded data from the emulated car

`./docker/start` also runs two more containers on the host network (unless `--no-zenoh`):

- **zenohd** (`eclipse/zenoh:1.9.0`, config `zenoh/zenohd.json5`). Listens on tcp/7447 for tools,
  udp/7447 for board Ethernet, and serves its REST API on :8000.
- **calypso**, built from your local `../Calypso` checkout (`calypso.Dockerfile`), so it decodes with your local
  Odyssey-Definitions JSON. It reads `vcan0`, which every board is bridged to, and publishes `ServerData` protobufs
  to zenohd. Use another checkout with `CALYPSO_DIR=/path/to/Calypso`. After changing definitions, rebuild with
  `COMPOSE_PROFILES=zenoh ./docker/sim build calypso` (incremental, about a minute).

Watch the decoded topics with zenohui (the Zenoh TUI in the NER `mqttui` repo, built from your local `../mqttui`;
use another checkout with `MQTTUI_DIR=/path/to/mqttui`):

```bash
./docker/sim run --rm zenohui                  # every topic (q to quit)
./docker/sim run --rm zenohui 'BMS/Cells/**'   # only some topics (Zenoh key expression)
```

Or run a zenohui you installed on the host: `zenohui --config docker/zenoh/client.json5`.

End-to-end example: set a cell on the emulated BMS chip, and `BMS/Cells/Volts_Low_Value` becomes 3.42 in zenohui:

```bash
printf 'mach set "shepherd-3"\nsysbus.spi1.segA SetCellVoltage 3 5 3.42\n' | nc -q1 localhost 1235
```

Tools on the host (e.g. a dashboard) connect with any Zenoh client to `tcp/127.0.0.1:7447`; `zenoh/client.json5`
is a ready config. Scouting is off everywhere, so the emulated car never mixes with a real car on the LAN.

Calypso's own logs (`./docker/sim logs -f calypso`) print the decode rate every 3 s; `CALYPSO_LOG=debug` for more.

## Adding a board

Copy a board service in `compose.yaml` (e.g. `shepherd-3`) and give it its own
`BOARD`, `RESC`, `ELF`, `LOG_PORT` and `MONITOR_PORT`.

Renode version: pinned in the `Dockerfile` (`RENODE_BUILD`) to the build the custom models were developed
against. Bump it deliberately and re-test the models.
