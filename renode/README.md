# Renode simulation (STM32H563 / cerberus-3)

Runs the real cerberus-3 firmware in [Renode](https://renode.io) with CAN, ADC/pedals,
SHT30 and LSM6DSV16X emulated.

## Run

```bash
cd ~/NER/h5-projects-rs/cerberus-3 && cargo build --release --features renode   # defmt over USART1
cd <renode portable dir> && ./renode ~/NER/h5-projects-rs/renode/cerberus-3.resc
nc localhost 3456 | defmt-print -e ~/NER/h5-projects-rs/target/thumbv8m.main-none-eabihf/release/cerberus-3
```

Host CAN (candump/cansend): create `vcan0` (see `cerberus-3-socketcan.resc` header) and run
`cerberus-3-socketcan.resc` instead.

Host Ethernet (Zenoh to a real router): make your PC `10.0.0.1` on a TAP interface and run
`zenohd` (see `cerberus-3-tap.resc` header), then run `cerberus-3-tap.resc`. Without it, nothing
answers the firmware's ARP for 10.0.0.1, Zenoh connect times out after ~10 s and
`ETHERNET_FAULT` is set (nereth does not retry).

## Monitor commands

| What | Command |
|---|---|
| APPS1 / APPS2 / BSE1 / BSE2 (ADC pin volts = sensor V x 0.6) | `sysbus.adc2 SetChannelVoltage 12 1.65` (APPS1), `10` (APPS2), `2` (BSE1), `6` (BSE2) |
| Plain ADC1 channel | `sysbus.adc1 SetChannelVoltage 3 1.0` |
| Mux input (selectHigh true/false) | `sysbus.adc1 SetMuxInputVoltage 9 false 2.32` (LV battery) |
| Mux map | ch0/PC6: high BRAKELIGHT, low BATTBOX · ch15/PC7: high LFIU_1, low LFIU_2 · ch5/PC8: high LV eFuse, low SHUTDOWN · ch9/PC9: high RADFAN, low LV_BATT |
| Show mux state | `sysbus.adc1 GetMuxes` |
| SHT30 | `sysbus.i2c2.sht30 Temperature 60`, `sysbus.i2c2.sht30 Humidity 70` |
| IMU (g, dps, °C) | `sysbus.spi2.imu AccelerationX 0.5`, `AngularRateZ 2`, `Temperature 30` |
| User button (PE2) | `sysbus.gpioE.userButton PressAndRelease` (or `Press` / `Release`) |
| Ethernet cable unplug / replug | `sysbus.ethernet.phy LinkUp false` / `true` |
| PHY / PLCA state | `sysbus.ethernet.phy PlcaEnabled`, `PlcaNodeId`, `PlcaNodeCount`, `GetMmdRegister 31 0xCA02` |
| DMA debug | `sysbus.lpdma1 GetChannelsInfo` |
| Reboot firmware | `machine Reset` (ADC inputs go back to the resting values in `analogDefaults`) |

## shepherd-3 (BMS)

```bash
cd ~/NER/h5-projects-rs/shepherd-3 && cargo build --release --features renode   # defmt over USART1
cd <renode portable dir> && ./renode ~/NER/h5-projects-rs/renode/shepherd-3.resc
nc localhost 3457 | defmt-print -e ~/NER/h5-projects-rs/target/thumbv8m.main-none-eabihf/release/shepherd-3
```

Docker: `CAN_IF= ./docker/sim up shepherd-3` (monitor on port 1235). Per-cell values are only logged
when built with `DEFMT_MONITOR=on cargo build --release --features renode`.

Emulated: 10 ADBMS6830B on one isoSPI ring (`segA` = line A on SPI1/PG10 at chip 0, `segB` =
line B on SPI2/PA3 at chip 9; `shepherd-3.resc` replaces the cerberus IMU on spi2 with `segB`)
and the HV plate ADBMS2950B (`hvA` = SPI3/PA4, `hvB` = SPI4/PE4). Defaults: 3.7 V cells
(C1-C13), 25 degC thermistors and die, 481 V pack, 0 A, TS 0 V. Chips are 0-based, cells and
GPIOs 1-based. Both ends of a chain accept the same commands.

| What | Command |
|---|---|
| Cell voltage (chip, cell, V) | `sysbus.spi1.segA SetCellVoltage 3 5 3.55`, `SetAllCellVoltages 3.7`, `GetCellVoltage 3 5` |
| Thermistor (chip, GPIO, degC) | `sysbus.spi1.segA SetThermistorTemperature 3 6 40`, `SetAllThermistorTemperatures 25` |
| Raw GPIO / die temp | `sysbus.spi1.segA SetGpioVoltage 0 3 1.2`, `SetDieTemperature 2 60` |
| C/S mismatch, open wire | `sysbus.spi1.segA SetRedundantOffset 1 4 0.05`, `SetOpenWire 1 4 true` |
| PEC errors | `sysbus.spi1.segA InjectReadPecErrors 4 3` (chip, count), `InjectCommandPecErrors 1` |
| isoSPI faults | `sysbus.spi1.segA BreakLink 5` / `RepairLink 5` (cable chip 5-6), `DisconnectChip 6` / `ReconnectChip 6`, `PowerCycle -1` |
| Segment state | `sysbus.spi1.segA Dump` |
| HV plate | `sysbus.spi3.hvA PackCurrent 120` (A, + = discharge), `PackVoltage 480`, `TsVoltage 470`, `ShuntTemperature 35`, `DieTemperature 30` |
| HV plate faults | `sysbus.spi3.hvA BreakLine "A"` / `RepairLine "A"`, `InjectReadPecErrors 20`, `InjectCommandPecErrors 1`, `PowerCycle`, `Dump` |

## lightning (RulesBoards, STM32H523)

```bash
cd ~/NER/RulesBoards/lightning && cargo build --release --features renode   # defmt over USART2 (PA2)
./docker/sim up lightning      # or: ./renode ~/NER/h5-projects-rs/renode/lightning.resc
nc localhost 3458 | defmt-print -e ~/NER/RulesBoards/target/thumbv8m.main-none-eabihf/release/lightning   # without docker
```

`lightning.repl` reuses `stm32h563.repl` (same H5 memory map, IRQs and peripheral IP) with the
H523's 512 KiB flash, and adds the status LEDs: `redLed` on PA4 and `greenLed` on PA3. The H563 RAM is
a superset of the H523's. Ethernet and the cerberus SHT30/IMU stay modelled but Lightning never touches
them. Every LED change is logged (`gpioA.redLed: LED state changed to True`).

The LEDs stay off for the 5 s grace period after boot, and frames received in that window are ignored.
Lightning stays off (Startup) until it has seen both IMD and BMS. Bits are packed MSB first.

| What | Command |
|---|---|
| LED state | `sysbus.gpioA.redLed State`, `sysbus.gpioA.greenLed State` (monitor, port 1236) |
| IMD OK / device error | `cansend vcan0 037#0000000000000000` / `cansend vcan0 037#0000000080000000` (`HV_pos_conn_fail`: `...40000000`) |
| BMS OK / critically faulted | `cansend vcan0 0000001E#00` / `cansend vcan0 0000001E#80` (extended ID) |
| Reset latching fault (VCU) | `cansend vcan0 510#80` (red only clears once the fault is gone) |
| Pulse from Lightning | `candump vcan0,AAE:1FFFFFFF` (extended 0xAAE every 500 ms) |

Expected: off -> green (IMD and BMS OK) -> red (any fault, latched) -> green after `510#80` with no fault.

The `.resc` sets `sysbus.lpdma1 LegacyUnpacedStatus false`: Lightning's boot-time LPUART1 DMA write
otherwise never completes, so `main` hangs before starting the watchdog (see `STM32H5_GPDMA.cs`).

## Files

| File | What |
|---|---|
| `stm32h563.repl` | Platform (derived from Renode's stm32c5a3.repl; H563 memory, IRQs, clocks at 175 MHz) |
| `cerberus-3.resc`, `cerberus-3-socketcan.resc`, `cerberus-3-tap.resc` | Startup scripts (plain / + host CAN / + host Ethernet) |
| `STM32H5_FDCAN.cs` | Renode STM32_FDCAN + fix for extended IDs > 0xFFFF |
| `STM32H5_EXTI.cs` | Renode STM32WBA_EXTI + working interrupt mask (IMR1), write-1-to-clear pending flags |
| `STM32H5_GPDMA.cs` | Renode STM32WBA55_GPDMA + linked-list mode, hardware requests, IDLEF |
| `STM32H5_ADC.cs` | H5 ADC (Renode STM32_ADC_Common) + GPDMA routing + analog mux |
| `STM32H5_SPI.cs` | Renode STM32H7_SPI + receive-only mode, TX/RX DMA requests (SPI1-4) |
| `shepherd-3.resc`, `shepherd-3-board.resc`, `shepherd-3.repl`, `shepherd-3-lineb.repl` | shepherd-3 startup (standalone / composable board setup) and board devices |
| `ADBMS6830B.cs`, `ADBMS2950.cs` | isoSPI daisy chain of ADBMS6830B cell monitors; ADBMS2950B pack monitor (see file headers) |
| `SHT3x.cs`, `LSM6DSV16X.cs` | Sensor models |
| `LAN8670.cs` | 10BASE-T1S PHY: BCR/BSR/ID, MMD indirect access, PLCA registers, `LinkUp` |
| `lightning.repl`, `lightning.resc` | Lightning (RulesBoards, STM32H523) board on top of `stm32h563.repl` |
| `stm32h5_rcc.py`, `stm32h5_flash.py` | Minimal RCC and flash-controller models |

## Not modelled / limitations

- ICACHE, debug unit (harmless warnings).
- Ethernet: frames are delivered instantly at "any speed" (no 10BASE-T1S timing, PLCA
  arbitration or collisions); MAC speed/duplex bits are ignored.
- ADC timing is abstract (~1 kHz sequences); no oversampling/differential/offsets.
- GPDMA: no 2D addressing, triggers, bursts or FIFO.
- SHT30/IMU: values are instant (no conversion timing, FIFO or interrupts).
- Clock-dependent values assume the h5-projects-rs 175 MHz clock tree.
