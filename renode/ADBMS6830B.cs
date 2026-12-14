//
// Copyright (c) 2026 NER (Northeastern Electric Racing)
//
// This file is licensed under the MIT License.
//
// Analog Devices ADBMS6830B 16-channel battery cell monitor: a whole isoSPI daisy chain of
// N chips seen from one SPI controller. Written for the shepherd-3 (BMS) Renode simulation
// (h5-projects-rs) and loaded at runtime with `include @ADBMS6830B.cs` before the platform.
// Protocol from the ADBMS6830B datasheet and the adbms6830b driver shepherd builds against
// (bjackson312006/firmware-rs, branch adbms6830b.pwm-helper: chip/commands.rs, chip/pec.rs,
// chip/registers/*, line.rs, turnkey/api.rs).
//
// Topology. isoSPI is transparent at the SPI level, so the chain looks like one long shift
// register. Chips are numbered 0..N-1 from the line A end (same as the driver's ChipId):
//   * reads:  the first 8-byte block clocked out is chip 0's (nearest the host);
//   * writes: the last 8-byte block on the wire lands in chip 0 (the driver reverses its
//     payload for this).
// shepherd wires the chain as a ring: SPI1 (line A) at chip 0 and SPI2 (line B) at chip N-1.
// One instance is the line A end and owns the chips; a second instance created with
// `peer: <lineA instance>` is the line B end of the same chain and sees it reversed
// (its block 0 is chip N-1). A command reaches chips in order from its end and stops after
// a chip with CFGA.COMM_BK set, before a disconnected chip, and at a broken link.
//
//     segA: Sensors.ADBMS6830B @ spi1
//         chips: 10
//     segB: Sensors.ADBMS6830B @ spi2
//         peer: segA
//     gpioG:
//         10 -> segA@0          // chip select, active low (GPIO input 0)
//
// Frames are delimited by chip select (CS low .. CS high). A frame is the 2 command bytes
// plus the command PEC15, then either nothing, a write of one 6-data + 2-PEC10 block per
// chip, or a read of the same shape. A frame without bytes (CS pulse, used by the driver as
// an isoSPI wakeup pulse) only counts as activity.
//
// Modelled (the commands shepherd uses, plus a few neighbours):
//   WRCFGA/RDCFGA, WRCFGB/RDCFGB, WRPWMA/RDPWMA, WRPWMB/RDPWMB, WRCOMM/RDCOMM/STCOMM (stored only),
//   ADCV (single shot / continuous, RD, RSTF), ADSV (incl. open-wire even/odd), ADAX, ADAX2,
//   RDCVA-F, RDACA-F, RDFCA-F, RDSVA-F, RDAUXA-D, RDRAXA-D, RDSTATA-E, RDSTATCERR, RDSID,
//   CLRCELL, CLRFC, CLRAUX, CLRSPIN, CLRFLAG (masked), CLOVUV (masked),
//   PLADC, PLCADC, PLSADC, PLAUX, PLAUX2, SNAP/UNSNAP, MUTE/UNMUTE, RSTCC, SRST.
//   Not modelled: RD*ALL multi-group reads, LPCM, retention, I2C/SPI master via COMM,
//   discharge effects on cell voltages, IIR filter dynamics (FC = AC = C), noise.
//
// Datasheet behaviour that the firmware can observe:
//   * Command PEC15 wrong: the command is ignored (no CCNT change); a read returns 0xFF.
//   * Write data PEC10 wrong for a chip: that chip discards the data and does not count
//     the command. (Same for chips that get no block because the write was too short.)
//   * CCNT (6 bits, reported in the top of every read PEC) counts every valid non-read
//     command (writes, ADC starts, polls, clears, SNAP, MUTE ...) and wraps 63 -> 1;
//     RSTCC and SRST set it to 0. (Same set as the driver's `Command::increments()`.)
//   * Power-on / SRST / sleep: registers to reset values, CCNT = 0, results 0x8000, and the
//     STATC/STATD flags latched as the datasheet POR values (incl. SLEEP) until CLRFLAG/CLOVUV.
//   * A chip that sees no isoSPI activity for 1.8 s (tSLEEP) goes to sleep and comes back
//     in the reset state with STATC.SLEEP set (e.g. after a disconnect or an unreached split).
//   * Conversions are instant except for the "busy" window seen by the PL* polls
//     (C-ADC 1 ms, S-ADC / RD=1 8 ms, AUX 1 ms, AUX2 8 ms). Results are taken from the
//     current inputs whenever a conversion runs; continuous ADCV/ADSV keep them live.
//     STATC.CT counts C-ADC conversions (1 per ms of virtual time in continuous mode).
//   * SNAP freezes C/AC/FC/S/STATC/STATD until UNSNAP (CFGA.SNAP_ST reads back);
//     MUTE/UNMUTE drive CFGA.MUTE_ST.
//   * STATD C*UV/C*OV latch when a C conversion is below VUV / above VOV (CFGB).
//   * STATC.CSxFLT latches when |C - S| exceeds CFGA.CTH on a redundant (RD=1) ADCV.
//
// Monitor commands (chip is 0-based like shepherd's ChipId, cell/gpio are 1-based like the
// datasheet's C1..C16 / GPIO1..GPIO10; any instance of the chain can be used):
//     sysbus.spi1.segA SetCellVoltage 3 5 3.55         // chip 3, cell 5, volts
//     sysbus.spi1.segA SetAllCellVoltages 3.7
//     sysbus.spi1.segA SetGpioVoltage 0 3 1.2          // raw GPIO3 volts on chip 0
//     sysbus.spi1.segA SetThermistorTemperature 0 1 40 // GPIO1 of chip 0 to 40 degC (shepherd NTC)
//     sysbus.spi1.segA SetAllThermistorTemperatures 25
//     sysbus.spi1.segA SetDieTemperature 2 60
//     sysbus.spi1.segA SetRedundantOffset 1 4 0.05     // S-ADC reads cell 4 of chip 1 50 mV high
//     sysbus.spi1.segA SetOpenWire 1 4 true            // open-wire test reads that cell as 0 V
//     sysbus.spi1.segA InjectReadPecErrors 4 3         // next 3 reads of chip 4 have a bad PEC
//     sysbus.spi1.segA InjectCommandPecErrors 1        // next command frame arrives corrupted
//     sysbus.spi1.segA DisconnectChip 6 / ReconnectChip 6
//     sysbus.spi1.segA BreakLink 5 / RepairLink 5      // cable between chip 5 and chip 6
//     sysbus.spi1.segA Dump                            // chip state table
//
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class ADBMS6830B : ISPIPeripheral, IGPIOReceiver
    {
        public ADBMS6830B(IMachine machine, int chips = 10, int cellsPerChip = 13, ADBMS6830B peer = null)
        {
            if(peer != null)
            {
                chain = peer.chain;
                fromLineB = true;
            }
            else
            {
                if(chips < 1 || chips > 64)
                {
                    throw new ArgumentException("chips must be 1..64");
                }
                if(cellsPerChip < 1 || cellsPerChip > Channels)
                {
                    throw new ArgumentException("cellsPerChip must be 1..16");
                }
                chain = new Chain(this, machine, chips, cellsPerChip);
            }
            Reset();
        }

        public void Reset()
        {
            // Chip state belongs to the chain (it is not reset with the MCU); only the port's
            // framing state is reset here. Use PowerCycle to reset the chips.
            chipSelectSeen = false;
            chipSelected = false;
            frame.Clear();
            response = null;
        }

        // GPIO 0: chip select, active low
        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                this.Log(LogLevel.Warning, "Unexpected GPIO {0}", number);
                return;
            }
            chipSelectSeen = true;
            var selected = !value;
            if(selected == chipSelected)
            {
                return;
            }
            chipSelected = selected;
            if(selected)
            {
                frame.Clear();
                response = null;
            }
            else
            {
                chain.EndFrame(this, fromLineB, frame);
                frame.Clear();
                response = null;
            }
        }

        public byte Transmit(byte data)
        {
            if(!chipSelected)
            {
                this.Log(LogLevel.Noisy, "Ignoring byte 0x{0:X2} sent while chip select is inactive", data);
                return 0xFF;
            }
            frame.Add(data);
            var index = frame.Count;
            if(index < CommandBytes)
            {
                return 0xFF;
            }
            if(index == CommandBytes)
            {
                response = chain.StartFrame(this, fromLineB, frame);
                return 0xFF;
            }
            var offset = index - CommandBytes - 1;
            if(response != null && offset < response.Length)
            {
                return response[offset];
            }
            return 0xFF;
        }

        public void FinishTransmission()
        {
            // Frames are delimited by the GPIO chip select. The SPI controller calls this at the
            // end of every DMA transfer, i.e. between the command and the payload of one frame.
        }

        // ---------------------------------------------------------------------------------
        // Monitor interface (all instances of a chain share the same chips)
        // ---------------------------------------------------------------------------------

        public int ChipCount => chain.Chips.Length;

        public void SetCellVoltage(int chip, int cell, double volts)
        {
            chain.GetChip(chip).Live.Cell[CheckCell(cell)] = volts;
        }

        public double GetCellVoltage(int chip, int cell)
        {
            return chain.GetChip(chip).Live.Cell[CheckCell(cell)];
        }

        public void SetAllCellVoltages(double volts)
        {
            foreach(var c in chain.Chips)
            {
                for(var i = 0; i < chain.CellsPerChip; i++)
                {
                    c.Live.Cell[i] = volts;
                }
            }
        }

        public void SetGpioVoltage(int chip, int gpio, double volts)
        {
            chain.GetChip(chip).Live.Gpio[CheckGpio(gpio)] = volts;
        }

        public double GetGpioVoltage(int chip, int gpio)
        {
            return chain.GetChip(chip).Live.Gpio[CheckGpio(gpio)];
        }

        // shepherd's thermistor network: 10 k pull-up from 3 V, NTC R25 = 10.1 k, B = 3462.28
        public void SetThermistorTemperature(int chip, int gpio, double celsius)
        {
            SetGpioVoltage(chip, gpio, ThermistorVolts(celsius));
        }

        public double GetThermistorTemperature(int chip, int gpio)
        {
            var v = GetGpioVoltage(chip, gpio);
            var r = 10000.0 * (3.0 - v) / v;
            return (298.15 * 3462.28) / (298.15 * Math.Log(r / 10100.0) + 3462.28) - 273.15;
        }

        public void SetAllThermistorTemperatures(double celsius)
        {
            foreach(var c in chain.Chips)
            {
                for(var i = 0; i < GpioCount; i++)
                {
                    c.Live.Gpio[i] = ThermistorVolts(celsius);
                }
            }
        }

        public void SetDieTemperature(int chip, double celsius)
        {
            chain.GetChip(chip).Live.DieTemp = celsius;
        }

        // Extra volts the S-ADC (redundant path) sees on a cell, to provoke CSxFLT.
        public void SetRedundantOffset(int chip, int cell, double volts)
        {
            chain.GetChip(chip).Live.SOffset[CheckCell(cell)] = volts;
        }

        public void SetOpenWire(int chip, int cell, bool open)
        {
            chain.GetChip(chip).Live.OpenWire[CheckCell(cell)] = open;
        }

        public void InjectReadPecErrors(int chip, int count)
        {
            chain.GetChip(chip).PendingReadPecErrors += count;
        }

        public void InjectCommandPecErrors(int count)
        {
            chain.PendingCommandPecErrors += count;
        }

        public void DisconnectChip(int chip)
        {
            var c = chain.GetChip(chip);
            c.Disconnected = true;
        }

        public void ReconnectChip(int chip)
        {
            chain.GetChip(chip).Disconnected = false;
        }

        // Breaks the isoSPI cable between chip `afterChip` and chip `afterChip + 1`.
        public void BreakLink(int afterChip)
        {
            chain.LinkBroken[CheckLink(afterChip)] = true;
        }

        public void RepairLink(int afterChip)
        {
            chain.LinkBroken[CheckLink(afterChip)] = false;
        }

        // Power-on reset of one chip (-1: all chips).
        public void PowerCycle(int chip)
        {
            foreach(var c in chain.Chips.Where(x => chip < 0 || x.Index == chip))
            {
                c.PowerOnReset(chain.Now, true);
            }
        }

        public string Dump()
        {
            return chain.Dump();
        }

        private static double ThermistorVolts(double celsius)
        {
            var r = 10100.0 * Math.Exp(3462.28 * (1.0 / (celsius + 273.15) - 1.0 / 298.15));
            return 30000.0 / (r + 10000.0);
        }

        private int CheckCell(int cell)
        {
            if(cell < 1 || cell > Channels)
            {
                throw new ArgumentException("cell must be 1..16");
            }
            return cell - 1;
        }

        private int CheckGpio(int gpio)
        {
            if(gpio < 1 || gpio > GpioCount)
            {
                throw new ArgumentException("gpio must be 1..10");
            }
            return gpio - 1;
        }

        private int CheckLink(int afterChip)
        {
            if(afterChip < 0 || afterChip >= chain.Chips.Length - 1)
            {
                throw new ArgumentException(String.Format("link index must be 0..{0} (between chip i and i+1)", chain.Chips.Length - 2));
            }
            return afterChip;
        }

        private readonly Chain chain;
        private readonly bool fromLineB;
        private readonly List<byte> frame = new List<byte>();
        private byte[] response;
        private bool chipSelectSeen;
        private bool chipSelected;

        private const int CommandBytes = 4;
        private const int GroupBytes = 6;
        private const int BlockBytes = 8;
        private const int Channels = 16;
        private const int GpioCount = 10;

        // ---------------------------------------------------------------------------------
        // Chain
        // ---------------------------------------------------------------------------------

        private class Chain
        {
            public Chain(ADBMS6830B owner, IMachine machine, int chips, int cellsPerChip)
            {
                this.owner = owner;
                this.machine = machine;
                CellsPerChip = cellsPerChip;
                Chips = new Chip[chips];
                for(var i = 0; i < chips; i++)
                {
                    Chips[i] = new Chip(i, cellsPerChip);
                    Chips[i].PowerOnReset(0, false);
                }
                LinkBroken = new bool[Math.Max(chips - 1, 0)];
            }

            public double Now => machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;

            public Chip GetChip(int index)
            {
                if(index < 0 || index >= Chips.Length)
                {
                    throw new ArgumentException(String.Format("chip must be 0..{0}", Chips.Length - 1));
                }
                return Chips[index];
            }

            // Chips reached from one end, nearest first.
            public List<Chip> Reach(bool fromLineB)
            {
                var result = new List<Chip>();
                var n = Chips.Length;
                for(var step = 0; step < n; step++)
                {
                    var i = fromLineB ? n - 1 - step : step;
                    if(step > 0)
                    {
                        var link = fromLineB ? i : i - 1;
                        if(LinkBroken[link])
                        {
                            break;
                        }
                    }
                    var chip = Chips[i];
                    if(chip.Disconnected)
                    {
                        break;
                    }
                    result.Add(chip);
                    if(chip.CommBreak)
                    {
                        break;
                    }
                }
                return result;
            }

            // Called once the 4 command bytes are in. Returns the bytes to clock out next (reads,
            // polls), or null.
            public byte[] StartFrame(ADBMS6830B port, bool fromLineB, List<byte> frame)
            {
                var now = Now;
                var reached = Reach(fromLineB);
                WakeAndTouch(reached, now);

                currentCommand = null;
                if(PendingCommandPecErrors > 0)
                {
                    PendingCommandPecErrors--;
                    port.Log(LogLevel.Info, "Injected command PEC error: frame ignored");
                    return null;
                }
                var cmd0 = frame[0];
                var cmd1 = frame[1];
                var pec = Pec15(new[] { cmd0, cmd1 });
                if(frame[2] != (byte)(pec >> 8) || frame[3] != (byte)pec || (cmd0 & 0xF8) != 0)
                {
                    port.Log(LogLevel.Warning, "Command PEC error ({0:X2} {1:X2} {2:X2} {3:X2}): ignored", cmd0, cmd1, frame[2], frame[3]);
                    return null;
                }
                var code = ((cmd0 & 0x07) << 8) | cmd1;
                var command = Decode(code);
                if(command == null)
                {
                    port.Log(LogLevel.Warning, "Unsupported command 0x{0:X3}: ignored", code);
                    return null;
                }
                currentCommand = command;
                currentReach = reached;
                port.Log(LogLevel.Noisy, "{0} {1} (0x{2:X3}) reaching {3} chip(s)", fromLineB ? "B" : "A", command.Name, code, reached.Count);

                switch(command.Kind)
                {
                case Kind.Read:
                {
                    var output = new byte[reached.Count * BlockBytes];
                    for(var p = 0; p < reached.Count; p++)
                    {
                        var chip = reached[p];
                        var data = command.Read(chip, now);
                        var block = DataBlockWithPec(data, chip.Ccnt);
                        if(chip.PendingReadPecErrors > 0)
                        {
                            chip.PendingReadPecErrors--;
                            block[BlockBytes - 1] ^= 0x01;
                            port.Log(LogLevel.Info, "Injected read PEC error on chip {0}", chip.Index);
                        }
                        Array.Copy(block, 0, output, p * BlockBytes, BlockBytes);
                    }
                    return output;
                }
                case Kind.Poll:
                {
                    var done = reached.All(c => command.PollDone(c, now));
                    foreach(var c in reached)
                    {
                        c.CountCommand();
                    }
                    var output = new byte[64];
                    for(var i = 0; i < output.Length; i++)
                    {
                        output[i] = done ? (byte)0xFF : (byte)0x00;
                    }
                    return output;
                }
                case Kind.Action:
                    foreach(var c in reached)
                    {
                        command.Action(c, now);
                        if(command.ResetsCounter)
                        {
                            c.Ccnt = 0;
                        }
                        else
                        {
                            c.CountCommand();
                        }
                    }
                    return null;
                default: // Write: data arrives next, applied at the end of the frame
                    return null;
                }
            }

            public void EndFrame(ADBMS6830B port, bool fromLineB, List<byte> frame)
            {
                if(frame.Count == 0)
                {
                    // CS pulse = isoSPI wakeup pulse
                    WakeAndTouch(Reach(fromLineB), Now);
                    return;
                }
                var command = currentCommand;
                currentCommand = null;
                if(frame.Count < CommandBytes || command == null || command.Kind != Kind.Write)
                {
                    return;
                }
                var payload = frame.Count - CommandBytes;
                var blocks = payload / BlockBytes;
                if(payload % BlockBytes != 0)
                {
                    port.Log(LogLevel.Warning, "{0}: payload of {1} bytes is not a whole number of blocks", command.Name, payload);
                }
                for(var p = 0; p < currentReach.Count; p++)
                {
                    var chip = currentReach[p];
                    var blockIndex = blocks - 1 - p;
                    if(blockIndex < 0)
                    {
                        port.Log(LogLevel.Debug, "{0}: chip {1} got no data block", command.Name, chip.Index);
                        continue;
                    }
                    var start = CommandBytes + blockIndex * BlockBytes;
                    var data = frame.Skip(start).Take(GroupBytes).ToArray();
                    var pec = Pec10(data, -1);
                    if((frame[start + 6] & 0x03) != ((pec >> 8) & 0x03) || frame[start + 7] != (byte)pec)
                    {
                        port.Log(LogLevel.Warning, "{0}: data PEC error for chip {1}: data discarded", command.Name, chip.Index);
                        continue;
                    }
                    command.Write(chip, data, Now);
                    chip.CountCommand();
                }
            }

            public string Dump()
            {
                var now = Now;
                var sb = new StringBuilder();
                sb.AppendFormat("t = {0:F1} ms, line A reaches {1} chip(s), line B reaches {2}\n", now, Reach(false).Count, Reach(true).Count);
                foreach(var c in Chips)
                {
                    sb.AppendFormat("chip {0}: {1}{2}ccnt={3} cfga={4} cfgb={5} cont={6} snap={7} mute={8} statC=[{9}] statD=[{10}]\n",
                        c.Index, c.Disconnected ? "DISCONNECTED " : "", c.CommBreak ? "COMM_BK " : "", c.Ccnt,
                        Hex(c.CfgA), Hex(c.CfgB), c.AdcvContinuous, c.Snapped, c.Muted, Hex(c.StatC), Hex(c.StatD));
                    sb.Append("    cells V: ");
                    sb.Append(String.Join(" ", c.Live.Cell.Select(v => v.ToString("F3"))));
                    sb.Append("\n    gpio V:  ");
                    sb.Append(String.Join(" ", c.Live.Gpio.Select(v => v.ToString("F3"))));
                    sb.AppendFormat("  die {0:F1} C\n", c.Live.DieTemp);
                }
                for(var i = 0; i < LinkBroken.Length; i++)
                {
                    if(LinkBroken[i])
                    {
                        sb.AppendFormat("link {0}-{1} BROKEN\n", i, i + 1);
                    }
                }
                return sb.ToString();
            }

            private void WakeAndTouch(List<Chip> reached, double now)
            {
                foreach(var c in reached)
                {
                    if(now - c.LastActivity > SleepTimeoutMs)
                    {
                        owner.Log(LogLevel.Info, "Chip {0} was idle for {1:F0} ms: it slept and lost its state", c.Index, now - c.LastActivity);
                        c.PowerOnReset(now, true);
                    }
                    c.LastActivity = now;
                }
            }

            public readonly Chip[] Chips;
            public readonly bool[] LinkBroken;
            public readonly int CellsPerChip;
            public int PendingCommandPecErrors;

            private readonly ADBMS6830B owner;
            private readonly IMachine machine;
            private CommandDef currentCommand;
            private List<Chip> currentReach = new List<Chip>();
        }

        // ---------------------------------------------------------------------------------
        // Chip
        // ---------------------------------------------------------------------------------

        private class Inputs
        {
            public double[] Cell = new double[Channels];
            public double[] SOffset = new double[Channels];
            public bool[] OpenWire = new bool[Channels];
            public double[] Gpio = new double[GpioCount];
            public double DieTemp = 25.0;
            public double Vref2 = 3.0;
            public double Vd = 3.3;
            public double Va = 5.0;
            public double Vres = 1.5;
            public double Vmv = 0.0;

            public Inputs Clone()
            {
                var c = (Inputs)MemberwiseClone();
                c.Cell = (double[])Cell.Clone();
                c.SOffset = (double[])SOffset.Clone();
                c.OpenWire = (bool[])OpenWire.Clone();
                c.Gpio = (double[])Gpio.Clone();
                return c;
            }
        }

        private class Chip
        {
            public Chip(int index, int cellsPerChip)
            {
                Index = index;
                for(var i = 0; i < cellsPerChip; i++)
                {
                    Live.Cell[i] = 3.7;
                }
                for(var i = 0; i < GpioCount; i++)
                {
                    Live.Gpio[i] = ThermistorVolts(25.0);
                }
                // Unique 48-bit serial ID per chip
                Sid = 0x6830B0000000UL | (ulong)(0x1000 + index);
            }

            public void PowerOnReset(double now, bool sleepFlag)
            {
                Ccnt = 0;
                CfgA = new byte[] { 0x01, 0x00, 0x00, 0xFF, 0x03, 0x00 };
                CfgB = new byte[] { 0x00, 0xF8, 0x7F, 0x00, 0x00, 0x00 };
                PwmA = new byte[6];
                PwmB = new byte[] { 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF };
                Comm = new byte[6];
                // STATC POR: CSxFLT, trim/supply errors, OSCCHK, TMODCHK, SLEEP, SPIFLT, VDE, VDEL set
                StatC = new byte[] { 0xFF, 0xFF, 0x00, 0x00, 0xFF, (byte)(sleepFlag ? 0xDB : 0xD3) };
                StatD = new byte[] { 0xFF, 0xFF, 0xFF, 0xFF };
                CellValid = SValid = FcValid = AuxValid = RAuxValid = StatAbValid = false;
                AdcvContinuous = AdsvContinuous = false;
                ConversionsBase = 0;
                SOpenWireMode = 0;
                Muted = false;
                Snapped = false;
                Frozen = null;
                CAdcBusyUntil = SAdcBusyUntil = AuxBusyUntil = Aux2BusyUntil = 0;
                LastActivity = now;
            }

            public void CountCommand()
            {
                Ccnt = Ccnt >= 63 ? (byte)1 : (byte)(Ccnt + 1);
            }

            public bool CommBreak => (CfgA[5] & 0x08) != 0;

            public Inputs In => Snapped ? Frozen : Live;

            public double TimeOf(double now) => Snapped ? SnapTime : now;

            public int Conversions(double now)
            {
                var t = TimeOf(now);
                var n = ConversionsBase;
                if(AdcvContinuous && t > ContinuousStart)
                {
                    n += (int)((t - ContinuousStart) / CAdcConversionMs);
                }
                return n;
            }

            public readonly int Index;
            public readonly ulong Sid;
            public readonly Inputs Live = new Inputs();
            public Inputs Frozen;
            public double SnapTime;

            public byte Ccnt;
            public byte[] CfgA, CfgB, PwmA, PwmB, Comm, StatC, StatD;
            public bool CellValid, SValid, FcValid, AuxValid, RAuxValid, StatAbValid;
            public bool AdcvContinuous, AdsvContinuous;
            public bool AdcvRedundant;
            public double ContinuousStart;
            public int ConversionsBase;
            public int SOpenWireMode; // 0 off, 1 even cells pulled, 2 odd cells pulled
            public bool Muted, Snapped;
            public double CAdcBusyUntil, SAdcBusyUntil, AuxBusyUntil, Aux2BusyUntil;
            public double LastActivity;
            public bool Disconnected;
            public int PendingReadPecErrors;
        }

        // ---------------------------------------------------------------------------------
        // Commands
        // ---------------------------------------------------------------------------------

        private enum Kind { Read, Write, Action, Poll }

        private class CommandDef
        {
            public string Name;
            public Kind Kind;
            public bool ResetsCounter;
            public Func<Chip, double, byte[]> Read;
            public Action<Chip, byte[], double> Write;
            public Action<Chip, double> Action;
            public Func<Chip, double, bool> PollDone;
        }

        private static CommandDef R(string name, Func<Chip, double, byte[]> read) => new CommandDef { Name = name, Kind = Kind.Read, Read = read };
        private static CommandDef W(string name, Action<Chip, byte[], double> write) => new CommandDef { Name = name, Kind = Kind.Write, Write = write };
        private static CommandDef A(string name, Action<Chip, double> action, bool resets = false) => new CommandDef { Name = name, Kind = Kind.Action, Action = action, ResetsCounter = resets };
        private static CommandDef P(string name, Func<Chip, double, bool> done) => new CommandDef { Name = name, Kind = Kind.Poll, PollDone = done };

        private static readonly Dictionary<int, CommandDef> Commands = new Dictionary<int, CommandDef>
        {
            { 0x001, W("WRCFGA", (c, d, t) => { c.CfgA = WithReadOnlyCfgA(d, c.CfgA); }) },
            { 0x002, R("RDCFGA", (c, t) => ReadCfgA(c)) },
            { 0x024, W("WRCFGB", (c, d, t) => { c.CfgB = (byte[])d.Clone(); }) },
            { 0x026, R("RDCFGB", (c, t) => (byte[])c.CfgB.Clone()) },
            { 0x020, W("WRPWMA", (c, d, t) => { c.PwmA = (byte[])d.Clone(); }) },
            { 0x022, R("RDPWMA", (c, t) => (byte[])c.PwmA.Clone()) },
            { 0x021, W("WRPWMB", (c, d, t) => { c.PwmB = (byte[])d.Clone(); }) },
            { 0x023, R("RDPWMB", (c, t) => (byte[])c.PwmB.Clone()) },
            { 0x721, W("WRCOMM", (c, d, t) => { c.Comm = (byte[])d.Clone(); }) },
            { 0x722, R("RDCOMM", (c, t) => (byte[])c.Comm.Clone()) },
            { 0x723, A("STCOMM", (c, t) => { }) },

            { 0x004, R("RDCVA", (c, t) => CellGroup(c, t, 0, Result.C)) },
            { 0x006, R("RDCVB", (c, t) => CellGroup(c, t, 3, Result.C)) },
            { 0x008, R("RDCVC", (c, t) => CellGroup(c, t, 6, Result.C)) },
            { 0x00A, R("RDCVD", (c, t) => CellGroup(c, t, 9, Result.C)) },
            { 0x009, R("RDCVE", (c, t) => CellGroup(c, t, 12, Result.C)) },
            { 0x00B, R("RDCVF", (c, t) => CellGroup(c, t, 15, Result.C)) },
            { 0x044, R("RDACA", (c, t) => CellGroup(c, t, 0, Result.AC)) },
            { 0x046, R("RDACB", (c, t) => CellGroup(c, t, 3, Result.AC)) },
            { 0x048, R("RDACC", (c, t) => CellGroup(c, t, 6, Result.AC)) },
            { 0x04A, R("RDACD", (c, t) => CellGroup(c, t, 9, Result.AC)) },
            { 0x049, R("RDACE", (c, t) => CellGroup(c, t, 12, Result.AC)) },
            { 0x04B, R("RDACF", (c, t) => CellGroup(c, t, 15, Result.AC)) },
            { 0x012, R("RDFCA", (c, t) => CellGroup(c, t, 0, Result.FC)) },
            { 0x013, R("RDFCB", (c, t) => CellGroup(c, t, 3, Result.FC)) },
            { 0x014, R("RDFCC", (c, t) => CellGroup(c, t, 6, Result.FC)) },
            { 0x015, R("RDFCD", (c, t) => CellGroup(c, t, 9, Result.FC)) },
            { 0x016, R("RDFCE", (c, t) => CellGroup(c, t, 12, Result.FC)) },
            { 0x017, R("RDFCF", (c, t) => CellGroup(c, t, 15, Result.FC)) },
            { 0x003, R("RDSVA", (c, t) => CellGroup(c, t, 0, Result.S)) },
            { 0x005, R("RDSVB", (c, t) => CellGroup(c, t, 3, Result.S)) },
            { 0x007, R("RDSVC", (c, t) => CellGroup(c, t, 6, Result.S)) },
            { 0x00D, R("RDSVD", (c, t) => CellGroup(c, t, 9, Result.S)) },
            { 0x00E, R("RDSVE", (c, t) => CellGroup(c, t, 12, Result.S)) },
            { 0x00F, R("RDSVF", (c, t) => CellGroup(c, t, 15, Result.S)) },

            { 0x019, R("RDAUXA", (c, t) => AuxGroup(c, 0, false)) },
            { 0x01A, R("RDAUXB", (c, t) => AuxGroup(c, 3, false)) },
            { 0x01B, R("RDAUXC", (c, t) => AuxGroup(c, 6, false)) },
            { 0x01F, R("RDAUXD", (c, t) => AuxGroup(c, 9, false)) },
            { 0x01C, R("RDRAXA", (c, t) => AuxGroup(c, 0, true)) },
            { 0x01D, R("RDRAXB", (c, t) => AuxGroup(c, 3, true)) },
            { 0x01E, R("RDRAXC", (c, t) => AuxGroup(c, 6, true)) },
            { 0x025, R("RDRAXD", (c, t) => AuxGroup(c, 9, true)) },

            { 0x030, R("RDSTATA", (c, t) => StatusA(c)) },
            { 0x031, R("RDSTATB", (c, t) => StatusB(c)) },
            { 0x032, R("RDSTATC", (c, t) => StatusC(c, t)) },
            { 0x072, R("RDSTATCERR", (c, t) => { c.StatC[5] |= 0x10; return StatusC(c, t); }) },
            { 0x033, R("RDSTATD", (c, t) => StatusD(c, t)) },
            { 0x034, R("RDSTATE", (c, t) => StatusE(c)) },
            { 0x02C, R("RDSID", (c, t) => Le48(c.Sid)) },

            { 0x711, A("CLRCELL", (c, t) => { c.CellValid = false; c.ConversionsBase = c.Conversions(t); c.ContinuousStart = t; }) },
            { 0x714, A("CLRFC", (c, t) => { c.FcValid = false; }) },
            { 0x712, A("CLRAUX", (c, t) => { c.AuxValid = false; c.RAuxValid = false; c.StatAbValid = false; }) },
            { 0x716, A("CLRSPIN", (c, t) => { c.SValid = false; }) },
            { 0x717, W("CLRFLAG", (c, d, t) => ClearFlags(c, d)) },
            { 0x715, W("CLOVUV", (c, d, t) => { for(var i = 0; i < 4; i++) { c.StatD[i] &= (byte)~d[i]; } }) },

            { 0x718, P("PLADC", (c, t) => t >= c.CAdcBusyUntil && t >= c.SAdcBusyUntil && t >= c.AuxBusyUntil && t >= c.Aux2BusyUntil) },
            { 0x71C, P("PLCADC", (c, t) => t >= c.CAdcBusyUntil) },
            { 0x71D, P("PLSADC", (c, t) => t >= c.SAdcBusyUntil) },
            { 0x71E, P("PLAUX", (c, t) => t >= c.AuxBusyUntil) },
            { 0x71F, P("PLAUX2", (c, t) => t >= c.Aux2BusyUntil) },

            { 0x02D, A("SNAP", (c, t) => { if(!c.Snapped) { c.Frozen = c.Live.Clone(); c.SnapTime = t; c.Snapped = true; } }) },
            { 0x02F, A("UNSNAP", (c, t) => { c.Snapped = false; c.Frozen = null; }) },
            { 0x028, A("MUTE", (c, t) => { c.Muted = true; }) },
            { 0x029, A("UNMUTE", (c, t) => { c.Muted = false; }) },
            { 0x02E, A("RSTCC", (c, t) => { }, true) },
            { 0x027, A("SRST", (c, t) => { c.PowerOnReset(t, true); }, true) },
        };

        private static CommandDef Decode(int code)
        {
            CommandDef def;
            if(Commands.TryGetValue(code, out def))
            {
                return def;
            }
            if((code & ~0x197) == 0x260)
            {
                return A("ADCV", (c, t) => Adcv(c, t, code));
            }
            if((code & ~0x093) == 0x168)
            {
                return A("ADSV", (c, t) => Adsv(c, t, code));
            }
            if((code & ~0x1CF) == 0x410)
            {
                return A("ADAX", (c, t) => { c.AuxValid = true; c.StatAbValid = true; c.AuxBusyUntil = t + AuxConversionMs; });
            }
            if((code & ~0x00F) == 0x400)
            {
                return A("ADAX2", (c, t) => { c.RAuxValid = true; c.Aux2BusyUntil = t + Aux2ConversionMs; });
            }
            return null;
        }

        private static void Adcv(Chip c, double t, int code)
        {
            var rd = (code & 0x100) != 0;
            var cont = (code & 0x080) != 0;
            c.ConversionsBase = c.Conversions(t);
            c.AdcvContinuous = cont;
            c.ContinuousStart = t;
            c.AdcvRedundant = rd;
            if(!cont)
            {
                c.ConversionsBase++;
            }
            c.CellValid = true;
            c.FcValid = true;
            if(rd)
            {
                c.SValid = true;
                c.SOpenWireMode = 0;
            }
            c.CAdcBusyUntil = t + (rd ? SAdcConversionMs : CAdcConversionMs);
            if(rd)
            {
                c.SAdcBusyUntil = c.CAdcBusyUntil;
            }
            UpdateFlags(c, t);
        }

        private static void Adsv(Chip c, double t, int code)
        {
            c.AdsvContinuous = (code & 0x080) != 0;
            var ow = code & 0x3;
            c.SOpenWireMode = ow == 0x1 ? 1 : ow == 0x2 ? 2 : ow == 0x3 ? 3 : 0;
            c.SValid = true;
            c.SAdcBusyUntil = t + SAdcConversionMs;
        }

        private enum Result { C, AC, FC, S }

        private static double CellResult(Chip c, int channel, Result kind)
        {
            var input = c.In;
            var v = input.Cell[channel];
            if(kind == Result.S)
            {
                v += input.SOffset[channel];
                var even = (channel + 1) % 2 == 0;
                var pulled = c.SOpenWireMode == 3 || (c.SOpenWireMode == 1 && even) || (c.SOpenWireMode == 2 && !even);
                if(pulled && input.OpenWire[channel])
                {
                    v = 0.0;
                }
            }
            return v;
        }

        private static bool ResultValid(Chip c, Result kind)
        {
            switch(kind)
            {
            case Result.C:
            case Result.AC:
                return c.CellValid;
            case Result.FC:
                return c.FcValid;
            default:
                return c.SValid;
            }
        }

        private static byte[] CellGroup(Chip c, double t, int first, Result kind)
        {
            var data = new byte[GroupBytes];
            for(var i = 0; i < 3; i++)
            {
                var ch = first + i;
                ushort code;
                if(ch >= Channels)
                {
                    code = 0xFFFF; // RDxxF: C16 then reserved bytes
                }
                else
                {
                    code = ResultValid(c, kind) ? VoltageCode(CellResult(c, ch, kind)) : (ushort)0x8000;
                }
                data[2 * i] = (byte)code;
                data[2 * i + 1] = (byte)(code >> 8);
            }
            return data;
        }

        private static byte[] AuxGroup(Chip c, int first, bool redundant)
        {
            var data = new byte[GroupBytes];
            var valid = redundant ? c.RAuxValid : c.AuxValid;
            for(var i = 0; i < 3; i++)
            {
                var index = first + i;
                ushort code;
                if(index < GpioCount)
                {
                    code = valid ? VoltageCode(c.Live.Gpio[index]) : (ushort)0x8000;
                }
                else if(redundant)
                {
                    code = 0xFFFF; // RDRAXD: RG10 then reserved
                }
                else if(index == 10)
                {
                    code = valid ? VoltageCode(c.Live.Vmv) : (ushort)0x8000;
                }
                else
                {
                    // VPV: 3.75 mV per code, 37.5 V offset; V+ is the sum of the cells
                    var vpv = c.Live.Cell.Sum();
                    code = valid ? Clamp16((vpv - 37.5) / 0.00375) : (ushort)0x8000;
                }
                data[2 * i] = (byte)code;
                data[2 * i + 1] = (byte)(code >> 8);
            }
            return data;
        }

        private static byte[] StatusA(Chip c)
        {
            var valid = c.StatAbValid;
            var vref2 = valid ? VoltageCode(c.Live.Vref2) : (ushort)0x8000;
            var itmp = valid ? Clamp16((c.Live.DieTemp + 73.0) / 0.02) : (ushort)0x7FFF;
            return new byte[] { (byte)vref2, (byte)(vref2 >> 8), (byte)itmp, (byte)(itmp >> 8), 0x00, 0x00 };
        }

        private static byte[] StatusB(Chip c)
        {
            var valid = c.StatAbValid;
            var vd = valid ? VoltageCode(c.Live.Vd) : (ushort)0x7FFF;
            var va = valid ? VoltageCode(c.Live.Va) : (ushort)0x7FFF;
            var vres = valid ? VoltageCode(c.Live.Vres) : (ushort)0x7FFF;
            return new byte[] { (byte)vd, (byte)(vd >> 8), (byte)va, (byte)(va >> 8), (byte)vres, (byte)(vres >> 8) };
        }

        private static void UpdateFlags(Chip c, double t)
        {
            if(!c.CellValid)
            {
                return;
            }
            // UV/OV comparison against CFGB thresholds (12-bit, 2.4 mV per code, 1.5 V offset)
            var vuvCode = (c.CfgB[0] | ((c.CfgB[1] & 0x0F) << 8));
            var vovCode = ((c.CfgB[1] >> 4) | (c.CfgB[2] << 4));
            var vuv = SignExtend12(vuvCode) * 0.0024 + 1.5;
            var vov = SignExtend12(vovCode) * 0.0024 + 1.5;
            var input = c.In;
            for(var ch = 0; ch < Channels; ch++)
            {
                var v = input.Cell[ch];
                var bit = ch * 2;
                if(v < vuv)
                {
                    c.StatD[bit / 8] |= (byte)(1 << (bit % 8));
                }
                if(v > vov)
                {
                    c.StatD[(bit + 1) / 8] |= (byte)(1 << ((bit + 1) % 8));
                }
            }
            // C vs S comparison on redundant conversions (CTH in CFGA[2:0])
            if(c.AdcvRedundant && c.SValid)
            {
                var cth = new[] { 0.0051, 0.0081, 0.0105, 0.0150, 0.0225, 0.0450, 0.0750, 0.1500 }[c.CfgA[0] & 0x7];
                for(var ch = 0; ch < Channels; ch++)
                {
                    if(Math.Abs(CellResult(c, ch, Result.C) - CellResult(c, ch, Result.S)) > cth)
                    {
                        c.StatC[ch / 8] |= (byte)(1 << (ch % 8));
                    }
                }
            }
        }

        private static byte[] StatusC(Chip c, double t)
        {
            if(c.AdcvContinuous && !c.Snapped)
            {
                UpdateFlags(c, t);
            }
            var ct = c.Conversions(t) & 0x7FF;
            var data = (byte[])c.StatC.Clone();
            data[2] = (byte)(ct >> 6);
            data[3] = (byte)((ct & 0x3F) << 2);
            // COMP: a comparison is active while redundant C conversions run
            if(c.AdcvContinuous && c.AdcvRedundant)
            {
                data[5] |= 0x20;
            }
            return data;
        }

        private static byte[] StatusD(Chip c, double t)
        {
            if(c.AdcvContinuous && !c.Snapped)
            {
                UpdateFlags(c, t);
            }
            return new byte[] { c.StatD[0], c.StatD[1], c.StatD[2], c.StatD[3], 0xFF, 0x00 };
        }

        private static byte[] StatusE(Chip c)
        {
            var gpi = 0;
            for(var i = 0; i < GpioCount; i++)
            {
                if(c.Live.Gpio[i] > 1.0)
                {
                    gpi |= 1 << i;
                }
            }
            return new byte[] { 0xFF, 0xFF, 0xFF, 0xFE, (byte)gpi, (byte)((gpi >> 8) & 0x3) };
        }

        private static void ClearFlags(Chip c, byte[] mask)
        {
            c.StatC[0] &= (byte)~mask[0];
            c.StatC[1] &= (byte)~mask[1];
            c.StatC[4] &= (byte)~mask[4];
            c.StatC[5] &= (byte)~(mask[5] & 0xDF); // COMP (bit 5) is not a latch
        }

        private static byte[] WithReadOnlyCfgA(byte[] written, byte[] current)
        {
            var d = (byte[])written.Clone();
            d[5] = (byte)((d[5] & ~0x30) | (current[5] & 0x30));
            return d;
        }

        private static byte[] ReadCfgA(Chip c)
        {
            var d = (byte[])c.CfgA.Clone();
            d[5] = (byte)(d[5] & ~0x30);
            if(c.Muted)
            {
                d[5] |= 0x10;
            }
            if(c.Snapped)
            {
                d[5] |= 0x20;
            }
            return d;
        }

        // ---------------------------------------------------------------------------------
        // Encoding and PEC
        // ---------------------------------------------------------------------------------

        // 16-bit result code: 150 uV per code, 1.5 V offset, two's complement
        private static ushort VoltageCode(double volts)
        {
            return Clamp16((volts - 1.5) / 150e-6);
        }

        private static ushort Clamp16(double code)
        {
            var c = Math.Round(code);
            if(c > 32767)
            {
                c = 32767;
            }
            if(c < -32768)
            {
                c = -32768;
            }
            return (ushort)(short)c;
        }

        private static int SignExtend12(int v)
        {
            return (v & 0x800) != 0 ? v - 0x1000 : v;
        }

        private static byte[] Le48(ulong v)
        {
            var d = new byte[GroupBytes];
            for(var i = 0; i < GroupBytes; i++)
            {
                d[i] = (byte)(v >> (8 * i));
            }
            return d;
        }

        private static string Hex(byte[] bytes)
        {
            return String.Join(" ", bytes.Select(b => b.ToString("X2")));
        }

        private static byte[] DataBlockWithPec(byte[] data, byte ccnt)
        {
            var block = new byte[BlockBytes];
            Array.Copy(data, block, GroupBytes);
            var pec = Pec10(data, ccnt);
            block[6] = (byte)(((ccnt & 0x3F) << 2) | ((pec >> 8) & 0x03));
            block[7] = (byte)pec;
            return block;
        }

        private static ushort Pec15(byte[] data)
        {
            ushort remainder = 16;
            foreach(var b in data)
            {
                var addr = ((remainder >> 7) ^ b) & 0xFF;
                remainder = (ushort)((remainder << 8) ^ Crc15Table[addr]);
            }
            return (ushort)(remainder << 1);
        }

        // ccnt < 0: host-to-chip (write) PEC, no command counter
        private static int Pec10(byte[] data, int ccnt)
        {
            const int polynomial = 0x8F;
            int remainder = 16;
            foreach(var b in data)
            {
                remainder ^= b << 2;
                for(var bit = 0; bit < 8; bit++)
                {
                    remainder = (remainder & 0x200) != 0 ? ((remainder << 1) ^ polynomial) : (remainder << 1);
                    remainder &= 0xFFFF;
                }
            }
            if(ccnt >= 0)
            {
                remainder ^= (ccnt & 0x3F) << 4;
            }
            for(var bit = 0; bit < 6; bit++)
            {
                remainder = (remainder & 0x200) != 0 ? ((remainder << 1) ^ polynomial) : (remainder << 1);
                remainder &= 0xFFFF;
            }
            return remainder & 0x3FF;
        }

        private static readonly ushort[] Crc15Table = BuildCrc15Table();

        private static ushort[] BuildCrc15Table()
        {
            var table = new ushort[256];
            for(var i = 0; i < 256; i++)
            {
                var remainder = i << 7;
                for(var bit = 8; bit > 0; bit--)
                {
                    remainder = (remainder & 0x4000) != 0 ? ((remainder << 1) ^ 0x4599) : (remainder << 1);
                }
                table[i] = (ushort)remainder;
            }
            return table;
        }

        private const double CAdcConversionMs = 1.0;
        private const double SAdcConversionMs = 8.0;
        private const double AuxConversionMs = 1.0;
        private const double Aux2ConversionMs = 8.0;
        private const double SleepTimeoutMs = 1800.0;
    }
}
