//
// Copyright (c) 2026 NER (Northeastern Electric Racing)
//
// This file is licensed under the MIT License.
//
// Analog Devices ADBMS2950B battery pack monitor (current, pack/TS voltage), as used on the
// shepherd-3 HV plate. Written for the shepherd-3 Renode simulation (h5-projects-rs) and
// loaded at runtime with `include @ADBMS2950.cs` before the platform. Protocol from the
// ADBMS2950B datasheet and the adbms2950 driver shepherd builds against
// (Northeastern-Electric-Racing/firmware-rs rev 810be7e: chip/commands.rs, chip/pec.rs,
// chip/registers/*, line.rs, api.rs).
//
// One chip with two isoSPI ports: shepherd talks to it on SPI3 (line A) and, after an isoSPI
// break, on SPI4 (line B). The line A instance owns the chip; a second instance created with
// `peer: <lineA instance>` is the line B port of the same chip.
//
//     hvA: Sensors.ADBMS2950 @ spi3
//     hvB: Sensors.ADBMS2950 @ spi4
//         peer: hvA
//     gpioA:
//         4 -> hvA@0            // chip select, active low (GPIO input 0)
//
// Frames are delimited by chip select: 2 command bytes + PEC15, then nothing, a 6+2 byte write
// block (data + PEC10), or a 6+2 byte read block (data + PEC10 with CCNT in the top 6 bits).
// A frame with no bytes is a wakeup pulse.
//
// Modelled commands: WRCFGA/RDCFGA, WRCFGB/RDCFGB, ADI1 (single shot / continuous), ADI2, ADV,
// ADX, RDI, RDVB, RDIVB1, RDOC, RDIACC, RDVBACC, RDIVB1ACC, RDV1A-D, RDV2A-E, RDXA-C, RDSTAT,
// RDFLAG, RDFLAGERR, RDSID, CLRI/CLRVX/CLRO/CLRA/CLRC (no effect on the live values),
// CLRFLAG (masked), PLADC/PLI1/PLI2/PLV/PLX, WRCOMM/RDCOMM/STCOMM (stored only), SNAP/UNSNAP,
// RSTCC, SRST. Not modelled: RDALL* reads, overcurrent comparators/outputs, diagnostics,
// open-wire, the GPIO/COMM master, noise.
//
// Behaviour:
//   * Bad command PEC15: command ignored, reads return 0xFF. Bad write PEC10: data discarded.
//     Neither changes CCNT.
//   * CCNT counts every valid non-read command (as the driver's `increments()`), wraps 63 -> 1;
//     RSTCC and SRST zero it.
//   * Power-on / SRST / sleep (no isoSPI activity for 1.8 s): registers to reset values,
//     CCNT = 0, FLAG latches set (all but THSD) until CLRFLAG, CFGA.REFUP = 0 for 1 ms.
//   * ADI1 continuous: after a 10 ms IxADC start-up STAT.I1CAL = 1 and one I1/VB1 conversion
//     per 1 ms of virtual time; FLAG.I1CNT/I1PHA count them, IVB1ACC/IACC/VBACC hold the sum
//     of the last complete window of ACCN = 4 * (ACCI + 1) conversions (ACCI latched at ADI1).
//   * SNAP freezes the results and counters until UNSNAP (CFGA.SNAPST).
//   * The PL* polls report busy (0x00) until the conversion time has passed, then 0xFF.
//
// Monitor commands (high level, using shepherd's HV plate board constants):
//     sysbus.spi3.hvA PackCurrent 120          // amps, positive = discharge (50 uOhm shunt)
//     sysbus.spi3.hvA PackVoltage 480          // BATT divider (3.6 M / 9.1 k) on VB1/VB2
//     sysbus.spi3.hvA TsVoltage 470            // TS divider (3.6 M / 4.53 k) on V2, against VREF1P25
//     sysbus.spi3.hvA ShuntTemperature 35      // NTC 10 k / B 3380 on V7, fed from VREF1P25 via 10 k
//     sysbus.spi3.hvA DieTemperature 30
// Low level / faults:
//     sysbus.spi3.hvA SetChannelVoltage 2 0.5  // raw V-ADC input (V1..V10), volts
//     sysbus.spi3.hvA InjectReadPecErrors 20   // next 20 reads return a bad PEC
//     sysbus.spi3.hvA InjectCommandPecErrors 1
//     sysbus.spi3.hvA BreakLine "A" / RepairLine "A"
//     sysbus.spi3.hvA PowerCycle
//     sysbus.spi3.hvA Dump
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
    public class ADBMS2950 : ISPIPeripheral, IGPIOReceiver
    {
        public ADBMS2950(IMachine machine, ADBMS2950 peer = null)
        {
            if(peer != null)
            {
                chip = peer.chip;
                lineB = true;
            }
            else
            {
                chip = new Chip(machine, this);
            }
            Reset();
        }

        public void Reset()
        {
            chipSelected = false;
            frame.Clear();
            response = null;
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                this.Log(LogLevel.Warning, "Unexpected GPIO {0}", number);
                return;
            }
            var selected = !value;
            if(selected == chipSelected)
            {
                return;
            }
            chipSelected = selected;
            if(!selected)
            {
                chip.EndFrame(this, lineB, frame);
            }
            frame.Clear();
            response = null;
        }

        public byte Transmit(byte data)
        {
            if(!chipSelected)
            {
                return 0xFF;
            }
            frame.Add(data);
            var index = frame.Count;
            if(index < 4)
            {
                return 0xFF;
            }
            if(index == 4)
            {
                response = chip.StartFrame(this, lineB, frame);
                return 0xFF;
            }
            var offset = index - 5;
            return response != null && offset < response.Length ? response[offset] : (byte)0xFF;
        }

        public void FinishTransmission()
        {
            // Frames are delimited by the GPIO chip select.
        }

        // ---------------------------------------------------------------------------------
        // Monitor interface
        // ---------------------------------------------------------------------------------

        // Pack current in amps, positive = discharge. Shunt voltage = -I * 50 uOhm (shepherd
        // negates the I1 reading so discharge is positive).
        public double PackCurrent
        {
            get => -chip.Live.Shunt / ShuntOhms;
            set => chip.Live.Shunt = -value * ShuntOhms;
        }

        public double PackVoltage
        {
            get => chip.Live.Vbat * (BattR1 + BattR2) / BattR2;
            set => chip.Live.Vbat = value * BattR2 / (BattR1 + BattR2);
        }

        public double TsVoltage
        {
            get => chip.Live.V[1] * (TsR1 + TsR2) / TsR2 + Vref1p25;
            set => chip.Live.V[1] = (value - Vref1p25) * TsR2 / (TsR1 + TsR2);
        }

        public double ShuntTemperature
        {
            get
            {
                var v = chip.Live.V[6];
                var r = ThermSeriesOhms * v / (Vref1p25 - v);
                return (ThermT0 * ThermBeta) / (ThermT0 * Math.Log(r / ThermR0) + ThermBeta) - 273.15;
            }
            set
            {
                var r = ThermR0 * Math.Exp(ThermBeta * (1.0 / (value + 273.15) - 1.0 / ThermT0));
                chip.Live.V[6] = Vref1p25 * r / (ThermSeriesOhms + r);
            }
        }

        public double DieTemperature
        {
            get => chip.Live.DieTemp;
            set => chip.Live.DieTemp = value;
        }

        // Raw V-ADC channel input (1..10), volts, as measured against its CFGA reference
        public void SetChannelVoltage(int channel, double volts)
        {
            if(channel < 1 || channel > 10)
            {
                throw new ArgumentException("channel must be 1..10");
            }
            chip.Live.V[channel - 1] = volts;
        }

        public double GetChannelVoltage(int channel)
        {
            if(channel < 1 || channel > 10)
            {
                throw new ArgumentException("channel must be 1..10");
            }
            return chip.Live.V[channel - 1];
        }

        public void InjectReadPecErrors(int count)
        {
            chip.PendingReadPecErrors += count;
        }

        public void InjectCommandPecErrors(int count)
        {
            chip.PendingCommandPecErrors += count;
        }

        public void BreakLine(string line)
        {
            chip.SetLineBroken(ParseLine(line), true);
        }

        public void RepairLine(string line)
        {
            chip.SetLineBroken(ParseLine(line), false);
        }

        public void PowerCycle()
        {
            chip.PowerOnReset(chip.Now);
        }

        public string Dump()
        {
            return chip.Dump();
        }

        private static bool ParseLine(string line)
        {
            switch((line ?? "").Trim().ToUpperInvariant())
            {
            case "A":
                return false;
            case "B":
                return true;
            default:
                throw new ArgumentException("line must be \"A\" or \"B\"");
            }
        }

        private readonly Chip chip;
        private readonly bool lineB;
        private readonly List<byte> frame = new List<byte>();
        private byte[] response;
        private bool chipSelected;

        // shepherd-3 HV plate board constants (shepherd-3/src/hv_plate/board.rs)
        private const double ShuntOhms = 50e-6;
        private const double BattR1 = 3600000.0, BattR2 = 9100.0;
        private const double TsR1 = 3600000.0, TsR2 = 4530.0;
        private const double Vref1p25 = 1.25;
        private const double ThermSeriesOhms = 10000.0, ThermR0 = 10000.0, ThermBeta = 3380.0, ThermT0 = 298.0;

        private const double IxAdcStartupMs = 10.0;
        private const double IxAdcConversionMs = 1.0;
        private const double VAdcConversionMs = 0.292;
        private const double SleepTimeoutMs = 1800.0;

        // ---------------------------------------------------------------------------------

        private class Inputs
        {
            public double Shunt;               // volts across the shunt (I1 / I2 input)
            public double Vbat;                // volts at the VBAT divider tap (VB1 / VB2 input)
            public double[] V = new double[10];
            public double Vref2 = 3.0;
            public double DieTemp = 25.0;
            public double Vreg = 5.0;
            public double Vdd = 5.0;
            public double Vdig = 1.8;
            public double Epad = 0.0;
            public double Vdiv = 1.0;

            public Inputs Clone()
            {
                var c = (Inputs)MemberwiseClone();
                c.V = (double[])V.Clone();
                return c;
            }
        }

        private class Chip
        {
            public Chip(IMachine machine, ADBMS2950 owner)
            {
                this.machine = machine;
                this.owner = owner;
                // Healthy idle pack: 0 A, 481 V (10 x 13 x 3.7 V), TS 0 V (contactors open), 25 degC
                Live.Vbat = 481.0 * BattR2 / (BattR1 + BattR2);
                Live.V[1] = (0.0 - Vref1p25) * TsR2 / (TsR1 + TsR2);
                var r = ThermR0 * Math.Exp(ThermBeta * (1.0 / (25.0 + 273.15) - 1.0 / ThermT0));
                Live.V[6] = Vref1p25 * r / (ThermSeriesOhms + r);
                PowerOnReset(0);
            }

            public double Now => machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds;

            public void PowerOnReset(double now)
            {
                Ccnt = 0;
                CfgA = new byte[] { 0x00, 0x00, 0x00, 0x3F, 0x3F, 0x01 };
                CfgB = new byte[6];
                Comm = new byte[6];
                // FLAG latches set at power-up, except THSD
                Flag = new byte[] { 0x3F, 0x3F, 0x00, 0x00, 0xFF, 0xDB };
                RefUpAt = now + 1.0;
                I1Running = false;
                I1Continuous = false;
                I1Start = 0;
                Accn = 8;
                ResultsValid = false;
                VBusyUntil = XBusyUntil = I1BusyUntil = I2BusyUntil = 0;
                Snapped = false;
                Frozen = null;
                LastActivity = now;
            }

            public void SetLineBroken(bool lineB, bool broken)
            {
                if(lineB)
                {
                    LineBBroken = broken;
                }
                else
                {
                    LineABroken = broken;
                }
            }

            public byte[] StartFrame(ADBMS2950 port, bool lineB, List<byte> frame)
            {
                if(lineB ? LineBBroken : LineABroken)
                {
                    return null;
                }
                var now = Now;
                Touch(now);
                current = null;
                if(PendingCommandPecErrors > 0)
                {
                    PendingCommandPecErrors--;
                    port.Log(LogLevel.Info, "Injected command PEC error: frame ignored");
                    return null;
                }
                var pec = Pec15(new[] { frame[0], frame[1] });
                if(frame[2] != (byte)(pec >> 8) || frame[3] != (byte)pec || (frame[0] & 0xF8) != 0)
                {
                    port.Log(LogLevel.Warning, "Command PEC error ({0:X2} {1:X2} {2:X2} {3:X2}): ignored", frame[0], frame[1], frame[2], frame[3]);
                    return null;
                }
                var code = ((frame[0] & 0x07) << 8) | frame[1];
                var cmd = Decode(code);
                if(cmd == null)
                {
                    port.Log(LogLevel.Warning, "Unsupported command 0x{0:X3}: ignored", code);
                    return null;
                }
                current = cmd;
                port.Log(LogLevel.Noisy, "{0} {1} (0x{2:X3})", lineB ? "B" : "A", cmd.Name, code);
                switch(cmd.Kind)
                {
                case Kind.Read:
                {
                    var data = cmd.Read(now);
                    var block = new byte[8];
                    Array.Copy(data, block, 6);
                    var p = Pec10(data, Ccnt);
                    block[6] = (byte)(((Ccnt & 0x3F) << 2) | ((p >> 8) & 0x03));
                    block[7] = (byte)p;
                    if(PendingReadPecErrors > 0)
                    {
                        PendingReadPecErrors--;
                        block[7] ^= 0x01;
                        port.Log(LogLevel.Info, "Injected read PEC error");
                    }
                    return block;
                }
                case Kind.Poll:
                {
                    var done = cmd.PollDone(now);
                    CountCommand();
                    var output = new byte[16];
                    for(var i = 0; i < output.Length; i++)
                    {
                        output[i] = done ? (byte)0xFF : (byte)0x00;
                    }
                    return output;
                }
                case Kind.Action:
                    cmd.Action(now);
                    if(cmd.ResetsCounter)
                    {
                        Ccnt = 0;
                    }
                    else
                    {
                        CountCommand();
                    }
                    return null;
                default:
                    return null;
                }
            }

            public void EndFrame(ADBMS2950 port, bool lineB, List<byte> frame)
            {
                if(lineB ? LineBBroken : LineABroken)
                {
                    return;
                }
                if(frame.Count == 0)
                {
                    Touch(Now);
                    return;
                }
                var cmd = current;
                current = null;
                if(cmd == null || cmd.Kind != Kind.Write)
                {
                    return;
                }
                if(frame.Count < 12)
                {
                    port.Log(LogLevel.Warning, "{0}: short write ({1} bytes): ignored", cmd.Name, frame.Count);
                    return;
                }
                var data = frame.Skip(4).Take(6).ToArray();
                var pec = Pec10(data, -1);
                if((frame[10] & 0x03) != ((pec >> 8) & 0x03) || frame[11] != (byte)pec)
                {
                    port.Log(LogLevel.Warning, "{0}: data PEC error: data discarded", cmd.Name);
                    return;
                }
                cmd.Write(data, Now);
                CountCommand();
            }

            public string Dump()
            {
                var now = Now;
                var sb = new StringBuilder();
                sb.AppendFormat("t = {0:F1} ms ccnt={1} lineA={2} lineB={3} cfga=[{4}] cfgb=[{5}] flag=[{6}]\n",
                    now, Ccnt, LineABroken ? "BROKEN" : "ok", LineBBroken ? "BROKEN" : "ok", Hex(ReadCfgA(now)), Hex(CfgB), Hex(ReadFlag(now)));
                sb.AppendFormat("I1 running={0} continuous={1} conversions={2} ACCN={3} snapped={4}\n", I1Running, I1Continuous, Conversions(now), Accn, Snapped);
                sb.AppendFormat("pack current {0:F3} A, pack {1:F2} V, TS {2:F2} V, shunt {3:F2} C, die {4:F1} C\n",
                    owner.PackCurrent, owner.PackVoltage, owner.TsVoltage, owner.ShuntTemperature, Live.DieTemp);
                sb.Append("V inputs: " + String.Join(" ", Live.V.Select(v => v.ToString("F4"))) + "\n");
                return sb.ToString();
            }

            private void Touch(double now)
            {
                if(now - LastActivity > SleepTimeoutMs)
                {
                    owner.Log(LogLevel.Info, "Idle for {0:F0} ms: chip slept and lost its state", now - LastActivity);
                    PowerOnReset(now);
                }
                LastActivity = now;
            }

            private void CountCommand()
            {
                Ccnt = Ccnt >= 63 ? (byte)1 : (byte)(Ccnt + 1);
            }

            private Inputs In => Snapped ? Frozen : Live;

            private double T(double now) => Snapped ? SnapTime : now;

            // I1ADC conversions since the last ADI1 (after start-up)
            private double ConversionsExact(double now)
            {
                if(!I1Running)
                {
                    return 0;
                }
                var t = T(now) - I1Start - IxAdcStartupMs;
                if(t < 0)
                {
                    return 0;
                }
                var n = t / IxAdcConversionMs;
                return I1Continuous ? n : Math.Min(n, 1.0);
            }

            private int Conversions(double now) => (int)Math.Floor(ConversionsExact(now));

            private bool I1Cal(double now) => I1Running && now - I1Start >= IxAdcStartupMs;

            private enum Kind { Read, Write, Action, Poll }

            private class Cmd
            {
                public string Name;
                public Kind Kind;
                public bool ResetsCounter;
                public Func<double, byte[]> Read;
                public Action<byte[], double> Write;
                public Action<double> Action;
                public Func<double, bool> PollDone;
            }

            private Cmd Decode(int code)
            {
                switch(code)
                {
                case 0x001: return Wr("WRCFGA", (d, t) => { CfgA = (byte[])d.Clone(); });
                case 0x002: return Rd("RDCFGA", ReadCfgA);
                case 0x024: return Wr("WRCFGB", (d, t) => { CfgB = (byte[])d.Clone(); });
                case 0x026: return Rd("RDCFGB", t => (byte[])CfgB.Clone());
                case 0x721: return Wr("WRCOMM", (d, t) => { Comm = (byte[])d.Clone(); });
                case 0x722: return Rd("RDCOMM", t => (byte[])Comm.Clone());
                case 0x723: return Act("STCOMM", t => { });

                case 0x004: return Rd("RDI", t => Concat(Le24(I1Code(t)), Le24(-I1Code(t))));
                case 0x006: return Rd("RDVB", t => Concat(new byte[] { 0xFF, 0xFF }, Le16(Vb1Code(t)), Le16(Vb2Code(t))));
                case 0x008: return Rd("RDIVB1", t => Concat(Le24(I1Code(t)), new byte[] { 0xFF }, Le16(Vb1Code(t))));
                case 0x00B: return Rd("RDOC", ReadOc);
                case 0x044: return Rd("RDIACC", t => Concat(Le24(AccSum(t, I1Code(t))), Le24(AccSum(t, -I1Code(t)))));
                case 0x046: return Rd("RDVBACC", t => Concat(Le24(AccSum(t, Vb1Code(t))), Le24(AccSum(t, Vb2Code(t)))));
                case 0x048: return Rd("RDIVB1ACC", t => Concat(Le24(AccSum(t, I1Code(t))), Le24(AccSum(t, Vb1Code(t)))));

                case 0x00A: return Rd("RDV1A", t => Concat(Le16(VA(0)), Le16(VA(1)), Le16(VA(2))));
                case 0x009: return Rd("RDV1B", t => Concat(Le16(VA(3)), Le16(VA(4)), Le16(VA(5))));
                case 0x003: return Rd("RDV1C", t => Concat(Le16(VA(6)), Le16(VA(7)), Le16(Vref2A())));
                case 0x01B: return Rd("RDV1D", t => Concat(Le16(VA(6)), Le16(VA(7)), Le16(VB(8))));
                case 0x007: return Rd("RDV2A", t => Concat(Le16(VB(0)), Le16(VB(1)), Le16(VB(2))));
                case 0x00D: return Rd("RDV2B", t => Concat(Le16(VB(3)), Le16(VB(4)), Le16(VB(5))));
                case 0x005: return Rd("RDV2C", t => Concat(Le16(VB(8)), Le16(VB(9)), Le16(Vref2B())));
                case 0x01F: return Rd("RDV2D", t => Concat(Le16(VB(9)), Le16(Vref2A()), Le16(Vref2B())));
                case 0x025: return Rd("RDV2E", t => Concat(Le16(VB(9)), new byte[] { 0xFF, 0xFF, 0xFF, 0xFF }));

                case 0x030: return Rd("RDXA", t => Concat(Le16(Code(In.Vref2 > 0 ? 1.25 : 0, 100e-6)), Le16(Clamp((In.DieTemp + 250.0) * 61.8)), Le16(Code(In.Vreg, 240e-6))));
                case 0x031: return Rd("RDXB", t => Concat(Le16(Code(In.Vdd, 1e-3)), Le16(Code(In.Vdig, 240e-6)), Le16(Code(In.Epad, 100e-6))));
                case 0x033: return Rd("RDXC", t => Concat(Le16(Code(In.Vdiv, 100e-6)), Le16(Clamp((In.DieTemp + 267.0) * 20.5)), new byte[] { 0xFF, 0x00 }));

                case 0x034: return Rd("RDSTAT", ReadStatus);
                case 0x032: return Rd("RDFLAG", ReadFlag);
                case 0x072: return Rd("RDFLAGERR", t => { Flag[5] |= 0x10; return ReadFlag(t); });
                case 0x02C: return Rd("RDSID", t => Le48((6UL << 41) | 0x2950_0000_01UL));

                case 0x711: return Act("CLRI", t => { });
                case 0x712: return Act("CLRVX", t => { });
                case 0x713: return Act("CLRO", t => { });
                case 0x714: return Act("CLRA", t => { });
                case 0x716: return Act("CLRC", t => { });
                case 0x717: return Wr("CLRFLAG", (d, t) =>
                {
                    Flag[0] &= (byte)~d[0];
                    Flag[1] &= (byte)~d[1];
                    Flag[4] &= (byte)~d[4];
                    Flag[5] &= (byte)~d[5];
                });

                case 0x718: return Poll("PLADC", t => t >= VBusyUntil && t >= XBusyUntil && t >= I1BusyUntil && t >= I2BusyUntil);
                case 0x71C: return Poll("PLI1", t => t >= I1BusyUntil);
                case 0x71D: return Poll("PLI2", t => t >= I2BusyUntil);
                case 0x71E: return Poll("PLV", t => t >= VBusyUntil);
                case 0x71F: return Poll("PLX", t => t >= XBusyUntil);

                case 0x02D: return Act("SNAP", t => { if(!Snapped) { Frozen = Live.Clone(); SnapTime = t; Snapped = true; } });
                case 0x02F: return Act("UNSNAP", t => { Snapped = false; Frozen = null; });
                case 0x02E: return Act("RSTCC", t => { }, true);
                case 0x027: return Act("SRST", t => PowerOnReset(t), true);

                case 0x530: return Act("ADX", t => { XBusyUntil = t + VAdcConversionMs; ResultsValid = true; });
                }
                if((code & ~0x193) == 0x260)
                {
                    return Act("ADI1", t =>
                    {
                        I1Running = true;
                        I1Continuous = (code & 0x080) != 0;
                        I1Start = t;
                        Accn = 4 * ((CfgA[5] & 0x07) + 1);
                        I1BusyUntil = t + IxAdcStartupMs + IxAdcConversionMs;
                        ResultsValid = true;
                    });
                }
                if((code & ~0x093) == 0x168)
                {
                    return Act("ADI2", t => { I2BusyUntil = t + IxAdcStartupMs + IxAdcConversionMs; });
                }
                if((code & ~0x0CF) == 0x430)
                {
                    var channels = new[] { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 3, 4, 4, 6, 9 }[code & 0xF];
                    return Act("ADV", t => { VBusyUntil = t + VAdcConversionMs * channels; ResultsValid = true; });
                }
                return null;
            }

            private static Cmd Rd(string n, Func<double, byte[]> f) => new Cmd { Name = n, Kind = Kind.Read, Read = f };
            private static Cmd Wr(string n, Action<byte[], double> f) => new Cmd { Name = n, Kind = Kind.Write, Write = f };
            private static Cmd Act(string n, Action<double> f, bool resets = false) => new Cmd { Name = n, Kind = Kind.Action, Action = f, ResetsCounter = resets };
            private static Cmd Poll(string n, Func<double, bool> f) => new Cmd { Name = n, Kind = Kind.Poll, PollDone = f };

            private byte[] ReadCfgA(double now)
            {
                var d = (byte[])CfgA.Clone();
                d[5] = (byte)(d[5] & ~0x30);
                if(now >= RefUpAt)
                {
                    d[5] |= 0x10;
                }
                if(Snapped)
                {
                    d[5] |= 0x20;
                }
                return d;
            }

            private byte[] ReadFlag(double now)
            {
                var d = (byte[])Flag.Clone();
                var exact = ConversionsExact(now);
                var n = (int)Math.Floor(exact);
                var cnt = n & 0x7FF;
                var pha = (int)Math.Floor((exact - n) * 4) & 0x3;
                d[2] = (byte)(cnt >> 6); // I2CNT (bits 5-7) stays 0
                d[3] = (byte)(pha | ((cnt & 0x3F) << 2));
                return d;
            }

            private byte[] ReadStatus(double now)
            {
                var d = new byte[6];
                if(I1Cal(now))
                {
                    d[1] |= 0x40;
                }
                // GPO pin levels follow CFGA.GPOxC (1 = high)
                var gpoc = CfgA[3];
                var gpoHigh = new bool[6];
                for(var i = 0; i < 5; i++)
                {
                    gpoHigh[i] = (gpoc & (1 << i)) != 0;
                }
                gpoHigh[5] = ((gpoc >> 5) & 0x3) == 0x1;
                d[3] = (byte)((gpoHigh[4] ? 0 : 0x01) | (gpoHigh[5] ? 0 : 0x02));
                for(var i = 0; i < 6; i++)
                {
                    if(gpoHigh[i])
                    {
                        d[3] |= (byte)(1 << (2 + i));
                    }
                }
                for(var i = 0; i < 4; i++)
                {
                    if(!gpoHigh[i])
                    {
                        d[4] |= (byte)(1 << (4 + i));
                    }
                }
                return d;
            }

            private byte[] ReadOc(double now)
            {
                // OCxADC: 5 mV per code at gain 1 (CFGB.OCxGC = 0), 2.5 mV at gain 2
                var codes = new byte[3];
                for(var i = 0; i < 3; i++)
                {
                    var lsb = (CfgB[4] & (1 << (1 + i))) != 0 ? 0.0025 : 0.005;
                    var c = Math.Max(-128, Math.Min(127, Math.Round(In.Shunt / lsb)));
                    codes[i] = (byte)(sbyte)c;
                }
                return new byte[] { codes[0], codes[1], codes[2], 0x00, codes[2], codes[2] };
            }

            private int I1Code(double now) => ResultsValid ? (int)Math.Round(In.Shunt / 1e-6) : 0;

            private int Vb1Code(double now) => ResultsValid ? (int)Math.Round(In.Vbat / 100e-6) : 0x7FFF;

            private int Vb2Code(double now) => ResultsValid ? (int)Math.Round(In.Vbat / -85e-6) : 0x7FFF;

            private int VA(int ch) => ResultsValid ? (int)Math.Round(In.V[ch] / 100e-6) : 0x7FFF;

            private int VB(int ch) => ResultsValid ? (int)Math.Round(In.V[ch] / -85e-6) : 0x7FFF;

            private int Vref2A() => ResultsValid ? (int)Math.Round(In.Vref2 / 240e-6) : 0x7FFF;

            private int Vref2B() => ResultsValid ? (int)Math.Round(In.Vref2 / -204e-6) : 0x7FFF;

            // Sum of the last complete window of ACCN conversions (inputs are constant between
            // monitor changes, so it is ACCN * the current code).
            private int AccSum(double now, int code)
            {
                if(Conversions(now) < Accn)
                {
                    return 0;
                }
                return code * Accn;
            }

            private static int Code(double volts, double lsb) => (int)Math.Round(volts / lsb);

            private static int Clamp(double v) => (int)Math.Round(v);

            private static byte[] Le16(int v)
            {
                v = Math.Max(-32768, Math.Min(32767, v));
                return new[] { (byte)v, (byte)(v >> 8) };
            }

            private static byte[] Le24(int v)
            {
                v = Math.Max(-0x800000, Math.Min(0x7FFFFF, v));
                return new[] { (byte)v, (byte)(v >> 8), (byte)(v >> 16) };
            }

            private static byte[] Le48(ulong v)
            {
                var d = new byte[6];
                for(var i = 0; i < 6; i++)
                {
                    d[i] = (byte)(v >> (8 * i));
                }
                return d;
            }

            private static byte[] Concat(params byte[][] parts) => parts.SelectMany(p => p).ToArray();

            private static string Hex(byte[] bytes) => String.Join(" ", bytes.Select(b => b.ToString("X2")));

            public readonly Inputs Live = new Inputs();
            public int PendingReadPecErrors;
            public int PendingCommandPecErrors;

            private readonly IMachine machine;
            private readonly ADBMS2950 owner;
            private Cmd current;
            private byte Ccnt;
            private byte[] CfgA, CfgB, Comm, Flag;
            private double RefUpAt;
            private bool I1Running, I1Continuous, ResultsValid;
            private double I1Start;
            private int Accn;
            private double VBusyUntil, XBusyUntil, I1BusyUntil, I2BusyUntil;
            private bool Snapped;
            private Inputs Frozen;
            private double SnapTime;
            private double LastActivity;
            private bool LineABroken, LineBBroken;
        }

        // ---------------------------------------------------------------------------------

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
    }
}
