//
// Copyright (c) 2026 NER (Northeastern Electric Racing)
//
// This file is licensed under the MIT License.
//
// Sensirion SHT3x (SHT30/SHT31/SHT35) temperature and humidity sensor, I2C
// interface. Written for the cerberus-3 Renode simulation (h5-projects-rs) and
// loaded at runtime with `include @SHT3x.cs` before the platform is loaded.
// Modelled after Renode's SI70xx / HS3001 sensor models (MIT, Antmicro).
//
// Attach in a .repl (address 0x44 with ADDR low, 0x45 with ADDR high):
//     sht30: Sensors.SHT3x @ i2c2 0x44
// Change the values from the Monitor:
//     sysbus.i2c2.sht30 Temperature 85
//     sysbus.i2c2.sht30 Humidity 60
//
// Supported commands (Sensirion SHT3x-DIS datasheet, section 4):
//   0x2C06/0x2C0D/0x2C10  single shot, clock stretching, high/medium/low repeatability
//   0x2400/0x240B/0x2416  single shot, no clock stretching, high/medium/low repeatability
//   0x20xx..0x27xx        periodic mode (0.5/1/2/4/10 mps, all repeatabilities)
//   0x2B32                periodic mode with ART (4 Hz)
//   0xE000                fetch data (periodic mode)
//   0x3093                break (stop periodic mode)
//   0x30A2                soft reset
//   0x306D / 0x3066       heater enable / disable (status bit 13)
//   0xF32D                read status register
//   0x3041                clear status register
// Measurements complete instantly: a read after a measurement command always
// returns [T_msb, T_lsb, CRC, RH_msb, RH_lsb, CRC].
//
using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Sensor;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class SHT3x : II2CPeripheral, ITemperatureSensor, IHumiditySensor
    {
        public SHT3x()
        {
            outputBuffer = new Queue<byte>();
            Temperature = DefaultTemperature;
            Humidity = DefaultHumidity;
            Reset();
        }

        public void Reset()
        {
            // Temperature/Humidity are environment values, not device state: keep them.
            SoftReset();
        }

        public void Write(byte[] data)
        {
            this.Log(LogLevel.Noisy, "Received {0} bytes: [{1}]", data.Length, string.Join(", ", data.Select(x => string.Format("0x{0:X2}", x))));
            if(data.Length == 0)
            {
                // Address-only probe; the device ACKs it.
                return;
            }
            if(data.Length < 2)
            {
                this.Log(LogLevel.Warning, "Incomplete command: [{0}]. Ignoring.", string.Join(", ", data.Select(x => string.Format("0x{0:X2}", x))));
                status |= StatusCommandFailed;
                return;
            }
            if(data.Length > 2)
            {
                this.Log(LogLevel.Warning, "Command 0x{0:X4} with {1} extra data bytes is not supported (alert limits are not modelled). Ignoring.",
                    (data[0] << 8) | data[1], data.Length - 2);
                status |= StatusCommandFailed;
                return;
            }

            var command = (ushort)((data[0] << 8) | data[1]);
            // Any new command discards data that was not read out.
            outputBuffer.Clear();
            // Bit 1 reports whether the previous command was processed, so the
            // status read below returns the value from before this command.
            var previousStatus = status;
            status &= unchecked((ushort)~StatusCommandFailed);

            switch(command)
            {
            case 0x2C06: case 0x2C0D: case 0x2C10: // single shot, clock stretching
            case 0x2400: case 0x240B: case 0x2416: // single shot, no clock stretching
                if(periodicMode)
                {
                    this.Log(LogLevel.Warning, "Single shot command 0x{0:X4} while in periodic mode; send Break (0x3093) first. Ignoring.", command);
                    status |= StatusCommandFailed;
                    return;
                }
                EnqueueMeasurement();
                break;

            case 0x2032: case 0x2024: case 0x202F: // 0.5 mps
            case 0x2130: case 0x2126: case 0x212D: // 1 mps
            case 0x2236: case 0x2220: case 0x222B: // 2 mps
            case 0x2334: case 0x2322: case 0x2329: // 4 mps
            case 0x2737: case 0x2721: case 0x272A: // 10 mps
            case 0x2B32:                           // ART
                this.Log(LogLevel.Debug, "Entering periodic mode (command 0x{0:X4}).", command);
                periodicMode = true;
                break;

            case 0xE000: // fetch data
                if(!periodicMode)
                {
                    this.Log(LogLevel.Warning, "Fetch data (0xE000) outside periodic mode; the read will be NACKed.");
                    return;
                }
                EnqueueMeasurement();
                break;

            case 0x3093: // break
                this.Log(LogLevel.Debug, "Break: leaving periodic mode.");
                periodicMode = false;
                break;

            case 0x30A2: // soft reset
                this.Log(LogLevel.Debug, "Soft reset.");
                SoftReset();
                break;

            case 0x306D: // heater enable
                status |= StatusHeater;
                break;

            case 0x3066: // heater disable
                status &= unchecked((ushort)~StatusHeater);
                break;

            case 0xF32D: // read status
                EnqueueWord(previousStatus);
                break;

            case 0x3041: // clear status
                status &= unchecked((ushort)~(StatusAlertPending | StatusRhAlert | StatusTAlert | StatusReset));
                break;

            default:
                this.Log(LogLevel.Warning, "Unknown command 0x{0:X4}. Ignoring.", command);
                status |= StatusCommandFailed;
                break;
            }
        }

        public byte[] Read(int count = 1)
        {
            if(outputBuffer.Count == 0)
            {
                // A real SHT3x NACKs a read header when it has no data. The I2C
                // controller models have no way to signal that, so return nothing.
                this.Log(LogLevel.Warning, "Read of {0} bytes with no data available (no measurement/status command issued).", count);
                return new byte[0];
            }
            var result = new List<byte>();
            while(result.Count < count && outputBuffer.Count > 0)
            {
                result.Add(outputBuffer.Dequeue());
            }
            if(result.Count < count)
            {
                this.Log(LogLevel.Warning, "Read of {0} bytes but only {1} available; padding with 0xFF.", count, result.Count);
                while(result.Count < count)
                {
                    result.Add(0xFF);
                }
            }
            this.Log(LogLevel.Noisy, "Read {0} bytes: [{1}]", count, string.Join(", ", result.Select(x => string.Format("0x{0:X2}", x))));
            // A read ends the data phase; remaining bytes are lost (master NACK).
            outputBuffer.Clear();
            return result.ToArray();
        }

        public void FinishTransmission()
        {
        }

        public static byte Crc8(byte msb, byte lsb)
        {
            // CRC-8, polynomial 0x31 (x^8 + x^5 + x^4 + 1), init 0xFF, no reflection, no final XOR
            byte crc = 0xFF;
            foreach(var b in new[] { msb, lsb })
            {
                crc ^= b;
                for(var i = 0; i < 8; i++)
                {
                    crc = (byte)((crc & 0x80) != 0 ? (crc << 1) ^ 0x31 : crc << 1);
                }
            }
            return crc;
        }

        /// <summary>Temperature in degrees Celsius (-45..130).</summary>
        public decimal Temperature
        {
            get => temperature;
            set
            {
                if(value < MinTemperature || value > MaxTemperature)
                {
                    throw new RecoverableException($"Temperature must be between {MinTemperature} and {MaxTemperature} C");
                }
                temperature = value;
            }
        }

        /// <summary>Relative humidity in percent (0..100).</summary>
        public decimal Humidity
        {
            get => humidity;
            set
            {
                if(value < MinHumidity || value > MaxHumidity)
                {
                    throw new RecoverableException($"Humidity must be between {MinHumidity} and {MaxHumidity} %RH");
                }
                humidity = value;
            }
        }

        public bool HeaterEnabled => (status & StatusHeater) != 0;

        public bool PeriodicMode => periodicMode;

        public ushort Status => status;

        public ushort RawTemperature => (ushort)Math.Round((temperature - MinTemperature) * 65535m / 175m);

        public ushort RawHumidity => (ushort)Math.Round(humidity * 65535m / 100m);

        private void SoftReset()
        {
            outputBuffer.Clear();
            periodicMode = false;
            // Datasheet: status after reset is 0x8010 (alert pending, reset detected).
            status = StatusAlertPending | StatusReset;
        }

        private void EnqueueMeasurement()
        {
            EnqueueWord(RawTemperature);
            EnqueueWord(RawHumidity);
        }

        private void EnqueueWord(ushort value)
        {
            var msb = (byte)(value >> 8);
            var lsb = (byte)value;
            outputBuffer.Enqueue(msb);
            outputBuffer.Enqueue(lsb);
            outputBuffer.Enqueue(Crc8(msb, lsb));
        }

        private decimal temperature;
        private decimal humidity;
        private ushort status;
        private bool periodicMode;

        private readonly Queue<byte> outputBuffer;

        private const decimal DefaultTemperature = 25;
        private const decimal DefaultHumidity = 40;
        private const decimal MinTemperature = -45;
        private const decimal MaxTemperature = 130;
        private const decimal MinHumidity = 0;
        private const decimal MaxHumidity = 100;

        private const ushort StatusAlertPending = 1 << 15;
        private const ushort StatusHeater = 1 << 13;
        private const ushort StatusRhAlert = 1 << 11;
        private const ushort StatusTAlert = 1 << 10;
        private const ushort StatusReset = 1 << 4;
        private const ushort StatusCommandFailed = 1 << 1;
    }
}
