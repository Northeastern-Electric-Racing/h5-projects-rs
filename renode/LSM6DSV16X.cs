//
// Copyright (c) 2026 NER (Northeastern Electric Racing)
//
// This file is licensed under the MIT License.
//
// ST LSM6DSV16X 6-axis IMU (accelerometer + gyroscope), SPI interface.
// Written for the cerberus-3 Renode simulation (h5-projects-rs) and loaded at
// runtime with `include @LSM6DSV16X.cs` before the platform is loaded.
// Modelled after Renode's LSM6DSO_IMU (MIT, Antmicro); register map from the
// LSM6DSV16X datasheet (DS13510) and the lsm6dsv16x-rs driver crate.
//
// Attach in a .repl (chip select is a plain GPIO on cerberus-3, PB9):
//     imu: Sensors.LSM6DSV16X @ spi2
//     gpioB:
//         9 -> imu@0
// Change the values from the Monitor:
//     sysbus.spi2.imu AccelerationX 0.5     // g
//     sysbus.spi2.imu AngularRateZ -90      // degrees per second
//     sysbus.spi2.imu Temperature 40        // degrees Celsius
//
// Model:
//   * SPI mode 0/3: first byte after CS falls is the address, bit 7 = read.
//     Following bytes read/write consecutive registers when CTRL3.IF_INC = 1
//     (default), otherwise the same register.
//   * Chip select: GPIO input 0, active low. Each falling edge starts a new
//     transaction. If CS is never driven, FinishTransmission() from the SPI
//     controller ends the transaction instead.
//   * WHO_AM_I (0x0F) = 0x70. All other main-bank registers 0x01..0x7F are stored
//     and read back, except the read-only status/output registers. Embedded
//     function and sensor hub banks (FUNC_CFG_ACCESS bits 7/6) are plain storage.
//   * CTRL3.SW_RESET restores control-register defaults and self-clears;
//     CTRL3.BOOT and FUNC_CFG_ACCESS.SW_POR self-clear (SW_POR = full reset).
//   * STATUS_REG (0x1E): XLDA/GDA/TDA are set while the accelerometer
//     (CTRL1.ODR_XL) / gyroscope (CTRL2.ODR_G) are not powered down. Data is
//     always "new" (no ODR timing is modelled).
//   * OUT_TEMP (0x20): 256 LSB/degC, 0 = 25 degC.
//     OUTX/Y/Z_G (0x22..0x27): scaled by CTRL6.FS_G (125..4000 dps).
//     OUTX/Y/Z_A (0x28..0x2D): scaled by CTRL8.FS_XL (2..16 g).
//     Outputs read 0 while the corresponding sensor is powered down; values
//     saturate at the int16 range.
//   Not modelled: FIFO, interrupts/INT pins, embedded functions, OIS, timestamp.
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class LSM6DSV16X : ISPIPeripheral, IGPIOReceiver, ITemperatureSensor
    {
        public LSM6DSV16X()
        {
            // Physical inputs are not touched by Reset()
            Temperature = 25m;
            AccelerationX = 0m;
            AccelerationY = 0m;
            AccelerationZ = 1m;
            AngularRateX = 0m;
            AngularRateY = 0m;
            AngularRateZ = 0m;
            Reset();
        }

        public void Reset()
        {
            mainBank = new byte[BankSize];
            embeddedBank = new byte[BankSize];
            sensorHubBank = new byte[BankSize];
            LoadControlDefaults();
            chipSelectSeen = false;
            chipSelected = false;
            ResetTransaction();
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
            if(selected != chipSelected)
            {
                ResetTransaction();
            }
            chipSelected = selected;
        }

        public byte Transmit(byte data)
        {
            if(chipSelectSeen && !chipSelected)
            {
                this.Log(LogLevel.Noisy, "Ignoring byte 0x{0:X2} received while chip select is inactive", data);
                return 0xFF;
            }

            if(!addressReceived)
            {
                addressReceived = true;
                isRead = (data & 0x80) != 0;
                address = (byte)(data & 0x7F);
                this.Log(LogLevel.Noisy, "{0} transaction starting at register 0x{1:X2}", isRead ? "Read" : "Write", address);
                return 0x00;
            }

            byte result = 0;
            if(isRead)
            {
                result = ReadRegister(address);
                this.Log(LogLevel.Noisy, "Read 0x{0:X2} from register 0x{1:X2}", result, address);
            }
            else
            {
                this.Log(LogLevel.Noisy, "Write 0x{0:X2} to register 0x{1:X2}", data, address);
                WriteRegister(address, data);
            }

            if(AutoIncrement)
            {
                address = (byte)((address + 1) & 0x7F);
            }
            return result;
        }

        public void FinishTransmission()
        {
            // With a GPIO chip select, the CS edges delimit transactions. The SPI
            // controller may signal end-of-transfer in the middle of a CS-framed
            // transaction (e.g. between the address write and the data read).
            if(!chipSelectSeen)
            {
                ResetTransaction();
            }
        }

        // Linear acceleration in g
        public decimal AccelerationX { get; set; }
        public decimal AccelerationY { get; set; }
        public decimal AccelerationZ { get; set; }

        // Angular rate in degrees per second
        public decimal AngularRateX { get; set; }
        public decimal AngularRateY { get; set; }
        public decimal AngularRateZ { get; set; }

        // Temperature in degrees Celsius
        public decimal Temperature { get; set; }

        public int AccelerometerFullScaleG => AccelFullScales[mainBank[(int)Registers.Ctrl8] & 0x3];

        public int GyroscopeFullScaleDps
        {
            get
            {
                var fs = mainBank[(int)Registers.Ctrl6] & 0xF;
                return GyroFullScales.TryGetValue(fs, out var value) ? value : 125;
            }
        }

        public bool IsAccelerometerPoweredOn => (mainBank[(int)Registers.Ctrl1] & 0xF) != 0;

        public bool IsGyroscopePoweredOn => (mainBank[(int)Registers.Ctrl2] & 0xF) != 0;

        private bool AutoIncrement => (mainBank[(int)Registers.Ctrl3] & Ctrl3IfInc) != 0;

        private byte[] CurrentBank
        {
            get
            {
                var access = mainBank[(int)Registers.FuncCfgAccess];
                if((access & FuncCfgEmbFuncRegAccess) != 0)
                {
                    return embeddedBank;
                }
                if((access & FuncCfgShubRegAccess) != 0)
                {
                    return sensorHubBank;
                }
                return mainBank;
            }
        }

        private void ResetTransaction()
        {
            addressReceived = false;
            isRead = false;
            address = 0;
        }

        private void LoadControlDefaults()
        {
            // Control registers default to 0 except CTRL3 (BDU and IF_INC set)
            for(var i = 0; i < BankSize; i++)
            {
                mainBank[i] = 0;
            }
            mainBank[(int)Registers.Ctrl3] = Ctrl3Bdu | Ctrl3IfInc; // 0x44
        }

        private byte ReadRegister(byte reg)
        {
            // FUNC_CFG_ACCESS is visible from every bank
            if(reg == (byte)Registers.FuncCfgAccess)
            {
                return mainBank[reg];
            }
            var bank = CurrentBank;
            if(bank != mainBank)
            {
                return bank[reg];
            }

            switch((Registers)reg)
            {
            case Registers.WhoAmI:
                return WhoAmIValue;
            case Registers.StatusReg:
            {
                byte status = 0;
                if(IsAccelerometerPoweredOn)
                {
                    status |= 0x1; // XLDA
                }
                if(IsGyroscopePoweredOn)
                {
                    status |= 0x2; // GDA
                }
                if(IsAccelerometerPoweredOn || IsGyroscopePoweredOn)
                {
                    status |= 0x4; // TDA
                }
                return status;
            }
            case Registers.OutTempL:
                return GetLow(TemperatureRaw);
            case Registers.OutTempH:
                return GetHigh(TemperatureRaw);
            case Registers.OutxLG:
                return GetLow(GyroRaw(AngularRateX));
            case Registers.OutxHG:
                return GetHigh(GyroRaw(AngularRateX));
            case Registers.OutyLG:
                return GetLow(GyroRaw(AngularRateY));
            case Registers.OutyHG:
                return GetHigh(GyroRaw(AngularRateY));
            case Registers.OutzLG:
                return GetLow(GyroRaw(AngularRateZ));
            case Registers.OutzHG:
                return GetHigh(GyroRaw(AngularRateZ));
            case Registers.OutxLA:
                return GetLow(AccelRaw(AccelerationX));
            case Registers.OutxHA:
                return GetHigh(AccelRaw(AccelerationX));
            case Registers.OutyLA:
                return GetLow(AccelRaw(AccelerationY));
            case Registers.OutyHA:
                return GetHigh(AccelRaw(AccelerationY));
            case Registers.OutzLA:
                return GetLow(AccelRaw(AccelerationZ));
            case Registers.OutzHA:
                return GetHigh(AccelRaw(AccelerationZ));
            case Registers.CtrlStatus:
            case Registers.FifoStatus1:
            case Registers.FifoStatus2:
            case Registers.AllIntSrc:
            case Registers.InternalFreq:
                return 0;
            default:
                return mainBank[reg];
            }
        }

        private void WriteRegister(byte reg, byte value)
        {
            if(reg == (byte)Registers.FuncCfgAccess)
            {
                if((value & FuncCfgSwPor) != 0)
                {
                    this.Log(LogLevel.Info, "Global reset (SW_POR)");
                    LoadControlDefaults();
                    embeddedBank = new byte[BankSize];
                    sensorHubBank = new byte[BankSize];
                    return; // SW_POR self-clears
                }
                mainBank[reg] = value;
                return;
            }

            var bank = CurrentBank;
            if(bank != mainBank)
            {
                bank[reg] = value;
                return;
            }

            switch((Registers)reg)
            {
            case Registers.WhoAmI:
            case Registers.CtrlStatus:
            case Registers.FifoStatus1:
            case Registers.FifoStatus2:
            case Registers.AllIntSrc:
            case Registers.StatusReg:
            case Registers.InternalFreq:
                this.Log(LogLevel.Warning, "Write 0x{0:X2} to read-only register 0x{1:X2} ignored", value, reg);
                return;
            case Registers.Ctrl3:
                if((value & Ctrl3SwReset) != 0)
                {
                    this.Log(LogLevel.Info, "Software reset (SW_RESET): control registers restored to defaults");
                    var bankAccess = mainBank[(int)Registers.FuncCfgAccess];
                    LoadControlDefaults();
                    mainBank[(int)Registers.FuncCfgAccess] = bankAccess;
                    return; // SW_RESET self-clears
                }
                if((value & Ctrl3Boot) != 0)
                {
                    this.Log(LogLevel.Info, "Reboot memory content (BOOT)");
                }
                // BOOT and SW_RESET self-clear, bit 1 is reserved
                mainBank[reg] = (byte)(value & ~(Ctrl3Boot | Ctrl3SwReset | 0x2));
                return;
            default:
                if(reg >= (byte)Registers.OutTempL && reg <= (byte)Registers.AhQvarOutH)
                {
                    this.Log(LogLevel.Warning, "Write 0x{0:X2} to read-only output register 0x{1:X2} ignored", value, reg);
                    return;
                }
                mainBank[reg] = value;
                return;
            }
        }

        private short TemperatureRaw => (IsAccelerometerPoweredOn || IsGyroscopePoweredOn)
            ? Saturate((Temperature - 25m) * TemperatureSensitivity)
            : (short)0;

        private short AccelRaw(decimal g)
        {
            if(!IsAccelerometerPoweredOn)
            {
                return 0;
            }
            // Sensitivity in mg/LSB: 0.061 (2 g), 0.122 (4 g), 0.244 (8 g), 0.488 (16 g)
            var sensitivity = AccelerometerFullScaleG * 0.0305m;
            return Saturate(g * 1000m / sensitivity);
        }

        private short GyroRaw(decimal dps)
        {
            if(!IsGyroscopePoweredOn)
            {
                return 0;
            }
            // Sensitivity in mdps/LSB: 4.375 (125 dps) ... 70 (2000 dps), 140 (4000 dps)
            var sensitivity = GyroscopeFullScaleDps * 0.035m;
            return Saturate(dps * 1000m / sensitivity);
        }

        private static short Saturate(decimal value)
        {
            value = Math.Round(value, MidpointRounding.AwayFromZero);
            if(value > short.MaxValue)
            {
                return short.MaxValue;
            }
            if(value < short.MinValue)
            {
                return short.MinValue;
            }
            return (short)value;
        }

        private static byte GetLow(short value) => (byte)(value & 0xFF);

        private static byte GetHigh(short value) => (byte)((value >> 8) & 0xFF);

        private bool chipSelectSeen;
        private bool chipSelected;
        private bool addressReceived;
        private bool isRead;
        private byte address;

        private byte[] mainBank;
        private byte[] embeddedBank;
        private byte[] sensorHubBank;

        private static readonly int[] AccelFullScales = { 2, 4, 8, 16 };
        private static readonly Dictionary<int, int> GyroFullScales = new Dictionary<int, int>
        {
            { 0x0, 125 }, { 0x1, 250 }, { 0x2, 500 }, { 0x3, 1000 }, { 0x4, 2000 }, { 0xC, 4000 },
        };

        private const int BankSize = 0x80;
        private const byte WhoAmIValue = 0x70;
        private const decimal TemperatureSensitivity = 256m; // LSB/degC

        private const byte FuncCfgEmbFuncRegAccess = 0x80;
        private const byte FuncCfgShubRegAccess = 0x40;
        private const byte FuncCfgSwPor = 0x04;
        private const byte Ctrl3Boot = 0x80;
        private const byte Ctrl3Bdu = 0x40;
        private const byte Ctrl3IfInc = 0x04;
        private const byte Ctrl3SwReset = 0x01;

        private enum Registers : byte
        {
            FuncCfgAccess = 0x01,
            PinCtrl = 0x02,
            IfCfg = 0x03,
            OdrTrigCfg = 0x06,
            FifoCtrl1 = 0x07,
            FifoCtrl2 = 0x08,
            FifoCtrl3 = 0x09,
            FifoCtrl4 = 0x0A,
            CounterBdrReg1 = 0x0B,
            CounterBdrReg2 = 0x0C,
            Int1Ctrl = 0x0D,
            Int2Ctrl = 0x0E,
            WhoAmI = 0x0F,
            Ctrl1 = 0x10,
            Ctrl2 = 0x11,
            Ctrl3 = 0x12,
            Ctrl4 = 0x13,
            Ctrl5 = 0x14,
            Ctrl6 = 0x15,
            Ctrl7 = 0x16,
            Ctrl8 = 0x17,
            Ctrl9 = 0x18,
            Ctrl10 = 0x19,
            CtrlStatus = 0x1A,
            FifoStatus1 = 0x1B,
            FifoStatus2 = 0x1C,
            AllIntSrc = 0x1D,
            StatusReg = 0x1E,
            OutTempL = 0x20,
            OutTempH = 0x21,
            OutxLG = 0x22,
            OutxHG = 0x23,
            OutyLG = 0x24,
            OutyHG = 0x25,
            OutzLG = 0x26,
            OutzHG = 0x27,
            OutxLA = 0x28,
            OutxHA = 0x29,
            OutyLA = 0x2A,
            OutyHA = 0x2B,
            OutzLA = 0x2C,
            OutzHA = 0x2D,
            AhQvarOutH = 0x3B,
            InternalFreq = 0x4F,
            TapCfg2 = 0x58,
            Md1Cfg = 0x5E,
            HaodrCfg = 0x62,
            EmbFuncCfg = 0x63,
            UiIntOis = 0x6F,
        }
    }
}
