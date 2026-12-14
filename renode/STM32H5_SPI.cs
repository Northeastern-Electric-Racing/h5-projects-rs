//
// Copyright (c) 2010-2024 Antmicro
// Copyright (c) 2026 NER (Northeastern Electric Racing)
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
// STM32H5 SPI: Renode's STM32H7_SPI (MIT, Antmicro) with the changes needed by
// embassy-stm32's async (DMA) SPI driver on the STM32H563, written for the
// cerberus-3 Renode simulation (h5-projects-rs) and loaded at runtime with
// `include @STM32H5_SPI.cs` before the platform is loaded.
//
// Changes vs STM32H7_SPI:
//   * CFG2.COMM = simplex receiver: CSTART clocks TSIZE dummy (0x00) frames
//     into the RX FIFO (the H7 model only clocked frames written to TXDR, so
//     receive-only DMA reads never completed).
//   * DMA requests: `DMATransmit` blinks once per TX data unit wanted while
//     SPE && TXDMAEN (pulled until the DMA stops writing TXDR or TSIZE is
//     reached); `DMAReceive` blinks once per frame placed in the RX FIFO while
//     RXDMAEN. RX frames of a burst are all queued before the RX requests are
//     raised, so a DMA that moves the whole block on the first request also works.
//     Wire them to the GPDMA channels the firmware uses, e.g. for SPI2 on
//     cerberus-3 (GPDMA1 ch2 = TX, ch3 = RX):  DMATransmit -> lpdma1@2
//                                                DMAReceive  -> lpdma1@3
//   * TXDMAEN/RXDMAEN in CFG1 may be changed while SPE = 1 (embassy clears them
//     in finish_dma() with the SPI still enabled); other CFG1/CFG2 bits remain
//     write-protected while SPE = 1.
//   * IFCR writes of the unmodelled flags are accepted silently; CFG1/CFG2
//     clocking and slave-select configuration bits are stored (no effect).
//
using System;
using System.Collections.Generic;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Utilities;

namespace Antmicro.Renode.Peripherals.SPI
{
    public class STM32H5_SPI : NullRegistrationPointPeripheralContainer<ISPIPeripheral>, IKnownSize, IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral
    {
        public STM32H5_SPI(IMachine machine) : base(machine)
        {
            registers = new DoubleWordRegisterCollection(this);
            IRQ = new GPIO();
            DMAReceive = new GPIO();
            DMATransmit = new GPIO();

            transmitFifo = new Queue<uint>();
            receiveFifo = new Queue<uint>();

            DefineRegisters();
            Reset();
        }

        public override void Reset()
        {
            IRQ.Unset();
            DMAReceive.Unset();
            DMATransmit.Unset();
            pumpingTransmitDma = false;
            transmitDataWrites = 0;
            iolockValue = false;
            transmittedPackets = 0;
            transmitFifo.Clear();
            receiveFifo.Clear();
            registers.Reset();
        }

        // We can't use AllowedTranslations because then WriteByte/WriteWord will trigger
        // an additional read (see ReadWriteExtensions:WriteByteUsingDoubleWord).
        // We can't have this happenning for the data register.
        public byte ReadByte(long offset)
        {
            return (byte)ReadDoubleWord(offset);
        }

        public void WriteByte(long offset, byte value)
        {
            WriteDoubleWord(offset, value);
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)ReadDoubleWord(offset);
        }

        public void WriteWord(long offset, ushort value)
        {
            WriteDoubleWord(offset, value);
        }

        public uint ReadDoubleWord(long offset)
        {
            return registers.Read(offset);
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(peripheralEnabled.Value && (Registers)offset == Registers.Configuration1)
            {
                // Only the DMA request enables may change while SPE = 1
                var current = registers.Read(offset);
                var dmaMask = (1u << 14) | (1u << 15);
                if(((current ^ value) & ~dmaMask) != 0)
                {
                    this.Log(LogLevel.Warning, "Ignoring write of non-DMA bits 0x{0:X} to {1} while peripheral is enabled", value, (Registers)offset);
                }
                registers.Write(offset, (current & ~dmaMask) | (value & dmaMask));
                return;
            }
            if(CanWriteToRegister((Registers)offset, value))
            {
                registers.Write(offset, value);
            }
        }

        public long Size => 0x400;

        public GPIO IRQ { get; }

        public GPIO DMAReceive { get; }

        public GPIO DMATransmit { get; }

        protected virtual bool IsWba { get; } = false;

        private void DefineRegisters()
        {
            Registers.Control1.Define(registers)
                .WithFlag(0, out peripheralEnabled, name: "SPE", changeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            PumpTransmitDma();
                            TryTransmitData();
                        }
                        else
                        {
                            ResetTransmissionState();
                            transmitFifo.Clear();
                            receiveFifo.Clear();
                            transmissionSize.Value = 0;
                        }
                    })
                .WithReservedBits(1, 7)
                .WithTaggedFlag("MASRX", 8)
                .WithFlag(9, out startTransmission, FieldMode.Read | FieldMode.Set, name: "CSTART", changeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            endOfTransfer.Value = false;
                            if(communicationMode.Value == CommunicationMode.SimplexReceiver)
                            {
                                ReceiveOnly();
                            }
                            else
                            {
                                PumpTransmitDma();
                                TryTransmitData();
                            }
                        }
                    })
                .WithFlag(10, FieldMode.Set, name: "CSUSP", writeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            if(!endOfTransfer.Value)
                            {
                                EndTransfer();
                            }
                            suspensionStatus.Value = true;
                            UpdateInterrupts();
                        }
                    })
                .WithTaggedFlag("HDDIR", 11)
                .WithFlag(12, name: "SSI")
                .WithTaggedFlag("CRC33_17", 13)
                .WithTaggedFlag("RCRCINI", 14)
                .WithTaggedFlag("TCRCINI", 15)
                .WithFlag(16, name: "IOLOCK", valueProviderCallback: _ => iolockValue, changeCallback: (_, value) =>
                    {
                        if(value && !peripheralEnabled.Value)
                        {
                            this.Log(LogLevel.Warning, "Attempted to set IOLOCK while peripheral is enabled");
                            return;
                        }

                        iolockValue = value;
                    })
                .WithReservedBits(17, 15);

            Registers.Control2.Define(registers)
                .WithValueField(0, 16, out transmissionSize, name: "TSIZE")
                .If(IsWba)
                    .Then(r => r.WithReservedBits(16, 16))
                    .Else(r => r.WithTag("TSER", 16, 16));

            Registers.Configuration1.Define(registers)
                .WithValueField(0, 5, out packetSizeBits, name: "DSIZE")
                .WithValueField(5, 4, name: "FTHLV")
                .If(IsWba)
                    .Then(r => r
                        .WithTaggedFlag("UDRCFG", 9)
                        .WithReservedBits(10, 3))
                    .Else(r => r
                        .WithTag("UDRCFG", 9, 2)
                        .WithTag("UDRDET", 11, 2))
                .WithReservedBits(13, 1)
                .WithFlag(14, out receiveDMAEnabled, name: "RXDMAEN")
                // Software expects this value to be as it was set. Transmitting with DMA doesn't require any special logic
                .WithFlag(15, out transmitDMAEnabled, name: "TXDMAEN", changeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            PumpTransmitDma();
                        }
                    })
                .WithTag("CRCSIZE", 16, 5)
                .WithReservedBits(21, 1)
                .WithTaggedFlag("CRCEN", 22)
                .WithReservedBits(23, 5)
                .WithValueField(28, 3, name: "MBR")
                .If(IsWba)
                    .Then(r => r.WithTaggedFlag("BPASS", 31))
                    .Else(r => r.WithReservedBits(31, 1));

            Registers.Configuration2.Define(registers)
                .WithValueField(0, 4, name: "MSSI")
                .WithValueField(4, 4, name: "MIDI")
                .WithReservedBits(8, 5)
                .If(IsWba)
                    .Then(r => r
                        .WithTaggedFlag("RDIOM", 13)
                        .WithTaggedFlag("RDIOP", 14))
                    .Else(r => r.WithReservedBits(13, 2))
                .WithFlag(15, name: "IOSWP")
                .WithReservedBits(16, 1)
                .WithEnumField(17, 2, out communicationMode, name: "COMM")
                .WithValueField(19, 3, name: "SP")
                // Only master mode is supported
                .WithFlag(22, name: "MASTER", valueProviderCallback: _ => true, writeCallback: (_, value) =>
                    {
                        if(!value)
                        {
                            this.Log(LogLevel.Error, "Attempted to set peripheral into SPI slave mode. Only master mode is supported");
                        }
                    })
                .WithFlag(23, out leastSignificantByteFirst, name: "LSBFRST")
                .WithFlag(24, name: "CPHA")
                .WithFlag(25, name: "CPOL")
                .WithFlag(26, name: "SSM")
                .WithReservedBits(27, 1)
                .WithFlag(28, name: "SSIOP")
                .WithFlag(29, name: "SSOE")
                .WithFlag(30, name: "SSOM")
                .WithFlag(31, name: "AFCNTR");

            Registers.InterruptEnable.Define(registers)
                .WithFlag(0, out receiveFifoThresholdInterruptEnable, name: "RXPIE")
                .WithFlag(1, out transmitFifoThresholdInterruptEnable, name: "TXPIE")
                .WithTaggedFlag("DXPIE", 2)
                .WithFlag(3, out endOfTransferInterruptEnable, name: "EOTIE")
                .WithTaggedFlag("TXTFIE", 4)
                .WithTaggedFlag("UDRIE", 5)
                .WithTaggedFlag("OVRIE", 6)
                .WithTaggedFlag("CRCEIE", 7)
                .WithTaggedFlag("TIFREIE", 8)
                .WithTaggedFlag("MODFIE", 9)
                .If(IsWba)
                    .Then(r => r.WithReservedBits(10, 1))
                    .Else(r => r.WithTaggedFlag("TSERFIE", 10))
                .WithReservedBits(11, 21)
                .WithWriteCallback((_, __) =>
                {
                    UpdateInterrupts();
                });

            Registers.Status.Define(registers)
                .WithFlag(0, FieldMode.Read, name: "RXP", valueProviderCallback: _ => receiveFifo.Count > 0)
                // We always report that there is space for additional packets
                .WithFlag(1, FieldMode.Read, name: "TXP", valueProviderCallback: _ => true)
                // This flag is equal to RXP && TXP. Since TXP is always true this flag is equal to RXP
                .WithFlag(2, FieldMode.Read, name: "DXP", valueProviderCallback: _ => receiveFifo.Count > 0)
                .WithFlag(3, out endOfTransfer, FieldMode.Read, name: "EOT")
                .WithTaggedFlag("TXTF", 4)
                // Overrun and underrun never occur in this model
                .WithTaggedFlag("UDR", 5)
                .WithTaggedFlag("OVR", 6)
                .WithTaggedFlag("CRCE", 7)
                .WithTaggedFlag("TIFRE", 8)
                .WithTaggedFlag("MODF", 9)
                .If(IsWba)
                    .Then(r => r.WithReservedBits(10, 1))
                    .Else(r => r.WithTaggedFlag("TSERF", 10))
                .WithFlag(11, out suspensionStatus, FieldMode.Read, name: "SUSP")
                .WithFlag(12, FieldMode.Read, name: "TXC",
                    valueProviderCallback: _ => transmissionSize.Value == 0 ? transmitFifo.Count == 0 : endOfTransfer.Value)
                .WithTag("RXPLVL", 13, 2)
                .WithTaggedFlag("RXWNE", 15)
                .WithValueField(16, 16, FieldMode.Read, name: "CTSIZE", valueProviderCallback: _ => transmissionSize.Value - transmittedPackets);

            Registers.InterruptStatusFlagsClear.Define(registers)
                .WithIgnoredBits(0, 3)
                .WithFlag(3, FieldMode.Write, name: "EOTC", writeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            ResetTransmissionState();
                        }
                    })
                .WithFlag(4, FieldMode.Write, name: "TXTFC")
                .WithFlag(5, FieldMode.Write, name: "UDRC")
                .WithFlag(6, FieldMode.Write, name: "OVRC")
                .WithFlag(7, FieldMode.Write, name: "CRCEC")
                .WithFlag(8, FieldMode.Write, name: "TIFREC")
                .WithFlag(9, FieldMode.Write, name: "MODFC")
                .If(IsWba)
                    .Then(r => r.WithReservedBits(10, 1))
                    .Else(r => r.WithFlag(10, FieldMode.Write, name: "TSERFC"))
                .WithFlag(11, name: "SUSPC", writeCallback: (_, value) =>
                    {
                        if(value)
                        {
                            suspensionStatus.Value = false;
                        }
                    })
                .WithIgnoredBits(12, 20);

            Registers.TransmitData.Define(registers)
                .WithValueField(0, 32, FieldMode.Write, name: "SPI_TXDR", writeCallback: (_, value) =>
                    {
                        transmitFifo.Enqueue((uint)value);
                        transmitDataWrites++;
                        TryTransmitData();
                    });

            Registers.ReceiveData.Define(registers)
                .WithValueField(0, 32, FieldMode.Read, name: "SPI_RXDR", valueProviderCallback: _ =>
                    {
                        if(!receiveFifo.TryDequeue(out var value))
                        {
                            this.Log(LogLevel.Error, "Receive data FIFO is empty. Returning 0");
                            return 0;
                        }
                        UpdateInterrupts();
                        return value;
                    });

            if(!IsWba)
            {
                Registers.I2SConfiguration.Define(registers)
                    .WithFlag(0, name: "I2SMOD", valueProviderCallback: _ => false, writeCallback: (_, value) =>
                        {
                            if(value)
                            {
                                this.Log(LogLevel.Error, "Attempted to enable I2S. This mode is not supported");
                            }
                        })
                    .WithTag("I2SCFG[2:0]", 1, 3)
                    .WithTag("I2SSTD[1:0]", 4, 2)
                    .WithReservedBits(6, 1)
                    .WithTaggedFlag("PCMSYNC", 7)
                    .WithTag("DATLEN[1:0]", 8, 2)
                    .WithTaggedFlag("CHLEN", 10)
                    .WithTaggedFlag("CKPOL", 11)
                    .WithTaggedFlag("FIXCH", 12)
                    .WithTaggedFlag("WSINV", 13)
                    .WithTaggedFlag("DATFMT", 14)
                    .WithReservedBits(15, 1)
                    .WithTag("I2SDIV[7:0]", 16, 8)
                    .WithTaggedFlag("ODD", 24)
                    .WithTaggedFlag("MCKOE", 25)
                    .WithReservedBits(26, 6);
            }
        }

        private bool CanWriteToRegister(Registers reg, uint value)
        {
            if(peripheralEnabled.Value)
            {
                switch(reg)
                {
                case Registers.Configuration1:
                case Registers.Configuration2:
                case Registers.CRCPolynomial:
                case Registers.UnderrunData:
                    this.Log(LogLevel.Error, "Attempted to write 0x{0:X} to {0} register while peripheral is enabled", value, reg);
                    return false;
                }
            }

            return true;
        }

        private void TryTransmitData()
        {
            if(!peripheralEnabled.Value || !startTransmission.Value || transmitFifo.Count == 0)
            {
                return;
            }

            // This many bytes are needed to hold all of the packet bits (using ceiling division)
            // The value of the register is one less that the amount of required bits
            var byteCount = (int)packetSizeBits.Value / 8 + 1;
            var bytes = new byte[MaxPacketBytes];
            var reverseBytes = BitConverter.IsLittleEndian && !leastSignificantByteFirst.Value;

            var received = 0;
            while(transmitFifo.Count != 0)
            {
                var value = transmitFifo.Dequeue();
                BitHelper.GetBytesFromValue(bytes, 0, value, byteCount, reverseBytes);

                for(var i = 0; i < byteCount; i++)
                {
                    bytes[i] = RegisteredPeripheral?.Transmit(bytes[i]) ?? 0;
                }

                receiveFifo.Enqueue(BitHelper.ToUInt32(bytes, 0, byteCount, reverseBytes));
                received++;
                transmittedPackets++;
            }
            RequestReceiveDma(received);

            if(transmissionSize.Value == 0)
            {
                // [Transaction handling, p. 1621](https://www.st.com/resource/en/reference_manual/rm0493-multiprotocol-wireless-bluetooth-lowenergy-and-ieee802154-stm32wba5xxx-armbased-32bit-mcus-stmicroelectronics.pdf)
                // SPI operates in endless transaction mode, which means that the SPI peripheral is not able to detect when a transaction completes.
                // CSTART flag is not reset automatically and we don't call FinishTransmission().
                // To reset CSTART and de-assert CS pin, CSUSP (master suspend request) flag should be set.
            }
            else if(transmittedPackets == transmissionSize.Value)
            {
                EndTransfer();
            }

            UpdateInterrupts();
        }

        private void ReceiveOnly()
        {
            if(!peripheralEnabled.Value)
            {
                return;
            }
            if(transmissionSize.Value == 0)
            {
                this.Log(LogLevel.Warning, "Receive-only mode with TSIZE = 0 (endless) is not supported");
                return;
            }

            var byteCount = (int)packetSizeBits.Value / 8 + 1;
            var bytes = new byte[MaxPacketBytes];
            var reverseBytes = BitConverter.IsLittleEndian && !leastSignificantByteFirst.Value;
            var received = 0;
            while(transmittedPackets < transmissionSize.Value)
            {
                for(var i = 0; i < byteCount; i++)
                {
                    bytes[i] = RegisteredPeripheral?.Transmit(0) ?? 0;
                }
                receiveFifo.Enqueue(BitHelper.ToUInt32(bytes, 0, byteCount, reverseBytes));
                received++;
                transmittedPackets++;
            }
            RequestReceiveDma(received);
            EndTransfer();
            UpdateInterrupts();
        }

        private void RequestReceiveDma(int count)
        {
            // One request per received frame. A DMA that moves the whole block on
            // the first request will find all frames already in the FIFO.
            for(var i = 0; i < count && receiveDMAEnabled.Value && receiveFifo.Count > 0; i++)
            {
                DMAReceive.Blink();
            }
        }

        private void PumpTransmitDma()
        {
            if(pumpingTransmitDma || !peripheralEnabled.Value || !transmitDMAEnabled.Value
               || communicationMode.Value == CommunicationMode.SimplexReceiver)
            {
                return;
            }
            pumpingTransmitDma = true;
            try
            {
                // Request data until the DMA stops providing it (its block is done
                // or it is not enabled) or the programmed transfer size is queued.
                while(transmitDMAEnabled.Value && peripheralEnabled.Value
                      && (transmissionSize.Value == 0 || transmittedPackets + (ulong)transmitFifo.Count < transmissionSize.Value))
                {
                    var writesBefore = transmitDataWrites;
                    DMATransmit.Blink();
                    if(transmitDataWrites == writesBefore)
                    {
                        break;
                    }
                }
            }
            finally
            {
                pumpingTransmitDma = false;
            }
        }

        private void EndTransfer()
        {
            RegisteredPeripheral?.FinishTransmission();
            endOfTransfer.Value = true;
            startTransmission.Value = false;
        }

        private void UpdateInterrupts()
        {
            var rxp = receiveFifo.Count > 0 && receiveFifoThresholdInterruptEnable.Value;
            var eot = (endOfTransfer.Value || suspensionStatus.Value) && endOfTransferInterruptEnable.Value;

            var irqValue = transmitFifoThresholdInterruptEnable.Value || rxp || eot;
            this.Log(LogLevel.Debug, "Setting IRQ to {0}", irqValue);
            IRQ.Set(irqValue);
        }

        private void ResetTransmissionState()
        {
            endOfTransfer.Value = false;
            startTransmission.Value = false;
            transmittedPackets = 0;
            UpdateInterrupts();
        }

        private bool iolockValue;
        private bool pumpingTransmitDma;
        private ulong transmitDataWrites;
        private IFlagRegisterField transmitDMAEnabled;
        private IEnumRegisterField<CommunicationMode> communicationMode;
        private IFlagRegisterField receiveFifoThresholdInterruptEnable;
        private IFlagRegisterField transmitFifoThresholdInterruptEnable;
        private IFlagRegisterField endOfTransferInterruptEnable;
        private IFlagRegisterField endOfTransfer;
        private IFlagRegisterField peripheralEnabled;
        private IFlagRegisterField receiveDMAEnabled;
        private IFlagRegisterField startTransmission;
        private IFlagRegisterField leastSignificantByteFirst;

        private IValueRegisterField transmissionSize;
        private IValueRegisterField packetSizeBits;
        private IFlagRegisterField suspensionStatus;

        private ulong transmittedPackets;

        private readonly DoubleWordRegisterCollection registers;
        private readonly Queue<uint> transmitFifo;
        private readonly Queue<uint> receiveFifo;

        private const int MaxPacketBytes = 4;

        private enum CommunicationMode
        {
            FullDuplex = 0,
            SimplexTransmitter = 1,
            SimplexReceiver = 2,
            HalfDuplex = 3,
        }

        private enum Registers
        {
            Control1 = 0x00,                    // SPI_CR1
            Control2 = 0x04,                    // SPI_CR2
            Configuration1 = 0x08,              // SPI_CFG1
            Configuration2 = 0x0C,              // SPI_CFG2
            InterruptEnable = 0x10,             // SPI_IER
            Status = 0x14,                      // SPI_SR
            InterruptStatusFlagsClear = 0x18,   // SPI_IFCR
            AutonomousModeControl = 0x1C,       // SPI_AUTOCR (WBA only)
            TransmitData = 0x20,                // SPI_TXDR
            ReceiveData = 0x30,                 // SPI_RXDR
            CRCPolynomial = 0x40,               // SPI_CRCPOLY
            TransmitterCRC = 0x44,              // SPI_TXCRC
            ReceiverCRC = 0x48,                 // SPI_RXCRC
            UnderrunData = 0x4C,                // SPI_UDRDR
            I2SConfiguration = 0x50,            // SPI_I2SCFGR (non-WBA only)
        }
    }
}