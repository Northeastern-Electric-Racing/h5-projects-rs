//
// Copyright (c) 2010-2026 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
// STM32H5 ADC1/ADC2 for Renode, loaded at runtime with `include @STM32H5_ADC.cs`.
// Built like Renode's STM32L5_ADC (renode-infrastructure master,
// src/Emulator/Peripherals/Peripherals/Analog/STM32L5_ADC.cs): a configuration of
// STM32_ADC_Common, which models the ADC v3 register file used by the H5.
// Needs STM32H5_GPDMA.cs to be included first.
//
// Differences from STM32L5_ADC:
//   - H5 configuration: 20 channels (INP0..INP19), no dual-mode mock (ADC2 is its
//     own instance at +0x100), VBAT/VREF/TS bits in CCR.
//   - One instance per ADC, registered with a 0x100-byte window
//     (`@ sysbus <0x42028000, +0x100>`). The ADC1/ADC2 common registers at
//     0x42028300 (CCR at 0x308) are outside that window and stay a plain memory
//     in the platform, which is enough for embassy's prescaler read-back.
//   - DMA: conversions raise the ADC's GPDMA hardware request (RM0481: ADC1 = 0,
//     ADC2 = 1) on STM32H5_GPDMA, which routes it to whichever channel the
//     firmware programmed with that REQSEL. Pass `dma` (and optionally `dma2`, the
//     request lines go to both GPDMAs) and `dmaRequest`.
//   - ADSTP also clears ADSTART (upstream left it set, so a driver waiting for
//     ADSTART to drop after ADSTP would hang).
//   - Analog multiplexers: `ConfigureMux channel gpioPort pin` makes `channel`
//     read one of two voltages depending on a GPIO output (select high / low);
//     set them with `SetMuxInputVoltage channel selectHigh volts`.
//   - Convenience monitor helpers: `SetChannelVoltage channel volts`,
//     `GetChannelVoltage channel`.
//

using System;
using System.Collections.Generic;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Exceptions;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.DMA;
using Antmicro.Renode.Peripherals.Sensor;
using Antmicro.Renode.Utilities.RESD;

namespace Antmicro.Renode.Peripherals.Analog
{
    public class STM32H5_ADC : STM32_ADC_Common, IDoubleWordPeripheral, IWordPeripheral
    {
        public STM32H5_ADC(IMachine machine, STM32H5_GPDMA dma = null, int dmaRequest = -1, STM32H5_GPDMA dma2 = null,
            double referenceVoltage = 3.3, uint externalEventFrequency = 1000)
            : base(
                machine,
                referenceVoltage,
                externalEventFrequency,
                (dma != null || dma2 != null) ? 1 : 0,
                CreateRequestLine(dma, dma2, dmaRequest),
                // Base class configuration
                watchdogCount: 3,
                hasCalibration: false,
                channelCount: 20,
                hasPrescaler: true,
                hasVbatPin: true,
                hasChannelSelect: false,
                hasChannelSequence: true,
                hasPowerRegister: false,
                hasOffset: true,
                hasDifferentialMode: true,
                samplingTime: SamplingTime.PerChannel,
                dualMode: false,
                hasLinearityCalibration: false,
                hasChannelInjection: true,
                hasSeparateThresholdRegisters: false,
                resolutionRange: ResolutionRange.Bits6_12,
                hasChannelPreselection: false,
                hasScanDirection: false
            )
        {
            this.machine = machine;
            // ADC_OR (H5): OP0 routes VDDCORE (ADC2) / internal channels; plain read/write here.
            RegistersCollection.AddRegister(OptionRegisterOffset, new DoubleWordRegister(this)
                .WithFlag(0, name: "OP0")
                .WithReservedBits(1, 31));
            // Subscribed after the base class's default-children handler, so mux sources
            // configured before the ADC got its name are installed once those exist.
            machine.PeripheralsChanged += (_, ev) =>
            {
                if(ev.Peripheral == this && ev.Operation == PeripheralsChangedEventArgs.PeripheralChangeType.NameChanged)
                {
                    foreach(var channel in muxes.Keys.ToList())
                    {
                        InstallMux(channel);
                    }
                }
            };
        }

        public new void WriteDoubleWord(long offset, uint value)
        {
            base.WriteDoubleWord(offset, value);
            if(offset == ControlRegisterOffset && (value & ADSTP) != 0)
            {
                ClearStart();
            }
        }

        public new void WriteWord(long offset, ushort value)
        {
            base.WriteWord(offset, value);
            if(offset == ControlRegisterOffset && (value & ADSTP) != 0)
            {
                ClearStart();
            }
        }

        // Sets the voltage at a (non-multiplexed) input, in volts.
        public void SetChannelVoltage(int channel, double volts)
        {
            if(muxes.ContainsKey(channel))
            {
                throw new RecoverableException($"Channel {channel} is multiplexed, use SetMuxInputVoltage {channel} <selectHigh> <volts>");
            }
            this.SetVoltage(ToMicrovolts(volts), channel);
        }

        // Voltage the ADC currently sees at `channel`, in volts.
        public double GetChannelVoltage(int channel)
        {
            return this.GetVoltage(channel) / 1e6;
        }

        // Makes `channel` an analog mux output: it reads the "high" input while output
        // `selectPin` of `selectPort` is set, the "low" input otherwise.
        public void ConfigureMux(int channel, IPeripheral selectPort, int selectPin)
        {
            this.AssertChannel(channel);
            var port = selectPort as INumberedGPIOOutput;
            if(port == null || !port.Connections.ContainsKey(selectPin))
            {
                throw new RecoverableException($"{selectPort} has no GPIO output {selectPin}");
            }
            if(!muxes.TryGetValue(channel, out var mux))
            {
                mux = new MuxedChannelSource(channel);
                muxes[channel] = mux;
            }
            mux.Select = port.Connections[selectPin];
            mux.SelectName = (machine.TryGetAnyName(selectPort, out var portName) ? portName : selectPort.ToString()) + $"#{selectPin}";
            InstallMux(channel);
        }

        public void SetMuxInputVoltage(int channel, bool selectHigh, double volts)
        {
            if(!muxes.TryGetValue(channel, out var mux))
            {
                throw new RecoverableException($"Channel {channel} has no mux, use ConfigureMux first");
            }
            if(selectHigh)
            {
                mux.HighMicrovolts = ToMicrovolts(volts);
            }
            else
            {
                mux.LowMicrovolts = ToMicrovolts(volts);
            }
        }

        public string[,] GetMuxes()
        {
            var table = new string[muxes.Count + 1, 5];
            table[0, 0] = "Channel";
            table[0, 1] = "Select";
            table[0, 2] = "Selected";
            table[0, 3] = "High input [V]";
            table[0, 4] = "Low input [V]";
            var row = 1;
            foreach(var mux in muxes.Values.OrderBy(m => m.Channel))
            {
                table[row, 0] = mux.Channel.ToString();
                table[row, 1] = mux.SelectName;
                table[row, 2] = mux.SelectHigh ? "high" : "low";
                table[row, 3] = (mux.HighMicrovolts / 1e6).ToString();
                table[row, 4] = (mux.LowMicrovolts / 1e6).ToString();
                row++;
            }
            return table;
        }

        private static IDMA CreateRequestLine(STM32H5_GPDMA dma, STM32H5_GPDMA dma2, int dmaRequest)
        {
            if(dma == null && dma2 == null)
            {
                return null;
            }
            if(dmaRequest < 0)
            {
                throw new ConstructionException("'dmaRequest' (the GPDMA request number of this ADC, RM0481: ADC1 = 0, ADC2 = 1) is required when 'dma' is set");
            }
            return new GpdmaRequestLine(dma, dma2, dmaRequest);
        }

        private static uint ToMicrovolts(double volts)
        {
            if(volts < 0)
            {
                throw new RecoverableException("Voltage must not be negative");
            }
            return (uint)Math.Round(volts * 1e6);
        }

        private void ClearStart()
        {
            // ADSTP finished immediately in this model: drop ADSTART (bit 2) without
            // re-triggering any other command bit. ADVREGEN and JADSTART keep their values.
            var control = base.ReadDoubleWord(ControlRegisterOffset);
            base.WriteDoubleWord(ControlRegisterOffset, control & ~(ADEN | ADDIS | ADSTART | ADSTP | JADSTP | ADCAL));
        }

        private void InstallMux(int channel)
        {
            var mux = muxes[channel];
            if(ADCContainer.TryGetByAddress(channel, out var current))
            {
                if(current == mux)
                {
                    return;
                }
                if(!(current is ADCDefaultChannelSource))
                {
                    throw new RecoverableException($"Channel {channel} already has a custom voltage source");
                }
            }
            else if(!machine.TryGetLocalName(this, out var _))
            {
                // Default children are not created yet; done from the NameChanged handler.
                return;
            }
            ((IRegisterablePeripheral<IRESDSampleSource<VoltageSample>, NumberRegistrationPoint<int>>)this)
                .Register(mux, new NumberRegistrationPoint<int>(channel));
        }

        private readonly IMachine machine;
        private readonly Dictionary<int, MuxedChannelSource> muxes = new Dictionary<int, MuxedChannelSource>();

        private const long ControlRegisterOffset = 0x08;
        private const long OptionRegisterOffset = 0xC8;
        private const uint ADEN = 1u << 0;
        private const uint ADDIS = 1u << 1;
        private const uint ADSTART = 1u << 2;
        private const uint ADSTP = 1u << 4;
        private const uint JADSTP = 1u << 5;
        private const uint ADCAL = 1u << 31;

        // Forwards the ADC's DMA request to the GPDMA(s) as hardware request `requestNumber`.
        private class GpdmaRequestLine : IDMA
        {
            public GpdmaRequestLine(STM32H5_GPDMA dma, STM32H5_GPDMA dma2, int requestNumber)
            {
                this.dma = dma;
                this.dma2 = dma2;
                this.requestNumber = requestNumber;
                dma?.RegisterHardwareRequest(requestNumber);
                dma2?.RegisterHardwareRequest(requestNumber);
            }

            public void RequestTransfer(int channel)
            {
                if(dma != null && dma.RequestTransfer(requestNumber))
                {
                    return;
                }
                dma2?.RequestTransfer(requestNumber);
            }

            public void Reset()
            {
            }

            public int NumberOfChannels => 1;

            private readonly STM32H5_GPDMA dma;
            private readonly STM32H5_GPDMA dma2;
            private readonly int requestNumber;
        }

        private class MuxedChannelSource : IRESDSampleSource<VoltageSample>
        {
            public MuxedChannelSource(int channel)
            {
                Channel = channel;
            }

            public bool TrySetSample(VoltageSample sample)
            {
                return false;
            }

            public void Reset()
            {
            }

            public VoltageSample Sample => new VoltageSample(SelectHigh ? HighMicrovolts : LowMicrovolts);

            public bool ReadOnly => true;

            public bool SelectHigh => Select != null && Select.IsSet;

            public int Channel { get; }

            public IGPIO Select { get; set; }

            public string SelectName { get; set; }

            public uint HighMicrovolts { get; set; }

            public uint LowMicrovolts { get; set; }
        }
    }
}
