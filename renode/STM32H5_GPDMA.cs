//
// Copyright (c) 2010-2024 Antmicro
//
// This file is licensed under the MIT License.
// Full license text is available in 'licenses/MIT.txt'.
//
// Local copy of Renode's STM32WBA55_GPDMA (renode-infrastructure master,
// src/Emulator/Peripherals/Peripherals/DMA/STM32WBA_GPDMA.cs), renamed to
// STM32H5_GPDMA and loaded at runtime with `include @STM32H5_GPDMA.cs`.
// Must be included before STM32H5_ADC.cs, which references this type.
//
// Changes from upstream (register layout per RM0481, STM32H5 GPDMA):
//   - Linked-list mode: CxLBAR/CxLLR are used. When a block ends (or the channel
//     is enabled with BNDT = 0, like embassy's "empty LLI0"), the next LLI is
//     fetched from LBA:LA, loading TR1, TR2, BR1, SAR, DAR, TR3, BR2, LLR in that
//     order for each UT1/UT2/UB1/USA/UDA/UT3/UB2/ULL bit set. A list whose last
//     item links back to itself (embassy's circular ring buffer) runs forever.
//   - Hardware-request-driven transfers: `RequestTransfer(requestNumber)` moves one
//     burst on the active channel whose TR2.REQSEL equals requestNumber (the RM0481
//     GPDMA request number, e.g. 0 = adc1_dma, 1 = adc2_dma). Only request lines
//     registered with `RegisterHardwareRequest` (done by STM32H5_ADC) wait for
//     requests; every other channel keeps the upstream behaviour of copying the
//     whole block as soon as it is enabled, so existing peripheral setups that
//     never raise requests are unaffected.
//   - TCEM (each block / each LLI / last LLI) for TC and HT events; HT fires once,
//     when half of the block has been transferred (upstream re-raised it on every
//     beat after the half).
//   - BNDT counts bytes: each beat now subtracts its size in bytes (upstream
//     subtracted 1 per beat, overrunning the buffer for 16/32-bit transfers).
//   - CxCR.EN reads back 1 while the channel is active; writing 0 to EN is
//     ignored (as on hardware). CxCR.SUSP suspends the channel and sets SUSPF;
//     CxCR.RESET resets it. CxSR.IDLEF is implemented (1 when disabled or
//     suspended). embassy polls IDLEF/SUSPF to decide whether a transfer is done.
//     For channels no modelled peripheral paces, these status bits stay as upstream
//     (EN/IDLEF read 0, no SUSPF) unless `LegacyUnpacedStatus` is set to false:
//     upstream never reported completion, and e.g. embassy's SPI driver busy-waits
//     on SPI EOT right after a completed DMA transfer, which STM32H7_SPI never sets
//     for DMA-only transfers (watchdog reset).
//   - CxCR.EN = 0 with BNDT = 0 and no link raises USEF instead of doing nothing.
//   - REQSEL is 7 bits and TRIGSEL 6 bits (H5); TR3, BR2, SECCFGR, PRIVCFGR and
//     RCFGLOCKR are plain read/write registers (no 2D addressing, no security).
//   - OnGPIO(channel) performs one hardware request on that channel (upstream
//     gated this on a FIFO level that was never set, so it did nothing).
//

using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.Linq;

using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.DMA
{
    public class STM32H5_GPDMA : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public STM32H5_GPDMA(IMachine machine, int numberOfChannels = 8, bool legacyUnpacedStatus = true)
        {
            this.machine = machine;
            LegacyUnpacedStatus = legacyUnpacedStatus;
            sysbus = machine.GetSystemBus(this);
            engine = new DmaEngine(sysbus);
            channels = new Channel[numberOfChannels];
            var innerConnections = new Dictionary<int, IGPIO>();

            for(var i = 0; i < channels.Length; ++i)
            {
                var gpio = new GPIO();
                channels[i] = new Channel(this, gpio, i);
                innerConnections[i] = gpio;
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(innerConnections);

            var nonsecureMaskedInteruptStatus = new DoubleWordRegister(this)
                .WithFlags(0, channels.Length, FieldMode.Read,
                    valueProviderCallback: (i, _) => channels[i].GlobalInterrupt,
                    name: "Masked interrupt status for channel (MISn)"
                )
                .WithReservedBits(channels.Length, 32 - channels.Length);

            var registerMap = new Dictionary<long, DoubleWordRegister>
            {
                {(long)Registers.SecureConfiguration, new DoubleWordRegister(this).WithValueField(0, channels.Length, name: "SECx")},
                {(long)Registers.PrivilegedConfiguration, new DoubleWordRegister(this).WithValueField(0, channels.Length, name: "PRIVx")},
                {(long)Registers.ConfigurationLock, new DoubleWordRegister(this).WithValueField(0, channels.Length, name: "LOCKx")},
                {(long)Registers.NonsecureMaskedInteruptStatus, nonsecureMaskedInteruptStatus},
                {(long)Registers.SecureMaskedInteruptStatus, new DoubleWordRegister(this).WithReservedBits(0, 32)},
            };
            registers = new DoubleWordRegisterCollection(this, registerMap);
        }

        public void Reset()
        {
            registers.Reset();
            foreach(var channel in channels)
            {
                channel.Reset();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(registers.TryRead(offset, out var result))
            {
                return result;
            }
            if(TryGetChannelBasedOnOffset(offset, out var channel))
            {
                return channel.ReadDoubleWord(offset);
            }
            this.LogUnhandledRead(offset);
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(registers.TryWrite(offset, value))
            {
                return;
            }
            if(TryGetChannelBasedOnOffset(offset, out var channel))
            {
                channel.WriteDoubleWord(offset, value);
                return;
            }
            this.LogUnhandledWrite(offset, value);
        }

        // Hardware request routed by channel number (kept for upstream compatibility).
        public void OnGPIO(int number, bool value)
        {
            var channel = channels.ElementAtOrDefault(number);
            if(channel == null)
            {
                this.Log(LogLevel.Warning, "Channel number {0} is out of range, must be in [0; {1}]", number, channels.Length - 1);
                return;
            }

            if(!value)
            {
                return;
            }

            this.Log(LogLevel.Noisy, "DMA peripheral request on channel {0}", number);
            if(!channel.TryHandleRequest())
            {
                this.Log(LogLevel.Debug, "DMA peripheral request on channel {0} ignored", number);
            }
        }

        // Hardware request line `requestNumber` (RM0481 GPDMA request number, i.e. the
        // value software writes to CxTR2.REQSEL) asks for one burst.
        // Returns true if a channel served it.
        public bool RequestTransfer(int requestNumber)
        {
            foreach(var channel in channels)
            {
                if(channel.RequestSelection == requestNumber && channel.TryHandleRequest())
                {
                    return true;
                }
            }
            this.Log(LogLevel.Noisy, "Hardware request {0} not served: no active channel waiting for it", requestNumber);
            return false;
        }

        // Marks request line `requestNumber` as driven by a modelled peripheral: channels
        // selecting it wait for RequestTransfer() calls instead of copying the whole
        // block at once when enabled.
        public void RegisterHardwareRequest(int requestNumber)
        {
            hardwareRequests.Add(requestNumber);
        }

        public void UnregisterHardwareRequest(int requestNumber)
        {
            hardwareRequests.Remove(requestNumber);
        }

        public string[,] GetChannelsInfo()
        {
            var table = new string[channels.Length + 1, 8];
            var header = new[] { "Channel", "Active", "Suspended", "REQSEL", "BNDT", "SAR", "DAR", "LLR" };
            for(var i = 0; i < header.Length; i++)
            {
                table[0, i] = header[i];
            }
            for(var c = 0; c < channels.Length; c++)
            {
                var info = channels[c].Describe();
                for(var i = 0; i < info.Length; i++)
                {
                    table[c + 1, i] = info[i];
                }
            }
            return table;
        }

        // When true (default), channels that no modelled peripheral paces (REQSEL not
        // registered, see above) report their status bits like upstream STM32WBA55_GPDMA:
        // CxCR.EN and CxSR.IDLEF read 0 and SUSP never sets SUSPF. Their data is still
        // copied at enable time, but drivers polling IDLEF (embassy) keep seeing the
        // transfer as running, exactly as before this model existed. Set to false to get
        // RM0481 status bits on every channel (the peripheral model then has to cope with
        // the driver moving on, e.g. SPI must raise EOT/TXC).
        public bool LegacyUnpacedStatus { get; set; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        public long Size => 0x1000;

        public int NumberOfChannels => channels.Length;

        private bool TryGetChannelBasedOnOffset(long offset, out Channel channel)
        {
            var shifted = offset - (long)Registers.Channel0LinkedListBaseAddress;
            if(shifted < 0)
            {
                channel = null;
                return false;
            }
            var channelNumber = shifted / ShiftBetweenChannels;
            channel = channels.ElementAtOrDefault((int)channelNumber);
            return channel != null;
        }

        private readonly IMachine machine;
        private readonly IBusController sysbus;
        private readonly DmaEngine engine;
        private readonly DoubleWordRegisterCollection registers;
        private readonly Channel[] channels;
        private readonly HashSet<int> hardwareRequests = new HashSet<int>();

        private const int ShiftBetweenChannels = 0x80;
        // Safety net for linked lists processed without hardware requests (e.g. a
        // circular list on a channel nobody paces): stop after this many items.
        private const int MaxLinkedItemsWithoutRequests = 64;
        // Consecutive zero-length items tolerated before giving up (an item linking to
        // itself with BNDT = 0 would otherwise loop forever).
        private const int MaxEmptyLinkedItems = 16;

        private class Channel
        {
            public Channel(STM32H5_GPDMA parent, IGPIO interrupt, int number)
            {
                this.parent = parent;
                this.interrupt = interrupt;
                channelNumber = number;

                var registersMap = new Dictionary<long, DoubleWordRegister>();
                var baseOffset = number * ShiftBetweenChannels;

                registersMap.Add((long)ChannelRegisters.ChannelLinkedListBaseAddress + baseOffset, new DoubleWordRegister(parent)
                    .WithReservedBits(0, 16)
                    .WithValueField(16, 16, out linkedListBaseAddress, name: "Linked list base address (LBA)"));

                registersMap.Add((long)ChannelRegisters.ChannelFlagClear + baseOffset, new DoubleWordRegister(parent)
                    .WithReservedBits(0, 8)
                    .WithFlag(8, FieldMode.Write, name: "Transfer complete flag clear (TCF)",
                            writeCallback: (_, val) => { if(val) { TransferComplete = false; } })
                    .WithFlag(9, FieldMode.Write, name: "Half transfer flag clear (HTF)",
                            writeCallback: (_, val) => { if(val) { HalfTransfer = false; } })
                    .WithFlag(10, FieldMode.Write, name: "Data transfer error flag clear (DTEF)",
                            writeCallback: (_, val) => { if(val) { DataTransferError = false; } })
                    .WithFlag(11, FieldMode.Write, name: "Update link transfer error flag clear (ULEF)",
                            writeCallback: (_, val) => { if(val) { UpdateLinkTransferError = false; } })
                    .WithFlag(12, FieldMode.Write, name: "User setting error flag clear (USEF)",
                            writeCallback: (_, val) => { if(val) { UserSettingError = false; } })
                    .WithFlag(13, FieldMode.Write, name: "Completed suspension flag clear (SUSPF)",
                            writeCallback: (_, val) => { if(val) { CompletedSuspension = false; } })
                    .WithFlag(14, FieldMode.Write, name: "Trigger overrun flag clear (TOF)",
                            writeCallback: (_, val) => { if(val) { TriggerOverrun = false; } })
                    .WithReservedBits(15, 17)
                    .WithWriteCallback((_, __) => Update())
                );

                registersMap.Add((long)ChannelRegisters.ChannelStatus + baseOffset, new DoubleWordRegister(parent)
                    .WithFlag(0, FieldMode.Read, name: "Idle (IDLEF)",
                        valueProviderCallback: _ => !LegacyStatus && (!active || suspended))
                    .WithReservedBits(1, 7)
                    .WithFlag(8, FieldMode.Read, name: "Transfer complete flag (TCF)",
                        valueProviderCallback: _ => TransferComplete)
                    .WithFlag(9, FieldMode.Read, name: "Half transfer flag (HTF)",
                        valueProviderCallback: _ => HalfTransfer)
                    .WithFlag(10, FieldMode.Read, name: "Data transfer error flag (DTEF)",
                        valueProviderCallback: _ => DataTransferError)
                    .WithFlag(11, FieldMode.Read, name: "Update link transfer error flag (ULEF)",
                        valueProviderCallback: _ => UpdateLinkTransferError)
                    .WithFlag(12, FieldMode.Read, name: "User setting error flag (USEF)",
                        valueProviderCallback: _ => UserSettingError)
                    .WithFlag(13, FieldMode.Read, name: "Completed suspension flag (SUSPF)",
                        valueProviderCallback: _ => CompletedSuspension)
                    .WithFlag(14, FieldMode.Read, name: "Trigger overrun flag (TOF)",
                        valueProviderCallback: _ => TriggerOverrun)
                    .WithReservedBits(15, 1)
                    .WithValueField(16, 8, FieldMode.Read, valueProviderCallback: _ => 0, name: "Monitored FIFO level (FIFOL)")
                    .WithReservedBits(24, 8));

                registersMap.Add((long)ChannelRegisters.ChannelControl + baseOffset, new DoubleWordRegister(parent)
                    .WithFlag(0, out channelEnable, name: "Enable (EN)",
                        valueProviderCallback: _ => !LegacyStatus && active)
                    .WithFlag(1, out channelReset, name: "RESET (RESET)",
                        valueProviderCallback: _ => false)
                    .WithFlag(2, out channelSuspend, name: "SUSPEND (SUSP)")
                    .WithReservedBits(3, 5)
                    .WithFlag(8, out transferCompleteInterruptEnable, name: "Transfer complete interrupt enable (TCIE)")
                    .WithFlag(9, out halfTransferInterruptEnable, name: "Half transfer interrupt enable (HTIE)")
                    .WithFlag(10, out dataTransferErrorInterruptEnable, name: "Data transfer error interrupt enable (DTEIE)")
                    .WithFlag(11, out updateLinkTransferErrorInterruptEnable, name: "Update link transfer error interrupt enable (ULEIE)")
                    .WithFlag(12, out userSettingErrorInterruptEnable, name: "User setting error interrupt enable (USEIE)")
                    .WithFlag(13, out completedSuspensionInterruptEnable, name: "Completed suspension interrupt enable (SUSPIE)")
                    .WithFlag(14, out triggerOverrunInterruptEnable, name: "Trigger overrun interrupt enable (TOIE)")
                    .WithReservedBits(15, 1)
                    .WithFlag(16, name: "Link step mode (LSM)")
                    .WithFlag(17, name: "Linked list allocated port (LAP)")
                    .WithReservedBits(18, 4)
                    .WithValueField(22, 2, name: "Priority level (PRIO)")
                    .WithReservedBits(24, 8)
                    .WithWriteCallback((_, __) => OnControlWrite()));

                registersMap.Add((long)ChannelRegisters.ChannelTransfer1 + baseOffset, new DoubleWordRegister(parent)
                    .WithEnumField(0, 2, out sourceDataWidth, name: "Binary logarithm source data width (SDW_LOG2)")
                    .WithReservedBits(2, 1)
                    .WithFlag(3, out sourceIncrementingBurst, name: "Source incrementing burst (SINC)")
                    .WithValueField(4, 6, name: "Source burst length (SBL_1)")
                    .WithReservedBits(10, 1)
                    .WithValueField(11, 2, name: "Padding alignment mode (PAM)")
                    .WithFlag(13, name: "Source byte exchange (SBX)")
                    .WithFlag(14, name: "Source allocated port (SAP)")
                    .WithFlag(15, name: "Security attribute source (SSEC)")
                    .WithEnumField(16, 2, out destinationDataWidth, name: "Binary logarithm destination data width (DDW_LOG2)")
                    .WithReservedBits(18, 1)
                    .WithFlag(19, out destinationIncrementingBurst, name: "Destination incrementing burst (DINC)")
                    .WithValueField(20, 6, name: "Destination burst length (DBL_1)")
                    .WithFlag(26, name: "Destination byte exchange (DBX)")
                    .WithFlag(27, name: "Destination half-word exchange (DHX)")
                    .WithReservedBits(28, 2)
                    .WithFlag(30, name: "Destination allocated port (DAP)")
                    .WithFlag(31, name: "Security attribute destination (DSEC)"));

                registersMap.Add((long)ChannelRegisters.ChannelTransfer2 + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 7, out hardwareRequestSelection, name: "Hardware request selection (REQSEL)")
                    .WithReservedBits(7, 2)
                    .WithFlag(9, out softwareRequest, name: "Software request (SWREQ)")
                    .WithFlag(10, name: "Destination hardware request (DREQ)")
                    .WithFlag(11, out blockHardwareRequest, name: "Block hardware request (BREQ)")
                    .WithReservedBits(12, 2)
                    .WithValueField(14, 2, name: "Trigger mode (TRIGM)")
                    .WithValueField(16, 6, name: "Trigger event input selection (TRIGSEL)")
                    .WithReservedBits(22, 2)
                    .WithValueField(24, 2, name: "Trigger event polarity (TRIGPOL)")
                    .WithReservedBits(26, 4)
                    .WithValueField(30, 2, out transferCompleteEventMode, name: "Transfer complete event mode (TCEM)"));

                registersMap.Add((long)ChannelRegisters.ChannelBlock1 + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 16, out blockNumberDataBytesFromSource, name: "Block number data bytes from source (BNDT)",
                        writeCallback: (_, val) => originalBlockNumberDataBytesFromSource = val)
                    .WithValueField(16, 16, name: "Block repeat / address update (2D channels only, not modelled)"));

                registersMap.Add((long)ChannelRegisters.ChannelSourceAddress + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 32, out sourceAddress, name: "Source address (SA)"));

                registersMap.Add((long)ChannelRegisters.ChannelDestinationAddress + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 32, out destinationAddress, name: "Destination address (DA)"));

                registersMap.Add((long)ChannelRegisters.ChannelTransfer3 + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 32, name: "Address offsets (TR3, 2D channels only, not modelled)"));

                registersMap.Add((long)ChannelRegisters.ChannelBlock2 + baseOffset, new DoubleWordRegister(parent)
                    .WithValueField(0, 32, name: "Block repeat offsets (BR2, 2D channels only, not modelled)"));

                registersMap.Add((long)ChannelRegisters.ChannelLinkedListAddress + baseOffset, new DoubleWordRegister(parent)
                    .WithReservedBits(0, 2)
                    .WithValueField(2, 14, out lowSignificantAddress, name: "Low-significant address (LA)")
                    .WithFlag(16, out updateLLRfromMemory, name: "Update CxLLR register from memory (ULL)")
                    .WithReservedBits(17, 8)
                    .WithFlag(25, out updateBR2fromMemory, name: "Update CxBR2 register from memory (UB2)")
                    .WithFlag(26, out updateTR3fromMemory, name: "Update CxTR3 register from memory (UT3)")
                    .WithFlag(27, out updateDARfromMemory, name: "Update CxDAR register from memory (UDA)")
                    .WithFlag(28, out updateSARfromMemory, name: "Update CxSAR register from memory (USA)")
                    .WithFlag(29, out updateBR1fromMemory, name: "Update CxBR1 register from memory (UB1)")
                    .WithFlag(30, out updateTR2fromMemory, name: "Update CxTR2 register from memory (UT2)")
                    .WithFlag(31, out updateTR1fromMemory, name: "Update CxTR1 register from memory (UT1)"));

                registers = new DoubleWordRegisterCollection(parent, registersMap);
                this.baseOffset = baseOffset;
            }

            public uint ReadDoubleWord(long offset)
            {
                return registers.Read(offset);
            }

            public void WriteDoubleWord(long offset, uint value)
            {
                registers.Write(offset, value);
            }

            public void Reset()
            {
                registers.Reset();
                active = false;
                suspended = false;
                TransferComplete = false;
                HalfTransfer = false;
                DataTransferError = false;
                UpdateLinkTransferError = false;
                UserSettingError = false;
                CompletedSuspension = false;
                TriggerOverrun = false;
                Update();
            }

            // One hardware request: move one burst (or the whole block with BREQ=1).
            public bool TryHandleRequest()
            {
                if(!active || suspended || !IsRequestDriven || blockNumberDataBytesFromSource.Value == 0)
                {
                    return false;
                }
                if(blockHardwareRequest.Value)
                {
                    CopyCurrentBlock();
                }
                else
                {
                    DoBeat();
                }
                if(active && !suspended && blockNumberDataBytesFromSource.Value == 0)
                {
                    // The link transfer loaded an empty item: let Run() skip/stop it.
                    Run();
                }
                Update();
                return true;
            }

            public string[] Describe()
            {
                return new[]
                {
                    channelNumber.ToString(),
                    active.ToString(),
                    suspended.ToString(),
                    hardwareRequestSelection.Value.ToString() + (IsRequestDriven ? " (requests)" : ""),
                    blockNumberDataBytesFromSource.Value.ToString(),
                    "0x" + sourceAddress.Value.ToString("X8"),
                    "0x" + destinationAddress.Value.ToString("X8"),
                    "0x" + registers.Read((long)ChannelRegisters.ChannelLinkedListAddress + baseOffset).ToString("X8"),
                };
            }

            public int RequestSelection => (int)hardwareRequestSelection.Value;

            public bool GlobalInterrupt => HalfTransfer || TransferComplete || DataTransferError || UpdateLinkTransferError || UserSettingError || CompletedSuspension || TriggerOverrun;

            public bool HalfTransfer { get; set; }

            public bool TransferComplete { get; set; }

            public bool DataTransferError { get; set; }

            public bool UpdateLinkTransferError { get; set; }

            public bool UserSettingError { get; set; }

            public bool CompletedSuspension { get; set; }

            public bool TriggerOverrun { get; set; }

            private bool LegacyStatus => parent.LegacyUnpacedStatus && !IsRequestDriven;

            private bool IsRequestDriven => !softwareRequest.Value && parent.hardwareRequests.Contains(RequestSelection);

            private bool HasLink =>
                updateTR1fromMemory.Value || updateTR2fromMemory.Value || updateBR1fromMemory.Value
                || updateSARfromMemory.Value || updateDARfromMemory.Value || updateLLRfromMemory.Value
                || updateTR3fromMemory.Value || updateBR2fromMemory.Value || lowSignificantAddress.Value != 0;

            private void OnControlWrite()
            {
                if(channelReset.Value)
                {
                    // RESET: back to the disabled state (EN = SUSP = 0), whatever else was written.
                    channelReset.Value = false;
                    channelSuspend.Value = false;
                    channelEnable.Value = false;
                    active = false;
                    suspended = false;
                    parent.Log(LogLevel.Noisy, "Channel {0} reset", channelNumber);
                    Update();
                    return;
                }

                var wasSuspended = suspended;
                if(channelSuspend.Value && !suspended)
                {
                    suspended = true;
                    if(active && !LegacyStatus)
                    {
                        CompletedSuspension = true;
                    }
                }
                else if(!channelSuspend.Value && suspended)
                {
                    suspended = false;
                }

                if(channelEnable.Value && !active)
                {
                    active = true;
                    linksWithoutRequests = 0;
                    emptyItemsInARow = 0;
                    parent.Log(LogLevel.Debug, "Channel {0} enabled: REQSEL={1}, BNDT={2}, SAR=0x{3:X}, DAR=0x{4:X}, linked list={5}, waits for requests={6}",
                        channelNumber, RequestSelection, blockNumberDataBytesFromSource.Value, sourceAddress.Value, destinationAddress.Value, HasLink, IsRequestDriven);
                    if(!suspended)
                    {
                        Run();
                    }
                }
                else if(active && wasSuspended && !suspended)
                {
                    linksWithoutRequests = 0;
                    emptyItemsInARow = 0;
                    Run();
                }
                // EN cannot be cleared by software; it reads back the channel state.
                channelEnable.Value = active;
                Update();
            }

            // Advances the channel as far as it can go without hardware requests.
            private void Run()
            {
                while(active && !suspended)
                {
                    if(blockNumberDataBytesFromSource.Value == 0)
                    {
                        // Channel enabled with an empty block (embassy's "empty LLI0"):
                        // go straight to the link transfer, no TC/HT for this block.
                        if(!HasLink)
                        {
                            parent.Log(LogLevel.Warning, "Channel {0} enabled with BNDT = 0 and no linked list: user setting error", channelNumber);
                            UserSettingError = true;
                            Finish();
                            return;
                        }
                        if(++emptyItemsInARow > MaxEmptyLinkedItems)
                        {
                            parent.Log(LogLevel.Error, "Channel {0}: linked list only loads empty (BNDT = 0) items, stopping with a link transfer error", channelNumber);
                            UpdateLinkTransferError = true;
                            Finish();
                            return;
                        }
                        if(!LoadNextItem())
                        {
                            return;
                        }
                        continue;
                    }

                    emptyItemsInARow = 0;
                    if(IsRequestDriven)
                    {
                        return;
                    }

                    // No modelled peripheral paces this channel: copy the whole block now
                    // (upstream behaviour).
                    if(++linksWithoutRequests > MaxLinkedItemsWithoutRequests)
                    {
                        parent.Log(LogLevel.Warning, "Channel {0}: linked list keeps running without hardware requests, stopping it here", channelNumber);
                        return;
                    }
                    CopyCurrentBlock();
                }
            }

            // Copies what is left of the current block, stopping at its end even if a
            // link transfer loaded the next item (that one is paced by Run()).
            private void CopyCurrentBlock()
            {
                var startBlock = blocksCompleted;
                while(active && !suspended && blockNumberDataBytesFromSource.Value > 0 && blocksCompleted == startBlock)
                {
                    DoBeat();
                }
            }

            private void DoBeat()
            {
                var width = Math.Max(WidthInBytes(sourceDataWidth.Value), WidthInBytes(destinationDataWidth.Value));
                var remaining = (uint)blockNumberDataBytesFromSource.Value;
                var toCopy = Math.Min(width, remaining);

                var request = new Request(
                    sourceAddress.Value,
                    destinationAddress.Value,
                    (int)toCopy,
                    SizeToType(sourceDataWidth.Value),
                    SizeToType(destinationDataWidth.Value),
                    sourceIncrementingBurst.Value,
                    destinationIncrementingBurst.Value
                );
                var response = parent.engine.IssueCopy(request);
                sourceAddress.Value = response.ReadAddress.Value;
                destinationAddress.Value = response.WriteAddress.Value;

                var half = originalBlockNumberDataBytesFromSource / 2;
                var before = blockNumberDataBytesFromSource.Value;
                blockNumberDataBytesFromSource.Value -= toCopy;
                var after = blockNumberDataBytesFromSource.Value;

                if(before > half && after <= half && after > 0 && EventsForThisItem)
                {
                    HalfTransfer = true;
                }

                if(after == 0)
                {
                    BlockCompleted();
                }
                Update();
            }

            private void BlockCompleted()
            {
                blocksCompleted++;
                var tcem = transferCompleteEventMode.Value;
                if(!HasLink)
                {
                    // Last item of the list (or a plain block transfer): channel done.
                    TransferComplete = true;
                    Finish();
                    return;
                }

                if(tcem == TcemEachBlock)
                {
                    TransferComplete = true;
                }
                if(!LoadNextItem())
                {
                    return;
                }
                if(tcem == TcemEachLinkedListItem)
                {
                    TransferComplete = true;
                }
            }

            // HT/TC events of the current item are generated unless TCEM says "last LLI only"
            // and there is another item after this one.
            private bool EventsForThisItem => transferCompleteEventMode.Value < TcemLastLinkedListItem || !HasLink;

            // Link transfer: fetch the next linked-list item into the register file.
            private bool LoadNextItem()
            {
                var address = ((ulong)linkedListBaseAddress.Value << 16) | ((ulong)lowSignificantAddress.Value << 2);
                var flags = new[]
                {
                    updateTR1fromMemory.Value, updateTR2fromMemory.Value, updateBR1fromMemory.Value,
                    updateSARfromMemory.Value, updateDARfromMemory.Value, updateTR3fromMemory.Value,
                    updateBR2fromMemory.Value, updateLLRfromMemory.Value
                };
                var targets = new[]
                {
                    ChannelRegisters.ChannelTransfer1, ChannelRegisters.ChannelTransfer2, ChannelRegisters.ChannelBlock1,
                    ChannelRegisters.ChannelSourceAddress, ChannelRegisters.ChannelDestinationAddress, ChannelRegisters.ChannelTransfer3,
                    ChannelRegisters.ChannelBlock2, ChannelRegisters.ChannelLinkedListAddress
                };

                var values = new List<Tuple<ChannelRegisters, uint>>();
                for(var i = 0; i < flags.Length; i++)
                {
                    if(!flags[i])
                    {
                        continue;
                    }
                    uint value;
                    try
                    {
                        value = parent.sysbus.ReadDoubleWord(address, context: parent);
                    }
                    catch(Exception e)
                    {
                        parent.Log(LogLevel.Error, "Channel {0}: link transfer from 0x{1:X} failed: {2}", channelNumber, address, e.Message);
                        UpdateLinkTransferError = true;
                        Finish();
                        return false;
                    }
                    values.Add(Tuple.Create(targets[i], value));
                    address += 4;
                }

                if(!flags[flags.Length - 1])
                {
                    // ULL = 0: the item just loaded is the last one.
                    values.Add(Tuple.Create(ChannelRegisters.ChannelLinkedListAddress, 0u));
                }

                foreach(var entry in values)
                {
                    registers.Write((long)entry.Item1 + baseOffset, entry.Item2);
                }
                parent.Log(LogLevel.Noisy, "Channel {0}: loaded LLI, BNDT={1}, SAR=0x{2:X}, DAR=0x{3:X}, LLR=0x{4:X}", channelNumber,
                    blockNumberDataBytesFromSource.Value, sourceAddress.Value, destinationAddress.Value,
                    registers.Read((long)ChannelRegisters.ChannelLinkedListAddress + baseOffset));
                return true;
            }

            private void Finish()
            {
                active = false;
                suspended = false;
                channelEnable.Value = false;
                channelSuspend.Value = false;
            }

            private void Update()
            {
                var result = (TransferComplete && transferCompleteInterruptEnable.Value)
                        || (HalfTransfer && halfTransferInterruptEnable.Value)
                        || (DataTransferError && dataTransferErrorInterruptEnable.Value)
                        || (UpdateLinkTransferError && updateLinkTransferErrorInterruptEnable.Value)
                        || (UserSettingError && userSettingErrorInterruptEnable.Value)
                        || (CompletedSuspension && completedSuspensionInterruptEnable.Value)
                        || (TriggerOverrun && triggerOverrunInterruptEnable.Value);
                interrupt.Set(result);
            }

            private static uint WidthInBytes(TransferSize size)
            {
                switch(size)
                {
                case TransferSize.Bits32:
                    return 4;
                case TransferSize.Bits16:
                    return 2;
                default:
                    return 1;
                }
            }

            private static TransferType SizeToType(TransferSize size)
            {
                switch(size)
                {
                case TransferSize.Bits32:
                    return TransferType.DoubleWord;
                case TransferSize.Bits16:
                    return TransferType.Word;
                case TransferSize.Bits8:
                default:
                    return TransferType.Byte;
                }
            }

            private bool active;
            private bool suspended;
            private int linksWithoutRequests;
            private int emptyItemsInARow;
            private ulong blocksCompleted;
            private ulong originalBlockNumberDataBytesFromSource;

            private readonly long baseOffset;

            private readonly IFlagRegisterField channelEnable;
            private readonly IFlagRegisterField channelReset;
            private readonly IFlagRegisterField channelSuspend;
            private readonly IFlagRegisterField transferCompleteInterruptEnable;
            private readonly IFlagRegisterField halfTransferInterruptEnable;
            private readonly IFlagRegisterField dataTransferErrorInterruptEnable;
            private readonly IFlagRegisterField updateLinkTransferErrorInterruptEnable;
            private readonly IFlagRegisterField userSettingErrorInterruptEnable;
            private readonly IFlagRegisterField completedSuspensionInterruptEnable;
            private readonly IFlagRegisterField triggerOverrunInterruptEnable;

            private readonly IValueRegisterField linkedListBaseAddress;

            private readonly IFlagRegisterField sourceIncrementingBurst;
            private readonly IFlagRegisterField destinationIncrementingBurst;
            private readonly IEnumRegisterField<TransferSize> sourceDataWidth;
            private readonly IEnumRegisterField<TransferSize> destinationDataWidth;
            private readonly IValueRegisterField hardwareRequestSelection;
            private readonly IFlagRegisterField softwareRequest;
            private readonly IFlagRegisterField blockHardwareRequest;
            private readonly IValueRegisterField transferCompleteEventMode;

            private readonly IValueRegisterField blockNumberDataBytesFromSource;
            private readonly IValueRegisterField sourceAddress;
            private readonly IValueRegisterField destinationAddress;

            private readonly IValueRegisterField lowSignificantAddress;
            private readonly IFlagRegisterField updateLLRfromMemory;
            private readonly IFlagRegisterField updateBR2fromMemory;
            private readonly IFlagRegisterField updateTR3fromMemory;
            private readonly IFlagRegisterField updateDARfromMemory;
            private readonly IFlagRegisterField updateSARfromMemory;
            private readonly IFlagRegisterField updateBR1fromMemory;
            private readonly IFlagRegisterField updateTR2fromMemory;
            private readonly IFlagRegisterField updateTR1fromMemory;

            private readonly DoubleWordRegisterCollection registers;
            private readonly STM32H5_GPDMA parent;
            private readonly int channelNumber;
            private readonly IGPIO interrupt;

            private const ulong TcemEachBlock = 0;
            private const ulong TcemEachLinkedListItem = 1;
            private const ulong TcemLastLinkedListItem = 2;

            private enum TransferSize
            {
                Bits8 = 0, // byte
                Bits16 = 1, // half-word (2 bytes)
                Bits32 = 2, // word (4 bytes)
                UserSettingError = 3
            }

            private enum ChannelRegisters
            {
                ChannelLinkedListBaseAddress = 0x50,
                ChannelFlagClear = 0x5C,
                ChannelStatus = 0x60,
                ChannelControl = 0x64,
                ChannelTransfer1 = 0x90,
                ChannelTransfer2 = 0x94,
                ChannelBlock1 = 0x98,
                ChannelSourceAddress = 0x9C,
                ChannelDestinationAddress = 0xA0,
                ChannelTransfer3 = 0xA4,
                ChannelBlock2 = 0xA8,
                ChannelLinkedListAddress = 0xCC,
            }
        }

        private enum Registers : long
        {
            SecureConfiguration = 0x00, //SECCFGR
            PrivilegedConfiguration = 0x04, //PRIVCFGR
            ConfigurationLock = 0x08, //RCFGLOCKR
            NonsecureMaskedInteruptStatus = 0x0C, //MISR
            SecureMaskedInteruptStatus = 0x10, //SMISR

            Channel0LinkedListBaseAddress = 0x50, //CxLBAR
        }
    }
}
