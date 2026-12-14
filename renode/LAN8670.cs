//
// Microchip LAN8670 10BASE-T1S Ethernet PHY model for Renode.
//
// Written for the NER h5-projects-rs simulation (cerberus-3 and other H5 boards).
// Licensed under the MIT License, like the Renode models it plugs into.
//
// Loaded at runtime with `include @LAN8670.cs` and attached to a MAC's MDIO bus:
//     phy: Network.LAN8670 @ ethernet 0
//
// Models what embassy-stm32's GenericPhy and the nereth crate use:
//   - Clause 22 registers: BCR (reset self-clears), BSR (link status follows
//     `LinkUp`), PHYID1/2, and storage for the rest of 0x00-0x1F.
//   - Clause 45 MMD indirect access through MMDCTRL (0x0D) / MMDAD (0x0E),
//     including post-increment modes; every MMD register is stored.
//   - PLCA (MMD 31): PLCA_IDVER (0xCA00), PLCA_CTRL0 (0xCA01, EN bit 15 and
//     RST bit 14), PLCA_CTRL1 (0xCA02, node count 15:8 / node ID 7:0),
//     PLCA_STS (0xCA03, PST bit 15 = PLCA active when enabled and link up),
//     PLCA_TOTMR (0xCA04) and PLCA_BURST (0xCA05) with datasheet defaults.
//
// Not modelled: the actual 10BASE-T1S physical layer, PLCA timing/collisions,
// interrupts, cable diagnostics, sleep/wake, and the vendor configuration
// writes that real silicon needs after reset (they are simply stored).
//
using System.Collections.Generic;

using Antmicro.Renode.Logging;

namespace Antmicro.Renode.Peripherals.Network
{
    public class LAN8670 : IPhysicalLayer<ushort>
    {
        public LAN8670()
        {
            Reset();
        }

        public void Reset()
        {
            clause22.Clear();
            mmd.Clear();
            mmdControl = 0;
            mmdAddress.Clear();

            clause22[(ushort)Register.BasicControl] = 0x0000;   // 10 Mb/s, half duplex, no autonegotiation
            clause22[(ushort)Register.PhyId1] = PhyId1;
            clause22[(ushort)Register.PhyId2] = PhyId2;

            SetMmd(VendorSpecific2Mmd, PlcaIdVer, 0x0A13);     // PLCA register map version 1.3
            SetMmd(VendorSpecific2Mmd, PlcaControl0, 0x0000);
            SetMmd(VendorSpecific2Mmd, PlcaControl1, 0x0800);  // node count 8, node ID 0
            SetMmd(VendorSpecific2Mmd, PlcaTransmitOpportunityTimer, 0x0020);
            SetMmd(VendorSpecific2Mmd, PlcaBurst, 0x0080);
        }

        public ushort Read(ushort addr)
        {
            ushort value;
            switch((Register)addr)
            {
            case Register.BasicStatus:
                value = BasicStatusValue;
                break;
            case Register.MmdControl:
                value = mmdControl;
                break;
            case Register.MmdAddressData:
                value = AccessMmdData(isWrite: false, 0);
                break;
            default:
                value = clause22.TryGetValue(addr, out var stored) ? stored : (ushort)0;
                break;
            }
            this.Log(LogLevel.Noisy, "MDIO read reg 0x{0:X2} -> 0x{1:X4}", addr, value);
            return value;
        }

        public void Write(ushort addr, ushort val)
        {
            this.Log(LogLevel.Noisy, "MDIO write reg 0x{0:X2} <- 0x{1:X4}", addr, val);
            switch((Register)addr)
            {
            case Register.BasicControl:
                if((val & BasicControlReset) != 0)
                {
                    this.Log(LogLevel.Debug, "PHY software reset");
                    var keepLink = LinkUp;
                    Reset();
                    LinkUp = keepLink;
                    val &= unchecked((ushort)~BasicControlReset);
                }
                clause22[addr] = val;
                break;
            case Register.BasicStatus:
            case Register.PhyId1:
            case Register.PhyId2:
                this.Log(LogLevel.Warning, "Write to read-only register 0x{0:X2} ignored (value 0x{1:X4})", addr, val);
                break;
            case Register.MmdControl:
                mmdControl = val;
                break;
            case Register.MmdAddressData:
                AccessMmdData(isWrite: true, val);
                break;
            default:
                clause22[addr] = val;
                break;
            }
        }

        public string GetMmdRegister(int device, int address)
        {
            return string.Format("MMD {0} reg 0x{1:X4} = 0x{2:X4}", device, address, GetMmd((ushort)device, (ushort)address));
        }

        public bool LinkUp { get; set; } = true;

        public bool PlcaEnabled => (GetMmd(VendorSpecific2Mmd, PlcaControl0) & PlcaEnableBit) != 0;

        public int PlcaNodeId => GetMmd(VendorSpecific2Mmd, PlcaControl1) & 0xFF;

        public int PlcaNodeCount => (GetMmd(VendorSpecific2Mmd, PlcaControl1) >> 8) & 0xFF;

        public bool PlcaActive => PlcaEnabled && LinkUp;

        private ushort BasicStatusValue
        {
            get
            {
                ushort value = BasicStatus10BaseTHalfDuplex | BasicStatusExtendedCapability;
                if(LinkUp)
                {
                    value |= BasicStatusLinkStatus;
                }
                return value;
            }
        }

        private ushort AccessMmdData(bool isWrite, ushort value)
        {
            var device = (ushort)(mmdControl & 0x1F);
            var function = (mmdControl >> 14) & 0x3;

            if(function == MmdFunctionAddress)
            {
                if(isWrite)
                {
                    mmdAddress[device] = value;
                    return value;
                }
                return mmdAddress.TryGetValue(device, out var address) ? address : (ushort)0;
            }

            var registerAddress = mmdAddress.TryGetValue(device, out var current) ? current : (ushort)0;
            ushort result;
            if(isWrite)
            {
                WriteMmd(device, registerAddress, value);
                result = value;
            }
            else
            {
                result = GetMmd(device, registerAddress);
                if(device == VendorSpecific2Mmd && registerAddress == PlcaStatus)
                {
                    result = (ushort)(PlcaActive ? PlcaStatusActiveBit : 0);
                }
            }

            var postIncrement = function == MmdFunctionDataPostIncrementReadWrite
                || (function == MmdFunctionDataPostIncrementWrite && isWrite);
            if(postIncrement)
            {
                mmdAddress[device] = (ushort)(registerAddress + 1);
            }
            return result;
        }

        private void WriteMmd(ushort device, ushort address, ushort value)
        {
            if(device == VendorSpecific2Mmd)
            {
                switch(address)
                {
                case PlcaIdVer:
                case PlcaStatus:
                    this.Log(LogLevel.Warning, "Write to read-only PLCA register 0x{0:X4} ignored", address);
                    return;
                case PlcaControl0:
                    if((value & PlcaResetBit) != 0)
                    {
                        this.Log(LogLevel.Debug, "PLCA reset");
                        value &= unchecked((ushort)~PlcaResetBit);
                    }
                    var wasEnabled = PlcaEnabled;
                    SetMmd(device, address, value);
                    if(PlcaEnabled != wasEnabled)
                    {
                        this.Log(LogLevel.Info, "PLCA {0} (node ID {1}, node count {2})",
                            PlcaEnabled ? "enabled" : "disabled", PlcaNodeId, PlcaNodeCount);
                    }
                    return;
                case PlcaControl1:
                    SetMmd(device, address, value);
                    this.Log(LogLevel.Info, "PLCA node ID {0}, node count {1}", PlcaNodeId, PlcaNodeCount);
                    return;
                }
            }
            SetMmd(device, address, value);
        }

        private ushort GetMmd(ushort device, ushort address)
        {
            return mmd.TryGetValue(Key(device, address), out var value) ? value : (ushort)0;
        }

        private void SetMmd(ushort device, ushort address, ushort value)
        {
            mmd[Key(device, address)] = value;
        }

        private static uint Key(ushort device, ushort address)
        {
            return ((uint)device << 16) | address;
        }

        private ushort mmdControl;
        private readonly Dictionary<ushort, ushort> clause22 = new Dictionary<ushort, ushort>();
        private readonly Dictionary<uint, ushort> mmd = new Dictionary<uint, ushort>();
        private readonly Dictionary<ushort, ushort> mmdAddress = new Dictionary<ushort, ushort>();

        // Microchip OUI; model 0x16 (LAN867x), revision 2. Real silicon revisions may differ.
        private const ushort PhyId1 = 0x0007;
        private const ushort PhyId2 = 0xC162;

        private const ushort BasicControlReset = 1 << 15;
        private const ushort BasicStatus10BaseTHalfDuplex = 1 << 11;
        private const ushort BasicStatusLinkStatus = 1 << 2;
        private const ushort BasicStatusExtendedCapability = 1 << 0;

        private const int MmdFunctionAddress = 0;
        private const int MmdFunctionDataPostIncrementReadWrite = 2;
        private const int MmdFunctionDataPostIncrementWrite = 3;

        private const ushort VendorSpecific2Mmd = 31;
        private const ushort PlcaIdVer = 0xCA00;
        private const ushort PlcaControl0 = 0xCA01;
        private const ushort PlcaControl1 = 0xCA02;
        private const ushort PlcaStatus = 0xCA03;
        private const ushort PlcaTransmitOpportunityTimer = 0xCA04;
        private const ushort PlcaBurst = 0xCA05;
        private const ushort PlcaEnableBit = 1 << 15;
        private const ushort PlcaResetBit = 1 << 14;
        private const ushort PlcaStatusActiveBit = 1 << 15;

        private enum Register : ushort
        {
            BasicControl = 0x00,
            BasicStatus = 0x01,
            PhyId1 = 0x02,
            PhyId2 = 0x03,
            MmdControl = 0x0D,
            MmdAddressData = 0x0E,
        }
    }
}
