# Minimal STM32H5 embedded-flash controller (FLASH @ 0x40022000) for Renode.
#
# Program writes go straight to the flash memory (Renode's MappedMemory accepts
# CPU writes), so this only has to:
#   - unlock NSCR when the key sequence is written to NSKEYR
#   - never report BSY / WBNE / DBNE
#   - perform sector (PER), bank (BER) and mass (MER) erases on STRT, filling with 0xFF
#   - set EOP after an operation and clear NSSR flags via NSCCR
#   - store and read back everything else (ACR latency, option registers, ...)
#
# Bit positions are from RM0481 / stm32-metapac flash_v5_h5.

FLASH_BASE = 0x08000000
BANK_SIZE = 0x100000        # 1 MiB per bank on STM32H563ZI
SECTOR_SIZE = 0x2000        # 8 KiB sectors

ACR, NSKEYR, NSSR, NSCR, NSCCR = 0x00, 0x04, 0x20, 0x28, 0x30
KEY1, KEY2 = 0x45670123, 0xCDEF89AB

CR_LOCK, CR_PER, CR_BER, CR_STRT, CR_MER = 1 << 0, 1 << 2, 1 << 3, 1 << 5, 1 << 15
CR_BKSEL = 1 << 31
SR_EOP = 1 << 16


def erase(start, size):
    from System import Array, Byte
    block = Array.CreateInstance(Byte, size)
    for i in range(size):
        block[i] = 0xFF
    self.GetMachine().SystemBus.WriteBytes(block, start)


if request.IsInit:
    regs = {ACR: 0x00000013, NSCR: CR_LOCK}
    nssr = 0
    key_stage = 0
elif request.IsRead:
    off = request.Offset
    if off == NSSR:
        request.Value = nssr
    else:
        request.Value = regs.get(off, 0)
elif request.IsWrite:
    off = request.Offset
    val = request.Value
    if off == NSKEYR:
        if key_stage == 0 and val == KEY1:
            key_stage = 1
        elif key_stage == 1 and val == KEY2:
            regs[NSCR] = regs.get(NSCR, 0) & ~CR_LOCK
            key_stage = 0
        else:
            key_stage = 0
    elif off == NSCCR:
        nssr &= ~(val & 0x00FF0000)
    elif off == NSCR:
        if regs.get(NSCR, CR_LOCK) & CR_LOCK and not (val & CR_LOCK):
            pass  # writes to a locked CR are ignored, except re-locking
        else:
            if val & CR_STRT:
                bank = 1 if val & CR_BKSEL else 0
                if val & CR_MER:
                    erase(FLASH_BASE, 2 * BANK_SIZE)
                elif val & CR_BER:
                    erase(FLASH_BASE + bank * BANK_SIZE, BANK_SIZE)
                elif val & CR_PER:
                    sector = (val >> 6) & 0x7F
                    erase(FLASH_BASE + bank * BANK_SIZE + sector * SECTOR_SIZE, SECTOR_SIZE)
                nssr |= SR_EOP
                val &= ~CR_STRT
            elif val & 0x2 and not (regs.get(NSCR, 0) & 0x2):
                pass  # entering program mode; data is written directly to flash memory
            if (regs.get(NSCR, 0) & 0x2) and not (val & 0x2):
                nssr |= SR_EOP  # leaving program mode completes the operation
            regs[NSCR] = val
    else:
        regs[off] = val
