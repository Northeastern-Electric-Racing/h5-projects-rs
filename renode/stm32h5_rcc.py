# Minimal STM32H5 RCC model for Renode: stores written values and reports
# oscillators/PLLs as ready as soon as they are switched on.
#   CR    (0x00): HSI/CSI/HSI48/HSE RDY = ON << 1, PLLxRDY = PLLxON << 1, HSIDIVF set
#   CFGR1 (0x1C): SWS (bits 5:3) mirrors SW (bits 2:0)
#   BDCR  (0xF0): LSERDY = LSEON << 1, LSIRDY = LSION << 1
if request.IsInit:
    regs = {0x00: 0x0000002B}
else:
    off = request.Offset
    if request.IsWrite:
        regs[off] = request.Value
    else:
        v = regs.get(off, 0)
        if off == 0x00:
            on_bits = (1 << 0) | (1 << 8) | (1 << 12) | (1 << 16) | (1 << 24) | (1 << 26) | (1 << 28)
            v = (v & ~(on_bits << 1)) | ((v & on_bits) << 1) | (1 << 5)
        elif off == 0x1C:
            v = (v & ~(0x7 << 3)) | ((v & 0x7) << 3)
        elif off == 0xF0:
            on_bits = (1 << 0) | (1 << 26)
            v = (v & ~(on_bits << 1)) | ((v & on_bits) << 1)
        request.Value = v & 0xFFFFFFFF
