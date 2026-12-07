# DRV8462 Motor Current Cheat Sheet (DDV + DDW)

Current settings for the X-ray gantry's DRV8462 drivers, using the **internal 3.3 V reference** (`VREF_INT_EN = 1` in CTRL13).

---

## The formula

| Package | KV (transimpedance gain) | Full scale (100%) | Max RMS (datasheet) |
|---|---|---|---|
| **DDV** | 0.33 V/A | **10 A** | 7 A |
| **DDW** | 0.66 V/A | **5 A** | 3.5 A |

```
Peak current = Full scale × (TRQ_DAC + 1) ÷ 256
RMS current  ≈ Peak ÷ 1.414
```

- `TRQ_DAC` lives in **CTRL11** (register `0x0E`)
- The same hex value gives **half the current on a DDW** compared to a DDV

**How to tell them apart:** look at the top of the chip. **Plain black = DDW**, **metal pad on top = DDV**.

---

## DDV values (full scale 10 A)

| `TRQ_DAC` | % | Peak | RMS | Good for |
|---|---|---|---|---|
| `0x10` | 6.6% | 0.66 A | 0.47 A | "does it twitch?" test |
| `0x20` | 12.9% | 1.29 A | 0.91 A | first bring-up |
| `0x30` | 19.1% | 1.91 A | 1.35 A | light testing |
| `0x40` | 25.4% | 2.54 A | 1.80 A | gentle, but real torque |
| `0x48` | 28.5% | 2.85 A | 2.02 A | 2.8 A motor: peak = rated (cool) |
| `0x50` | 31.6% | 3.16 A | 2.24 A | |
| `0x60` | 37.9% | 3.79 A | 2.68 A | |
| `0x64` | 39.5% | 3.95 A | 2.79 A | **2.8 A motor: full rated (its max)** |
| `0x70` | 44.1% | 4.41 A | 3.12 A | |
| `0x80` | 50.4% | 5.04 A | 3.56 A | 5 A motor: peak = rated (cool, ~70% torque) |
| `0x90` | 56.6% | 5.66 A | 4.00 A | |
| `0xA0` | 62.9% | 6.29 A | 4.45 A | |
| `0xB4` | 70.7% | 7.07 A | 5.00 A | **5 A motor: full rated (its max)** |
| `0xC0` | 75.4% | 7.54 A | 5.33 A | ⚠️ over the 5 A motor's rating |
| `0xC9` | 78.9% | 7.89 A | 5.58 A | ⚠️ over (this was the old DDW value!) |
| `0xFF` | 100% | 10.0 A | 7.07 A | ❌ driver max, way over both motors |

### DDV safe ranges

| Motor | Start testing at | Don't go above |
|---|---|---|
| 23HS39-5004S (5.0 A) | `0x20` – `0x40` | **`0xB4`** |
| 2.8 A motor | `0x20` – `0x30` | **`0x64`** |

---

## DDW values (full scale 5 A)

| `TRQ_DAC` | % | Peak | RMS | Good for |
|---|---|---|---|---|
| `0x10` | 6.6% | 0.33 A | 0.23 A | "does it twitch?" test |
| `0x20` | 12.9% | 0.64 A | 0.46 A | very gentle |
| `0x30` | 19.1% | 0.96 A | 0.68 A | |
| `0x40` | 25.4% | 1.27 A | 0.90 A | first bring-up |
| `0x50` | 31.6% | 1.58 A | 1.12 A | |
| `0x60` | 37.9% | 1.89 A | 1.34 A | |
| `0x70` | 44.1% | 2.21 A | 1.56 A | |
| `0x80` | 50.4% | 2.52 A | 1.78 A | |
| `0x8F` | 56.3% | 2.81 A | 1.99 A | 2.8 A motor: peak = rated (cool) |
| `0xA0` | 62.9% | 3.14 A | 2.22 A | |
| `0xC0` | 75.4% | 3.77 A | 2.67 A | |
| `0xC9` | 78.9% | 3.95 A | 2.79 A | **2.8 A motor: full rated** |
| `0xE0` | 87.9% | 4.39 A | 3.11 A | safer max for long runs |
| `0xFF` | 100% | 5.00 A | 3.54 A | **DDW max** (right at its 3.5 A RMS limit) |

### DDW safe ranges

| Motor | Start testing at | Don't go above | Notes |
|---|---|---|---|
| 2.8 A motor | `0x40` – `0x60` | **`0xC9`** | fits fine on a DDW |
| 23HS39-5004S (5.0 A) | `0x40` – `0x80` | **`0xFF`** | ⚠️ the DDW **can't** reach this motor's rating. `0xFF` = ~71% (3.54 A RMS) |

---

## Same hex, different chip

| `TRQ_DAC` | DDW | DDV |
|---|---|---|
| `0x40` | 1.27 A | 2.54 A |
| `0x80` | 2.52 A | 5.04 A |
| `0xC9` | 3.95 A | **7.89 A** ⚠️ |
| `0xFF` | 5.00 A | **10.0 A** ❌ |

**Always confirm the chip before copying values between boards.**

---

## Holding current (standstill power saving)

Uses the **same tables**, written to a different register. A good start is **about half the run current**.

| Register | Address | Field | Default | Suggested |
|---|---|---|---|---|
| CTRL10 | `0x0D` | `ISTSL` (hold current) | `0x80` | about half of `TRQ_DAC` |
| CTRL12 | `0x0F` | `EN_STSL` (bit 7, on/off switch) | `0x20` (off) | `0xA0` (on) |
| CTRL13 | `0x10` | `TSTSL_DLY` (bits 7–2, wait before dropping) | `0x10` (~64 ms) | leave it |

- Without `EN_STSL = 1`, `ISTSL` does nothing and the motor holds at full run current
- CTRL13 also holds `VREF_INT_EN` (bit 1). Keep it set if you ever touch `TSTSL_DLY`
- Z fights gravity, so give it more hold margin (~70% of run) than X/Y (~50%)

```c
drv_write_reg(axis, DRV_REG_CTRL10, 0x40);    // hold current
drv_write_reg(axis, DRV_REG_CTRL12, 0xA0);    // EN_STSL = 1: standstill saving ON
```

---

## Tuning tips

1. **Start low** and go up one row at a time
2. **Too low:** the motor stalls, skips steps, or buzzes without moving under load
3. **Too high:** the motor gets hot (touch-check after a few minutes) and pulls more from the supply
4. **Sweet spot:** the lowest value that moves reliably with the real load, plus a little margin
5. If the board starts **resetting** after raising the current, suspect the **power supply** first (current limit / brownout)
6. Above ~`0x80` on a DDV, the chip wants a **heatsink** on top
7. Different motors on different axes need different values. Eventually, give each axis its own `trq_dac` in its axis box

---

## Motor reference

| Motor | Rated current | Phase resistance | Heat at full rated current |
|---|---|---|---|
| 23HS39-5004S | 5.0 A / phase | 0.6 Ω | ~15 W per phase (~30 W total) |
| 2.8 A motor | 2.8 A / phase | — | — |

Rated current is treated as **RMS**. Setting **peak = rated** (the cooler option) gives ~70% of full torque. Setting **peak = rated × 1.414** gives full rated current.