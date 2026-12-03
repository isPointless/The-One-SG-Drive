# JMC probe: developer notes

User guide (setup, running, fetching the results): [jmc-guide/3-probe.md](jmc-guide/3-probe.md).
Firmware: `test_fw/jmc_probe/main.cpp`, env `tool-jmc-probe-v1`.

## What it does, in short

1. **Reads every address** (about 6600) one at a time. For each one the drive can:
   - answer with a value,
   - refuse ("exception"),
   - say nothing at all ("silent"), or
   - answer too late, or with a damaged message.
2. **Writes the same values back.** Every setting that answered gets written with the value it
   just gave, so nothing changes. This shows which settings accept a write. It never touches the
   control word or the save/restore commands.
3. Saves everything on the board as it goes. One command afterwards turns that into two files
   you send us: the full log and a results table.

A full run takes **up to about 30 minutes**. There is also a **quick probe** of about 50 important
settings that takes about a minute.

## Commands

Type the letter in the serial monitor:

| Key | What it does |
| --- | --- |
| `s` | Full probe: read scan, then write-back test (same as the START button) |
| `q` | Quick probe: about 50 key settings, with 8N1 and 8N2 |
| `r` | Read scan only |
| `a` | Everything scan: every address, then function 04 (~70 minutes, reads only) |
| `w` | Write-back test only (uses the saved read results) |
| `c` | Print the results table (CSV) again |
| `d` | Print the saved log again: everything earlier runs printed, also after a power cycle |
| `e` | Erase the saved log and results (type it twice) |
| `v` | Verbose: also list every silent address |
| `f` / `b` / `t` | Next framing (8N1, 8N2, 8E1, 8O1) / baud rate / reply timeout |
| `x` | Stop a running probe (or press START) |
| `h` | Help |

## Reading the log (for developers)

One line per address:

```
READ  0x2510  9488 P05-10         1r  = 2000 (0x07D0)  [12 ms]
READ  0x2113  8467 P01-13         1r  EXC 02 illegal address
W06   0x2510  9488 P05-10         1r  accepted  [14 ms]
W10   0x2510  9488 P05-10         1r  silent
LATE  0x2288: 7 bytes arrived after the 250 ms timeout
```

- Columns: type, address in hex, address in decimal, the parameter it probably is, number of
  registers, result.
- Names: `0x2GII` is shown as `P0G-II` (hex scheme). `0`..`999` is the decimal scheme
  (`P05-10 dec` = 510). `2100`..`2199` are the `dNN` monitor values.
- Silent addresses are only counted in the summary line every 256 addresses. Use `v` to list
  them.
- `[12 ms]` is how long the drive took to start answering. `LATE` means the drive did answer,
  just after the timeout: raise it with `t`.

Everything scan (`a`):

- Reads 0x0000..0xFFFF with function 03, a 50 ms reply timeout and a 4 ms gap (never below
  3.5 characters). Silent CiA objects in 0x10xx and 0x60xx also get a 2-register read.
- `RLATE` lines: addresses that answered after 50 ms, read again with a 500 ms timeout.
- `F04` lines: function 04 (read input registers) on every address that answered 03, compared with
  the 03 value (`DIFFERS`), and on the key registers plus P00-24 that 03 didn't answer
  (`<< ONLY ON 04`). The CSV gets `read04`, `read04_value` and `read04_exc` columns.
- `bin?` in a name: the address read as `0x0GII` binary (P05-10 = 0x050A), one of the candidate
  schemes.
- Results saved by an older probe version can't be used by `w` after updating: run a scan again.
