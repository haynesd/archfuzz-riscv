# ArchFuzz Lab — Setup Guide

This is a from-zero, physical-bench-up build guide for the ArchFuzz differential
fuzzing rig: one FPGA controller, three RISC-V single-board computers (SBCs),
one digital oscilloscope, and a Windows host PC. Every command, pin number,
and file path below is taken directly from this repository's source
(`fpga/fpga_fuzz.ctrl.xdc`, `board/runner.c`, `board/provision_board.sh`,
`host/main.c`, `host/serial.h`) — nothing here is a generic placeholder unless
explicitly marked `TBD`.

Follow the parts in order. Each part ends with a verification step — do not
move on until it passes.

For a parts/cost tracking sheet, see [equipment_list.xlsx](equipment_list.xlsx).

---

## 0. Architecture at a glance

```text
HOST PC (rl_host.exe)
   │
   │ USB → COM port (115200 8N1) → FT232/onboard USB-UART bridge
   ▼
FPGA Controller (Digilent Nexys A7-100T, XC7A100T-1CSG324C)
   │
   ├── PMOD JB (uart0) → Board 0
   ├── PMOD JC (uart1) → Board 1
   ├── PMOD JD (uart2) → Board 2
   └── PMOD JA pin 9 (trig_out) → Oscilloscope CH4 (trigger)

Board 0 power rail → shunt → Oscilloscope CH1
Board 1 power rail → shunt → Oscilloscope CH2
Board 2 power rail → shunt → Oscilloscope CH3

Oscilloscope (Rigol DS1054Z) ── Ethernet/SCPI (port 5555) ── Host PC
```

Every `RUN` command the host sends is relayed by the FPGA to exactly one
board over its dedicated UART, and the FPGA fires `trig_out` at the moment it
dispatches — that pulse is what lets the host align all three boards' power
captures to the same instant, regardless of each board's own clock drift.

---

## 1. Bill of materials

| # | Item | Confirmed identity |
|---|---|---|
| 1 | FPGA controller board | Digilent Nexys A7-100T (Xilinx XC7A100T-1CSG324C) |
| 2 | Board 0 | Orange Pi RISC-V SBC |
| 3 | Board 1 | BeagleV-Ahead |
| 4 | Board 2 | Milk-V RISC-V SBC |
| 5 | Oscilloscope | Rigol DS1054Z (4-channel) |
| 6 | Host PC | Windows, with a free USB port and Ethernet/Wi-Fi on the lab LAN |
| 7 | Current-sense shunts × 3 | one per board, in-line on its power rail — exact part TBD, see equipment list |
| 8 | PMOD-compatible jumper wires | for JB/JC/JD (board UARTs) and JA (host UART + trigger) |
| 9 | BNC cables × 4 | 3 for CH1–CH3 (shunts → scope), 1 for CH4 (trigger → scope) |
| 10 | Ethernet cables | host, scope, and each board onto the same LAN/switch |
| 11 | USB cable (Micro-USB or USB-C per board model) | Nexys A7 ↔ host PC |
| 12 | Per-board power supply × 3 | routed through that board's shunt |

Fill in model numbers and costs in [equipment_list.xlsx](equipment_list.xlsx)
as you confirm them against the physical rig.

---

## 2. Wire the FPGA controller

All pin numbers below come straight from `fpga/fpga_fuzz.ctrl.xdc`. The
Nexys A7's PMOD headers are labeled JA/JB/JC/JD silkscreened on the board.

### 2.1 PMOD JA — host UART + trigger

| Signal | PMOD pin | FPGA pin | Connects to |
|---|---|---|---|
| `uart_host_tx` | JA1 | C17 | FT232/USB-UART bridge **RX** |
| `uart_host_rx` | JA2 | D18 | FT232/USB-UART bridge **TX** |
| `trig_out` | JA9 | F18 | Oscilloscope **CH4** (BNC, via a PMOD-to-BNC or jumper-to-probe-hook adapter) |

> On most Nexys A7 setups the "host UART" is carried over the board's own
> USB-UART bridge chip rather than a second external FT232 — if your board
> exposes `uart_host_tx`/`uart_host_rx` only on PMOD JA (as this constraint
> file assumes), wire an external USB-UART adapter (e.g. an FT232 breakout)
> to JA1/JA2 instead. Confirm which applies to your board revision before
> wiring.

### 2.2 PMOD JB — Board 0 UART

| Signal | PMOD pin | FPGA pin | Connects to |
|---|---|---|---|
| `uart0_tx` | JB1 | D14 | Board 0 UART **RX** pin |
| `uart0_rx` | JB2 | F16 | Board 0 UART **TX** pin |

### 2.3 PMOD JC — Board 1 UART

| Signal | PMOD pin | FPGA pin | Connects to |
|---|---|---|---|
| `uart1_tx` | JC1 | K1 | Board 1 UART **RX** pin |
| `uart1_rx` | JC2 | F6 | Board 1 UART **TX** pin |

### 2.4 PMOD JD — Board 2 UART

| Signal | PMOD pin | FPGA pin | Connects to |
|---|---|---|---|
| `uart2_tx` | JD1 | H4 | Board 2 UART **RX** pin |
| `uart2_rx` | JD2 | H1 | Board 2 UART **TX** pin |

Each board's UART RX/TX pair is whatever header exposes its serial console
(often a 3-pin header: GND/TX/RX, or a USB-serial debug port) — consult that
board's own documentation for which physical pins carry UART. **Do not cross
the ground reference between boards and the FPGA** — tie all grounds
(FPGA, 3 boards, scope) to a common reference, or power/trigger measurements
will be unreliable (see §3).

### 2.5 Debug LEDs (sanity-check only, no wiring needed)

The onboard LEDs LD0–LD3 are already mapped to FPGA pins H17/K15/J13/N14 by
the constraint file:

| LED | Meaning |
|---|---|
| LD0 | Host RX activity (lights when the FPGA receives a byte from the host) |
| LD1 | Host TX activity |
| LD2 | Board RX activity (any of the 3 board UARTs) |
| LD3 | Board TX activity |

These are useful later for confirming activity without a logic analyzer.

### 2.6 Program the FPGA

A pre-built bitstream already exists in this repo at
`fpga/fpga.runs/impl_1/fpga_fuzz_ctrl.bit`. You do **not** need to resynthesize
unless you've changed the Verilog.

1. Connect the Nexys A7's USB port to the host PC (this is also the JTAG
   programming link — same cable as the UART in most configurations).
2. Open Vivado → **Open Hardware Manager** → **Open target** → **Auto Connect**.
3. **Program device**, select `fpga_fuzz_ctrl.bit`, click **Program**.
4. If you *did* change `fpga/fpga_fuzz_ctrl.v`, `uart_rx.v`, or `uart_tx.v`:
   open `fpga/fpga.xpr` in Vivado, re-run **Generate Bitstream** (Synthesis →
   Implementation → Bitstream), then program the newly generated `.bit` as above.

**Verify:** power-cycle the Nexys A7. LEDs should be dark/idle (no board
traffic yet since nothing has been plugged in or hasn't booted) — if an LED is
stuck solidly on rather than idle, check for a wiring short on that signal
before proceeding.

---

## 3. Wire power measurement

1. Insert each board's current-sense shunt **in-line** on its power supply
   rail — the shunt measures current drawn by that board, so it must be in
   series between the supply and the board, not merely in parallel.
2. Connect each shunt's sense output to the oscilloscope by BNC, using this
   fixed channel assignment (matches `host/main.c`'s channel model exactly —
   getting this backwards will silently mislabel every finding by board):
   - **CH1 → Board 0**
   - **CH2 → Board 1**
   - **CH3 → Board 2**
3. Connect `trig_out` (PMOD JA9, §2.1) to **CH4**.
4. Tie the oscilloscope's ground reference to the same common ground used by
   the FPGA and all three boards (§2.4's warning applies here too — a floating
   or mismatched ground is the single most common cause of noisy/unusable
   power captures on this kind of rig).

**Verify:** with the FPGA powered and idle, CH4 on the scope should read a
flat, low (idle) voltage with no spontaneous pulses. CH1–CH3 should show each
board's quiescent/idle current draw once its board is powered on — a channel
reading exactly 0 V usually means a disconnected shunt or wrong channel.

---

## 4. Configure the oscilloscope network link

The host talks to the Rigol DS1054Z over a raw SCPI socket on **TCP port
5555** — this project assumes IP **`192.168.1.178`** (every example command
and the live campaign logs use this address; change it everywhere below if
your scope's address differs).

1. Connect the scope's LAN port to the same switch/LAN as the host PC and the
   three boards.
2. On the scope: **Utility → IO Config → LAN** (menu path may vary slightly
   by firmware revision). Set a **static IP** of `192.168.1.178` (or your
   chosen address), matching subnet mask/gateway to your LAN.
3. Enable the LAN/LXI service if it's not already on by default.

**Verify** from the host PC:

```
ping 192.168.1.178
```

and, once `rl_host.exe` is built (§6), a raw SCPI identity query via the
tool itself is the real test — see §7.2.

---

## 5. Assign network addresses and verify boards boot Linux

Each board must already be running a Linux userspace with a working `gcc`
(the provisioning script in §5.2 compiles `runner.c` on-device) and a serial
console wired per §2. Flashing each board's base OS image is outside this
repo's scope — follow that board vendor's own imaging instructions first.

1. Give each board a static IP (or a DHCP reservation) on the same LAN as the
   host and scope. This project's live rig uses three fixed addresses for
   SSH access during provisioning/maintenance — record whatever you assign
   in your own notes, not in this file (see the credentials note below).
2. Confirm each board boots to a login prompt and has outbound network
   (needed only for the provisioning step itself, e.g. `apt`/`gcc` if not
   already installed).

> **Credentials note:** `provision_board.sh` (next section) creates the
> `archfuzz` account with **no password and no SSH key** by default — you
> set one yourself during provisioning (`sudo passwd archfuzz`, or pass a
> public key as the script's second argument). Do not write real board
> passwords into this file, commit messages, or any file in this repo; keep
> them in your own password manager or a `.gitignore`'d local notes file.

### 5.1 Copy the provisioning files onto each board

From the host (or any machine with SCP/SSH access to the board):

```
scp board/provision_board.sh board/runner.c <board-ssh-user>@<board-ip>:/tmp/
ssh <board-ssh-user>@<board-ip>
```

### 5.2 Run the provisioning script

On the board, as a user with `sudo`:

```
cd /tmp
chmod +x provision_board.sh
sudo ./provision_board.sh /dev/ttyS1
```

Replace `/dev/ttyS1` with whichever serial device node corresponds to the
UART you wired to the FPGA in §2.2–2.4 for *this specific board* — confirm
with `dmesg | grep tty` or `ls /dev/tty*` before/after plugging in, since the
exact device node is board/kernel dependent (Board 0's deploy in this
project's own history, for example, logs `runner started on /dev/ttyS0` —
yours may differ).

To also install your SSH key for later passwordless access:

```
sudo ./provision_board.sh /dev/ttyS1 /path/to/your_id_ed25519.pub
```

What this does, in order (straight from `board/provision_board.sh`):

1. Creates the `archfuzz` system user (idempotent — safe to re-run).
2. Adds it to the `dialout` group (serial port access) and `sudo`.
3. Optionally installs your SSH public key.
4. Compiles `runner.c` → **`/home/archfuzz/runner`** (note: *not* whichever
   user you SSH'd in as — this is the one fixed deploy path the whole system
   assumes; if you ever hand-copy a rebuilt `runner` binary instead of
   re-running this script, it must land at this exact path).
5. Writes and enables a systemd unit, `runner.service`, with
   `ExecStart=/home/archfuzz/runner <your UART device>`, `Restart=always`,
   running as the `archfuzz` user.
6. Starts the service immediately and prints `systemctl status`.

### 5.3 Verify

```
sudo systemctl status runner.service --no-pager
```

Expect `active (running)` and a log line like
`[INFO] runner started on /dev/ttyXX`. If the service shows `failed`, check
`journalctl -u runner.service -n 30 --no-pager` — the most common cause is
the wrong UART device node in the `ExecStart` line (re-run the provisioning
script with the correct device, it updates the unit file in place).

Repeat §5.1–5.3 for all three boards, each with its own UART device node.

---

## 6. Build the host controller (Windows PC)

### 6.1 Install MinGW-w64

Install MSYS2 (https://www.msys2.org) and, from an MSYS2 shell:

```
pacman -S mingw-w64-x86_64-gcc
```

Make sure the **MinGW-w64 `gcc.exe`** (not WSL's or any other Linux `gcc`)
is the one on your `PATH` when you build. Verify:

```
gcc --version
```

The output must mention an `x86_64-w64-mingw32` target. If you run this from
inside a WSL shell, you will get WSL's own Linux `gcc` instead, which lacks
`windows.h`/`winsock2.h` entirely and fails to compile this project — build
from an **MSYS2 MINGW64 shell** (or Git Bash with MinGW-w64 on `PATH`, or
plain `cmd.exe`/PowerShell with MinGW-w64's `bin` directory on `PATH`), not
from WSL.

### 6.2 Install the FT232/USB-UART driver

Plug the Nexys A7 into the host PC's USB port. Windows should install the
FTDI VCP driver automatically (Windows Update) or you may need Digilent's
Adept software / the driver directly from FTDI. Once installed, the board
will enumerate as a COM port.

**Find the COM port number:** Device Manager → Ports (COM & LPT). Note the
number (e.g. `COM4`) — it is assigned per-USB-port by Windows and is **not**
guaranteed to match any example in this repo's docs (which use `COM5` as a
placeholder); use whatever Device Manager actually shows you.

### 6.3 Build

From inside `host/`, in an MSYS2 MINGW64 shell or Git Bash:

```
cd host
gcc -O2 -Wall -Wextra -std=c11 \
  -o rl_host.exe \
  main.c serial.c rigol.c waveform.c rl.c logging.c \
  -lws2_32 -lm
```

Single-line form (PowerShell/cmd.exe, which doesn't support the backslash
line continuation above):

```
gcc -O2 -Wall -Wextra -std=c11 -o rl_host.exe main.c serial.c rigol.c waveform.c rl.c logging.c -lws2_32 -lm
```

**Verify:** the build should produce `rl_host.exe` with zero errors (warnings
are fine). Confirm it's current and has the flags you expect:

```
ls -la rl_host.exe
./rl_host.exe
```

Running with no arguments prints the full usage/flag reference and exits —
that's expected, not a failure.

---

## 7. First smoke tests — do these before any real campaign

Run every step in this section before launching an unattended campaign.
Each one isolates a single link in the chain, so a failure here tells you
exactly where to look instead of debugging the whole rig at once.

### 7.1 PING each board individually

```
rl_host.exe ping COM4 0
rl_host.exe ping COM4 1
rl_host.exe ping COM4 2
```

(Replace `COM4` with your actual port from §6.2.) Each should print a `PONG`
response. If board *N* doesn't respond:
- Check LD2/LD3 on the FPGA (§2.5) — no activity means the wiring to that
  board's UART (§2.2–2.4) is the problem, not the board itself.
- SSH into the board and check `systemctl status runner.service` (§5.3).

### 7.2 Confirm the scope link

```
rl_host.exe rl_scope COM4 1 1 192.168.1.178 5555
```

(A seed range of `1 1` runs exactly one iteration, so this doubles as a
single-shot full-pipeline test.) Expect to see in the console/log:
```
Rigol IDN: RIGOL TECHNOLOGIES,DS1054Z,...
Requested memory depth ..., scope reports it is now set to: ...
Rigol scope armed for single-shot acquisition
```
If this hangs or errors, re-check §4 (scope IP/port) before touching
anything else.

### 7.3 Single deterministic RUN, checked against a known-good checksum

```
rl_host.exe run1 COM4 0 42 256
rl_host.exe run1 COM4 1 42 256
rl_host.exe run1 COM4 2 42 256
```

This project's own validated baseline for **seed=42, steps=256, diag_flags=0**
is checksum **`2332305251`** on all three boards (identical architectural
result expected — this workload doesn't deliberately exercise any of the
divergent constructs). If any board reports a different checksum here,
something is wrong with that board's `runner` build or wiring — don't
proceed to a real campaign until this matches.

### 7.4 One isolated construct, to confirm `DIAG_FLAGS` reaches the board

```
rl_host.exe run1 COM4 0 9553 32 0x40
```

(`0x40` = `DIAG_CSR_CYCLE`, a single `rdcycle` read — see the table in
`rl_host.exe`'s usage text or `board/runner.c`'s header comment for the full
list.) Confirm the `DONE` line's fields parse as
`DONE <seed> <checksum> <total_ns> <flags> <worst_window> <worst_ns> <last_op_id>`
— 7 fields. If a board's `runner` is stale (built from an older `runner.c`),
you'll either get a parse mismatch or the construct will silently behave like
plain `DEFAULT` — re-run §5 provisioning on that board if so.

---

## 8. Launching a real campaign

Once every check in §7 passes, a typical adaptive campaign (this project's
actual production invocation) looks like:

```
./rl_host.exe --adaptive-diag --load-threads 3 \
  --results campaign.csv --checkpoint campaign.ckpt \
  rl_scope COM4 16 65536 192.168.1.178 5555 200 50000 0.15 0.0 0.0 3000000 \
  >> campaign.log 2>> campaign.err.log &
```

- `--adaptive-diag` — a second UCB1 bandit picks which `DIAG_*` construct
  runs each iteration (otherwise every iteration runs the plain combined
  workload and rare constructs like CSR reads are structurally unreachable).
- `--load-threads 3` — forces 3 extra CPU-bound threads per board per `RUN`,
  needed to make the power-divergence term resolvable on this rig's shunts.
- `--results`/`--checkpoint` — CSV logging and periodic UCB-state
  checkpointing, so an interrupted campaign can resume (`rl_host.exe` detects
  and resumes from an existing checkpoint file automatically — watch for
  `Resumed checkpoint ... at iteration=N` in the log, not a fresh restart).
- `16 65536` — seed range for this campaign.
- `200 50000 0.15 0.0 0.0 3000000` — scope pre-trigger samples, window
  samples, trigger threshold (V), timebase scale/offset, and memory depth,
  in that order (see `rl_host.exe`'s usage text for the full parameter list).

**Verify it's actually running, not stuck:**
```
tasklist | grep rl_host
tail -n 20 campaign.err.log
```
The log should show new `iter=N` lines advancing every few seconds, and
`DONE` lines from all three boards with real checksums — not a single `RUN`
sent with no response ever following (that pattern means a board is hung;
check its reachability and `runner.service` as in §7.1).

---

## 9. Troubleshooting index

Problems this rig has actually hit, and how they were diagnosed:

| Symptom | Likely cause | Check |
|---|---|---|
| `recv failed (WSA=10060)` in the host log, campaign otherwise silent | TCP timeout to the oscilloscope (link dropped) | `ping` the scope's IP; power-cycle the scope if unreachable |
| Host sends `RUN` to a board, no `DONE` ever follows, process otherwise alive | That board is hung/offline | `ping` the board's IP — "destination host unreachable" means it's off the network; power-cycle it, then re-check `runner.service` (§5.3) |
| `gcc`/`windows.h: No such file or directory` | Built from WSL's own Linux `gcc` instead of MinGW-w64 | Rebuild from an MSYS2 MINGW64 shell, or call the MinGW `gcc.exe` by its full path explicitly (§6.1) |
| `rl_host.exe` always falls through to the usage/help text | Argument count or flag ordering wrong, or a stale binary missing a flag you're passing | `strings rl_host.exe \| grep <flag-name>` (or `grep -ac`) to confirm the binary actually contains the flag you're passing before re-checking argument order |
| Campaign resumes but a construct you expect (e.g. a newly added `DIAG_*`) never fires | The checkpoint's construct-arm list predates that construct, so it was never added to the resumed bandit's arm set | Start a fresh (non-resumed) campaign with a new `--checkpoint` path to pick up new constructs |
| `rl_host.exe` can't open the COM port | Another instance (possibly an orphaned background process from an earlier test) still holds it | `tasklist \| grep rl_host`, `taskkill //F //PID <pid>` before relaunching |

---

## 10. Summary checklist

- [ ] FPGA wired per §2 (JA/JB/JC/JD) and bitstream programmed
- [ ] Shunts and trigger wired to CH1–CH4 per §3, common ground confirmed
- [ ] Scope has a static IP and LAN/LXI enabled, reachable by `ping` (§4)
- [ ] All 3 boards provisioned, `runner.service` active on each (§5)
- [ ] `rl_host.exe` built on the host with MinGW-w64, not WSL gcc (§6)
- [ ] PING, scope-link, checksum, and construct smoke tests all pass (§7)
- [ ] Campaign launched, log shows advancing `iter=N` with real `DONE` lines (§8)
