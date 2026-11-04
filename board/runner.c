/*
===============================================================================
File        : runner.c
Language    : C (GNU/Linux userspace)
Target      : Linux on RISC-V boards
Build       : GCC on-board
Output      : runner

TITLE
-------------------------------------------------------------------------------
Deterministic Board Runner for FPGA Differential Fuzzing Lab

PURPOSE
-------------------------------------------------------------------------------
This program runs on each target RISC-V board in the differential fuzzing lab.

It listens for newline-terminated ASCII commands from the FPGA over UART and
returns newline-terminated ASCII responses.

Supported commands:
  1) PING
       Input : PING\n
       Input : PING\r\n
       Output: PONG\n

  2) RUN
       Input : RUN <seed_dec> <steps_dec> [diag_flags_dec] [load_threads_dec]\n
       Output: DONE <seed_dec> <checksum_dec> <total_ns_dec> <flags_dec> <worst_window_dec> <worst_ns_dec> <last_op_id_dec>\n

last_op_id is OP_NONE (0) on a clean run (meaningless then, same reasoning
as worst_window/worst_ns being meaningless on a faulted run) or the OP_*
id of whichever single sub-instruction was about to execute when a fault
hit otherwise - see the OP_* enum near DIAG_* for the full numbering and
g_last_op_id's doc comment near g_fault_flags for why it survives
siglongjmp. Opcode-level attribution for faults, not for silent data
corruption (a checksum-only divergence with no faulting board has no
meaningful last_op_id).

checksum and total_ns are reported as separate fields (not combined) so the
host can tell architectural/correctness divergence (checksum) apart from
pure clock-speed/timing divergence (total_ns) instead of conflating both
into one number.

diag_flags is an optional third field, defaulting to 0 when absent. 0 is a
reserved sentinel meaning "the normal full workload" (identical to every
build before this field existed: ALU + memory + AMO(1/32 steps) +
branch(1/1024 steps)). Any nonzero value is treated as an explicit bitmask
of which constructs actually run, so a caller can isolate or combine any
subset without the board ever needing new code for a new combination:

  DIAG_ALU         0x001  unconditional multiply/shift/rotate mixing
  DIAG_MEMORY      0x002  load/modify/store into mem[], 4-byte aligned
  DIAG_AMO         0x004  9 RISC-V AMO ops, fires on ~1/32 of steps
  DIAG_BRANCH      0x008  branch-like XOR perturbation, ~1/1024 of steps
  DIAG_FP          0x010  double-precision denormal/NaN/rounding-tie stress
  DIAG_MISALIGN    0x020  deliberately misaligned 16/32-bit mem[] access
  DIAG_CSR_CYCLE   0x040  rdcycle read
  DIAG_CSR_TIME    0x080  rdtime read
  DIAG_CSR_INSTRET 0x100  rdinstret read
  DIAG_AMO_D       0x200  64-bit (.d) AMOs, the 9-op mirror of DIAG_AMO
  DIAG_LRSC        0x400  lr.w/sc.w + lr.d/sc.d, bounded-retry probe
  DIAG_DIV         0x800  DIV/DIVU/REM/REMU edge cases (div-by-zero, INT_MIN/-1)
  DIAG_FP_SINGLE  0x1000  single-precision denormal/NaN/rounding-tie
  DIAG_BITMANIP   0x2000  Zbb clz/ctz/cpop/ror (real opcode iff __riscv_zbb)
  DIAG_FRM        0x4000  non-default FP rounding mode probe (self-restoring)
  DIAG_VECTOR     0x8000  plain RVV vle32.v/vadd.vv/vse32.v (real opcode iff
                          __riscv_vector; safe no-op otherwise - NOT a
                          GhostWrite-class test, see diag_step_vector's doc
                          comment)

Example: diag_flags=0x011 runs ALU+FP only; 0x1C0 runs all three CSR reads
together. Only rl_host.exe's run1 and rl_diag modes ever send diag_flags
!= 0; the rl/rl_scope bandit loop always sends 0, so a live research
campaign's results are unaffected by this field's existence.

load_threads is an optional fourth field, defaulting to 0 (no extra
threads). When nonzero, that many additional threads run pure CPU-bound
busy-work (power_load_thread(), see "Power Load Threads" below)
concurrently with the measured workload, started just before and joined
just after it - purely to occupy the board's other cores with real work
for the duration of the RUN, the same way `stress-ng --cpu N` does. This
exists because a single measured core's current draw is too small a
fraction of total board power to resolve on the external shunt/scope used
for the power-divergence reward term (D_power in host/rl.c) - proven
experimentally: a sustained 4-core stress-ng load shows a clean, easily
visible voltage step where the single-core synthetic workload shows
nothing above noise. The load threads touch no shared state with the
measured workload (no mem[], no synchronization beyond a stop flag), so
checksum/total_ns/worst_window/worst_ns are unaffected - the field exists
purely to change the board's power draw during the window being measured,
not the measurement itself.

Investigation history
-------------------------------------------------------------------------------
2026-09-25: built to bisect a cross-board checksum divergence where board 0
disagreed with boards 1/2 on essentially every run in a multi-day campaign
(overnight_divergence.csv, 944782 rows, 100% divergence). Per-construct
bisection matched cleanly across all three boards for known-divergent
(seed, steps) pairs - the first sign something was off, since a real
per-instruction architectural difference should have shown up in at least
one isolated construct. A fresh, carefully verified redeploy to all three
boards (confirmed via systemd's "active (running) since Xms ago" on every
board, not just a successful scp) reproduced 0 divergence across 347 fresh
iterations on the exact pairs that had previously diverged 100% of the
time. Conclusion: the original divergence was board 0 silently running
stale/different code during the campaign, not a genuine SpacemiT K1
defect. This tooling is kept as general-purpose diagnostic infrastructure,
not because there's a currently open divergence to explain.

2026-09-29: FP-only isolation - 3002 unique seeds across all 3 boards, 0
mismatches, 0 faults. Misaligned-access + CSR-read combined probe hit
FLAG_SIGILL on 8/8 seeds on boards 0 and 1, clean on board 2, every time.
Isolating the two apart: misaligned access alone matched cleanly on all 3
boards (not the cause); CSR-read alone reproduced the exact same 8/8
SIGILL pattern (confirmed as the sole cause) - boards 0/1's kernels do not
permit unprivileged (U-mode) rdcycle/rdtime/rdinstret reads, almost
certainly an mcounteren/scounteren default that differs between each
board's stock OS image, not a silicon/architectural difference. The
first real, 100%-reproducible cross-board divergence this system
confirmed - a kernel/OS config fact about this fleet, not an
architectural defect.

2026-10-01: the combined CSR-read probe reads cycle/time/instret
back-to-back, so if the first one tried faults, the workload unwinds
immediately and the other two never get a chance to execute - it can only
prove "at least the first one is blocked," not which, or whether all
three are. Isolating each individually: none of the three faults alone,
on any board, including boards 0/1 - only reading multiple together
triggers it. Whether that's pure read *volume* or specifically *mixing
different CSR types* is still open; the bitmask scheme above replaced the
numbered-mode ladder this investigation was originally bisected with, so
any future follow-up (e.g. reading rdcycle 3x to match the combined
probe's volume with only one CSR type) needs no new code, just a
different diag_flags value from the caller.

flags is 0 for a clean run, or a bitwise-OR of FLAG_SIGILL (0x1) /
FLAG_SIGSEGV (0x2) / FLAG_SIGBUS (0x4) / FLAG_SIGFPE (0x8) if the board
raised a genuine hardware fault partway through the workload - in that case
checksum/total_ns/worst_window/worst_ns are all 0 since the run did not
complete. See the "Fault Detection" section below for why/how.

The RUN command executes a deterministic synthetic workload driven by the seed.
The workload is divided into fixed-size windows so timing hotspots can be
localized.

STEPS (steps_dec)
-------------------------------------------------------------------------------
The 'steps' parameter defines how many iterations of the workload will be 
executed for a given seed. 

The workload is divided into fixed-size windows so timing issues can be
localized.

Each step represents one full pass through the workload loop, which includes:
  - ALU operations (integer math, shifts, mixing)
  - Memory accesses (loads, stores, data-dependent indexing)
  - Atomic operations (RISC-V AMO instructions)
  - Control-flow variation (branch-like behavior)

Steps control the *duration and depth* of a test case.

In the differential fuzzing system:
  - The same (seed, steps) pair is executed on multiple boards.
  - Results are compared to detect architectural differences.
  - Increasing steps increases the opportunity for divergence.

STEPS - SO WHAT?
-------------------------------------------------------------------------------
Small step counts:
  - Faster execution
  - Good for quick scanning of many seeds
  - Lower chance of exposing subtle timing or state differences

Large step counts:
  - Longer execution time
  - More stress on memory, pipelines, and atomic units
  - Higher chance of exposing:
      - timing differences
      - cache/memory effects
      - ordering/atomic behavior differences
      - rare control-flow interactions

STEPS - WINDOWING RELATIONSHIP
-------------------------------------------------------------------------------
The workload is divided into fixed-size windows (WINDOW_SIZE).

steps determines:
  total_windows = ceil(steps / WINDOW_SIZE)

Each window is timed independently to identify the "worst" region of execution.
This allows the system to detect not just total slowdown, but *where* it occurs.

HOW TO USE STEPS
-------------------------------------------------------------------------------
Typical usage patterns:

  Exploration phase:
    - Use smaller step counts (e.g., 64–512)
    - Scan large ranges of seeds quickly

  Deep analysis phase:
    - Use larger step counts (e.g., 1024–10000+)
    - Focus on seeds that already show divergence



SEED 
-------------------------------------------------------------------------------
A seed random number that controls how the test behaves.

Same seed:
  - same generated operation sequence
  - same memory access pattern
  - same workload structure

Different seed:
  - different deterministic test pattern

In practice:
  seed = one reproducible test case

ATOMIC OPERATIONS 
-------------------------------------------------------------------------------
Atomic Operations are used to better expose differences across architectures and 
implementations, this runner includes explicit RISC-V atomic memory operations in 
the workload.

These operations can amplify differences in:
  - memory subsystem timing
  - atomic instruction implementation
  - cache / coherence behavior
  - ordering overhead
  - compiler / ISA support differences

This makes the workload more useful for differential analysis than a purely
non-atomic arithmetic loop.

LOGGING
-------------------------------------------------------------------------------
This runner logs to the local board console:
  - [RX] UART line
  - [TX] UART line
  - workload start information
  - human-readable DONE summary

Example console output:
  [INFO] runner started on /dev/ttyS1
  [RX] PING\n
  [TX] PONG\n
  [RX] RUN 12345 256\n
  [RUN] seed=12345 steps=256
  [DONE] seed=12345 checksum=987654321 total_ns=48213 flags=0 worst_window=5 worst_ns=1842
  [TX] DONE 12345 987654321 48213 0 5 1842\n

BUILD (on-board)
-------------------------------------------------------------------------------
On each Linux board:
  gcc -O2 -Wall -Wextra -std=gnu11 -o runner runner.c -lpthread

Optional explicit ISA build if needed:
  gcc -O2 -Wall -Wextra -std=gnu11 -march=rv64gc -mabi=lp64d -o runner runner.c -lpthread

RUN
-------------------------------------------------------------------------------
  ./runner /dev/ttyS0

Replace /dev/ttyS0 with the UART device connected to the FPGA.

===============================================================================
*/

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

//============================================================================
//   Workload Configuration
//============================================================================

#define MEM_WORDS   (64 * 1024)
#define WINDOW_SIZE 32
#define MAX_WINDOWS 10000000  /* no per-window storage exists - this only
                                  bounds steps (WINDOW_SIZE*MAX_WINDOWS =
                                  320M steps, ~tens of seconds) well clear
                                  of int overflow in step_begin = w*WINDOW_SIZE */

//============================================================================
//   UART Helpers
//============================================================================

static void die(const char *msg) {
    perror(msg);
    exit(1);
}

//--------------------------------------------------------------------------
//   print_visible_line
//--------------------------------------------------------------------------
//   Print a tagged string to the local console and render CR/LF visibly.
//   Example:
//     [RX] PING\n
//     [TX] PONG\n
//-------------------------------------------------------------------------- 
static void print_visible_line(const char *tag, const char *s) {
    fputs(tag, stdout);

    for (size_t i = 0; s[i] != '\0'; i++) {
        unsigned char c = (unsigned char)s[i];

        if (c == '\n') {
            fputs("\\n", stdout);
        } else if (c == '\r') {
            fputs("\\r", stdout);
        } else if (c >= 32 && c <= 126) {
            fputc((int)c, stdout);
        } else {
            fprintf(stdout, "\\x%02X", c);
        }
    }

    fputc('\n', stdout);
    fflush(stdout);
}

//--------------------------------------------------------------------------
//   open_uart
//--------------------------------------------------------------------------
//   Open and configure a UART device in raw 115200 8N1 mode.
//-------------------------------------------------------------------------- 
static int open_uart(const char *dev) {
    int fd = open(dev, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        die("open uart");
    }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0) {
        die("tcgetattr");
    }

    cfmakeraw(&tio);

    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);

    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;

    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 1;

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        die("tcsetattr");
    }

    tcflush(fd, TCIOFLUSH);
    return fd;
}

//============================================================================
//   readline_uart
//============================================================================
//   Read one newline-terminated line from UART.

//   Returns:
//     0  -> timeout slice / no full line yet
//     0  -> bytes read
//----------------------------------------------------------------------------
static int readline_uart(int fd, char *out, size_t max) {
    size_t n = 0;

    while (n + 1 < max) {
        char c;
        int r = (int)read(fd, &c, 1);

        if (r < 0) {
            if (errno == EINTR) {
                continue;
            }
            die("read");
        }

        if (r == 0) {
            if (n == 0) {
                return 0;
            }
            continue;
        }

        out[n++] = c;
        if (c == '\n') {
            break;
        }
    }

    out[n] = '\0';
    return (int)n;
}

//============================================================================
//   write_all
//============================================================================
//   Write the full string to UART and log it to the local console.
//============================================================================ */
static void write_all(int fd, const char *s) {
    size_t len = strlen(s);

    print_visible_line("[TX] ", s);

    while (len) {
        ssize_t n = write(fd, s, len);

        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            die("write");
        }

        s   += (size_t)n;
        len -= (size_t)n;
    }
}

//============================================================================
//   Timing Source
//============================================================================

static inline uint64_t monotonic_ticks_u64(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        die("clock_gettime");
    }

    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

//============================================================================
//   Fault Detection
//============================================================================
//   The workload only ever performs bounds-checked memory access and valid
//   instruction sequences, so under correct CPU/memory-subsystem behavior it
//   should never raise a hardware fault. If a board's silicon, cache
//   coherency, or atomic-unit implementation has a genuine defect, the most
//   likely externally-visible symptom is the kernel delivering SIGILL
//   (illegal/unsupported instruction - e.g. a botched AMO decode), SIGBUS
//   (misaligned or otherwise invalid access the bus can't service), SIGSEGV
//   (an access the MMU/cache path resolves to the wrong or a protected
//   page), or SIGFPE (an arithmetic trap).
//
//   Without handling these, the runner process would simply be killed by
//   the kernel: the host sees a UART timeout with zero diagnostic
//   information about what happened, and systemd silently respawns the
//   process, losing the finding entirely. Instead, a handler here records
//   which fault occurred and uses sigsetjmp/siglongjmp to unwind straight
//   back to the top of the current RUN's handling, so the runner reports a
//   DONE line with the fault flag set and keeps serving the UART.
//
//   Caveat: process/memory state after a genuine SIGSEGV/SIGBUS is not
//   strictly well-defined by the C standard. Continuing in-process (rather
//   than exiting and letting systemd restart) is a deliberate choice for
//   this research tool - it keeps a long unattended campaign moving and
//   preserves UART framing - but any fault-flagged result should be treated
//   as a strong finding to manually reproduce in isolation, not blindly
//   trusted alongside ordinary runs.
//============================================================================

#define FLAG_SIGILL  (1u << 0)
#define FLAG_SIGSEGV (1u << 1)
#define FLAG_SIGBUS  (1u << 2)
#define FLAG_SIGFPE  (1u << 3)

static sigjmp_buf g_fault_jmp;
static volatile sig_atomic_t g_fault_flags;

/* Opcode-level attribution breadcrumb - see the OP_* enum (defined below,
   next to DIAG_*) for the full rationale. Must be a plain global, not
   stack-local, so it survives siglongjmp exactly like g_fault_flags: a
   fault's DONE line can then report which single sub-instruction was
   about to execute, not just which construct/step. */
static volatile sig_atomic_t g_last_op_id;

static void fault_signal_handler(int sig) {
    switch (sig) {
        case SIGILL:  g_fault_flags |= FLAG_SIGILL;  break;
        case SIGSEGV: g_fault_flags |= FLAG_SIGSEGV; break;
        case SIGBUS:  g_fault_flags |= FLAG_SIGBUS;  break;
        case SIGFPE:  g_fault_flags |= FLAG_SIGFPE;  break;
        default: break;
    }
    siglongjmp(g_fault_jmp, 1);
}

static void install_fault_handlers(void) {
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = fault_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; /* no SA_RESTART: readline_uart/write_all already retry on EINTR */

    int sigs[] = { SIGILL, SIGSEGV, SIGBUS, SIGFPE };
    for (size_t i = 0; i < sizeof(sigs) / sizeof(sigs[0]); ++i) {
        if (sigaction(sigs[i], &sa, NULL) != 0) {
            die("sigaction");
        }
    }
}

//============================================================================
//   Power Load Threads
//============================================================================
//   A single measured core's current draw is too small a fraction of total
//   board power to resolve on an external shunt/scope - proven experimentally
//   against a sustained stress-ng --cpu 4 load, which produces a clean,
//   easily-visible signal where a single-core workload shows nothing above
//   noise. These threads exist purely to occupy the board's other cores
//   with CPU-bound work for the duration of a RUN command, the same way
//   stress-ng does, so the power side-channel has something real to measure.
//
//   Deliberately zero shared state with the measured workload (no touching
//   mem[], no synchronization beyond the stop flag) - pure ALU churn on a
//   thread-local value, so there is no way this can perturb the
//   checksum/timing results workload_windowed() produces.
//============================================================================

#define MAX_LOAD_THREADS 15

static volatile sig_atomic_t g_load_stop;

static void *power_load_thread(void *arg) {
    (void)arg;
    uint32_t x = 0x9E3779B9u;
    while (!g_load_stop) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
    }
    return NULL;
}

//============================================================================
//   RISC-V AMO Helpers
//============================================================================

/* Arithmetic atomic update */
static inline uint32_t amoadd_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amoadd.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

/* Bitwise atomic updates */
static inline uint32_t amoxor_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amoxor.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

static inline uint32_t amoand_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amoand.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

static inline uint32_t amoor_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amoor.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

/* Exchange */
static inline uint32_t amoswap_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amoswap.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

/* Signed comparison AMOs */
static inline uint32_t amomin_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amomin.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

static inline uint32_t amomax_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amomax.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

/* Unsigned comparison AMOs */
static inline uint32_t amominu_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amominu.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

static inline uint32_t amomaxu_w(volatile uint32_t *p, uint32_t val) {
    uint32_t old;
    asm volatile (
        "amomaxu.w %0, %2, (%1)"
        : "=r"(old)
        : "r"(p), "r"(val)
        : "memory"
    );
    return old;
}

//============================================================================
//   RISC-V 64-bit AMO Helpers (.d) + LR/SC
//============================================================================
//   The 9 ops above only ever exercise the 32-bit (.w) AMO encodings. RV64's
//   A extension mandates a full separate 64-bit (.d) encoding for each of
//   them, plus lr/sc (load-reserved/store-conditional) at both widths -
//   none of which share an implementation with the .w path on real
//   silicon, so a defect isolated to the 64-bit atomic unit or the
//   LR/SC reservation logic would be invisible to every construct above.
//   Both require no toolchain/-march changes: RV64's "A" extension (part
//   of the "G" in every board's existing rv64gc build) already guarantees
//   .w, .d, and lr/sc at both widths - this is purely unexercised, not
//   unsupported.
//============================================================================

static inline uint64_t amoadd_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amoadd.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amoxor_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amoxor.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amoand_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amoand.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amoor_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amoor.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amoswap_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amoswap.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amomin_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amomin.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amomax_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amomax.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amominu_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amominu.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

static inline uint64_t amomaxu_d(volatile uint64_t *p, uint64_t val) {
    uint64_t old;
    asm volatile ("amomaxu.d %0, %2, (%1)" : "=r"(old) : "r"(p), "r"(val) : "memory");
    return old;
}

/* Returns 0 on a successful store, nonzero on failure (reservation lost) -
   exactly sc.w/sc.d's own return convention, so callers retry the same way
   real RISC-V code is expected to. *out_old receives the value lr.w/lr.d
   actually loaded, regardless of whether this store attempt succeeded.
   The early-clobber ("=&r") on both outputs is required: without it GCC is
   free to allocate `old`/`fail` in the same register as `p`/`newval`,
   which lr.w/sc.w would then clobber mid-sequence before sc.w even reads
   newval. */
static inline uint32_t lrsc_w_try(volatile uint32_t *p, uint32_t newval, uint32_t *out_old) {
    uint32_t old;
    uint32_t fail;
    asm volatile (
        "lr.w %0, (%2)\n\t"
        "sc.w %1, %3, (%2)\n\t"
        : "=&r"(old), "=&r"(fail)
        : "r"(p), "r"(newval)
        : "memory"
    );
    *out_old = old;
    return fail;
}

static inline uint64_t lrsc_d_try(volatile uint64_t *p, uint64_t newval, uint64_t *out_old) {
    uint64_t old;
    uint64_t fail;
    asm volatile (
        "lr.d %0, (%2)\n\t"
        "sc.d %1, %3, (%2)\n\t"
        : "=&r"(old), "=&r"(fail)
        : "r"(p), "r"(newval)
        : "memory"
    );
    *out_old = old;
    return fail;
}

//============================================================================
//   RISC-V Zbb Bit-Manipulation Helpers
//============================================================================
//   clz/ctz/cpop/ror use the real opcode only when the active compile
//   target defines __riscv_zbb (a standard predefined macro GCC/Clang set
//   automatically from -march, never forced here) - so this can never
//   break a build that worked before it existed on any board, regardless
//   of that board's toolchain/kernel Zbb support. Without __riscv_zbb this
//   is a portable software equivalent instead: not a test of real
//   B-extension silicon on that board, but still correct and safe.
//============================================================================

static inline uint32_t bitmanip_clz32(uint32_t x) {
#if defined(__riscv_zbb)
    uint32_t out;
    asm volatile ("clz %0, %1" : "=r"(out) : "r"(x));
    return out;
#else
    return x ? (uint32_t)__builtin_clz(x) : 32u;
#endif
}

static inline uint32_t bitmanip_ctz32(uint32_t x) {
#if defined(__riscv_zbb)
    uint32_t out;
    asm volatile ("ctz %0, %1" : "=r"(out) : "r"(x));
    return out;
#else
    return x ? (uint32_t)__builtin_ctz(x) : 32u;
#endif
}

static inline uint32_t bitmanip_cpop32(uint32_t x) {
#if defined(__riscv_zbb)
    uint32_t out;
    asm volatile ("cpop %0, %1" : "=r"(out) : "r"(x));
    return out;
#else
    return (uint32_t)__builtin_popcount(x);
#endif
}

static inline uint32_t bitmanip_ror32(uint32_t x, uint32_t n) {
    n &= 31u;
#if defined(__riscv_zbb)
    uint32_t out;
    asm volatile ("ror %0, %1, %2" : "=r"(out) : "r"(x), "r"(n));
    return out;
#else
    return n ? (x >> n) | (x << (32u - n)) : x;
#endif
}

//============================================================================
//   RISC-V FP Rounding-Mode Helper
//============================================================================
//   fsrm (register form) is a standard F-extension pseudo-instruction
//   (CSRRW on the frm CSR) always available whenever F is present - no
//   extension-gating needed, unlike Zbb above.
//============================================================================

static inline uint32_t fp_set_rounding_mode(uint32_t mode) {
    uint32_t old;
    asm volatile ("fsrm %0, %1" : "=r"(old) : "r"(mode));
    return old;
}

//============================================================================
//   RISC-V CSR Helpers
//============================================================================
//   rdcycle/rdtime/rdinstret read hardware counter CSRs. Whether a U-mode
//   (unprivileged) program is allowed to read them at all is gated by the
//   kernel's mcounteren/scounteren CSR configuration - a per-kernel-build
//   decision, not something the RISC-V ISA itself guarantees. If a kernel
//   doesn't permit it, the read raises an illegal-instruction exception
//   (SIGILL to this process) instead of returning a value. Used by the
//   DIAG_CSR_* constructs purely as a permission probe - see
//   diag_step_csr_cycle()/time()/instret() for why the returned values
//   are never folded into the checksum.
//============================================================================

static inline uint64_t read_csr_cycle(void) {
    uint64_t val;
    asm volatile ("rdcycle %0" : "=r"(val));
    return val;
}

static inline uint64_t read_csr_time(void) {
    uint64_t val;
    asm volatile ("rdtime %0" : "=r"(val));
    return val;
}

static inline uint64_t read_csr_instret(void) {
    uint64_t val;
    asm volatile ("rdinstret %0" : "=r"(val));
    return val;
}

//============================================================================
//   Diagnostic Bitmask Flags
//============================================================================
//   See the RUN command doc at the top of this file for the full field
//   semantics. DIAG_DEFAULT is the reserved diag_flags=0 sentinel meaning
//   "the normal full workload" - every bit that was unconditionally on
//   before this flag scheme existed.
//============================================================================

#define DIAG_ALU         (1u << 0)
#define DIAG_MEMORY      (1u << 1)
#define DIAG_AMO         (1u << 2)
#define DIAG_BRANCH      (1u << 3)
#define DIAG_FP          (1u << 4)
#define DIAG_MISALIGN    (1u << 5)
#define DIAG_CSR_CYCLE   (1u << 6)
#define DIAG_CSR_TIME    (1u << 7)
#define DIAG_CSR_INSTRET (1u << 8)
#define DIAG_AMO_D       (1u << 9)  /* 64-bit (.d) AMOs - see "RISC-V 64-bit AMO Helpers" */
#define DIAG_LRSC        (1u << 10) /* lr.w/sc.w + lr.d/sc.d */
#define DIAG_DIV         (1u << 11) /* DIV/DIVU/REM/REMU edge cases (div-by-zero, INT_MIN/-1) */
#define DIAG_FP_SINGLE   (1u << 12) /* single-precision denormal/NaN/rounding-tie */
#define DIAG_BITMANIP    (1u << 13) /* Zbb clz/ctz/cpop/ror */
#define DIAG_FRM         (1u << 14) /* non-default FP rounding mode probe */
#define DIAG_VECTOR      (1u << 15) /* plain RVV vle32.v/vadd.vv/vse32.v - real opcode iff __riscv_vector */

#define DIAG_DEFAULT  (DIAG_ALU | DIAG_MEMORY | DIAG_AMO | DIAG_BRANCH)
#define DIAG_ALL_BITS (DIAG_ALU | DIAG_MEMORY | DIAG_AMO | DIAG_BRANCH | \
                       DIAG_FP | DIAG_MISALIGN | DIAG_CSR_CYCLE | \
                       DIAG_CSR_TIME | DIAG_CSR_INSTRET | DIAG_AMO_D | \
                       DIAG_LRSC | DIAG_DIV | DIAG_FP_SINGLE | \
                       DIAG_BITMANIP | DIAG_FRM | DIAG_VECTOR)

//============================================================================
//   Opcode-Level Attribution IDs (OP_*)
//============================================================================
//   A completely separate numbering space from DIAG_* on purpose: DIAG_*
//   is a bitmask of which constructs to run; OP_* is a single scalar
//   identifying one in-flight sub-instruction, written to g_last_op_id
//   immediately before that instruction executes. Conflating the two
//   would make a value ambiguous as to which axis it belongs to.
//
//   Two tiers:
//     - Dispatch-level ids (one per construct), set in workload_windowed()
//       right before each diag_step_*() call - gives every single-op
//       construct (ALU/MEMORY/BRANCH/FP/MISALIGN/CSR_*/FP_SINGLE) exact
//       attribution for free, and identifies which of DEFAULT's four
//       sub-calls was in flight.
//     - Sub-op ids inside the seven compound constructs that issue several
//       distinct instructions per call (AMO, AMO_D, LRSC, DIV, BITMANIP,
//       FRM, VECTOR) - one id per distinct instruction, in program order,
//       overwriting the dispatch-level id the moment execution actually
//       enters that specific sub-instruction.
//
//   LRSC gets one id per retry *loop* (OP_LR_SC_W / OP_LR_SC_D), not one
//   per lr/sc instruction or per retry iteration: lrsc_w_try()/
//   lrsc_d_try() each already combine lr+sc into a single opaque call
//   from diag_step_lrsc()'s point of view, so that's the finest
//   granularity attributable without changing those helpers too.
//============================================================================

enum {
    OP_NONE = 0,

    /* dispatch-level */
    OP_ALU,
    OP_MEMORY,
    OP_AMO,
    OP_BRANCH,
    OP_FP,
    OP_MISALIGN,
    OP_CSR_CYCLE,
    OP_CSR_TIME,
    OP_CSR_INSTRET,
    OP_AMO_D,
    OP_LRSC,
    OP_DIV,
    OP_FP_SINGLE,
    OP_BITMANIP,
    OP_FRM,
    OP_VECTOR,

    /* diag_step_amo sub-ops, program order (runner.c diag_step_amo) */
    OP_AMO_ADD_W,
    OP_AMO_XOR_W,
    OP_AMO_AND_W,
    OP_AMO_OR_W,
    OP_AMO_SWAP_W,
    OP_AMO_MIN_W,
    OP_AMO_MAX_W,
    OP_AMO_MINU_W,
    OP_AMO_MAXU_W,

    /* diag_step_amo_d sub-ops, program order */
    OP_AMO_ADD_D,
    OP_AMO_XOR_D,
    OP_AMO_AND_D,
    OP_AMO_OR_D,
    OP_AMO_SWAP_D,
    OP_AMO_MIN_D,
    OP_AMO_MAX_D,
    OP_AMO_MINU_D,
    OP_AMO_MAXU_D,

    /* diag_step_lrsc - one id per retry loop, see doc comment above */
    OP_LR_SC_W,
    OP_LR_SC_D,

    /* diag_step_div sub-ops, program order */
    OP_DIV_S32_ZERO,
    OP_REM_S32_ZERO,
    OP_DIVU_ZERO,
    OP_REMU_ZERO,
    OP_DIV_OVERFLOW,
    OP_REM_OVERFLOW,
    OP_DIV_S64_ZERO,
    OP_REM_S64_ZERO,
    OP_DIVU64_ZERO,
    OP_REMU64_ZERO,
    OP_DIV64_OVERFLOW,
    OP_REM64_OVERFLOW,

    /* diag_step_bitmanip sub-ops, program order */
    OP_CLZ,
    OP_CTZ,
    OP_CPOP,
    OP_ROR,

    /* diag_step_frm sub-ops - OP_FRM_RESTORE matters on its own, since
       skipping it via a fault leaves global FP rounding-mode state
       corrupted for every subsequent RUN */
    OP_FRM_SET,
    OP_FRM_COMPUTE,
    OP_FRM_RESTORE,

    /* diag_step_vector sub-ops, program order */
    OP_VECTOR_LOAD,
    OP_VECTOR_ADD,
    OP_VECTOR_STORE
};

//============================================================================
//   Deterministic Workload
//============================================================================

static uint32_t mem[MEM_WORDS];

/* Dedicated 64-bit scratch array for DIAG_AMO_D/DIAG_LRSC's .d-width ops -
   kept separate from mem[] rather than reinterpreting pairs of its
   uint32_t elements as a uint64_t, so natural 8-byte alignment is
   guaranteed by the element type itself. A misaligned .d AMO would
   SIGBUS for reasons that have nothing to do with whether a board's
   64-bit atomic unit is actually correct, which would confound the one
   signal this construct exists to produce. */
#define MEM64_WORDS (MEM_WORDS / 2)
static uint64_t mem64[MEM64_WORDS];

/*
 * volatile so "fv / fp_div_zero" in the FP section below genuinely executes
 * on the FPU at runtime instead of being constant-folded by the compiler at
 * -O2 - the whole point of that construct is to observe what this board's
 * hardware actually produces for 0.0 division, not a compile-time constant
 * every board would trivially agree on.
 */
static volatile double fp_div_zero = 0.0;

static inline uint32_t xorshift32(uint32_t *s) {
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

//============================================================================
//   Per-Step Diagnostic Constructs
//============================================================================
//   One function per DIAG_* bit. workload_windowed()'s per-step dispatcher
//   calls whichever of these are enabled in diag_flags, in a fixed order
//   (ALU, memory, AMO, branch, FP, misalign, CSR cycle/time/instret, AMO.d,
//   LR/SC, DIV, FP single, bitmanip, FRM) that exactly reproduces the
//   original always-on behavior when diag_flags is the DIAG_DEFAULT
//   sentinel (the first four bits only - every construct added after the
//   original four is, and always has been, opt-in only via a nonzero
//   diag_flags).
//============================================================================

/* Unconditional multiply/shift/rotate mixing - exercises integer datapath
   and compiler codegen for ALU-heavy code. */
static inline void diag_step_alu(uint32_t *acc, uint32_t r) {
    *acc ^= (r * 2654435761u);
    *acc += (*acc << 7) ^ (r >> 3);
    *acc = (*acc << 3) | (*acc >> 29);
}

/* Data-dependent load/modify/store into mem[], always 4-byte aligned here -
   see diag_step_misalign() for the deliberately-unaligned counterpart.
   idx is computed once per step by the caller (after ALU, if enabled, so
   it reflects any ALU-updated acc) and shared with diag_step_amo() so
   either can run independently of whether the other is also enabled. */
static inline void diag_step_memory(uint32_t *acc, uint32_t r, uint32_t idx) {
    uint32_t v = mem[idx];
    v ^= (*acc + r);
    v += (v << 11) ^ (v >> 9);
    mem[idx] = v;
    *acc ^= mem[(idx + (*acc & 1023u)) % MEM_WORDS];
}

/* RISC-V AMO stress: 9 atomic ops, fires on ~1/32 of steps (r & 0x1F == 0)
   so it influences the workload without dominating every step. Shares idx
   with diag_step_memory() but does not require it to have run. */
static inline void diag_step_amo(uint32_t *acc, uint32_t r, uint32_t idx) {
    if ((r & 0x1Fu) != 0u) {
        return;
    }

    volatile uint32_t *aptr = &mem[(idx + 17u) % MEM_WORDS];

    g_last_op_id = OP_AMO_ADD_W;
    uint32_t old_add  = amoadd_w(aptr, (r | 1u));
    g_last_op_id = OP_AMO_XOR_W;
    uint32_t old_xor  = amoxor_w(aptr, *acc);
    g_last_op_id = OP_AMO_AND_W;
    uint32_t old_and  = amoand_w(aptr, ~r);
    g_last_op_id = OP_AMO_OR_W;
    uint32_t old_or   = amoor_w(aptr, (*acc | 1u));
    g_last_op_id = OP_AMO_SWAP_W;
    uint32_t old_swap = amoswap_w(aptr, r ^ *acc);
    g_last_op_id = OP_AMO_MIN_W;
    uint32_t old_min  = amomin_w(aptr, r);
    g_last_op_id = OP_AMO_MAX_W;
    uint32_t old_max  = amomax_w(aptr, *acc);
    g_last_op_id = OP_AMO_MINU_W;
    uint32_t old_umin = amominu_w(aptr, r ^ 0xAAAAAAAAu);
    g_last_op_id = OP_AMO_MAXU_W;
    uint32_t old_umax = amomaxu_w(aptr, *acc ^ 0x55555555u);

    *acc ^= old_add;
    *acc += old_xor;
    *acc ^= old_and;
    *acc += old_or;
    *acc ^= old_swap;
    *acc += old_min;
    *acc ^= old_max;
    *acc += old_umin;
    *acc ^= old_umax;
}

/* Occasional branch-like perturbation, fires on ~1/1024 of steps
   (r & 0x3FF == 0x155) to vary the control-flow profile without being
   uniform. */
static inline void diag_step_branch(uint32_t *acc, uint32_t r) {
    if ((r & 0x3FFu) != 0x155u) {
        return;
    }
    *acc ^= 0xDEADBEEFu;
}

/* Double-precision denormal/NaN/rounding-tie stress - the only construct
   in this workload that touches an FPU at all. See fp_div_zero's own
   comment for why the NaN construct genuinely executes on hardware
   instead of being constant-folded. */
static inline void diag_step_fp(uint32_t *acc, uint32_t r) {
    double fv = (double)(int32_t)r;

    /* Denormal (subnormal) generation: 1e-318 scales every nonzero
       int32_t magnitude (1 to 2^31) down into the double subnormal range
       (below ~2.2e-308, down to ~4.9e-324) without underflowing all the
       way to exact zero. Some FPU implementations compute subnormals
       precisely; others flush-to-zero (FTZ) for performance. */
    double denorm = fv * 1e-318;

    /* Genuine hardware-computed NaN: fp_div_zero is volatile, so this
       division cannot be constant-folded away by the compiler. The
       *fact* of being NaN is required by IEEE 754 and will agree
       everywhere, but the specific NaN bit pattern (sign + mantissa
       payload) a 0.0/0.0 invalid operation produces is
       implementation-defined, not standardized. */
    double nan_val = fv / fp_div_zero;

    /* Rounding-tie-sensitive value: 0.1 has no exact binary
       floating-point representation, and adding 1e16 pushes the result
       to a magnitude where the ULP is large enough that the final
       rounding step (round-to-nearest-even by IEEE 754 default)
       actually discards real information. */
    double tie = fv * 0.1 + 1e16;

    /* Fold all three raw bit patterns into the running integer checksum,
       the same way the AMO section folds its "old" values back into
       acc - so FP divergence, if any exists, surfaces in the DONE
       line's checksum instead of being dead computation the optimizer
       could discard. */
    uint64_t bits;
    memcpy(&bits, &denorm, sizeof(bits));
    *acc ^= (uint32_t)(bits ^ (bits >> 32));
    memcpy(&bits, &nan_val, sizeof(bits));
    *acc ^= (uint32_t)(bits ^ (bits >> 32));
    memcpy(&bits, &tie, sizeof(bits));
    *acc ^= (uint32_t)(bits ^ (bits >> 32));
}

/* Deliberately misaligned 16-bit and 32-bit load/store into mem[] -
   RISC-V's base ISA does not require hardware support for misaligned
   access, so a core may handle it natively or trap for the kernel to
   emulate. volatile so the compiler can't "fix" the misalignment away
   via a load/store-combining optimization. */
static inline void diag_step_misalign(uint32_t *acc, uint32_t r) {
    volatile uint8_t *bytes = (volatile uint8_t *)mem;
    size_t byte_len = sizeof(mem);

    uint32_t base_idx = (r ^ *acc) % MEM_WORDS;
    size_t off16 = ((size_t)base_idx * 4u + 1u) % (byte_len - 4u);            /* always an odd (misaligned) byte offset */
    size_t off32 = ((size_t)base_idx * 4u + 2u + (r & 1u)) % (byte_len - 4u); /* offset 2 or 3: misaligned for a 4-byte access */

    volatile uint16_t *hp = (volatile uint16_t *)&bytes[off16];
    uint16_t hv = *hp;
    hv = (uint16_t)(hv ^ (uint16_t)r ^ (uint16_t)*acc);
    *hp = hv;

    volatile uint32_t *wp = (volatile uint32_t *)&bytes[off32];
    uint32_t wv = *wp;
    wv ^= (r + *acc);
    wv += (wv << 9) ^ (wv >> 7);
    *wp = wv;

    *acc ^= hv;
    *acc ^= wv;
}

/* CSR probe family: rdcycle/rdtime/rdinstret only succeed in U-mode if the
   kernel's mcounteren/scounteren CSR permits it - if not, this raises
   SIGILL, caught by the existing fault handler exactly like any other
   fault. The values themselves are read (asm volatile guarantees the
   instruction isn't optimized away) but deliberately discarded rather
   than folded into acc: they're free-running hardware counters, not
   reproducible across runs of the same seed, so letting them influence
   the checksum would break the one property (checksum is a pure function
   of (seed, steps)) this whole comparison depends on. Only whether
   reading them succeeds at all is the signal these three produce. */
static inline void diag_step_csr_cycle(void) {
    (void)read_csr_cycle();
}

static inline void diag_step_csr_time(void) {
    (void)read_csr_time();
}

static inline void diag_step_csr_instret(void) {
    (void)read_csr_instret();
}

/* 64-bit AMO stress: the 9-op .d mirror of diag_step_amo(), on the
   dedicated mem64[] scratch array rather than mem[] - see that array's
   own comment for why. Fires on the same ~1/32-of-steps cadence as the
   .w version so it influences the workload without dominating every
   step. Shares idx with diag_step_memory()/diag_step_amo() but requires
   neither to have run. */
static inline void diag_step_amo_d(uint32_t *acc, uint32_t r, uint32_t idx) {
    if ((r & 0x1Fu) != 0u) {
        return;
    }

    volatile uint64_t *aptr = &mem64[idx % MEM64_WORDS];
    uint64_t rr = (uint64_t)r;
    uint64_t av = (uint64_t)*acc;

    g_last_op_id = OP_AMO_ADD_D;
    uint64_t old_add  = amoadd_d(aptr, (rr | 1u));
    g_last_op_id = OP_AMO_XOR_D;
    uint64_t old_xor  = amoxor_d(aptr, av);
    g_last_op_id = OP_AMO_AND_D;
    uint64_t old_and  = amoand_d(aptr, ~rr);
    g_last_op_id = OP_AMO_OR_D;
    uint64_t old_or   = amoor_d(aptr, (av | 1u));
    g_last_op_id = OP_AMO_SWAP_D;
    uint64_t old_swap = amoswap_d(aptr, rr ^ av);
    g_last_op_id = OP_AMO_MIN_D;
    uint64_t old_min  = amomin_d(aptr, rr);
    g_last_op_id = OP_AMO_MAX_D;
    uint64_t old_max  = amomax_d(aptr, av);
    g_last_op_id = OP_AMO_MINU_D;
    uint64_t old_umin = amominu_d(aptr, rr ^ 0xAAAAAAAAAAAAAAAAull);
    g_last_op_id = OP_AMO_MAXU_D;
    uint64_t old_umax = amomaxu_d(aptr, av ^ 0x5555555555555555ull);

    *acc ^= (uint32_t)(old_add  ^ (old_add  >> 32));
    *acc += (uint32_t)(old_xor  ^ (old_xor  >> 32));
    *acc ^= (uint32_t)(old_and  ^ (old_and  >> 32));
    *acc += (uint32_t)(old_or   ^ (old_or   >> 32));
    *acc ^= (uint32_t)(old_swap ^ (old_swap >> 32));
    *acc += (uint32_t)(old_min  ^ (old_min  >> 32));
    *acc ^= (uint32_t)(old_max  ^ (old_max  >> 32));
    *acc += (uint32_t)(old_umin ^ (old_umin >> 32));
    *acc ^= (uint32_t)(old_umax ^ (old_umax >> 32));
}

/* LR/SC probe, both .w and .d widths. Unlike the AMO constructs, LR/SC's
   reservation can legitimately fail even with zero real contention
   (implementation-defined reservation granularity, or a spurious failure
   the spec explicitly permits) - retried a bounded number of times so a
   transient failure can't hang the workload, with the retry count itself
   folded into acc since "how many attempts this implementation needed"
   is itself a potentially interesting cross-board signal. No shared
   state with power_load_thread() or any other core (see its own
   comment), so a genuinely surprising retry count or a fault here points
   at the LR/SC implementation itself, not contention. */
static inline void diag_step_lrsc(uint32_t *acc, uint32_t r, uint32_t idx) {
    volatile uint32_t *p32 = &mem[(idx + 31u) % MEM_WORDS];
    uint32_t old32 = 0;
    int tries32 = 0;
    g_last_op_id = OP_LR_SC_W;
    while (lrsc_w_try(p32, r ^ *acc, &old32) != 0 && tries32 < 8) {
        tries32++;
    }
    *acc ^= old32;
    *acc += (uint32_t)tries32;

    volatile uint64_t *p64 = &mem64[(idx + 7u) % MEM64_WORDS];
    uint64_t old64 = 0;
    int tries64 = 0;
    g_last_op_id = OP_LR_SC_D;
    while (lrsc_d_try(p64, (uint64_t)r ^ (uint64_t)*acc, &old64) != 0 && tries64 < 8) {
        tries64++;
    }
    *acc ^= (uint32_t)(old64 ^ (old64 >> 32));
    *acc += (uint32_t)tries64;
}

/* volatile zero divisors (signed/unsigned, 32/64-bit) and a volatile
   INT_MIN/-1 pair, so these are genuine runtime div/rem instructions on
   real hardware - like fp_div_zero above, compile-time-constant operands
   would either be constant-folded or hit C's own UB diagnostics for
   these exact cases, neither of which is what this construct wants to
   observe. C treats both division-by-zero and INT_MIN/-1 overflow as
   undefined/implementation-defined, but RISC-V's M extension gives both
   a precisely specified, non-trapping hardware result instead: DIV/DIVU
   return -1/all-ones and REM/REMU return the dividend unchanged for the
   zero-divisor case; the INT_MIN/-1 overflow case returns the dividend
   for DIV and 0 for REM. This construct checks that every board's
   silicon actually produces those specified results. */
static volatile int32_t  g_div_zero_s32 = 0;
static volatile uint32_t g_div_zero_u32 = 0;
static volatile int64_t  g_div_zero_s64 = 0;
static volatile uint64_t g_div_zero_u64 = 0;
static volatile int32_t  g_int32_min    = INT32_MIN;
static volatile int32_t  g_neg_one_s32  = -1;
static volatile int64_t  g_int64_min    = INT64_MIN;
static volatile int64_t  g_neg_one_s64  = -1;

static inline void diag_step_div(uint32_t *acc, uint32_t r) {
    int32_t rs = (int32_t)r;

    g_last_op_id = OP_DIV_S32_ZERO;
    int32_t  dz_s  = rs / g_div_zero_s32;
    g_last_op_id = OP_REM_S32_ZERO;
    int32_t  rz_s  = rs % g_div_zero_s32;
    g_last_op_id = OP_DIVU_ZERO;
    uint32_t dz_u  = r  / g_div_zero_u32;
    g_last_op_id = OP_REMU_ZERO;
    uint32_t rz_u  = r  % g_div_zero_u32;

    g_last_op_id = OP_DIV_OVERFLOW;
    int32_t ov_d = g_int32_min / g_neg_one_s32;
    g_last_op_id = OP_REM_OVERFLOW;
    int32_t ov_r = g_int32_min % g_neg_one_s32;

    g_last_op_id = OP_DIV_S64_ZERO;
    int64_t  dz_s64  = (int64_t)rs  / g_div_zero_s64;
    g_last_op_id = OP_REM_S64_ZERO;
    int64_t  rz_s64  = (int64_t)rs  % g_div_zero_s64;
    g_last_op_id = OP_DIVU64_ZERO;
    uint64_t dz_u64  = (uint64_t)r  / g_div_zero_u64;
    g_last_op_id = OP_REMU64_ZERO;
    uint64_t rz_u64  = (uint64_t)r  % g_div_zero_u64;
    g_last_op_id = OP_DIV64_OVERFLOW;
    int64_t  ov_d64  = g_int64_min / g_neg_one_s64;
    g_last_op_id = OP_REM64_OVERFLOW;
    int64_t  ov_r64  = g_int64_min % g_neg_one_s64;

    *acc ^= (uint32_t)dz_s;
    *acc += (uint32_t)rz_s;
    *acc ^= dz_u;
    *acc += rz_u;
    *acc ^= (uint32_t)ov_d;
    *acc += (uint32_t)ov_r;
    *acc ^= (uint32_t)(dz_s64 ^ (dz_s64 >> 32));
    *acc += (uint32_t)(rz_s64 ^ (rz_s64 >> 32));
    *acc ^= (uint32_t)(dz_u64 ^ (dz_u64 >> 32));
    *acc += (uint32_t)(rz_u64 ^ (rz_u64 >> 32));
    *acc ^= (uint32_t)(ov_d64 ^ (ov_d64 >> 32));
    *acc += (uint32_t)(ov_r64 ^ (ov_r64 >> 32));
}

/* Single-precision mirror of diag_step_fp() - the existing FP construct
   only ever touches the double-precision (D-extension) pipeline. Single
   precision has its own, independent denormal/NaN/rounding-tie
   boundaries at completely different magnitudes than double, so a board
   whose F and D units are implemented differently (not uncommon - D is
   sometimes implemented by promoting to double in microcode on simpler
   cores) gets an independent chance to show divergence here that
   diag_step_fp() alone could never surface. */
static volatile float fp_div_zero_f = 0.0f;

static inline void diag_step_fp_single(uint32_t *acc, uint32_t r) {
    float fv = (float)(int32_t)r;

    float denorm = fv * 1e-38f;
    float nan_val = fv / fp_div_zero_f;
    float tie = fv * 0.1f + 1e7f;

    uint32_t bits;
    memcpy(&bits, &denorm, sizeof(bits));
    *acc ^= bits;
    memcpy(&bits, &nan_val, sizeof(bits));
    *acc ^= bits;
    memcpy(&bits, &tie, sizeof(bits));
    *acc ^= bits;
}

/* clz/ctz/cpop/ror - see "RISC-V Zbb Bit-Manipulation Helpers" above for
   why the real opcode only fires when the board's own build already
   targets Zbb, with a portable fallback otherwise that can never break
   a build. Zero is a legal, well-defined input to all four (clz(0)=32,
   ctz(0)=32, cpop(0)=0, ror by 0 is a no-op) so no masking is needed to
   avoid it. */
static inline void diag_step_bitmanip(uint32_t *acc, uint32_t r) {
    g_last_op_id = OP_CLZ;
    *acc ^= bitmanip_clz32(r);
    g_last_op_id = OP_CTZ;
    *acc += bitmanip_ctz32(r);
    g_last_op_id = OP_CPOP;
    *acc ^= bitmanip_cpop32(r);
    g_last_op_id = OP_ROR;
    *acc += bitmanip_ror32(r, *acc);
}

/* Writes a non-default, but fully valid and specified, FP rounding mode
   (frm), executes one deterministic FP operation under it, folds the
   result into acc, then restores the default round-to-nearest-even mode
   before returning. Restoring is mandatory here (unlike every other
   construct in this file): frm is process-global state this long-lived
   runner carries across every future RUN command, including ones with
   DIAG_FP/DIAG_FP_SINGLE enabled - leaving it changed would silently
   corrupt every later run's FP results for the rest of this process's
   uptime. Only modes 1-4 are used (round-toward-zero/down/up/to-nearest-
   max-magnitude - all legal per the F extension spec and required of
   every conformant implementation, unlike the reserved 5-7 range), so
   this should never fault anywhere; if a board's FPU doesn't correctly
   honor a non-default rounding mode, that surfaces as an ordinary
   checksum divergence, the same signal every other construct produces. */
static inline void diag_step_frm(uint32_t *acc, uint32_t r) {
    uint32_t mode = (r % 4u) + 1u;
    float fv = (float)(int32_t)r;

    g_last_op_id = OP_FRM_SET;
    (void)fp_set_rounding_mode(mode);
    g_last_op_id = OP_FRM_COMPUTE;
    float tie = fv * 0.1f + 1e7f;
    g_last_op_id = OP_FRM_RESTORE;
    fp_set_rounding_mode(0);

    uint32_t bits;
    memcpy(&bits, &tie, sizeof(bits));
    *acc ^= bits;
    *acc += mode;
}

/* Plain, architecturally-valid RVV (vector) exercise: vsetvli, two
   vle32.v loads, one vadd.vv, one vse32.v store, all on ordinary local
   arrays via ordinary virtual addresses - no raw opcode encoding, no
   physical addresses, no /proc/self/pagemap, no root. This is NOT a
   GhostWrite-class (CVE-2024-44067) test: that bug lives specifically on
   a malformed/non-standard vector-store encoding that bypasses normal
   address translation, and a well-formed vse32.v never touches that
   path. This construct exists only to give the vector unit *any* cross-
   board coverage at all (previously zero - every other construct in
   this file is scalar) through the existing checksum/power/bisection
   pipeline, same as every other DIAG_* here.

   Real opcode only when the board's own build already targets the V
   extension (__riscv_vector, set by -march, never forced here) - exactly
   the __riscv_zbb precedent above. Unlike Zbb there is no meaningful
   portable software equivalent for "exercise the real vector unit", so
   the fallback is a safe no-op, not an emulation: a board without V
   support simply contributes nothing from this construct, the same
   honest "unsupported" behavior discussed for anything that can't run
   safely on a given board. */
static inline void diag_step_vector(uint32_t *acc, uint32_t r, uint32_t idx) {
#if defined(__riscv_vector)
    uint32_t a[4], b[4], out[4];
    for (int i = 0; i < 4; i++) {
        a[i] = r ^ (uint32_t)(idx + (uint32_t)i);
        b[i] = *acc + (uint32_t)i;
    }

    g_last_op_id = OP_VECTOR_LOAD;
    asm volatile (
        "vsetvli zero, %0, e32, m1\n\t"
        "vle32.v v0, (%1)\n\t"
        "vle32.v v1, (%2)"
        :
        : "r"(4), "r"(a), "r"(b)
        : "memory"
    );
    g_last_op_id = OP_VECTOR_ADD;
    asm volatile ("vadd.vv v2, v0, v1" ::: "memory");
    g_last_op_id = OP_VECTOR_STORE;
    asm volatile (
        "vse32.v v2, (%0)"
        :
        : "r"(out)
        : "memory"
    );

    *acc ^= out[0];
    *acc += out[1] ^ out[2] ^ out[3];
#else
    (void)acc;
    (void)r;
    (void)idx;
#endif
}

typedef struct {
    uint32_t checksum;
    uint32_t flags;
    uint64_t total_ns;      /* wall-clock nanoseconds, from clock_gettime(CLOCK_MONOTONIC); not a CPU cycle count */
    uint32_t worst_window;
    uint64_t worst_ns;      /* wall-clock nanoseconds for the worst window; not a CPU cycle count */
    uint32_t last_op_id;    /* OP_NONE on a clean run (meaningless then, same reasoning as worst_ns
                               on a faulted run); the OP_* id in flight at fault time otherwise */
} run_result_t;

/* ----------------------------------------------------------------------------
   workload_windowed
   ----------------------------------------------------------------------------
   This function is the core synthetic workload used by the fuzzing runner compiled
   and ran on each target board.

   The goal is to generate a deterministic pattern that can expose architectural
   differences across boards.

   This function turns one seed into one reproducible stress pattern, and that
   stress pattern is used to find architectural differences through repeated,
   comparable execution across multiple boards.

   Architectual Differential Fuzzing Process (ADFP):
     1. The same seed and step count are sent to multiple boards.
     2. Each board executes the same intended workload.
     3. If the boards differ in timing, atomic behavior, memory behavior,
        instruction implementation, or platform effects, their measured results
        may diverge.
     4. The host compares those results and scores seeds that produce the most
        interesting differences.

   Workload structure:
     - ALU-heavy math stresses arithmetic datapaths and compiler codegen.
     - Memory loads/stores to stress caches, buses, and memory subsystems.
     - Data-dependent indexing makes access patterns harder to predict.
     - Atomic AMO operations stress ordering and architectural support for the
       RISC-V A-extension.
     - Occasional branch-like alterations to create control-flow variation.
     - Windowed timing identifies *where* in the run the highest timing cost
       occurred, not just the total time.

   Function results:
     - checksum      : a deterministic summary of the computed data path
     - total_ns      : total run time in nanoseconds (clock_gettime(CLOCK_MONOTONIC)) for the entire workload
     - worst_window  : which timing window was slowest
     - worst_ns      : how slow that worst window was, in nanoseconds
     - flags         : 0 if the run completed cleanly; otherwise a bitwise-OR
                       of FLAG_SIGILL/FLAG_SIGSEGV/FLAG_SIGBUS/FLAG_SIGFPE
                       recorded by fault_signal_handler() when the caller's
                       sigsetjmp recovery point is hit mid-run (see "Fault
                       Detection" above) - this function itself never sets a
                       fault bit, since by the time it can return normally
                       the run genuinely completed without one.

   diag_flags selects which DIAG_* constructs actually execute each step,
   for bisecting a cross-board checksum divergence down to a specific
   construct (see the RUN command doc at the top of this file). 0 is the
   reserved DIAG_DEFAULT sentinel - byte-for-byte the original, always-on
   behavior this function had before diag_flags existed.
   ---------------------------------------------------------------------------- */
static run_result_t workload_windowed(uint32_t seed, int steps, int diag_flags) {
    if (diag_flags == 0) {
        diag_flags = DIAG_DEFAULT;
    }

    run_result_t rr;                                  /* Create the result struct that will hold checksum, timing, and window info. */
    memset(&rr, 0, sizeof(rr));                      /* Start with all result fields cleared so defaults are known and safe. */

    uint32_t st  = seed ^ 0xA5A5A5A5u;               /* Initialize the pseudo-random state from the input seed, but mix it first so small seed patterns do not map too directly into the generator state. */
    uint32_t acc = 0x12345678u;                      /* Initialize the running accumulator/checksum state with a non-zero constant so the workload starts from a fixed, known baseline. */

    int n_windows = (steps + WINDOW_SIZE - 1) / WINDOW_SIZE; /* Compute how many fixed-size timing windows are needed to cover the requested step count, rounding up for partial final windows. */
    if (n_windows > MAX_WINDOWS) {                   /* Guard against excessive window counts so the workload stays inside the designed analysis limits. */
        n_windows = MAX_WINDOWS;                     /* Limit the number of windows to the maximum supported value. */
    }

    /*
     * mem[] is a static array reused across every RUN command this process
     * ever handles, and the warm-up/main loops below only ever XOR into it -
     * without resetting it here first, this run's result would depend on
     * the accumulated history of every prior seed this runner has executed
     * since it started, not just on (seed, steps) as intended. Confirmed
     * experimentally: five back-to-back runs of the same seed on the same
     * board produced three different checksums before this fix. Resetting
     * to a fixed baseline here (before total_start is captured below) makes
     * checksum a pure, reproducible function of (seed, steps), and costs
     * nothing in the measured timing since it happens before the clock
     * starts.
     */
    memset(mem, 0, sizeof(mem));
    memset(mem64, 0, sizeof(mem64)); /* same reproducibility reason as mem[] above */

    for (int i = 0; i < 1024; i++) {                 /* Run a deterministic warm-up loop to initialize scratch memory into a seed-dependent state before timing the main workload. */
        uint32_t r = xorshift32(&st);                /* Advance the deterministic pseudo-random generator to get the next workload-driving value. */
        mem[r % MEM_WORDS] ^= (r + (uint32_t)i);     /* Touch memory at a pseudo-random location and perturb it so later operations depend on a nontrivial, seed-specific memory state. */
    }

    uint64_t total_start = monotonic_ticks_u64();    /* Record the start time of the full workload so total execution cost can be measured. */

    for (int w = 0; w < n_windows; w++) {            /* Iterate over timing windows so the run can be analyzed in smaller regions, not only as one total block. */
        int step_begin = w * WINDOW_SIZE;            /* Compute the first step index belonging to this window. */
        int step_end   = step_begin + WINDOW_SIZE;   /* Compute the nominal end step index for this window. */
        if (step_end > steps) {                      /* Check whether the last window would run past the requested number of steps. */
            step_end = steps;                        /* Trim the final window so the total number of executed steps exactly matches the request. */
        }

        uint64_t w0 = monotonic_ticks_u64();         /* Record the start time of this window so its local timing cost can be measured. */

        for (int i = step_begin; i < step_end; i++) { /* Execute each step in this timing window. */
            uint32_t r = xorshift32(&st);            /* Generate the next deterministic pseudo-random value that drives this step's behavior. */

            /* ALU runs first (if enabled) so idx below reflects any
               ALU-updated acc, exactly matching the original always-on
               ordering for the DIAG_DEFAULT case. */
            if (diag_flags & DIAG_ALU) {
                g_last_op_id = OP_ALU;
                diag_step_alu(&acc, r);
            }

            /* idx is computed unconditionally (cheap: one XOR, one mod) so
               memory and AMO can each run independently of the other
               being enabled, rather than AMO requiring memory to have
               run first to produce it. */
            uint32_t idx = (r ^ acc) % MEM_WORDS;

            if (diag_flags & DIAG_MEMORY) {
                g_last_op_id = OP_MEMORY;
                diag_step_memory(&acc, r, idx);
            }
            if (diag_flags & DIAG_AMO) {
                g_last_op_id = OP_AMO;
                diag_step_amo(&acc, r, idx);
            }
            if (diag_flags & DIAG_BRANCH) {
                g_last_op_id = OP_BRANCH;
                diag_step_branch(&acc, r);
            }
            if (diag_flags & DIAG_FP) {
                g_last_op_id = OP_FP;
                diag_step_fp(&acc, r);
            }
            if (diag_flags & DIAG_MISALIGN) {
                g_last_op_id = OP_MISALIGN;
                diag_step_misalign(&acc, r);
            }
            if (diag_flags & DIAG_CSR_CYCLE) {
                g_last_op_id = OP_CSR_CYCLE;
                diag_step_csr_cycle();
            }
            if (diag_flags & DIAG_CSR_TIME) {
                g_last_op_id = OP_CSR_TIME;
                diag_step_csr_time();
            }
            if (diag_flags & DIAG_CSR_INSTRET) {
                g_last_op_id = OP_CSR_INSTRET;
                diag_step_csr_instret();
            }
            if (diag_flags & DIAG_AMO_D) {
                g_last_op_id = OP_AMO_D;
                diag_step_amo_d(&acc, r, idx);
            }
            if (diag_flags & DIAG_LRSC) {
                g_last_op_id = OP_LRSC;
                diag_step_lrsc(&acc, r, idx);
            }
            if (diag_flags & DIAG_DIV) {
                g_last_op_id = OP_DIV;
                diag_step_div(&acc, r);
            }
            if (diag_flags & DIAG_FP_SINGLE) {
                g_last_op_id = OP_FP_SINGLE;
                diag_step_fp_single(&acc, r);
            }
            if (diag_flags & DIAG_BITMANIP) {
                g_last_op_id = OP_BITMANIP;
                diag_step_bitmanip(&acc, r);
            }
            if (diag_flags & DIAG_FRM) {
                g_last_op_id = OP_FRM;
                diag_step_frm(&acc, r);
            }
            if (diag_flags & DIAG_VECTOR) {
                g_last_op_id = OP_VECTOR;
                diag_step_vector(&acc, r, idx);
            }
        }

        uint64_t w1 = monotonic_ticks_u64();          /* Record the end time of the current window. */
        uint64_t w_ns = w1 - w0;                      /* Compute the elapsed nanoseconds for just this window. */

        if (w_ns > rr.worst_ns) {                     /* Check whether this window is the slowest one seen so far. */
            rr.worst_ns = w_ns;                       /* Save the timing of the slowest window so far. */
            rr.worst_window = (uint32_t)w;            /* Save which window index produced that worst timing. */
        }
    }

    uint64_t total_end = monotonic_ticks_u64();       /* Record the end time of the full workload. */

    rr.total_ns = total_end - total_start;            /* Save the total run time (ns) so the host can compare overall timing behavior across boards. */
    rr.checksum     = acc;                            /* Save the final accumulator as the deterministic data-path summary for this seed/run. */
    rr.flags        = 0;                              /* Leave flags clear for now; TBD */
    rr.last_op_id   = OP_NONE;                        /* A clean run's "last op" is meaningless - explicit, not just relying on the memset above. */

    return rr;                                        /* Return the completed result structure to the caller so it can be formatted into the DONE line. */
}

//============================================================================
//  Main
//============================================================================

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <uart_device>\n", argv[0]);
        fprintf(stderr, "Example: %s /dev/ttyS1\n", argv[0]);
        return 2;
    }

    int fd = open_uart(argv[1]);
    char line[256];

    install_fault_handlers();

    printf("[INFO] runner started on %s\n", argv[1]);
    fflush(stdout);

    for (;;) {
        int n = readline_uart(fd, line, sizeof(line));
        if (n == 0) {
            continue;
        }

        print_visible_line("[RX] ", line);

        /* PING / PONG path */
        if (strcmp(line, "PING\n") == 0 || strcmp(line, "PING\r\n") == 0) {
            write_all(fd, "PONG\n");
            continue;
        }

        /* RUN command: RUN <seed_dec> <steps_dec> [diag_flags_dec] [load_threads_dec]\n
           diag_flags defaults to 0 (DIAG_DEFAULT sentinel, full workload)
           and load_threads defaults to 0 (no extra power-load threads)
           when their fields are absent, which is the normal case for
           every existing caller - see the RUN command doc at the top of
           this file. */
        unsigned seed = 0;
        int steps = 0;
        int diag_flags = 0;
        int load_threads = 0;

        {
            int parsed = sscanf(line, "RUN %u %d %d %d", &seed, &steps, &diag_flags, &load_threads);
            if (parsed == 2) {
                diag_flags = 0;
                load_threads = 0;
            } else if (parsed == 3) {
                load_threads = 0;
            } else if (parsed != 4) {
                printf("[INFO] ignored unrecognized command\n");
                fflush(stdout);
                continue;
            }
        }

        if (steps < 1) {
            steps = 1;
        }

        if (steps > WINDOW_SIZE * MAX_WINDOWS) {
            printf("[WARN] requested steps=%d exceeds cap %d, clamping\n",
                   steps, WINDOW_SIZE * MAX_WINDOWS);
            fflush(stdout);
            steps = WINDOW_SIZE * MAX_WINDOWS;
        }

        if (diag_flags < 0 || (diag_flags & ~(int)DIAG_ALL_BITS) != 0) {
            diag_flags = 0;
        }

        if (load_threads < 0 || load_threads > MAX_LOAD_THREADS) {
            load_threads = 0;
        }

        printf("[RUN] seed=%u steps=%d diag_flags=0x%x load_threads=%d\n",
               (uint32_t)seed, steps, (uint32_t)diag_flags, load_threads);
        fflush(stdout);

        /* Load threads bracket the measured workload below, started just
           before and joined just after it, purely to occupy the board's
           other cores for the power-divergence reward term - see "Power
           Load Threads" above and the RUN command doc at the top of this
           file. They touch no shared state with the measured workload, so
           checksum/total_ns/worst_window/worst_ns are unaffected. */
        pthread_t load_tids[MAX_LOAD_THREADS];
        g_load_stop = 0;
        for (int i = 0; i < load_threads; i++) {
            pthread_create(&load_tids[i], NULL, power_load_thread, NULL);
        }

        run_result_t rr;
        g_fault_flags = 0;
        g_last_op_id = OP_NONE; /* reset alongside g_fault_flags so a stale id from a prior RUN can't leak into one that doesn't fault */
        if (sigsetjmp(g_fault_jmp, 1) != 0) {
            /* Landed here via siglongjmp from fault_signal_handler(): the
               workload below did not complete, so checksum/total_ns/
               worst_window/worst_ns stay at their zeroed defaults and only
               the fault flag(s) (and g_last_op_id, read out below) are
               meaningful for this result. */
            memset(&rr, 0, sizeof(rr));
            rr.flags = (uint32_t)g_fault_flags;
            rr.last_op_id = (uint32_t)g_last_op_id;
            printf("[FAULT] seed=%u flags=0x%x last_op_id=%u\n", (uint32_t)seed, rr.flags, rr.last_op_id);
            fflush(stdout);
        } else {
            rr = workload_windowed((uint32_t)seed, steps, diag_flags);
        }

        /* Unconditional - must run regardless of which branch above was
           taken. A siglongjmp out of the workload on a real fault would
           otherwise skip past a join placed only in the else branch,
           leaving load threads running and leaking across RUN commands. */
        g_load_stop = 1;
        for (int i = 0; i < load_threads; i++) {
            pthread_join(load_tids[i], NULL);
        }

        /* Human-readable local console summary */
        printf(
            "[DONE] seed=%u checksum=%u total_ns=%" PRIu64
            " flags=%u worst_window=%u worst_ns=%" PRIu64 " last_op_id=%u\n",
            (uint32_t)seed,
            rr.checksum,
            rr.total_ns,
            (uint32_t)rr.flags,
            rr.worst_window,
            rr.worst_ns,
            rr.last_op_id
        );
        fflush(stdout);

        /* Machine-readable protocol line back to FPGA/host */
        char out[256];
        snprintf(
            out,
            sizeof(out),
            "DONE %u %u %" PRIu64 " %u %u %" PRIu64 " %u\n",
            (uint32_t)seed,
            rr.checksum,
            rr.total_ns,
            (uint32_t)rr.flags,
            rr.worst_window,
            rr.worst_ns,
            rr.last_op_id
        );

        write_all(fd, out);
    }

    return 0;
}