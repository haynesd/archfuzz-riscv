/*
===============================================================================
File        : rl.h
Language    : C (C11-compatible style)
Target      : Windows host PC
Purpose     : Reinforcement-learning control loop and reward computation

Description
-------------------------------------------------------------------------------
This module contains the logic for the architectural differential fuzzing host. 
It parses DONE lines, computes architectural divergence, combines
that with waveform divergence when available, and drives the UCB-based arm
selection policy.

Design Notes
-------------------------------------------------------------------------------
- The RL layer depends on serial transport for board execution.
- Optional Rigol integration is injected through rigol_config_t.
- The public API below corresponds directly to the host executable modes.
===============================================================================
*/

#ifndef RL_H
#define RL_H

#include "common.h"
#include "rigol.h"
#include "waveform.h"

/*
-------------------------------------------------------------------------------
DIAG_* construct flags
-------------------------------------------------------------------------------
Host-side mirror of the bitmask defined in board/runner.c - must stay in
sync with that file's DIAG_* values, since these are sent over the wire as
the RUN command's diag_flags field. 0 is the reserved
DIAG_DEFAULT sentinel (the normal full workload); any nonzero value is an
explicit bitwise-OR of the flags below. See the RUN command doc at the top
of board/runner.c for full semantics of both fields.
-------------------------------------------------------------------------------
*/
#define DIAG_ALU         (1 << 0)
#define DIAG_MEMORY      (1 << 1)
#define DIAG_AMO         (1 << 2)
#define DIAG_BRANCH      (1 << 3)
#define DIAG_FP          (1 << 4)
#define DIAG_MISALIGN    (1 << 5)
#define DIAG_CSR_CYCLE   (1 << 6)
#define DIAG_CSR_TIME    (1 << 7)
#define DIAG_CSR_INSTRET (1 << 8)
#define DIAG_AMO_D       (1 << 9)  /* 64-bit (.d) AMOs */
#define DIAG_LRSC        (1 << 10) /* lr.w/sc.w + lr.d/sc.d */
#define DIAG_DIV         (1 << 11) /* DIV/DIVU/REM/REMU edge cases */
#define DIAG_FP_SINGLE   (1 << 12) /* single-precision denormal/NaN/rounding-tie */
#define DIAG_BITMANIP    (1 << 13) /* Zbb clz/ctz/cpop/ror */
#define DIAG_FRM         (1 << 14) /* non-default FP rounding mode probe */
#define DIAG_VECTOR      (1 << 15) /* plain RVV vle32.v/vadd.vv/vse32.v - real opcode iff __riscv_vector */

#define DIAG_ALL_BITS (DIAG_ALU | DIAG_MEMORY | DIAG_AMO | DIAG_BRANCH | \
                       DIAG_FP | DIAG_MISALIGN | DIAG_CSR_CYCLE | \
                       DIAG_CSR_TIME | DIAG_CSR_INSTRET | DIAG_AMO_D | \
                       DIAG_LRSC | DIAG_DIV | DIAG_FP_SINGLE | \
                       DIAG_BITMANIP | DIAG_FRM | DIAG_VECTOR)

/*
-------------------------------------------------------------------------------
OP_* opcode-attribution ids
-------------------------------------------------------------------------------
Host-side mirror of the OP_* enum in board/runner.c (same duplication
pattern already used for DIAG_* above) - must stay in sync, since these
values arrive over the wire as the DONE line's last_op_id field. See that
enum's doc comment in runner.c for the dispatch-level-vs-sub-op-id
rationale. rl_op_id_name() translates a value for logging/CSV.
-------------------------------------------------------------------------------
*/
enum {
    OP_NONE = 0,

    OP_ALU, OP_MEMORY, OP_AMO, OP_BRANCH, OP_FP, OP_MISALIGN,
    OP_CSR_CYCLE, OP_CSR_TIME, OP_CSR_INSTRET, OP_AMO_D, OP_LRSC, OP_DIV,
    OP_FP_SINGLE, OP_BITMANIP, OP_FRM, OP_VECTOR,

    OP_AMO_ADD_W, OP_AMO_XOR_W, OP_AMO_AND_W, OP_AMO_OR_W, OP_AMO_SWAP_W,
    OP_AMO_MIN_W, OP_AMO_MAX_W, OP_AMO_MINU_W, OP_AMO_MAXU_W,

    OP_AMO_ADD_D, OP_AMO_XOR_D, OP_AMO_AND_D, OP_AMO_OR_D, OP_AMO_SWAP_D,
    OP_AMO_MIN_D, OP_AMO_MAX_D, OP_AMO_MINU_D, OP_AMO_MAXU_D,

    OP_LR_SC_W, OP_LR_SC_D,

    OP_DIV_S32_ZERO, OP_REM_S32_ZERO, OP_DIVU_ZERO, OP_REMU_ZERO,
    OP_DIV_OVERFLOW, OP_REM_OVERFLOW, OP_DIV_S64_ZERO, OP_REM_S64_ZERO,
    OP_DIVU64_ZERO, OP_REMU64_ZERO, OP_DIV64_OVERFLOW, OP_REM64_OVERFLOW,

    OP_CLZ, OP_CTZ, OP_CPOP, OP_ROR,

    OP_FRM_SET, OP_FRM_COMPUTE, OP_FRM_RESTORE,

    OP_VECTOR_LOAD, OP_VECTOR_ADD, OP_VECTOR_STORE
};

const char *rl_op_id_name(uint32_t op_id);

/* Mirrors MAX_LOAD_THREADS in board/runner.c - the ceiling on how many
   concurrent power-load threads a board will run alongside the measured
   workload. Values above this are clamped to 0 board-side, so the host
   validates against the same bound up front rather than silently sending
   a value the board will just ignore. */
#define RL_MAX_LOAD_THREADS 15

/*
-------------------------------------------------------------------------------
triple_result_t
-------------------------------------------------------------------------------
Aggregates the architectural and waveform results for one seed/steps test case
executed across all boards.

checksum and total_ns are reported by board/runner.c as separate fields
(rather than one XORed "score") specifically so architectural/correctness
divergence (checksum) and pure clock-speed/timing divergence (total_ns) can
be told apart instead of conflated into a single number - three boards
running at different clock speeds will show total_ns differences on
essentially every run regardless of whether the computed result was
actually correct, so that term alone was never a reliable defect signal.

flags is 0 for boards whose runner_c workload/runner.c completed cleanly,
or a bitwise-OR of the board-side FLAG_SIGILL/FLAG_SIGSEGV/FLAG_SIGBUS/
FLAG_SIGFPE bits (see board/runner.c) if the board's kernel delivered a
genuine hardware fault signal partway through the workload - in that case
that board's checksum/total_ns/worst_window/worst_ns are all 0, since the
run did not complete.

A cross-board checksum mismatch is a real, meaningful correctness-divergence
signal - but treat it as a lead, not a conclusion, until the boards' running
binaries are independently confirmed identical (see the diag_mode
investigation note in board/runner.c for a case where an apparent 100%
divergence across 944782 campaign rows turned out to be board 0 silently
running stale code, not an architectural difference).
-------------------------------------------------------------------------------
*/
typedef struct {
    uint32_t seed;
    int steps;
    uint32_t checksum[RL_BOARD_COUNT];
    uint64_t total_ns[RL_BOARD_COUNT]; /* wall-clock nanoseconds for the whole run; not a CPU cycle count */
    uint32_t flags[RL_BOARD_COUNT];
    uint32_t worst_window[RL_BOARD_COUNT];
    uint64_t worst_ns[RL_BOARD_COUNT]; /* wall-clock nanoseconds for the worst window; not a CPU cycle count */
    uint32_t last_op_id[RL_BOARD_COUNT]; /* OP_NONE unless flags[i] != 0 - see board/runner.c's OP_* enum */
    wave_metrics_t wave[RL_BOARD_COUNT];
    bool done[RL_BOARD_COUNT];
    bool ok;
} triple_result_t;

/*
-------------------------------------------------------------------------------
rl_arm_t
-------------------------------------------------------------------------------
Represents one "arm" in the bandit problem.

In this system, an arm corresponds to:
  a specific workload configuration (e.g., a specific step count)

Each arm tracks how well that configuration performs in terms of producing
useful fuzzing signals.

Parameters:
  steps       - the step count or other workload parameter associated with this arm.
  pulls       - how many times this arm has been selected and executed.
  mean_reward - the average reward observed from this arm so far.
-------------------------------------------------------------------------------
*/
typedef struct {
    int steps;
    uint64_t pulls;
    double mean_reward;
} rl_arm_t;

/*
-------------------------------------------------------------------------------
rl_parse_done_line
-------------------------------------------------------------------------------
Parses one board DONE response into the aggregate result structure.

Parameters:
  line        - raw DONE line received from the board path.
  board_index - board index associated with this line.
  result      - aggregate result structure to update.

Returns:
  true  - line parsed successfully.
  false - line did not match the expected DONE format.
-------------------------------------------------------------------------------
*/
bool rl_parse_done_line(const char *line, int board_index, triple_result_t *result);

/*
-------------------------------------------------------------------------------
rl_compute_digital_divergence
-------------------------------------------------------------------------------
Computes the architectural-only divergence score for a completed triplet.

Parameters:
  result     - aggregate triplet result.
  skip_board - board index to exclude from every pairwise comparison, or -1
               to compare all RL_BOARD_COUNT boards as usual.

Returns:
  Architectural divergence scalar.
-------------------------------------------------------------------------------
*/
double rl_compute_digital_divergence(const triple_result_t *result, int skip_board);

/*
-------------------------------------------------------------------------------
rl_compute_combined_reward
-------------------------------------------------------------------------------
Combines architectural divergence with optional waveform divergence.

Parameters:
  result       - aggregate triplet result.
  wave_summary - optional waveform differential summary, or NULL.
  skip_board   - board index to exclude from every pairwise comparison, or -1
                 to compare all RL_BOARD_COUNT boards as usual.

Returns:
  Combined reward value used by the bandit policy.
-------------------------------------------------------------------------------
*/
double rl_compute_combined_reward(const triple_result_t *result, const wave_diff_summary_t *wave_summary, int skip_board);

/*
-------------------------------------------------------------------------------
rl_compute_construct_divergence
-------------------------------------------------------------------------------
Like rl_compute_digital_divergence, but deliberately excludes D_timing and
D_power (the window_bonus/worst_ns term and the caller-side RL_GAMMA*wave
term) - alpha*D_semantic + delta*D_fault only.

Exists for the construct-selection bandit (see adaptive_diag in
rl_run_options_t below): D_timing is dominated by routine cross-board
clock-speed skew that grows with run duration regardless of which DIAG_*
construct is under test, and D_power needs a captured waveform at all. Both
would swamp the one signal that actually indicates a construct is worth
revisiting - a genuine checksum divergence or fault - exactly the failure
mode that left the main step-count bandit converging on "run longest"
instead of anything construct-specific. The step-count bandit still uses
the full rl_compute_combined_reward; only construct selection uses this.

Parameters:
  result     - aggregate triplet result.
  skip_board - board index to exclude from every pairwise comparison, or -1.

Returns:
  alpha*D_semantic + delta*D_fault.
-------------------------------------------------------------------------------
*/
double rl_compute_construct_divergence(const triple_result_t *result, int skip_board);

/*
-------------------------------------------------------------------------------
rl_choose_ucb_arm
-------------------------------------------------------------------------------
Selects the next arm (configuration) to run using the UCB1 algorithm.

This is the "decision engine" of the Architecture Fuzzing Board Process (AFBP).
Answering which workload configuration should be tested next.

UCB formula:
  value = mean_reward + reward_scale * exploration_bonus

Where:
  - mean_reward   = how good this arm has been so far
  - bonus         = classic UCB1 term, sqrt(2*ln(total_pulls)/pulls);
                    encourages trying less-tested arms
  - reward_scale  = average magnitude of the arms' own observed mean
                    rewards. Classic UCB1 assumes rewards roughly in
                    [0,1]; this system's rewards are raw divergence
                    magnitudes (often in the hundreds of thousands), so
                    the bonus is rescaled to that magnitude - otherwise
                    it is negligible next to mean_reward and the bandit
                    stops meaningfully exploring after each arm's first
                    pull.

This ensures:
  - High-performing configs are reused
  - Under-tested configs are still explored

Parameters:
  arms      - array of arm descriptors.
  arm_count - number of valid entries in arms.

Returns:
  Index of the selected arm.
-------------------------------------------------------------------------------
*/
int rl_choose_ucb_arm(rl_arm_t *arms, int arm_count);

/*
-------------------------------------------------------------------------------
rl_update_arm
-------------------------------------------------------------------------------
Updates one arm with an observed reward using an incremental running mean.

Parameters:
  arm    - arm to update.
  reward - observed reward from the most recent run.
-------------------------------------------------------------------------------
*/
void rl_update_arm(rl_arm_t *arm, double reward);

/*
-------------------------------------------------------------------------------
rl_mode_ping
-------------------------------------------------------------------------------
Implements the executable's ping mode.

Parameters:
  com_port    - COM port name.
  board_index - board to ping.

Returns:
  Process-style status code.
-------------------------------------------------------------------------------
*/
int rl_mode_ping(const char *com_port, int board_index);

/*
-------------------------------------------------------------------------------
rl_mode_run1
-------------------------------------------------------------------------------
Implements the executable's single-run validation mode.

Parameters:
  com_port       - COM port name.
  board_index    - board to exercise.
  seed           - deterministic workload seed.
  steps          - workload length or stress parameter.
  diag_flags     - 0 for the normal full workload (DIAG_DEFAULT sentinel),
                   or an explicit bitwise-OR of the DIAG_* construct flags
                   to bisect a cross-board checksum divergence down to a
                   specific construct (see the RUN command doc at the top
                   of board/runner.c). Only this manual single-run mode and
                   rl_mode_diag can send nonzero flags; the rl/rl_scope
                   bandit loop always runs diag_flags 0.
  load_threads   - 0 (no extra threads) or the number of concurrent
                   CPU-bound power-load threads the board should run
                   alongside the measured workload, to make the board's
                   power draw large enough to resolve on the shunt/scope -
                   see board/runner.c's RUN command doc.

Returns:
  Process-style status code.
-------------------------------------------------------------------------------
*/
int rl_mode_run1(const char *com_port, int board_index, uint32_t seed, int steps, int diag_flags, int load_threads);

/*
-------------------------------------------------------------------------------
rl_run_options_t
-------------------------------------------------------------------------------
Optional experiment-control settings for rl_mode_loop, layered on top of the
required com_port/seed range/rigol arguments so campaigns are reproducible and
can survive being killed and restarted.

Fields:
  rng_seed           - master seed for the deterministic seed-selection PRNG.
                        0 means "derive a seed from the current time" (the
                        previous, non-reproducible default behavior).
  results_path       - optional path to a CSV file that receives one row per
                        completed iteration, or NULL to disable.
  checkpoint_path    - optional path used to persist/restore bandit arm
                        statistics so a long campaign can resume after being
                        interrupted, or NULL to disable.
  checkpoint_interval - number of iterations between checkpoint writes.
                        Ignored when checkpoint_path is NULL.
  skip_board          - board index to exclude entirely (not run, not
                         compared) for this session, or -1 to run and
                         compare all RL_BOARD_COUNT boards as usual. Useful
                         for continuing to collect data from known-good
                         boards while a specific board's link is being
                         debugged separately.
  board_delay_ms      - milliseconds to pause before addressing each board
                         within an iteration, or 0 for no delay (back to
                         back, as fast as possible). Diagnostic knob for
                         testing whether a board's link is being disturbed
                         by insufficient settling time after the previous
                         board's activity (e.g. a shared power rail not
                         having fully settled) rather than a wiring fault.
  dump_waveform_dir    - optional directory to receive raw per-channel
                         waveform samples (time_s,volts CSV, one file per
                         board per dumped iteration), or NULL to disable.
                         Only meaningful with a Rigol config (rl_scope).
                         This is a diagnostic escape hatch: normal operation
                         only ever sees the reduced scalar metrics
                         (energy/peak/rms/etc.) baked into the results CSV,
                         which makes it impossible to visually confirm a
                         capture is actually a real workload-driven current
                         burst rather than noise or a misaligned window.
                         Dumping a handful of raw traces lets you plot them
                         directly and check for a visible step at the
                         trigger, held for roughly the run's total_ns, then
                         a step back to baseline.
  dump_waveform_count  - number of iterations' worth of raw waveforms to
                         dump before dumping stops (to avoid an unbounded
                         diagnostic run filling the disk). Ignored when
                         dump_waveform_dir is NULL. 0 with a non-NULL dir
                         defaults to 5 iterations.
  diag_flags           - 0 (default) sends the normal full workload via
                         serial_send_run, identical to every prior release
                         of this loop. Nonzero routes every RUN command
                         through serial_send_run_diag instead, so a live
                         campaign can be deliberately driven with an
                         explicit DIAG_* bitmask from board/runner.c (e.g.
                         DIAG_CSR_CYCLE|DIAG_CSR_TIME|DIAG_CSR_INSTRET, the
                         confirmed-reproducible CSR-read fault) purely to
                         validate that the reward/bandit pipeline reacts
                         correctly to a real divergence - never intended
                         for an actual overnight research campaign, which
                         should always leave this at 0.
  load_threads         - 0 (default) sends RUN commands unchanged. Nonzero
                         routes every RUN command through
                         serial_send_run_power instead, telling each board
                         to run that many extra CPU-bound threads
                         concurrently with the measured workload - see
                         board/runner.c's RUN command doc. Exists because a
                         single measured core's current draw is too small
                         a fraction of total board power to resolve on the
                         shunt/scope used for the D_power reward term; a
                         sustained multi-core load (proven experimentally
                         against stress-ng --cpu N) is. Forced uniformly
                         across whichever arm the bandit picks, the same
                         way diag_flags is - not part of arm identity.
  adaptive_diag        - false (default): diag_flags above is a single fixed
                         value forced for the whole session, exactly as
                         before. true: diag_flags is ignored (must be 0) and
                         a second, independent UCB1 bandit - one arm per
                         DIAG_* construct plus a DEFAULT arm (0, the normal
                         combined workload) - picks which construct runs
                         each iteration, the same way the existing bandit
                         picks step count. This is what lets a real overnight
                         campaign actually reach CSR/FP/misalign instead of
                         only ever running DIAG_DEFAULT: previously diag_flags
                         was campaign-wide and fixed at 0 for every normal
                         run, so those constructs were structurally
                         unreachable no matter how long the campaign ran or
                         how well the step-count bandit converged. The
                         construct bandit is updated with
                         rl_compute_construct_divergence (semantic+fault
                         only), not the full combined reward, so cross-board
                         clock skew can't starve a rare construct the way it
                         dominated step-count selection. A fixed fraction of
                         iterations (RL_DIAG_EXPLORE_EPSILON in rl.c) are
                         forced to a uniformly random construct arm instead
                         of UCB1's argmax, so a confirmed high-reward arm
                         (e.g. a reproducible SIGILL fault) can't fully
                         starve exploration of the remaining constructs for
                         the rest of a long campaign.
  random_diag          - false (default). true: like adaptive_diag, a second
                         bandit's worth of construct selection happens every
                         iteration (diag_flags must be 0), but both the
                         construct arm and the step-count arm are drawn
                         uniformly at random instead of via UCB1, and
                         retirement/the 15% epsilon slice are bypassed
                         entirely (every arm, including an already-confirmed
                         one, stays equally likely forever). Exists purely as
                         an ablation baseline - same reward computation, same
                         incident/bisection/attribution pipeline, same wire
                         protocol, only the selection POLICY differs - so a
                         campaign run with this flag is directly comparable
                         to one run with --adaptive-diag on the same rig.
                         Mutually exclusive with --adaptive-diag and
                         --diag-flags.
-------------------------------------------------------------------------------
*/
typedef struct {
    uint32_t rng_seed;
    const char *results_path;
    const char *checkpoint_path;
    int checkpoint_interval;
    int skip_board;
    int board_delay_ms;
    const char *dump_waveform_dir;
    int dump_waveform_count;
    int diag_flags;
    int load_threads;
    bool adaptive_diag;
    bool random_diag;
} rl_run_options_t;

/*
-------------------------------------------------------------------------------
rl_mode_loop
-------------------------------------------------------------------------------
Implements the continuous RL loop. When a Rigol configuration is provided and
enabled, each board execution is followed by a waveform capture.

Parameters:
  com_port - COM port name.
  seed_lo  - inclusive lower seed bound.
  seed_hi  - inclusive upper seed bound.
  rigol    - optional Rigol capture configuration, or NULL.
  options  - optional experiment-control settings, or NULL to use defaults
             (time-derived RNG seed, no results CSV, no checkpointing).

Returns:
  Process-style status code. The loop is normally continuous until terminated.
-------------------------------------------------------------------------------
*/
int rl_mode_loop(const char *com_port,
                 uint32_t seed_lo,
                 uint32_t seed_hi,
                 const rigol_config_t *rigol,
                 const rl_run_options_t *options);

/*
-------------------------------------------------------------------------------
rl_diag_arm_t
-------------------------------------------------------------------------------
One arm in the category-bisecting bandit used by rl_mode_diag(). Unlike
rl_arm_t (which explores step counts), each arm here is a single DIAG_*
construct tested in isolation at a fixed step count - so the bandit
explores *which construct* correlates with divergence, the same way the
main campaign explores *how long* to run.
-------------------------------------------------------------------------------
*/
typedef struct {
    int diag_flags;
    const char *name;
    uint64_t pulls;
    double mean_reward;
} rl_diag_arm_t;

/*
-------------------------------------------------------------------------------
rl_diag_options_t
-------------------------------------------------------------------------------
Experiment-control settings specific to rl_mode_diag(), layered the same
way rl_run_options_t is for rl_mode_loop().

Fields:
  rng_seed          - master seed for the deterministic seed-selection PRNG.
                       0 means "derive a seed from the current time".
  results_path      - optional path to a CSV file that receives one row per
                       completed iteration, or NULL to disable.
  steps             - fixed step count used for every arm (the category
                       bandit does not also explore step count).
-------------------------------------------------------------------------------
*/
typedef struct {
    uint32_t rng_seed;
    const char *results_path;
    int steps;
} rl_diag_options_t;

/*
-------------------------------------------------------------------------------
rl_mode_diag
-------------------------------------------------------------------------------
Implements the category-bisecting bandit mode: explores which single
DIAG_* construct correlates with cross-board divergence, using the same
reward/UCB machinery as rl_mode_loop (rl_parse_done_line,
rl_compute_digital_divergence, rl_choose_ucb_arm, rl_update_arm) but with
rl_diag_arm_t arms instead of step-count arms. Intended for bisecting a
suspected real divergence down to a specific construct - kept entirely
separate from rl_mode_loop so the real research campaign's arm space,
checkpoint format, and CSV schema are never touched by this mode's
existence.

Parameters:
  com_port - COM port name.
  seed_lo  - inclusive lower seed bound.
  seed_hi  - inclusive upper seed bound.
  options  - optional experiment-control settings, or NULL to use defaults
             (time-derived RNG seed, no results CSV, steps=1024).

Returns:
  Process-style status code. The loop is normally continuous until terminated.
-------------------------------------------------------------------------------
*/
int rl_mode_diag(const char *com_port,
                 uint32_t seed_lo,
                 uint32_t seed_hi,
                 const rl_diag_options_t *options);

#endif
