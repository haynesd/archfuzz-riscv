#define _CRT_SECURE_NO_WARNINGS
#include "rl.h"

#include "serial.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

/*
-------------------------------------------------------------------------------
Seed-selection PRNG
-------------------------------------------------------------------------------
Windows rand()/RAND_MAX is capped at 32767 (on both MSVC and MinGW). Any seed
range wider than that (e.g. "rl COM5 16 65536", the value used in the README
example) silently drops the seeds above RAND_MAX from ever being selected by
`rand() % span`, halving the effective seed-space coverage of a campaign with
no error or warning. This xorshift32 generator has full 32-bit range and is
explicitly seeded so a campaign can also be reproduced via --rng-seed.
-------------------------------------------------------------------------------
*/
static uint32_t rl_rng_next(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

/*
-------------------------------------------------------------------------------
Reward function coefficients
-------------------------------------------------------------------------------
Named to match the formal reward function documented in README.md:
  R = alpha*D_semantic + beta*D_timing + gamma*D_power + delta*D_fault
Centralizing them here makes the mapping from the paper's formula to this
implementation explicit and gives a single place to change for future
ablation experiments. Values are chosen to reproduce the magnitudes used
before this was split out (checksum/1000, +1e6 per fault, +2e5 window-location
mismatch, wave divergence * 1000).

D_semantic is computed from checksum, not the old combined "score" field -
board/runner.c now reports checksum and total_ns as separate DONE fields
instead of XORing them together, so this term reflects actual
architectural/correctness divergence rather than being polluted by
clock-speed differences between boards (which alone would make it nonzero
on nearly every run).

D_fault (delta term) is driven by board/runner.c's on-board SIGILL/SIGSEGV/
SIGBUS/SIGFPE handling: a board whose kernel delivers one of those signals
mid-workload reports a nonzero flags value instead of crashing silently,
and this term rewards that heavily (+1e6) since it is the strongest
possible defect signal this system can produce.

D_timing/D_power rebalance (2026-09-28): an overnight campaign
(overnight_9_27_2026.csv, 10950 rows) showed reward was almost entirely
driven by raw worst_ns deltas - board-to-board clock-speed skew alone
routinely put those in the hundreds of thousands to low millions of
nanoseconds, since worst_ns is raw wall-clock time with no normalization,
unlike D_semantic which already divides checksum delta by 1000. That
drowned out D_power, whose gamma*grand_total term topped out around 8-9k
(RL_GAMMA=1000 times a scalar+trace total bounded near ~12-13) and could
never move reward relative to timing spikes 100-1000x larger. Fixed two
ways: RL_TIMING_NS_SCALE normalizes worst_ns deltas the same way
D_semantic already normalizes checksum deltas, and RL_GAMMA is raised
now that waveform_subtract_baseline() (see waveform.c) removes each
channel's fixed DC offset before comparison, giving D_power more real
dynamic range to reward instead of sitting near a saturated ceiling.
Both are starting points - retune against a fresh campaign's reward/digital
distribution once baseline-subtracted wave data is available.
-------------------------------------------------------------------------------
*/
#define RL_ALPHA 1.0     /* D_semantic weight */
#define RL_BETA  1.0     /* D_timing weight   */
#define RL_GAMMA 20000.0 /* D_power weight    */
#define RL_DELTA 1.0     /* D_fault weight    */
#define RL_TIMING_NS_SCALE 1000.0 /* worst_ns delta divisor, mirrors D_semantic's checksum/1000 */

/*
 * Power-anomaly reward (2026-11-01): adaptive_diag's construct bandit
 * (rl_compute_construct_divergence) deliberately excludes D_power because
 * its raw magnitude is dominated by the persistent board0-vs-others power
 * offset found during the campaign-wide power audit - rewarding raw
 * wave_pairXY would make every construct look equally "powerful" and add
 * noise, not signal. Instead each construct arm keeps a running
 * mean/variance (Welford) of its own wave_pairXY history
 * (rl_power_baseline_t/rl_power_zscore_and_update below), and only the
 * *excess* over that construct's own baseline - a z-score - earns reward.
 * RL_ZETA is the same order of magnitude as RL_GAMMA since both ultimately
 * weight a power-divergence term, but the z-score excess is a small,
 * roughly-unitless number (a few, once past RL_POWER_ZSCORE_THRESHOLD),
 * not a raw wave_pairXY magnitude, so the resulting reward bump sits well
 * below a confirmed fault's +1e6 - enough to pull UCB1 toward a construct
 * showing an unusual power signature without it masquerading as a fault.
 */
#define RL_ZETA 20000.0              /* power-anomaly weight, see above */
#define RL_POWER_ZSCORE_THRESHOLD 3.0 /* z above which excess starts counting */

/*
 * Found 2026-11-25: RL_ZETA*excess (above) was being folded into
 * construct_reward on the raw single-sample z-score, before any
 * replication check at all - the exact same "one lucky/unlucky reading
 * permanently biases mean_reward" failure mode RL_DIAG_EXPLORE_EPSILON
 * was added to contain for d_fault. The investigation gate below
 * (RL_POWER_BISECT_TRIGGER_ZSCORE/RL_POWER_REPLICATE_TRIALS) only
 * guards whether a full bisection launches; it did nothing to stop a
 * transient spike that never clears that higher bar - like the
 * documented z=8.98 case that didn't reproduce on replay - from still
 * landing in the bandit's reward history every time the lower bar (3.0)
 * is crossed. RL_POWER_REWARD_CONFIRM_TRIALS gates the reward itself:
 * a few cheap replication probes, scored against the same frozen
 * baseline_snapshot, must show a strict majority still elevated before
 * excess is allowed to touch construct_reward. Deliberately smaller
 * than RL_POWER_REPLICATE_TRIALS - this guards one reward credit, not a
 * multi-minute incident investigation - and, like every other
 * replication probe in this file, never folds into the live
 * power_baseline[].
 */
#define RL_POWER_REWARD_CONFIRM_TRIALS 3

/*
 * A power anomaly big enough to trigger a full replication+bisection
 * investigation needs a much stricter bar than the reward-bonus
 * threshold above: each probe in that investigation costs a full Rigol
 * scope capture (~10-15s observed), so a full descent + confirmation
 * trials costs roughly 2-3 minutes versus seconds for a digital
 * incident. Seen exactly once (z=8.98) in a 12-hour/3952-iteration
 * campaign on 2026-11-02 that did not reproduce on replay - the concrete
 * argument for gating this on a high trigger threshold plus a
 * replication majority (RL_POWER_REPLICATE_TRIALS below) before
 * committing to a full investigation, not a single reading.
 */
#define RL_POWER_BISECT_TRIGGER_ZSCORE 6.0
#define RL_POWER_REPLICATE_TRIALS 5 /* matches RL_BISECT_REPRO_TRIALS for consistency */

/*
 * v3.0 (2026-11-29): RL_ZETA*excess (used unshaped below in earlier
 * versions) pays the same reward per unit of z-score regardless of how
 * close that z-score is to RL_POWER_BISECT_TRIGGER_ZSCORE. Observed in
 * adaptive_run2_2026-11-28: MISALIGN's z plateaued around 4-5 - confirmed,
 * real, but never close to the 6.0 investigation trigger - and absorbed
 * ~75% of all construct-bandit pulls for the rest of the run, starving
 * everything else. rl_power_reward_shape() keeps reward small while a
 * construct sits in that "confirmed but plateaued" zone and ramps it up
 * steeply only as z approaches the trigger, so UCB1 is pulled toward
 * constructs actually closing in on a real investigation rather than ones
 * that found a comfortable, uninformative mid-range z. Above the trigger
 * itself the shaping is linear, same as the old unshaped behavior - this
 * only changes the climb toward RL_POWER_BISECT_TRIGGER_ZSCORE, not
 * anything past it.
 */
static double rl_power_reward_shape(double excess) {
    double span = RL_POWER_BISECT_TRIGGER_ZSCORE - RL_POWER_ZSCORE_THRESHOLD;
    if (excess <= 0.0 || span <= 0.0) {
        return 0.0;
    }
    if (excess >= span) {
        return span + (excess - span);
    }
    double t = excess / span;
    return span * t * t * t;
}

/*
 * v3.0 (2026-11-29): paid once per genuinely-confirmed incident - either a
 * digital bisection that actually ran (not a cheap skipped(confirmed) re-
 * hit) or a power-triggered investigation that passed both replication and
 * bisection - on top of whatever per-sample reward already applies. Before
 * this, confirming a real incident earned a construct no more reward than
 * one large sample already had, so nothing pushed UCB1 to keep favoring a
 * construct that's actively producing confirmable incidents over one
 * that's merely noisy. Scaled well above RL_ZETA times
 * rl_power_reward_shape's ceiling (RL_ZETA * the threshold-to-trigger span)
 * so a real confirmation clearly outweighs accumulated plateau noise, but
 * far below a fault's ~1e6/board scale so it never reads as equivalent to
 * an architectural fault. Applied via an extra rl_diag_update_arm() call
 * (not folded into construct_reward) since confirmation happens in code
 * that runs after this iteration's one regular update - this means the
 * bonus counts as one extra pull on construct_pulls, a known, deliberately
 * accepted side effect of keeping this change small rather than
 * restructuring the main loop's update ordering.
 */
#define RL_FINDING_BONUS 200000.0

/*
 * Fraction of adaptive_diag iterations forced to a uniformly random
 * construct arm instead of UCB1's argmax. d_fault (+1e6/board) is so much
 * larger than any divergence-free arm's reward that once the construct
 * bandit finds a reproducible fault (confirmed 2026-10-30: CSR_CYCLE and
 * CSR_INSTRET reliably SIGILL on boards 0/1), pure UCB1 exploits it on
 * ~99.7% of iterations and effectively stops revisiting the other 8
 * constructs for the rest of a multi-day campaign - correct bandit
 * behavior given the reward signal, but it means a second, rarer bug
 * living in an unrelated construct would never be found. This floor
 * guarantees every arm keeps getting sampled regardless of how lopsided
 * the reward distribution gets.
 */
#define RL_DIAG_EXPLORE_EPSILON 0.15

bool rl_parse_done_line(const char *line, int board_index, triple_result_t *result) {
    unsigned seed = 0;
    unsigned checksum = 0;
    unsigned long long total_ns = 0;
    unsigned flags = 0;
    unsigned worst_window = 0;
    unsigned long long worst_ns = 0;
    unsigned last_op_id = 0;

    if (!line || !result || board_index < 0 || board_index >= RL_BOARD_COUNT) {
        return false;
    }

    int matched = sscanf(line,
                         "DONE %u %u %llu %u %u %llu %u",
                         &seed,
                         &checksum,
                         &total_ns,
                         &flags,
                         &worst_window,
                         &worst_ns,
                         &last_op_id);
    if (matched != 7) {
        return false;
    }

    result->seed = seed;
    result->checksum[board_index] = checksum;
    result->total_ns[board_index] = (uint64_t)total_ns;
    result->flags[board_index] = flags;
    result->worst_window[board_index] = worst_window;
    result->worst_ns[board_index] = (uint64_t)worst_ns;
    result->last_op_id[board_index] = last_op_id;
    result->done[board_index] = true;
    result->ok = result->done[0] && result->done[1] && result->done[2];
    return true;
}

const char *rl_op_id_name(uint32_t op_id) {
    switch (op_id) {
        case OP_NONE: return "NONE";
        case OP_ALU: return "ALU";
        case OP_MEMORY: return "MEMORY";
        case OP_AMO: return "AMO";
        case OP_BRANCH: return "BRANCH";
        case OP_FP: return "FP";
        case OP_MISALIGN: return "MISALIGN";
        case OP_CSR_CYCLE: return "CSR_CYCLE";
        case OP_CSR_TIME: return "CSR_TIME";
        case OP_CSR_INSTRET: return "CSR_INSTRET";
        case OP_AMO_D: return "AMO_D";
        case OP_LRSC: return "LRSC";
        case OP_DIV: return "DIV";
        case OP_FP_SINGLE: return "FP_SINGLE";
        case OP_BITMANIP: return "BITMANIP";
        case OP_FRM: return "FRM";
        case OP_VECTOR: return "VECTOR";
        case OP_AMO_ADD_W: return "AMO_ADD_W";
        case OP_AMO_XOR_W: return "AMO_XOR_W";
        case OP_AMO_AND_W: return "AMO_AND_W";
        case OP_AMO_OR_W: return "AMO_OR_W";
        case OP_AMO_SWAP_W: return "AMO_SWAP_W";
        case OP_AMO_MIN_W: return "AMO_MIN_W";
        case OP_AMO_MAX_W: return "AMO_MAX_W";
        case OP_AMO_MINU_W: return "AMO_MINU_W";
        case OP_AMO_MAXU_W: return "AMO_MAXU_W";
        case OP_AMO_ADD_D: return "AMO_ADD_D";
        case OP_AMO_XOR_D: return "AMO_XOR_D";
        case OP_AMO_AND_D: return "AMO_AND_D";
        case OP_AMO_OR_D: return "AMO_OR_D";
        case OP_AMO_SWAP_D: return "AMO_SWAP_D";
        case OP_AMO_MIN_D: return "AMO_MIN_D";
        case OP_AMO_MAX_D: return "AMO_MAX_D";
        case OP_AMO_MINU_D: return "AMO_MINU_D";
        case OP_AMO_MAXU_D: return "AMO_MAXU_D";
        case OP_LR_SC_W: return "LR_SC_W";
        case OP_LR_SC_D: return "LR_SC_D";
        case OP_DIV_S32_ZERO: return "DIV_S32_ZERO";
        case OP_REM_S32_ZERO: return "REM_S32_ZERO";
        case OP_DIVU_ZERO: return "DIVU_ZERO";
        case OP_REMU_ZERO: return "REMU_ZERO";
        case OP_DIV_OVERFLOW: return "DIV_OVERFLOW";
        case OP_REM_OVERFLOW: return "REM_OVERFLOW";
        case OP_DIV_S64_ZERO: return "DIV_S64_ZERO";
        case OP_REM_S64_ZERO: return "REM_S64_ZERO";
        case OP_DIVU64_ZERO: return "DIVU64_ZERO";
        case OP_REMU64_ZERO: return "REMU64_ZERO";
        case OP_DIV64_OVERFLOW: return "DIV64_OVERFLOW";
        case OP_REM64_OVERFLOW: return "REM64_OVERFLOW";
        case OP_CLZ: return "CLZ";
        case OP_CTZ: return "CTZ";
        case OP_CPOP: return "CPOP";
        case OP_ROR: return "ROR";
        case OP_FRM_SET: return "FRM_SET";
        case OP_FRM_COMPUTE: return "FRM_COMPUTE";
        case OP_FRM_RESTORE: return "FRM_RESTORE";
        case OP_VECTOR_LOAD: return "VECTOR_LOAD";
        case OP_VECTOR_ADD: return "VECTOR_ADD";
        case OP_VECTOR_STORE: return "VECTOR_STORE";
        default: return "UNKNOWN";
    }
}

double rl_compute_digital_divergence(const triple_result_t *result, int skip_board) {
    double d_semantic = 0.0;
    double timing_ns_term = 0.0;

    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        for (int j = i + 1; j < RL_BOARD_COUNT; ++j) {
            if (j == skip_board) {
                continue;
            }
            d_semantic += fabs((double)result->checksum[i] - (double)result->checksum[j]);
            timing_ns_term += fabs((double)result->worst_ns[i] - (double)result->worst_ns[j]);
        }
    }
    d_semantic /= 1000.0;
    timing_ns_term /= RL_TIMING_NS_SCALE;

    double d_fault = 0.0;
    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        if (result->flags[i] != 0) {
            d_fault += 1e6;
        }
    }

    double window_bonus = 0.0;
    {
        int first_window = -1;
        bool mismatch = false;
        for (int i = 0; i < RL_BOARD_COUNT; ++i) {
            if (i == skip_board) {
                continue;
            }
            if (first_window < 0) {
                first_window = (int)result->worst_window[i];
            } else if (result->worst_window[i] != (uint32_t)first_window) {
                mismatch = true;
            }
        }
        if (mismatch) {
            window_bonus = 2e5;
        }
    }

    double d_timing = timing_ns_term + window_bonus;

    return (RL_ALPHA * d_semantic) + (RL_BETA * d_timing) + (RL_DELTA * d_fault);
}

double rl_compute_combined_reward(const triple_result_t *result, const wave_diff_summary_t *wave_summary, int skip_board) {
    double reward = rl_compute_digital_divergence(result, skip_board);
    if (wave_summary && wave_summary->valid) {
        reward += RL_GAMMA * wave_summary->grand_total;
    }
    return reward;
}

double rl_compute_construct_divergence(const triple_result_t *result, int skip_board) {
    double d_semantic = 0.0;
    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        for (int j = i + 1; j < RL_BOARD_COUNT; ++j) {
            if (j == skip_board) {
                continue;
            }
            d_semantic += fabs((double)result->checksum[i] - (double)result->checksum[j]);
        }
    }
    d_semantic /= 1000.0;

    double d_fault = 0.0;
    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        if (result->flags[i] != 0) {
            d_fault += 1e6;
        }
    }

    return (RL_ALPHA * d_semantic) + (RL_DELTA * d_fault);
}

int rl_choose_ucb_arm(rl_arm_t *arms, int arm_count) {
    uint64_t total_pulls = 0;
    for (int i = 0; i < arm_count; ++i) {
        total_pulls += arms[i].pulls;
    }

    for (int i = 0; i < arm_count; ++i) {
        if (arms[i].pulls == 0) {
            return i;
        }
    }

    /*
     * Classic UCB1's exploration bonus assumes rewards normalized to roughly
     * [0,1]; this system's rewards are raw divergence magnitudes, routinely
     * in the hundreds of thousands. Left unscaled, the bonus is negligible
     * next to mean_reward and the bandit degenerates into "whichever arm
     * got a lucky reward on its first pull, forever" - it stops exploring
     * in practice after the initial one-pull-per-arm round. Scale the bonus
     * to the same order of magnitude as the rewards actually being seen,
     * using the arms' own observed means as that scale reference.
     */
    double reward_scale = 0.0;
    for (int i = 0; i < arm_count; ++i) {
        reward_scale += fabs(arms[i].mean_reward);
    }
    reward_scale /= (double)arm_count;
    if (reward_scale < 1.0) {
        reward_scale = 1.0;
    }

    double best_value = -1e300;
    int best_index = 0;

    for (int i = 0; i < arm_count; ++i) {
        double bonus = reward_scale * sqrt(2.0 * log((double)total_pulls) / (double)arms[i].pulls);
        double value = arms[i].mean_reward + bonus;
        if (value > best_value) {
            best_value = value;
            best_index = i;
        }
    }

    return best_index;
}

void rl_update_arm(rl_arm_t *arm, double reward) {
    arm->pulls++;
    double alpha = 1.0 / (double)arm->pulls;
    arm->mean_reward = (1.0 - alpha) * arm->mean_reward + alpha * reward;
}

static bool rl_read_one_response(serial_t *serial, char *line, int line_size) {
    return serial_read_line(serial, line, line_size);
}

int rl_mode_ping(const char *com_port, int board_index) {
    serial_t serial = serial_open(com_port);
    char line[512];

    serial_send_ping(&serial, board_index);

    while (true) {
        if (!rl_read_one_response(&serial, line, (int)sizeof(line))) {
            continue;
        }

        if (strncmp(line, "PONG", 4) == 0) {
            rl_log_message(RL_LOG_INFO, "[OK] Received PONG from board %d", board_index);
            serial_close(&serial);
            return 0;
        }

        if (strcmp(line, "T\n") == 0 || strcmp(line, "T\r\n") == 0) {
            rl_log_message(RL_LOG_ERROR, "[FAIL] Timeout waiting for board %d", board_index);
            serial_close(&serial);
            return 1;
        }
    }
}

int rl_mode_run1(const char *com_port, int board_index, uint32_t seed, int steps, int diag_flags, int load_threads) {
    serial_t serial = serial_open(com_port);
    char line[512];

    if (load_threads != 0) {
        serial_send_run_power(&serial, board_index, seed, steps, diag_flags, load_threads);
    } else if (diag_flags != 0) {
        serial_send_run_diag(&serial, board_index, seed, steps, diag_flags);
    } else {
        serial_send_run(&serial, board_index, seed, steps);
    }

    while (true) {
        if (!rl_read_one_response(&serial, line, (int)sizeof(line))) {
            continue;
        }

        if (strncmp(line, "DONE", 4) == 0) {
            rl_log_message(RL_LOG_INFO, "[OK] Single run completed on board %d", board_index);
            serial_close(&serial);
            return 0;
        }

        if (strcmp(line, "T\n") == 0 || strcmp(line, "T\r\n") == 0) {
            rl_log_message(RL_LOG_ERROR, "[FAIL] Timeout waiting for board %d", board_index);
            serial_close(&serial);
            return 1;
        }
    }
}

/*
-------------------------------------------------------------------------------
Results CSV
-------------------------------------------------------------------------------
Every prior version of this loop only ever wrote human-readable text to the
log stream, which is awkward to turn into the coverage/divergence/reward
plots a research write-up needs. When enabled via rl_run_options_t, one row
per completed iteration is appended to a CSV file instead.
-------------------------------------------------------------------------------
*/
static FILE *g_results_file = NULL;

static void rl_results_open(const char *path) {
    if (!path || !*path) {
        return;
    }

    g_results_file = fopen(path, "a");
    if (!g_results_file) {
        rl_log_message(RL_LOG_WARN, "Failed to open results CSV: %s", path);
        return;
    }

    if (ftell(g_results_file) == 0) {
        fprintf(g_results_file,
                "iteration,seed,steps,arm_steps,pulls,mean_reward,digital,reward,"
                "checksum0,checksum1,checksum2,total_ns0,total_ns1,total_ns2,flags0,flags1,flags2,"
                "worst_window0,worst_window1,worst_window2,"
                "worst_ns0,worst_ns1,worst_ns2,"
                "wave_valid,wave_grand_total,wave_pair01,wave_pair02,wave_pair12,"
                "diag_flags_used,construct_name,construct_pulls,construct_mean_reward\n");
        fflush(g_results_file);
    }

    rl_log_message(RL_LOG_INFO, "Results CSV: %s", path);
}

static void rl_results_write_row(uint64_t iteration,
                                 const triple_result_t *result,
                                 int arm_steps,
                                 uint64_t pulls,
                                 double mean_reward,
                                 double digital,
                                 double reward,
                                 const wave_diff_summary_t *wave_summary,
                                 int diag_flags_used,
                                 const char *construct_name,
                                 uint64_t construct_pulls,
                                 double construct_mean_reward) {
    if (!g_results_file) {
        return;
    }

    bool wave_ok = wave_summary && wave_summary->valid;

    fprintf(g_results_file,
            "%" PRIu64 ",%u,%d,%d,%" PRIu64 ",%.6f,%.6f,%.6f,"
            "%u,%u,%u,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%u,%u,%u,"
            "%u,%u,%u,"
            "%" PRIu64 ",%" PRIu64 ",%" PRIu64 ","
            "%d,%.6f,%.6f,%.6f,%.6f,"
            "0x%x,%s,%" PRIu64 ",%.6f\n",
            iteration, result->seed, result->steps, arm_steps, pulls, mean_reward, digital, reward,
            result->checksum[0], result->checksum[1], result->checksum[2],
            result->total_ns[0], result->total_ns[1], result->total_ns[2],
            result->flags[0], result->flags[1], result->flags[2],
            result->worst_window[0], result->worst_window[1], result->worst_window[2],
            result->worst_ns[0], result->worst_ns[1], result->worst_ns[2],
            wave_summary ? (int)wave_summary->valid : 0,
            wave_summary ? wave_summary->grand_total : 0.0,
            wave_ok ? wave_summary->pair01.total : 0.0,
            wave_ok ? wave_summary->pair02.total : 0.0,
            wave_ok ? wave_summary->pair12.total : 0.0,
            (unsigned)diag_flags_used, construct_name, construct_pulls, construct_mean_reward);
    fflush(g_results_file);
}

static void rl_results_close(void) {
    if (g_results_file) {
        fclose(g_results_file);
        g_results_file = NULL;
    }
}

/*
-------------------------------------------------------------------------------
Bandit-state checkpointing
-------------------------------------------------------------------------------
The loop below runs forever until the process is killed, which previously
meant every UCB arm statistic was lost on restart. When enabled, arm state
(and the iteration counter) is periodically written to a small text file and
restored from it at startup, so a multi-day campaign can resume instead of
starting the bandit from scratch. This only checkpoints periodically (not on
every iteration or on a clean-shutdown hook), so up to checkpoint_interval
iterations of state can be lost if the process is killed between saves.
-------------------------------------------------------------------------------
*/
static void rl_checkpoint_save(const char *path, const rl_arm_t *arms, int arm_count, uint64_t iteration) {
    if (!path || !*path) {
        return;
    }

    FILE *f = fopen(path, "w");
    if (!f) {
        rl_log_message(RL_LOG_WARN, "Failed to write checkpoint: %s", path);
        return;
    }

    fprintf(f, "%" PRIu64 "\n", iteration);
    for (int i = 0; i < arm_count; ++i) {
        fprintf(f, "%d %" PRIu64 " %.17g\n", arms[i].steps, arms[i].pulls, arms[i].mean_reward);
    }
    fclose(f);
}

static uint64_t rl_checkpoint_load(const char *path, rl_arm_t *arms, int arm_count) {
    if (!path || !*path) {
        return 0;
    }

    FILE *f = fopen(path, "r");
    if (!f) {
        return 0;
    }

    uint64_t iteration = 0;
    if (fscanf(f, "%" SCNu64, &iteration) != 1) {
        fclose(f);
        return 0;
    }

    for (int i = 0; i < arm_count; ++i) {
        int steps = 0;
        uint64_t pulls = 0;
        double mean_reward = 0.0;
        if (fscanf(f, "%d %" SCNu64 " %lf", &steps, &pulls, &mean_reward) != 3) {
            rl_log_message(RL_LOG_WARN, "Checkpoint %s is truncated; ignoring", path);
            fclose(f);
            return 0;
        }
        if (steps != arms[i].steps) {
            rl_log_message(RL_LOG_WARN,
                           "Checkpoint arm %d steps mismatch (file=%d expected=%d); ignoring checkpoint",
                           i, steps, arms[i].steps);
            fclose(f);
            return 0;
        }
        arms[i].pulls = pulls;
        arms[i].mean_reward = mean_reward;
    }

    fclose(f);
    rl_log_message(RL_LOG_INFO, "Resumed checkpoint %s at iteration=%" PRIu64, path, iteration);
    return iteration;
}

/*
-------------------------------------------------------------------------------
Construct-bandit checkpointing (adaptive_diag)
-------------------------------------------------------------------------------
Kept in a separate "<checkpoint_path>.diag" file rather than folded into the
step-arm checkpoint above: rl_checkpoint_save/load's format and call sites
are already validated against live overnight campaigns, and adaptive_diag is
an opt-in feature most sessions will never enable. A missing or mismatched
.diag file is non-fatal - the construct bandit just starts fresh - since
losing a few hours of construct-arm statistics is far cheaper than risking
the step-arm checkpoint format every existing checkpoint file on disk uses.
-------------------------------------------------------------------------------
*/
static void rl_construct_checkpoint_save(const char *base_path, const rl_diag_arm_t *arms, int arm_count) {
    if (!base_path || !*base_path) {
        return;
    }

    char path[600];
    snprintf(path, sizeof(path), "%s.diag", base_path);

    FILE *f = fopen(path, "w");
    if (!f) {
        rl_log_message(RL_LOG_WARN, "Failed to write construct checkpoint: %s", path);
        return;
    }

    for (int i = 0; i < arm_count; ++i) {
        fprintf(f, "%d %" PRIu64 " %.17g\n", arms[i].diag_flags, arms[i].pulls, arms[i].mean_reward);
    }
    fclose(f);
}

static void rl_construct_checkpoint_load(const char *base_path, rl_diag_arm_t *arms, int arm_count) {
    if (!base_path || !*base_path) {
        return;
    }

    char path[600];
    snprintf(path, sizeof(path), "%s.diag", base_path);

    FILE *f = fopen(path, "r");
    if (!f) {
        return;
    }

    for (int i = 0; i < arm_count; ++i) {
        int diag_flags = 0;
        uint64_t pulls = 0;
        double mean_reward = 0.0;
        if (fscanf(f, "%d %" SCNu64 " %lf", &diag_flags, &pulls, &mean_reward) != 3) {
            rl_log_message(RL_LOG_WARN, "Construct checkpoint %s is truncated; stopping at arm %d", path, i);
            break;
        }
        if (diag_flags == arms[i].diag_flags) {
            arms[i].pulls = pulls;
            arms[i].mean_reward = mean_reward;
        } else {
            rl_log_message(RL_LOG_WARN,
                           "Construct checkpoint arm %d flags mismatch (file=0x%x expected=0x%x); leaving fresh",
                           i, (unsigned)diag_flags, (unsigned)arms[i].diag_flags);
        }
    }

    fclose(f);
    rl_log_message(RL_LOG_INFO, "Resumed construct checkpoint %s", path);
}

/*
-------------------------------------------------------------------------------
rl_dump_waveform_csv
-------------------------------------------------------------------------------
Writes one aligned power-channel waveform to <dir>/iter<N>_seed<S>_board<B>.csv
as plain time_s,volts rows, so it can be plotted and visually inspected. This
exists because the normal reward path only ever sees the reduced scalar
metrics (energy/peak/rms/etc.) - there was previously no way to confirm a
capture is actually a real workload-driven current burst (a visible step at
the trigger, held for roughly the run's total_ns, then a step back to
baseline) rather than noise or a window that doesn't span the real burst.
-------------------------------------------------------------------------------
*/
static void rl_dump_waveform_csv(const char *dir, uint64_t iteration, uint32_t seed, int board_index, const waveform_t *wave) {
    if (!wave->time_s || !wave->volts || wave->sample_count == 0) {
        return;
    }

    char path[512];
    snprintf(path, sizeof(path), "%s/iter%" PRIu64 "_seed%u_board%d.csv", dir, iteration, seed, board_index);

    FILE *f = fopen(path, "w");
    if (!f) {
        rl_log_message(RL_LOG_WARN, "Could not open waveform dump file: %s", path);
        return;
    }

    fprintf(f, "time_s,volts\n");
    for (size_t i = 0; i < wave->sample_count; ++i) {
        fprintf(f, "%.9e,%.9e\n", wave->time_s[i], wave->volts[i]);
    }
    fclose(f);

    rl_log_message(RL_LOG_INFO, "Dumped raw waveform: %s (%zu samples)", path, wave->sample_count);
}

/*
-------------------------------------------------------------------------------
rl_report_wave_outage
-------------------------------------------------------------------------------
Escalates a run of consecutive failed/invalid power captures into a loud,
infrequent log line, on top of the per-iteration WARN already emitted at the
call site. A single missed capture is routine (trigger jitter, an occasional
dropped SCPI exchange); a long run of them means the scope link or trigger
is actually down for the rest of the campaign, which previously produced no
signal beyond an easy-to-miss WARN once per iteration for hours on end.
-------------------------------------------------------------------------------
*/
static void rl_report_wave_outage(uint64_t consecutive_failures) {
    if (consecutive_failures == 10 || consecutive_failures == 50 ||
        (consecutive_failures >= 100 && consecutive_failures % 200 == 0)) {
        rl_log_message(RL_LOG_ERROR,
                       "Power capture has failed %" PRIu64
                       " iterations in a row - scope link or trigger is likely down; "
                       "board-only data is still being collected",
                       consecutive_failures);
    }
}

/* Defined below, in the category-bisecting bandit section - rl_mode_loop's
   adaptive_diag path reuses the same rl_diag_arm_t UCB1 machinery that
   rl_mode_diag() uses, rather than a third copy of the same ~20 lines. */
static int rl_diag_choose_ucb_arm(rl_diag_arm_t *arms, int arm_count, const bool *retired);
static void rl_diag_update_arm(rl_diag_arm_t *arm, double reward);

/*
-------------------------------------------------------------------------------
Per-construct power baseline (rl_power_baseline_t)
-------------------------------------------------------------------------------
One of these per construct arm, indexed the same way as construct_arms[].
Tracks a running mean/variance of each pairwise wave total (pair01/02/12)
using Welford's online algorithm, so "is this construct's power draw
unusual" can be answered relative to *that construct's own history*
instead of a campaign-wide average that would be swamped by the known
board0 constant offset. Not checkpointed - unlike the construct bandit's
pulls/mean_reward, losing this on restart just means a few dozen iterations
of re-warming the baseline before z-scores become meaningful again (n>=5
gate below), which is cheap compared to the complexity of extending the
.diag checkpoint file format to carry it.
-------------------------------------------------------------------------------
*/
typedef struct {
    double mean[3];
    double m2[3];
    uint64_t n[3];
} rl_power_baseline_t;

/*
-------------------------------------------------------------------------------
rl_power_zscore_and_update
-------------------------------------------------------------------------------
Computes how many standard deviations `x` sits above this pair's history
*before* folding `x` into that history (so the anomaly is judged against
what came before it, not against itself), then updates the running
mean/variance. Returns 0 until at least 5 samples have been seen (n>=5
gate) since variance from a handful of samples is too noisy to trust.
-------------------------------------------------------------------------------
*/
static double rl_power_zscore_and_update(rl_power_baseline_t *baseline, int pair_idx, double x) {
    uint64_t n = baseline->n[pair_idx];
    double z = 0.0;
    if (n >= 5) {
        double variance = baseline->m2[pair_idx] / (double)(n - 1);
        double stddev = sqrt(variance);
        if (stddev > 1e-9) {
            z = (x - baseline->mean[pair_idx]) / stddev;
        }
    }

    baseline->n[pair_idx] = n + 1;
    double delta = x - baseline->mean[pair_idx];
    baseline->mean[pair_idx] += delta / (double)baseline->n[pair_idx];
    double delta2 = x - baseline->mean[pair_idx];
    baseline->m2[pair_idx] += delta * delta2;

    return z;
}

/*
-------------------------------------------------------------------------------
rl_power_zscore_against
-------------------------------------------------------------------------------
Read-only counterpart to rl_power_zscore_and_update() above - same math,
but never mutates baseline. Needed so every probe in a power-triggered
investigation (rl_replicate_power_incident/rl_bisect_power_incident below)
is judged against a frozen snapshot of the baseline as it stood *before*
the triggering sample, rather than a live baseline that each new probe -
including the anomalous ones - would otherwise keep contaminating.
-------------------------------------------------------------------------------
*/
static double rl_power_zscore_against(const rl_power_baseline_t *baseline, int pair_idx, double x) {
    uint64_t n = baseline->n[pair_idx];
    if (n < 5) {
        return 0.0;
    }
    double variance = baseline->m2[pair_idx] / (double)(n - 1);
    double stddev = sqrt(variance);
    if (stddev <= 1e-9) {
        return 0.0;
    }
    return (x - baseline->mean[pair_idx]) / stddev;
}

static double rl_wave_pair_total(const wave_diff_summary_t *summary, int pair_idx) {
    switch (pair_idx) {
        case 0: return summary->pair01.total;
        case 1: return summary->pair02.total;
        case 2: return summary->pair12.total;
        default: return 0.0;
    }
}

/*
-------------------------------------------------------------------------------
Disagreement detection + auto-bisection
-------------------------------------------------------------------------------
A "disagreement" is a cross-board checksum mismatch or a fault flag -
rl_compute_digital_divergence's D_semantic/D_fault terms, restated as plain
booleans here since bisection needs a reproduces/does-not-reproduce test,
not a scalar. Any disagreement at full step count immediately triggers an
inline bisection (rl_bisect_incident) that halves `steps` repeatedly,
re-running the same seed/diag_flags, to find the smallest step count that
still reproduces it - the "exactly how to repeat this" answer the overnight
campaign couldn't previously produce on its own. This assumes reproduction
is roughly monotonic in step count, which holds for every deterministic
fault found so far (the CSR_CYCLE/CSR_INSTRET SIGILL fires unconditionally
on every step, so it collapses straight to the floor); for a probabilistic
effect like board 1/2's LRSC non-determinism it isn't monotonic, so a
non-reproducing first halving is treated as "no further reduction found"
rather than chased with a full binary search, and the repro-rate trial at
whatever step count was reached becomes the meaningful answer instead.

Deliberately does not touch the Rigol scope - these are diagnostic re-runs
of a single construct's step count, not scored bandit pulls, and adding a
multi-second scope capture to every bisection probe would make tracking
down a rare incident far slower for no benefit (the trigger that got us
here already came from the scored iteration's own capture).
-------------------------------------------------------------------------------
*/
#define RL_BISECT_MIN_STEPS 32   /* mirrors board/runner.c's WINDOW_SIZE - no point bisecting below one timing window */
#define RL_BISECT_REPRO_TRIALS 5

/*
 * How many consecutive identical (monotonic, 100%-repro) bisections a
 * construct needs before rl_mode_loop stops re-bisecting it. Found
 * 2026-11-02 in overnight_campaign_2026-10-29_adaptive.csv.incidents.csv:
 * CSR_CYCLE/CSR_INSTRET accounted for 3778 of 3785 incidents in one
 * overnight session, every single one identical (minimal_steps=32,
 * repro_rate=100%) - each costing ~10 extra RUN round-trips for zero new
 * information, the overwhelming majority of the campaign's bisection
 * throughput spent re-confirming an already-fully-characterized fault.
 * Anything that ever shows variability (a probabilistic effect like board
 * 1/2's LRSC non-determinism) never reaches this threshold and keeps
 * getting bisected every occurrence, since each one is new statistical
 * evidence about its repro rate - only a provably deterministic result
 * gets memoized.
 */
#define RL_INCIDENT_CONFIRM_THRESHOLD 3

/*
 * How many total bisection attempts a construct gets before it's retired
 * as "characterized probabilistic" even without ever reaching
 * RL_INCIDENT_CONFIRM_THRESHOLD's deterministic streak. Added 2026-11-16
 * after the --adaptive-diag vs --random-diag ablation comparison
 * (ablation_random_diag_2026-11-14 vs adaptive_diag_2026-11-15, 6000
 * iterations each): LRSC's checksum-mismatch reward is real but its repro
 * rate never stabilizes, so confirmed_stable can never fire "by
 * construction" (see rl_incident_memo_update's doc comment below) and
 * UCB1 kept re-selecting it forever - 4928/6000 pulls (82%) in the
 * adaptive run, versus ~350 (uniform) for every other arm in the random
 * baseline run over the same budget. Unlike RL_INCIDENT_CONFIRM_THRESHOLD,
 * this doesn't require identical results - just enough independent
 * samples that the repro-rate statistic itself is now the answer, and
 * continuing to spend the construct bandit's budget re-deriving it adds
 * no new information. Kept well above RL_INCIDENT_CONFIRM_THRESHOLD so a
 * genuinely deterministic construct is never caught by this path instead
 * of the real one - it should only ever fire for something that keeps
 * showing variability.
 */
#define RL_PROBABILISTIC_CHARACTERIZE_THRESHOLD 10

/*
-------------------------------------------------------------------------------
rl_incident_memo_t
-------------------------------------------------------------------------------
One per construct arm, indexed the same way as construct_arms[]/
power_baseline[]. Tracks whether this construct's disagreement has already
been bisected to a stable, deterministic minimal reproducer, so repeated
incidents from the same construct stop re-running the full descent once
that's established. Checkpointed (see rl_incident_memo_checkpoint_save/load
below) - originally left out on the assumption retirement state was "cheap
to re-earn" after a restart, but a 2026-11-26/27 campaign with two
hardware-triggered restarts showed otherwise: LRSC and the CSR constructs
lost their retirement every time and had to re-accumulate bisect_attempts/
consecutive_identical from zero, burning real bisection and scope time
re-deriving conclusions that were already settled. Unlike
rl_power_baseline_t (still intentionally not checkpointed - a running
mean/variance is genuinely cheap to rebuild and isn't tied to a
pass/fail verdict), losing this state has a real, measured cost.
-------------------------------------------------------------------------------
*/
typedef struct {
    bool confirmed_stable;
    bool characterized_probabilistic;  /* retired via RL_PROBABILISTIC_CHARACTERIZE_THRESHOLD instead of a deterministic streak - see its doc comment */
    bool has_last;
    int last_minimal_steps;
    bool last_monotonic;
    double last_repro_rate_pct;
    uint32_t last_attributed_op_id;   /* remembered for the skipped(confirmed)/skipped(probabilistic) CSV row once this construct retires */
    double last_op_attribution_pct;
    int consecutive_identical;
    int bisect_attempts;    /* total rl_incident_memo_update() calls ever, never reset by variability (unlike consecutive_identical) */
    double repro_rate_sum;  /* sum of repro_rate_pct across bisect_attempts, for reporting the mean once characterized_probabilistic fires */
    uint64_t skip_count;
} rl_incident_memo_t;

/*
-------------------------------------------------------------------------------
rl_incident_memo_is_retired
-------------------------------------------------------------------------------
True once a construct should stop being offered to the construct bandit -
either because it's a confirmed deterministic fault (confirmed_stable) or
because it's been sampled enough times that its non-deterministic repro
rate is itself the stable answer (characterized_probabilistic). Centralizes
the OR so a future third retirement reason doesn't need to be duplicated
at every call site.
-------------------------------------------------------------------------------
*/
static inline bool rl_incident_memo_is_retired(const rl_incident_memo_t *memo) {
    return memo->confirmed_stable || memo->characterized_probabilistic;
}

/*
-------------------------------------------------------------------------------
Incident-memo checkpointing (adaptive_diag/random_diag retirement state)
-------------------------------------------------------------------------------
Kept in its own "<checkpoint_path>.memo" file, parallel to
rl_construct_checkpoint_save/load's "<checkpoint_path>.diag" - same reasoning
for a separate file (this is opt-in-feature state, never touches the
long-validated step-arm checkpoint format). Each line also carries that
arm's diag_flags so a mismatched or reordered construct_arms[] is detected
and the whole file is discarded rather than silently assigning one
construct's retirement history to a different construct.
-------------------------------------------------------------------------------
*/
static void rl_incident_memo_checkpoint_save(const char *base_path, const rl_incident_memo_t *memo,
                                             const rl_diag_arm_t *arms, int arm_count) {
    if (!base_path || !*base_path) {
        return;
    }

    char path[600];
    snprintf(path, sizeof(path), "%s.memo", base_path);

    FILE *f = fopen(path, "w");
    if (!f) {
        rl_log_message(RL_LOG_WARN, "Failed to write incident-memo checkpoint: %s", path);
        return;
    }

    for (int i = 0; i < arm_count; ++i) {
        const rl_incident_memo_t *m = &memo[i];
        fprintf(f, "%d %d %d %d %d %d %.17g %u %.17g %d %d %.17g %" PRIu64 "\n",
               arms[i].diag_flags,
               m->confirmed_stable ? 1 : 0,
               m->characterized_probabilistic ? 1 : 0,
               m->has_last ? 1 : 0,
               m->last_minimal_steps,
               m->last_monotonic ? 1 : 0,
               m->last_repro_rate_pct,
               m->last_attributed_op_id,
               m->last_op_attribution_pct,
               m->consecutive_identical,
               m->bisect_attempts,
               m->repro_rate_sum,
               m->skip_count);
    }
    fclose(f);
}

static void rl_incident_memo_checkpoint_load(const char *base_path, rl_incident_memo_t *memo,
                                             const rl_diag_arm_t *arms, int arm_count) {
    if (!base_path || !*base_path) {
        return;
    }

    char path[600];
    snprintf(path, sizeof(path), "%s.memo", base_path);

    FILE *f = fopen(path, "r");
    if (!f) {
        return;
    }

    for (int i = 0; i < arm_count; ++i) {
        int diag_flags = 0;
        int confirmed_stable = 0, characterized_probabilistic = 0, has_last = 0, last_monotonic = 0;
        int last_minimal_steps = 0, consecutive_identical = 0, bisect_attempts = 0;
        double last_repro_rate_pct = 0.0, last_op_attribution_pct = 0.0, repro_rate_sum = 0.0;
        unsigned last_attributed_op_id = 0;
        uint64_t skip_count = 0;

        if (fscanf(f, "%d %d %d %d %d %d %lf %u %lf %d %d %lf %" SCNu64,
                   &diag_flags, &confirmed_stable, &characterized_probabilistic, &has_last,
                   &last_minimal_steps, &last_monotonic, &last_repro_rate_pct,
                   &last_attributed_op_id, &last_op_attribution_pct, &consecutive_identical,
                   &bisect_attempts, &repro_rate_sum, &skip_count) != 13) {
            rl_log_message(RL_LOG_WARN, "Incident-memo checkpoint %s is truncated; stopping at arm %d", path, i);
            break;
        }
        if (diag_flags != arms[i].diag_flags) {
            rl_log_message(RL_LOG_WARN,
                           "Incident-memo checkpoint arm %d flags mismatch (file=0x%x expected=0x%x); leaving fresh",
                           i, (unsigned)diag_flags, (unsigned)arms[i].diag_flags);
            continue;
        }

        memo[i].confirmed_stable = confirmed_stable != 0;
        memo[i].characterized_probabilistic = characterized_probabilistic != 0;
        memo[i].has_last = has_last != 0;
        memo[i].last_minimal_steps = last_minimal_steps;
        memo[i].last_monotonic = last_monotonic != 0;
        memo[i].last_repro_rate_pct = last_repro_rate_pct;
        memo[i].last_attributed_op_id = last_attributed_op_id;
        memo[i].last_op_attribution_pct = last_op_attribution_pct;
        memo[i].consecutive_identical = consecutive_identical;
        memo[i].bisect_attempts = bisect_attempts;
        memo[i].repro_rate_sum = repro_rate_sum;
        memo[i].skip_count = skip_count;
    }

    fclose(f);
    rl_log_message(RL_LOG_INFO, "Resumed incident-memo checkpoint %s", path);
}

/*
-------------------------------------------------------------------------------
rl_bisect_result_t
-------------------------------------------------------------------------------
What rl_bisect_incident found, returned so the caller can update
rl_incident_memo_t without re-deriving it from the log/CSV output.
-------------------------------------------------------------------------------
*/
typedef struct {
    int minimal_steps;
    bool monotonic;
    double repro_rate_pct;
    uint32_t attributed_op_id;   /* OP_NONE if no board faulted during the confirmation trials (e.g. a pure checksum mismatch) */
    double op_attribution_pct;   /* fraction of fault-exhibiting confirmation trials agreeing on attributed_op_id; 0 if attributed_op_id is OP_NONE */
} rl_bisect_result_t;

/*
-------------------------------------------------------------------------------
rl_op_id_tally_t
-------------------------------------------------------------------------------
Small fixed-size tally used by rl_bisect_incident()'s confirmation loop to
find the most frequent last_op_id across every board that actually
faulted in each of the RL_BISECT_REPRO_TRIALS confirmation probes - a
plain linear scan over a handful of distinct ids is simpler and plenty
fast at this scale (at most RL_BISECT_REPRO_TRIALS * RL_BOARD_COUNT
observations per incident) rather than a hash map.
-------------------------------------------------------------------------------
*/
#define RL_OP_TALLY_MAX 16
typedef struct {
    uint32_t op_id[RL_OP_TALLY_MAX];
    int count[RL_OP_TALLY_MAX];
    int n;
    int total_fault_observations;
} rl_op_id_tally_t;

static void rl_op_id_tally_add(rl_op_id_tally_t *tally, uint32_t op_id) {
    tally->total_fault_observations++;
    for (int i = 0; i < tally->n; ++i) {
        if (tally->op_id[i] == op_id) {
            tally->count[i]++;
            return;
        }
    }
    if (tally->n < RL_OP_TALLY_MAX) {
        tally->op_id[tally->n] = op_id;
        tally->count[tally->n] = 1;
        tally->n++;
    }
}

static void rl_op_id_tally_mode(const rl_op_id_tally_t *tally, uint32_t *out_op_id, double *out_pct) {
    if (tally->n == 0 || tally->total_fault_observations == 0) {
        *out_op_id = OP_NONE;
        *out_pct = 0.0;
        return;
    }
    int best_i = 0;
    for (int i = 1; i < tally->n; ++i) {
        if (tally->count[i] > tally->count[best_i]) {
            best_i = i;
        }
    }
    *out_op_id = tally->op_id[best_i];
    *out_pct = 100.0 * (double)tally->count[best_i] / (double)tally->total_fault_observations;
}

static bool rl_result_has_mismatch(const triple_result_t *result, int skip_board) {
    uint32_t reference = 0;
    bool have_reference = false;
    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        if (!have_reference) {
            reference = result->checksum[i];
            have_reference = true;
        } else if (result->checksum[i] != reference) {
            return true;
        }
    }
    return false;
}

static bool rl_result_has_fault(const triple_result_t *result, int skip_board) {
    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
        if (i == skip_board) {
            continue;
        }
        if (result->flags[i] != 0) {
            return true;
        }
    }
    return false;
}

/*
-------------------------------------------------------------------------------
rl_execute_triple
-------------------------------------------------------------------------------
Sends one RUN command to each non-skipped board and collects the DONE
triplet, without any scope/bandit involvement - the bisection-only
counterpart to the per-board send/receive block inside rl_mode_loop's main
loop. Deliberately a separate, simpler copy rather than a shared helper the
main loop is refactored to call through: rl_mode_diag already follows this
precedent (see its own header comment) of duplicating the UCB/send-receive
pattern rather than risking an already-validated hot path for the sake of
a second caller.
-------------------------------------------------------------------------------
*/
static bool rl_execute_triple(serial_t *serial,
                              int skip_board,
                              int board_delay_ms,
                              uint32_t seed,
                              int steps,
                              int diag_flags,
                              int load_threads,
                              char *line_buf,
                              int line_buf_size,
                              triple_result_t *result) {
    memset(result, 0, sizeof(*result));
    result->steps = steps;

    for (int b = 0; b < RL_BOARD_COUNT; ++b) {
        if (b == skip_board) {
            result->done[b] = true;
            result->ok = result->done[0] && result->done[1] && result->done[2];
            continue;
        }

        if (board_delay_ms > 0) {
            Sleep((DWORD)board_delay_ms);
        }

        if (load_threads != 0) {
            serial_send_run_power(serial, b, seed, steps, diag_flags, load_threads);
        } else if (diag_flags != 0) {
            serial_send_run_diag(serial, b, seed, steps, diag_flags);
        } else {
            serial_send_run(serial, b, seed, steps);
        }

        while (true) {
            if (!rl_read_one_response(serial, line_buf, line_buf_size)) {
                continue;
            }
            if (strcmp(line_buf, "T\n") == 0 || strcmp(line_buf, "T\r\n") == 0) {
                rl_log_message(RL_LOG_WARN, "[INCIDENT PROBE] timeout on board %d", b);
                return false;
            }
            if (strncmp(line_buf, "DONE", 4) == 0) {
                if (!rl_parse_done_line(line_buf, b, result)) {
                    rl_log_message(RL_LOG_WARN, "[INCIDENT PROBE] parse error board %d line=%s", b, line_buf);
                    return false;
                }
                break;
            }
        }
    }

    return result->ok;
}

/*
-------------------------------------------------------------------------------
rl_execute_triple_with_power
-------------------------------------------------------------------------------
Wraps rl_execute_triple() with the scope-arm/capture/wave-diff sequence
mirroring rl_mode_loop's own main-loop capture block (arm before sending
RUN so the FPGA's CH4 trigger is armed in time; capture+analyze only if
the digital side completed; abandon the session if it didn't). Needed
because bisection has never needed power before - rl_execute_triple alone
is digital-only. *wave_summary_out is zeroed and left with .valid=false
if no scope is configured/enabled, or if digital execution failed, or if
the capture/alignment itself failed - callers must check .valid before
reading any pair value out of it.
-------------------------------------------------------------------------------
*/
static bool rl_execute_triple_with_power(serial_t *serial,
                                         const rigol_config_t *rigol,
                                         int skip_board,
                                         int board_delay_ms,
                                         uint32_t seed,
                                         int steps,
                                         int diag_flags,
                                         int load_threads,
                                         char *line_buf,
                                         int line_buf_size,
                                         triple_result_t *result,
                                         wave_diff_summary_t *wave_summary_out) {
    memset(wave_summary_out, 0, sizeof(*wave_summary_out));

    rigol_session_t *rigol_session = NULL;
    if (rigol && rigol->enabled) {
        rigol_session = rigol_arm_single_capture(rigol);
    }

    bool ok = rl_execute_triple(serial, skip_board, board_delay_ms, seed, steps,
                               diag_flags, load_threads, line_buf, line_buf_size, result);
    if (!ok) {
        rigol_session_abandon(rigol_session);
        return false;
    }

    if (rigol_session) {
        waveform_capture_set_t capture = rigol_capture_scope_set(rigol_session);
        waveform_t aligned[RL_BOARD_COUNT];
        memset(aligned, 0, sizeof(aligned));

        *wave_summary_out = waveform_align_and_analyze_capture_set(
            &capture, rigol->trigger_threshold_v, rigol->pre_trigger_samples,
            rigol->window_samples, aligned);

        for (int i = 0; i < RL_BOARD_COUNT; ++i) {
            waveform_free(&aligned[i]);
        }
        waveform_capture_set_free(&capture);
    }

    return true;
}

/*
-------------------------------------------------------------------------------
rl_bisect_incident
-------------------------------------------------------------------------------
Halves `full_steps` repeatedly (floored at RL_BISECT_MIN_STEPS), re-running
the same seed/diag_flags combination at each size, until the disagreement
stops reproducing or the floor is hit. Finishes with RL_BISECT_REPRO_TRIALS
reruns at whatever step count was reached, to report a repro rate - the
honest answer for a probabilistic hardware effect, and simply 100% for a
deterministic one. Writes one row to incidents_file (if non-NULL) and logs
a ready-to-paste `run1` command line reproducing the minimal case.
-------------------------------------------------------------------------------
*/
static rl_bisect_result_t rl_bisect_incident(serial_t *serial,
                               const rl_run_options_t *options,
                               uint32_t seed,
                               int diag_flags,
                               const char *construct_name,
                               int full_steps,
                               const char *trigger_reason,
                               FILE *incidents_file,
                               char *line_buf,
                               int line_buf_size) {
    rl_log_message(RL_LOG_ERROR,
                   "[INCIDENT] seed=%u construct=%s diag_flags=0x%x steps=%d trigger=%s - bisecting for minimal repro",
                   seed, construct_name, (unsigned)diag_flags, full_steps, trigger_reason);

    int minimal_steps = full_steps;
    int probe_steps = full_steps;
    bool monotonic = true;
    bool first_probe = true;

    while (probe_steps > RL_BISECT_MIN_STEPS) {
        int half = probe_steps / 2;
        if (half < RL_BISECT_MIN_STEPS) {
            half = RL_BISECT_MIN_STEPS;
        }

        triple_result_t probe_result;
        bool ok = rl_execute_triple(serial, options->skip_board, options->board_delay_ms,
                                    seed, half, diag_flags, options->load_threads,
                                    line_buf, line_buf_size, &probe_result);
        if (!ok) {
            rl_log_message(RL_LOG_WARN, "[INCIDENT] bisection probe at steps=%d failed to complete; stopping descent", half);
            break;
        }

        bool reproduces = rl_result_has_fault(&probe_result, options->skip_board) ||
                          rl_result_has_mismatch(&probe_result, options->skip_board);

        rl_log_message(RL_LOG_INFO, "[INCIDENT] probe steps=%d reproduces=%s", half, reproduces ? "yes" : "no");

        if (!reproduces) {
            if (first_probe) {
                monotonic = false;
            }
            break;
        }

        minimal_steps = half;
        probe_steps = half;
        first_probe = false;
    }

    int repro_hits = 0;
    rl_op_id_tally_t op_tally;
    memset(&op_tally, 0, sizeof(op_tally));
    for (int t = 0; t < RL_BISECT_REPRO_TRIALS; ++t) {
        triple_result_t probe_result;
        bool ok = rl_execute_triple(serial, options->skip_board, options->board_delay_ms,
                                    seed, minimal_steps, diag_flags, options->load_threads,
                                    line_buf, line_buf_size, &probe_result);
        if (ok && (rl_result_has_fault(&probe_result, options->skip_board) ||
                  rl_result_has_mismatch(&probe_result, options->skip_board))) {
            repro_hits++;
        }
        if (ok) {
            for (int b = 0; b < RL_BOARD_COUNT; ++b) {
                if (b == options->skip_board) {
                    continue;
                }
                if (probe_result.flags[b] != 0) {
                    rl_op_id_tally_add(&op_tally, probe_result.last_op_id[b]);
                }
            }
        }
    }
    double repro_rate_pct = 100.0 * (double)repro_hits / (double)RL_BISECT_REPRO_TRIALS;

    uint32_t attributed_op_id = OP_NONE;
    double op_attribution_pct = 0.0;
    rl_op_id_tally_mode(&op_tally, &attributed_op_id, &op_attribution_pct);

    rl_log_message(RL_LOG_ERROR,
                   "[INCIDENT] seed=%u construct=%s diag_flags=0x%x minimal_steps=%d (%s) repro_rate=%.0f%% (%d/%d) "
                   "op=%s (%.0f%% agreement) - repeat with: run1 <board> %u %d 0x%x",
                   seed, construct_name, (unsigned)diag_flags, minimal_steps,
                   monotonic ? "monotonic descent" : "non-monotonic/probabilistic - did not shrink below full step count",
                   repro_rate_pct, repro_hits, RL_BISECT_REPRO_TRIALS,
                   rl_op_id_name(attributed_op_id), op_attribution_pct,
                   seed, minimal_steps, (unsigned)diag_flags);

    if (incidents_file) {
        fprintf(incidents_file,
               "%u,0x%x,%s,%d,%s,%d,%.1f,%d,%d,%s,%u,%s\n",
               seed, (unsigned)diag_flags, construct_name, full_steps, trigger_reason,
               minimal_steps, repro_rate_pct, repro_hits, RL_BISECT_REPRO_TRIALS,
               monotonic ? "monotonic" : "probabilistic",
               attributed_op_id, rl_op_id_name(attributed_op_id));
        fflush(incidents_file);
    }

    rl_bisect_result_t out;
    out.minimal_steps = minimal_steps;
    out.monotonic = monotonic;
    out.repro_rate_pct = repro_rate_pct;
    out.attributed_op_id = attributed_op_id;
    out.op_attribution_pct = op_attribution_pct;
    return out;
}

/*
-------------------------------------------------------------------------------
rl_incident_memo_update
-------------------------------------------------------------------------------
Folds one fresh rl_bisect_result_t into a construct's memo. Only a result
that exactly matches the previous one (same minimal_steps, monotonic,
100% repro) extends the streak; anything else - including the very first
result, or any variability at all - resets it to 1. Reaching
RL_INCIDENT_CONFIRM_THRESHOLD identical results in a row is what a
genuinely deterministic construct (like the CSR fault) does almost
immediately; a probabilistic one (like LRSC) never reaches it, by
construction, since its repro rate itself varies run to run.
-------------------------------------------------------------------------------
*/
static void rl_incident_memo_update(rl_incident_memo_t *memo, rl_bisect_result_t result) {
    bool matches_last = memo->has_last &&
                        memo->last_minimal_steps == result.minimal_steps &&
                        memo->last_monotonic == result.monotonic &&
                        memo->last_repro_rate_pct == result.repro_rate_pct;

    memo->consecutive_identical = matches_last ? (memo->consecutive_identical + 1) : 1;
    memo->has_last = true;
    memo->last_minimal_steps = result.minimal_steps;
    memo->last_monotonic = result.monotonic;
    memo->last_repro_rate_pct = result.repro_rate_pct;
    memo->last_attributed_op_id = result.attributed_op_id;
    memo->last_op_attribution_pct = result.op_attribution_pct;
    memo->bisect_attempts++;
    memo->repro_rate_sum += result.repro_rate_pct;

    if (!memo->confirmed_stable &&
        result.monotonic && result.repro_rate_pct >= 100.0 &&
        memo->consecutive_identical >= RL_INCIDENT_CONFIRM_THRESHOLD) {
        memo->confirmed_stable = true;
    }

    /* Only reachable while still !confirmed_stable (checked above may have
       just flipped it true this call, which short-circuits this one) - a
       construct can retire via exactly one of the two paths, never both. */
    if (!memo->confirmed_stable && !memo->characterized_probabilistic &&
        memo->bisect_attempts >= RL_PROBABILISTIC_CHARACTERIZE_THRESHOLD) {
        memo->characterized_probabilistic = true;
    }
}

/*
-------------------------------------------------------------------------------
rl_bisect_power_incident
-------------------------------------------------------------------------------
Power-anomaly counterpart to rl_bisect_incident() above - same
halving-descent shape (same RL_BISECT_MIN_STEPS floor, same
RL_BISECT_REPRO_TRIALS confirmation count, same rl_bisect_result_t return
shape) but "reproduces" means "the z-score against the frozen
pre-anomaly baseline_snapshot, for the specific pair that triggered
this, still exceeds RL_POWER_ZSCORE_THRESHOLD" - deliberately the lower,
existing reward-bonus threshold rather than the higher
RL_POWER_BISECT_TRIGGER_ZSCORE, since exact reproduction of one extreme
reading isn't the realistic test; "still clearly elevated" is. Returning
the same rl_bisect_result_t shape means this feeds the existing
rl_incident_memo_update()/retirement machinery unmodified. Never touches
power_baseline[] - every probe here is diagnostic, not a scored
exploration pull, mirroring rl_bisect_incident's own treatment of digital
bisection probes.
-------------------------------------------------------------------------------
*/
static rl_bisect_result_t rl_bisect_power_incident(serial_t *serial,
                               const rigol_config_t *rigol,
                               const rl_run_options_t *options,
                               uint32_t seed,
                               int diag_flags,
                               const char *construct_name,
                               int full_steps,
                               int pair_idx,
                               const rl_power_baseline_t *baseline_snapshot,
                               FILE *incidents_file,
                               char *line_buf,
                               int line_buf_size) {
    static const char *pair_names[3] = { "01", "02", "12" };

    rl_log_message(RL_LOG_ERROR,
                   "[INCIDENT] seed=%u construct=%s diag_flags=0x%x steps=%d trigger=power_anomaly pair=%s - "
                   "bisecting for minimal repro",
                   seed, construct_name, (unsigned)diag_flags, full_steps, pair_names[pair_idx]);

    int minimal_steps = full_steps;
    int probe_steps = full_steps;
    bool monotonic = true;
    bool first_probe = true;

    while (probe_steps > RL_BISECT_MIN_STEPS) {
        int half = probe_steps / 2;
        if (half < RL_BISECT_MIN_STEPS) {
            half = RL_BISECT_MIN_STEPS;
        }

        triple_result_t probe_result;
        wave_diff_summary_t probe_wave;
        bool ok = rl_execute_triple_with_power(serial, rigol, options->skip_board, options->board_delay_ms,
                                               seed, half, diag_flags, options->load_threads,
                                               line_buf, line_buf_size, &probe_result, &probe_wave);
        if (!ok) {
            rl_log_message(RL_LOG_WARN, "[INCIDENT] power bisection probe at steps=%d failed to complete; stopping descent", half);
            break;
        }

        bool reproduces = probe_wave.valid &&
                          rl_power_zscore_against(baseline_snapshot, pair_idx,
                                                  rl_wave_pair_total(&probe_wave, pair_idx)) >= RL_POWER_ZSCORE_THRESHOLD;

        rl_log_message(RL_LOG_INFO, "[INCIDENT] power probe steps=%d reproduces=%s", half, reproduces ? "yes" : "no");

        if (!reproduces) {
            if (first_probe) {
                monotonic = false;
            }
            break;
        }

        minimal_steps = half;
        probe_steps = half;
        first_probe = false;
    }

    int repro_hits = 0;
    for (int t = 0; t < RL_BISECT_REPRO_TRIALS; ++t) {
        triple_result_t probe_result;
        wave_diff_summary_t probe_wave;
        bool ok = rl_execute_triple_with_power(serial, rigol, options->skip_board, options->board_delay_ms,
                                               seed, minimal_steps, diag_flags, options->load_threads,
                                               line_buf, line_buf_size, &probe_result, &probe_wave);
        if (ok && probe_wave.valid &&
            rl_power_zscore_against(baseline_snapshot, pair_idx,
                                    rl_wave_pair_total(&probe_wave, pair_idx)) >= RL_POWER_ZSCORE_THRESHOLD) {
            repro_hits++;
        }
    }
    double repro_rate_pct = 100.0 * (double)repro_hits / (double)RL_BISECT_REPRO_TRIALS;

    rl_log_message(RL_LOG_ERROR,
                   "[INCIDENT] seed=%u construct=%s diag_flags=0x%x minimal_steps=%d (%s) repro_rate=%.0f%% (%d/%d) "
                   "power pair=%s - repeat with: run1 <board> %u %d 0x%x",
                   seed, construct_name, (unsigned)diag_flags, minimal_steps,
                   monotonic ? "monotonic descent" : "non-monotonic/probabilistic - did not shrink below full step count",
                   repro_rate_pct, repro_hits, RL_BISECT_REPRO_TRIALS, pair_names[pair_idx],
                   seed, minimal_steps, (unsigned)diag_flags);

    if (incidents_file) {
        fprintf(incidents_file,
               "%u,0x%x,%s,%d,power_anomaly,%d,%.1f,%d,%d,%s,%u,%s\n",
               seed, (unsigned)diag_flags, construct_name, full_steps,
               minimal_steps, repro_rate_pct, repro_hits, RL_BISECT_REPRO_TRIALS,
               monotonic ? "monotonic" : "probabilistic",
               (unsigned)OP_NONE, rl_op_id_name(OP_NONE));
        fflush(incidents_file);
    }

    rl_bisect_result_t out;
    out.minimal_steps = minimal_steps;
    out.monotonic = monotonic;
    out.repro_rate_pct = repro_rate_pct;
    out.attributed_op_id = OP_NONE;
    out.op_attribution_pct = 0.0;
    return out;
}

/*
-------------------------------------------------------------------------------
rl_replicate_power_incident
-------------------------------------------------------------------------------
Entry point for a power-triggered investigation: runs
RL_POWER_REPLICATE_TRIALS full digital+scope probes at the exact
triggering (seed, steps, diag_flags), each scored against the frozen
pre-anomaly baseline_snapshot (never the live, still-mutating
power_baseline[]). A strict majority still elevated -> hands off to
rl_bisect_power_incident() for a full minimal-reproducer descent.
Otherwise -> logged as a transient (the seed-502374 outcome from
2026-11-02: a z=8.98 spike that did not reproduce on replay) and
dropped - no bisection, and these probes are not folded into the live
baseline either way, since they're diagnostic, not exploration pulls.
Returns a zeroed rl_bisect_result_t (and *out_confirmed = false) when the
anomaly didn't replicate, so the caller knows not to feed it into
rl_incident_memo_update().
-------------------------------------------------------------------------------
*/
static rl_bisect_result_t rl_replicate_power_incident(serial_t *serial,
                               const rigol_config_t *rigol,
                               const rl_run_options_t *options,
                               uint32_t seed,
                               int diag_flags,
                               const char *construct_name,
                               int full_steps,
                               int pair_idx,
                               double trigger_z,
                               const rl_power_baseline_t *baseline_snapshot,
                               FILE *incidents_file,
                               char *line_buf,
                               int line_buf_size,
                               bool *out_confirmed) {
    static const char *pair_names[3] = { "01", "02", "12" };

    rl_log_message(RL_LOG_WARN,
                   "[POWER] construct=%s pair%s z=%.2f exceeds bisection trigger threshold %.1f - running %d "
                   "replication trial(s) before committing to a full investigation",
                   construct_name, pair_names[pair_idx], trigger_z, (double)RL_POWER_BISECT_TRIGGER_ZSCORE,
                   RL_POWER_REPLICATE_TRIALS);

    int elevated_count = 0;
    for (int t = 0; t < RL_POWER_REPLICATE_TRIALS; ++t) {
        triple_result_t probe_result;
        wave_diff_summary_t probe_wave;
        bool ok = rl_execute_triple_with_power(serial, rigol, options->skip_board, options->board_delay_ms,
                                               seed, full_steps, diag_flags, options->load_threads,
                                               line_buf, line_buf_size, &probe_result, &probe_wave);
        if (ok && probe_wave.valid) {
            double z = rl_power_zscore_against(baseline_snapshot, pair_idx, rl_wave_pair_total(&probe_wave, pair_idx));
            rl_log_message(RL_LOG_INFO, "[POWER] replication probe %d/%d: z=%.2f", t + 1, RL_POWER_REPLICATE_TRIALS, z);
            if (z >= RL_POWER_ZSCORE_THRESHOLD) {
                elevated_count++;
            }
        }
    }

    bool confirmed = elevated_count * 2 > RL_POWER_REPLICATE_TRIALS; /* strict majority */
    *out_confirmed = confirmed;

    if (!confirmed) {
        rl_log_message(RL_LOG_INFO,
                       "[POWER] construct=%s pair%s - %d/%d replications still elevated, not a majority - "
                       "treating as transient, no bisection",
                       construct_name, pair_names[pair_idx], elevated_count, RL_POWER_REPLICATE_TRIALS);
        if (incidents_file) {
            fprintf(incidents_file,
                   "%u,0x%x,%s,%d,power_anomaly,%d,%.1f,%d,%d,transient,%u,%s\n",
                   seed, (unsigned)diag_flags, construct_name, full_steps,
                   full_steps, 100.0 * (double)elevated_count / (double)RL_POWER_REPLICATE_TRIALS,
                   elevated_count, RL_POWER_REPLICATE_TRIALS,
                   (unsigned)OP_NONE, rl_op_id_name(OP_NONE));
            fflush(incidents_file);
        }
        rl_bisect_result_t empty;
        memset(&empty, 0, sizeof(empty));
        return empty;
    }

    rl_log_message(RL_LOG_INFO,
                   "[POWER] construct=%s pair%s - %d/%d replications confirmed elevated - proceeding to "
                   "minimal-reproducer bisection",
                   construct_name, pair_names[pair_idx], elevated_count, RL_POWER_REPLICATE_TRIALS);

    return rl_bisect_power_incident(serial, rigol, options, seed, diag_flags, construct_name,
                                    full_steps, pair_idx, baseline_snapshot, incidents_file,
                                    line_buf, line_buf_size);
}

/*
-------------------------------------------------------------------------------
rl_power_reward_confirmed
-------------------------------------------------------------------------------
Guards construct_reward's power-anomaly bonus (RL_ZETA * excess, added in
rl_mode_loop below) against being credited from a single noisy reading -
see RL_POWER_REWARD_CONFIRM_TRIALS's doc comment for why this exists.
Runs a few extra digital+scope probes at the exact triggering (seed,
steps, diag_flags), each scored with rl_power_zscore_against() against
the frozen pre-anomaly baseline_snapshot (never the live, still-mutating
power_baseline[]), and requires a strict majority to still clear
RL_POWER_ZSCORE_THRESHOLD - same majority rule as
rl_replicate_power_incident, just a cheaper trial count since this gates
one reward credit, not a full incident investigation. These probes are
diagnostic only and are never folded into power_baseline[].
-------------------------------------------------------------------------------
*/
static bool rl_power_reward_confirmed(serial_t *serial,
                               const rigol_config_t *rigol,
                               const rl_run_options_t *options,
                               uint32_t seed,
                               int diag_flags,
                               int full_steps,
                               int pair_idx,
                               const rl_power_baseline_t *baseline_snapshot,
                               char *line_buf,
                               int line_buf_size) {
    int elevated_count = 0;
    for (int t = 0; t < RL_POWER_REWARD_CONFIRM_TRIALS; ++t) {
        triple_result_t probe_result;
        wave_diff_summary_t probe_wave;
        bool ok = rl_execute_triple_with_power(serial, rigol, options->skip_board, options->board_delay_ms,
                                               seed, full_steps, diag_flags, options->load_threads,
                                               line_buf, line_buf_size, &probe_result, &probe_wave);
        if (ok && probe_wave.valid) {
            double z = rl_power_zscore_against(baseline_snapshot, pair_idx, rl_wave_pair_total(&probe_wave, pair_idx));
            rl_log_message(RL_LOG_INFO, "[POWER] reward-confirm probe %d/%d: z=%.2f",
                           t + 1, RL_POWER_REWARD_CONFIRM_TRIALS, z);
            if (z >= RL_POWER_ZSCORE_THRESHOLD) {
                elevated_count++;
            }
        }
    }
    return elevated_count * 2 > RL_POWER_REWARD_CONFIRM_TRIALS; /* strict majority, mirrors rl_replicate_power_incident */
}

int rl_mode_loop(const char *com_port,
                 uint32_t seed_lo,
                 uint32_t seed_hi,
                 const rigol_config_t *rigol,
                 const rl_run_options_t *options) {
    if (seed_hi < seed_lo) {
        die("SEED_END must be >= SEED_START");
    }

    static const rl_run_options_t default_options = {
        .rng_seed = 0,
        .results_path = NULL,
        .checkpoint_path = NULL,
        .checkpoint_interval = 0,
        .skip_board = -1,
        .board_delay_ms = 0,
        .dump_waveform_dir = NULL,
        .dump_waveform_count = 0,
        .diag_flags = 0,
        .adaptive_diag = false,
        .random_diag = false,
    };
    if (!options) {
        options = &default_options;
    }
    if (options->adaptive_diag && options->diag_flags != 0) {
        die("adaptive_diag and a nonzero diag_flags are mutually exclusive - adaptive mode "
            "selects diag_flags per iteration via its own bandit");
    }
    if (options->random_diag && options->diag_flags != 0) {
        die("random_diag and a nonzero diag_flags are mutually exclusive - random_diag mode "
            "selects diag_flags per iteration uniformly at random");
    }
    if (options->random_diag && options->adaptive_diag) {
        die("random_diag and adaptive_diag are mutually exclusive - pick one construct-selection "
            "policy");
    }
    /* True for either construct-selection mode (UCB1 or uniform-random) -
       everything downstream of arm selection itself (checkpointing, incident
       memo/retirement, bisection, logging) is shared between the two so the
       ablation comparison holds every variable fixed except the selection
       rule. */
    bool diag_arm_active = options->adaptive_diag || options->random_diag;
    int checkpoint_interval = options->checkpoint_interval > 0 ? options->checkpoint_interval : 20;

    if (options->skip_board >= 0 && options->skip_board < RL_BOARD_COUNT) {
        rl_log_message(RL_LOG_INFO,
                       "Board %d excluded for this session - running/comparing the remaining boards only",
                       options->skip_board);
    }
    if (options->board_delay_ms > 0) {
        rl_log_message(RL_LOG_INFO, "Inter-board delay: %d ms before addressing each board", options->board_delay_ms);
    }
    if (options->adaptive_diag) {
        rl_log_message(RL_LOG_INFO,
                       "adaptive_diag ENABLED - diag_flags selected per iteration by its own UCB1 bandit "
                       "over {DEFAULT, ALU, MEMORY, AMO, BRANCH, FP, MISALIGN, CSR_CYCLE, CSR_TIME, "
                       "CSR_INSTRET}, scored on D_semantic+D_fault only so cross-board clock skew can't "
                       "starve a rare construct; %.0f%% of pulls are forced uniformly random across the "
                       "remaining arms so a confirmed high-reward arm can't fully starve exploration of "
                       "the rest; once a construct's incidents are confirmed stable (deterministic, "
                       "100%% repro) it is retired from both UCB1 and this random slice for the rest of "
                       "the run",
                       RL_DIAG_EXPLORE_EPSILON * 100.0);
    } else if (options->random_diag) {
        rl_log_message(RL_LOG_INFO,
                       "random_diag ENABLED (ablation baseline) - diag_flags and step count drawn "
                       "uniformly at random every iteration instead of via UCB1/epsilon-slice; a "
                       "confirmed-stable construct is still skipped for re-bisection (same memo as "
                       "--adaptive-diag, to avoid burning bisection cost on a fully characterized "
                       "fault), but selection itself never excludes it - every arm stays equally "
                       "likely to be picked for the whole campaign. Everything else (reward "
                       "computation, incident detection, bisection, checkpointing) is identical to "
                       "--adaptive-diag so the two are directly comparable on this rig");
    } else if (options->diag_flags != 0) {
        rl_log_message(RL_LOG_WARN,
                       "diag_flags=0x%x forced for every RUN command - this is a reward/bandit pipeline "
                       "validation run, NOT a normal research campaign",
                       (unsigned)options->diag_flags);
    }
    if (options->load_threads != 0) {
        rl_log_message(RL_LOG_INFO,
                       "load_threads=%d forced for every RUN command - boards will run %d extra CPU-bound "
                       "thread(s) alongside the measured workload to make D_power resolvable",
                       options->load_threads, options->load_threads);
    }

    int waveform_dump_limit = options->dump_waveform_count > 0 ? options->dump_waveform_count : 5;
    int waveform_dumps_written = 0;
    if (options->dump_waveform_dir) {
        rl_log_message(RL_LOG_INFO,
                       "Raw waveform dump enabled: dir=%s, first %d valid iteration(s)",
                       options->dump_waveform_dir,
                       waveform_dump_limit);
    }

    serial_t serial = serial_open(com_port);

    rl_arm_t arms[RL_ARM_COUNT] = {
        {64, 0, 0.0}, {128, 0, 0.0}, {256, 0, 0.0}, {512, 0, 0.0}, {1024, 0, 0.0}
    };

    /* DEFAULT (0) is the normal combined workload (ALU|MEMORY|AMO|BRANCH),
       identical to what every prior release of this loop always ran - it
       stays in the arm set so the construct bandit can keep spending most
       of its pulls there while still reaching every isolated construct,
       instead of forcing every iteration into a single-construct run. */
    rl_diag_arm_t construct_arms[] = {
        { 0,                "DEFAULT",     0, 0.0 },
        { DIAG_ALU,         "ALU",         0, 0.0 },
        { DIAG_MEMORY,      "MEMORY",      0, 0.0 },
        { DIAG_AMO,         "AMO",         0, 0.0 },
        { DIAG_BRANCH,      "BRANCH",      0, 0.0 },
        { DIAG_FP,          "FP",          0, 0.0 },
        { DIAG_MISALIGN,    "MISALIGN",    0, 0.0 },
        { DIAG_CSR_CYCLE,   "CSR_CYCLE",   0, 0.0 },
        { DIAG_CSR_TIME,    "CSR_TIME",    0, 0.0 },
        { DIAG_CSR_INSTRET, "CSR_INSTRET", 0, 0.0 },
        { DIAG_AMO_D,       "AMO_D",       0, 0.0 },
        { DIAG_LRSC,        "LRSC",        0, 0.0 },
        { DIAG_DIV,         "DIV",         0, 0.0 },
        { DIAG_FP_SINGLE,   "FP_SINGLE",   0, 0.0 },
        { DIAG_BITMANIP,    "BITMANIP",    0, 0.0 },
        { DIAG_FRM,         "FRM",         0, 0.0 },
        { DIAG_VECTOR,      "VECTOR",      0, 0.0 },
    };
    int construct_arm_count = (int)(sizeof(construct_arms) / sizeof(construct_arms[0]));

    /* Per-construct power-anomaly baseline, parallel-indexed to
       construct_arms - see rl_power_baseline_t's doc comment for why this
       is not checkpointed. */
    rl_power_baseline_t power_baseline[sizeof(construct_arms) / sizeof(construct_arms[0])];
    memset(power_baseline, 0, sizeof(power_baseline));

    /* Per-construct bisection memo, parallel-indexed to construct_arms -
       see rl_incident_memo_t's doc comment. */
    rl_incident_memo_t incident_memo[sizeof(construct_arms) / sizeof(construct_arms[0])];
    memset(incident_memo, 0, sizeof(incident_memo));

    uint64_t iteration = rl_checkpoint_load(options->checkpoint_path, arms, RL_ARM_COUNT);
    if (diag_arm_active) {
        rl_construct_checkpoint_load(options->checkpoint_path, construct_arms, construct_arm_count);
        rl_incident_memo_checkpoint_load(options->checkpoint_path, incident_memo, construct_arms, construct_arm_count);
    }

    uint32_t rng_state = options->rng_seed ? options->rng_seed : (uint32_t)time(NULL);
    if (rng_state == 0) {
        rng_state = 1; /* xorshift32 requires a nonzero state */
    }
    rl_log_message(RL_LOG_INFO, "RNG seed=%u (%s)", rng_state,
                   options->rng_seed ? "explicit" : "time-derived");

    rl_results_open(options->results_path);

    /* Incidents CSV: one row per auto-bisected disagreement (checksum
       mismatch or fault), derived from results_path rather than a new CLI
       flag - see rl_bisect_incident's doc comment above. */
    FILE *incidents_file = NULL;
    if (options->results_path && *options->results_path) {
        char incidents_path[600];
        snprintf(incidents_path, sizeof(incidents_path), "%s.incidents.csv", options->results_path);
        incidents_file = fopen(incidents_path, "a");
        if (incidents_file) {
            if (ftell(incidents_file) == 0) {
                fprintf(incidents_file,
                       "seed,diag_flags,construct_name,full_steps,trigger_reason,"
                       "minimal_steps,repro_rate_pct,repro_hits,repro_trials,descent_kind,"
                       "op_id,op_name\n");
                fflush(incidents_file);
            }
            rl_log_message(RL_LOG_INFO, "Incidents CSV: %s", incidents_path);
        } else {
            rl_log_message(RL_LOG_WARN, "Failed to open incidents CSV: %s", incidents_path);
        }
    }

    char line[512];

    /*
     * Tracks consecutive failed/invalid scope captures so a dead Rigol link
     * or trigger gets noticed loudly instead of silently degrading a whole
     * unattended campaign. overnight_9_27_2026.csv (2026-09-27) ran 10950
     * iterations but wave_valid went to 0 at iteration 6896 and stayed
     * there for the rest of the night (4054 rows, ~37% of the campaign)
     * with nothing in the log calling that out - board data kept flowing
     * normally so nothing else looked wrong. Escalating log lines below
     * make that state visible within minutes instead of the next morning.
     */
    uint64_t consecutive_wave_failures = 0;

    while (true) {
        int arm_index = options->random_diag
            ? (int)(rl_rng_next(&rng_state) % (uint32_t)RL_ARM_COUNT)
            : rl_choose_ucb_arm(arms, RL_ARM_COUNT);
        int steps = arms[arm_index].steps;

        int construct_arm_index = -1;
        int effective_diag_flags = options->diag_flags;
        if (options->random_diag) {
            /* Ablation baseline for --adaptive-diag: uniform over every
               construct arm, no retirement check, no epsilon split - the
               point is a selection policy with no adaptation at all, not a
               cheaper version of the bandit. */
            construct_arm_index = (int)(rl_rng_next(&rng_state) % (uint32_t)construct_arm_count);
            effective_diag_flags = construct_arms[construct_arm_index].diag_flags;
        } else if (options->adaptive_diag) {
            /* Recomputed every iteration (cheap, O(16)) rather than
               maintained incrementally - both confirmed_stable and
               characterized_probabilistic only ever flip false->true,
               never back, so this is always consistent with
               incident_memo's current state. */
            bool construct_retired[sizeof(construct_arms) / sizeof(construct_arms[0])];
            int live_arm_count = 0;
            for (int i = 0; i < construct_arm_count; ++i) {
                construct_retired[i] = rl_incident_memo_is_retired(&incident_memo[i]);
                if (!construct_retired[i]) {
                    live_arm_count++;
                }
            }

            double explore_roll = (double)rl_rng_next(&rng_state) / 4294967296.0; /* [0,1) */
            if (explore_roll < RL_DIAG_EXPLORE_EPSILON && live_arm_count > 0) {
                /* Uniform over non-retired arms only - otherwise the 15%
                   forced-exploration slice would keep re-pulling a fully
                   characterized fault even after UCB1 itself stopped
                   choosing it, which is the same over-sampling problem by
                   another path. */
                int pick = (int)(rl_rng_next(&rng_state) % (uint32_t)live_arm_count);
                for (int i = 0; i < construct_arm_count; ++i) {
                    if (!construct_retired[i]) {
                        if (pick == 0) {
                            construct_arm_index = i;
                            break;
                        }
                        pick--;
                    }
                }
            } else {
                construct_arm_index = rl_diag_choose_ucb_arm(construct_arms, construct_arm_count, construct_retired);
            }
            effective_diag_flags = construct_arms[construct_arm_index].diag_flags;
        }
        /*
         * span must be computed in 64 bits: a full-range campaign
         * (seed_lo=0, seed_hi=UINT32_MAX) makes seed_hi - seed_lo + 1
         * overflow to 0 in uint32_t, and the modulo below then divides by
         * zero - an unhandled hardware trap that kills the process with no
         * diagnostic output at all (crashed on the very first iteration,
         * before any board/scope activity, while launching the
         * 2026-09-28 overnight campaign at the user's requested full
         * 32-bit seed range). The 64-bit span has no such overflow case.
         */
        uint64_t span = (uint64_t)seed_hi - (uint64_t)seed_lo + 1;
        uint32_t seed = seed_lo + (uint32_t)(rl_rng_next(&rng_state) % span);

        triple_result_t result;
        memset(&result, 0, sizeof(result));
        result.steps = steps;

        bool any_timeout = false;
        bool any_parse_error = false;

        rigol_session_t *rigol_session = NULL;
        if (rigol && rigol->enabled) {
            rigol_session = rigol_arm_single_capture(rigol);
        }

        for (int b = 0; b < RL_BOARD_COUNT; ++b) {
            if (b == options->skip_board) {
                result.done[b] = true;
                result.ok = result.done[0] && result.done[1] && result.done[2];
                continue;
            }

            if (options->board_delay_ms > 0) {
                Sleep((DWORD)options->board_delay_ms);
            }

            if (options->load_threads != 0) {
                serial_send_run_power(&serial, b, seed, steps, effective_diag_flags, options->load_threads);
            } else if (effective_diag_flags != 0) {
                serial_send_run_diag(&serial, b, seed, steps, effective_diag_flags);
            } else {
                serial_send_run(&serial, b, seed, steps);
            }

            while (true) {
                if (!rl_read_one_response(&serial, line, (int)sizeof(line))) {
                    continue;
                }

                if (strcmp(line, "T\n") == 0 || strcmp(line, "T\r\n") == 0) {
                    rl_log_message(RL_LOG_WARN, "[TIMEOUT] board %d", b);
                    any_timeout = true;
                    break;
                }

                if (strncmp(line, "DONE", 4) == 0) {
                    if (!rl_parse_done_line(line, b, &result)) {
                        rl_log_message(RL_LOG_WARN, "[PARSE ERROR] board %d line=%s", b, line);
                        any_parse_error = true;
                    }
                    break;
                }
            }

            if (any_timeout || any_parse_error) {
                break;
            }
        }

        if (any_timeout || any_parse_error || !result.ok) {
            rigol_session_abandon(rigol_session);
            rl_log_message(RL_LOG_WARN,
                           "iter=%" PRIu64 " seed=%u steps=%d skipped",
                           iteration,
                           seed,
                           steps);
            iteration++;
            continue;
        }

        wave_diff_summary_t wave_summary;
        memset(&wave_summary, 0, sizeof(wave_summary));
        wave_diff_summary_t *wave_summary_ptr = NULL;

        if (rigol_session) {
            waveform_capture_set_t capture = rigol_capture_scope_set(rigol_session);
            waveform_t aligned[RL_BOARD_COUNT];
            memset(aligned, 0, sizeof(aligned));

            wave_summary = waveform_align_and_analyze_capture_set(
                &capture,
                rigol->trigger_threshold_v,
                rigol->pre_trigger_samples,
                rigol->window_samples,
                aligned);

            if (wave_summary.valid) {
                consecutive_wave_failures = 0;
                wave_summary_ptr = &wave_summary;

                for (int i = 0; i < RL_BOARD_COUNT; ++i) {
                    result.wave[i] = aligned[i].metrics;
                }

                waveform_log_pair("01", &wave_summary.pair01);
                waveform_log_pair("02", &wave_summary.pair02);
                waveform_log_pair("12", &wave_summary.pair12);

                if (options->dump_waveform_dir && waveform_dumps_written < waveform_dump_limit) {
                    for (int i = 0; i < RL_BOARD_COUNT; ++i) {
                        rl_dump_waveform_csv(options->dump_waveform_dir, iteration, seed, i, &aligned[i]);
                    }
                    waveform_dumps_written++;
                    if (waveform_dumps_written == waveform_dump_limit) {
                        rl_log_message(RL_LOG_INFO, "Raw waveform dump limit reached (%d iterations); dumping stops here", waveform_dump_limit);
                    }
                }

                rl_log_message(RL_LOG_INFO,
                               "Aligned scope window: trigger_idx=%zu start=%zu samples=%zu total=%.6f",
                               wave_summary.trigger_index,
                               wave_summary.window_start,
                               wave_summary.window_samples,
                               wave_summary.grand_total);
            } else {
                consecutive_wave_failures++;
                rl_log_message(RL_LOG_WARN,
                               "Aligned scope analysis unavailable for this iteration (%" PRIu64 " consecutive)",
                               consecutive_wave_failures);
                rl_report_wave_outage(consecutive_wave_failures);
            }

            for (int i = 0; i < RL_BOARD_COUNT; ++i) {
                waveform_free(&aligned[i]);
            }
            waveform_capture_set_free(&capture);
        } else if (rigol && rigol->enabled) {
            /* rigol_arm_single_capture() failed to produce a session even
               though a scope was configured and enabled - counts the same
               as a failed capture so an outage during the arm step (not
               just the read-back step) is still caught. */
            consecutive_wave_failures++;
            rl_log_message(RL_LOG_WARN,
                           "Failed to arm scope capture for this iteration (%" PRIu64 " consecutive)",
                           consecutive_wave_failures);
            rl_report_wave_outage(consecutive_wave_failures);
        }

        double digital = rl_compute_digital_divergence(&result, options->skip_board);
        double reward = rl_compute_combined_reward(&result, wave_summary_ptr, options->skip_board);

        /*
         * When adaptive_diag is on, only let the step-count bandit learn
         * from iterations where the construct bandit picked DEFAULT (the
         * normal combined workload) this round. Discovered 2026-10-31 in
         * overnight_campaign_2026-10-29_adaptive.csv: because step and
         * construct are chosen independently each iteration, a few early
         * coincidental overlaps between steps=256 and a CSR_CYCLE/
         * CSR_INSTRET fault draw pushed arm 256's mean_reward to ~10x every
         * other step arm - fault reward is enormous and has nothing to do
         * with step count - and once that happened UCB1 locked onto
         * steps=256 for every single one of the next ~11000 iterations,
         * regardless of which construct was drawn. Gating the update to
         * DEFAULT-only iterations restores the step bandit's original,
         * validated meaning (how long should the normal workload run)
         * instead of letting it be contaminated by whatever the construct
         * bandit happens to be doing. Applies under random_diag too, for the
         * same reason. No effect when neither is on (effective_diag_flags is
         * always options->diag_flags, unchanged).
         */
        bool step_arm_informative = !diag_arm_active || (effective_diag_flags == 0);
        if (step_arm_informative) {
            rl_update_arm(&arms[arm_index], reward);
        }

        if (diag_arm_active) {
            double construct_reward = rl_compute_construct_divergence(&result, options->skip_board);

            /* Snapshot before this iteration's rl_power_zscore_and_update()
               calls mutate power_baseline[] below - a power-triggered
               investigation (if one fires) judges every replication/
               bisection probe against the baseline as it stood *before*
               the triggering sample, never the live one. */
            rl_power_baseline_t baseline_snapshot = power_baseline[construct_arm_index];
            double worst_z = 0.0;
            int worst_pair = -1;

            if (wave_summary_ptr) {
                double pair_values[3] = {
                    wave_summary_ptr->pair01.total,
                    wave_summary_ptr->pair02.total,
                    wave_summary_ptr->pair12.total
                };
                static const char *pair_names[3] = { "01", "02", "12" };
                for (int p = 0; p < 3; ++p) {
                    double z = rl_power_zscore_and_update(&power_baseline[construct_arm_index], p, pair_values[p]);
                    if (z > worst_z) {
                        worst_z = z;
                        worst_pair = p;
                    }
                }
                double excess = worst_z - RL_POWER_ZSCORE_THRESHOLD;
                if (excess > 0.0) {
                    bool reward_confirmed = rl_power_reward_confirmed(
                        &serial, rigol, options, seed, effective_diag_flags, steps,
                        worst_pair, &baseline_snapshot, line, (int)sizeof(line));
                    if (reward_confirmed) {
                        double shaped_excess = rl_power_reward_shape(excess);
                        construct_reward += RL_ZETA * shaped_excess;
                        rl_log_message(RL_LOG_WARN,
                                       "[POWER] construct=%s pair%s z=%.2f (threshold=%.1f) - elevated power "
                                       "divergence relative to this construct's own history, confirmed by a "
                                       "majority of %d replication probes, reward+=%.1f",
                                       construct_arms[construct_arm_index].name,
                                       pair_names[worst_pair], worst_z, RL_POWER_ZSCORE_THRESHOLD,
                                       RL_POWER_REWARD_CONFIRM_TRIALS, RL_ZETA * shaped_excess);
                    } else {
                        rl_log_message(RL_LOG_INFO,
                                       "[POWER] construct=%s pair%s z=%.2f (threshold=%.1f) - did not replicate "
                                       "across %d confirmation probe(s), not crediting reward (likely transient noise)",
                                       construct_arms[construct_arm_index].name,
                                       pair_names[worst_pair], worst_z, RL_POWER_ZSCORE_THRESHOLD,
                                       RL_POWER_REWARD_CONFIRM_TRIALS);
                    }
                }
            }

            rl_diag_update_arm(&construct_arms[construct_arm_index], construct_reward);

            /*
             * Power-triggered investigation: a spike well above the
             * reward-bonus threshold is worth a full replication+bisection
             * pass - see RL_POWER_BISECT_TRIGGER_ZSCORE's doc comment for
             * why the bar is much higher here than the one just above.
             * Skipped once this construct is already retired (either
             * confirmed_stable or characterized_probabilistic) - matches
             * the digital path's treatment and avoids re-investigating an
             * already-characterized construct.
             */
            if (worst_pair >= 0 && worst_z >= RL_POWER_BISECT_TRIGGER_ZSCORE &&
                !rl_incident_memo_is_retired(&incident_memo[construct_arm_index])) {
                bool power_confirmed = false;
                rl_bisect_result_t power_result = rl_replicate_power_incident(
                    &serial, rigol, options, seed, effective_diag_flags,
                    construct_arms[construct_arm_index].name, steps, worst_pair, worst_z,
                    &baseline_snapshot, incidents_file, line, (int)sizeof(line), &power_confirmed);
                if (power_confirmed) {
                    /* v3.0: reward the bandit for this construct actually
                       producing a confirmable incident, not just an
                       elevated sample - see RL_FINDING_BONUS's doc comment. */
                    rl_diag_update_arm(&construct_arms[construct_arm_index], RL_FINDING_BONUS);
                    rl_incident_memo_t *power_memo = &incident_memo[construct_arm_index];
                    rl_incident_memo_update(power_memo, power_result);
                    if (power_memo->confirmed_stable && power_memo->skip_count == 0) {
                        rl_log_message(RL_LOG_INFO,
                                       "[INCIDENT] construct=%s confirmed stable after %d identical "
                                       "bisections (minimal_steps=%d, repro_rate=100%%) - retired "
                                       "from the construct bandit for the rest of this run; campaign "
                                       "throughput goes to other constructs instead",
                                       construct_arms[construct_arm_index].name,
                                       RL_INCIDENT_CONFIRM_THRESHOLD, power_result.minimal_steps);
                    } else if (power_memo->characterized_probabilistic && power_memo->skip_count == 0) {
                        rl_log_message(RL_LOG_INFO,
                                       "[INCIDENT] construct=%s characterized as probabilistic after %d "
                                       "power-triggered bisection attempts (never reached a stable "
                                       "monotonic repro streak; mean repro_rate=%.1f%%, last=%.1f%%) - "
                                       "retired from the construct bandit for the rest of this run; "
                                       "campaign throughput goes to other constructs instead",
                                       construct_arms[construct_arm_index].name, power_memo->bisect_attempts,
                                       power_memo->repro_rate_sum / power_memo->bisect_attempts,
                                       power_result.repro_rate_pct);
                    }
                }
            }
        }

        /*
         * Disagreement -> auto-bisection. Any cross-board checksum mismatch
         * or fault at this iteration's full step count is immediately
         * chased down to a minimal reproducer, regardless of adaptive_diag -
         * see rl_bisect_incident's doc comment above. Runs inline (pausing
         * the main bandit loop) rather than deferred, so the boards are
         * still in the exact state that produced the disagreement.
         */
        {
            bool has_fault = rl_result_has_fault(&result, options->skip_board);
            bool has_mismatch = rl_result_has_mismatch(&result, options->skip_board);
            if (has_fault || has_mismatch) {
                const char *reason = has_fault ? "fault" : "checksum_mismatch";
                const char *construct_name = diag_arm_active
                                                  ? construct_arms[construct_arm_index].name
                                                  : "FIXED";
                /* The memo only applies when a construct bandit (adaptive or
                   random) is active, where construct_arm_index identifies
                   which construct to key it by - a fixed-diag_flags session
                   (construct_arm_index==-1) always bisects, matching its
                   existing, less-visited, already-cautious validation-mode
                   behavior. */
                rl_incident_memo_t *memo = diag_arm_active ? &incident_memo[construct_arm_index] : NULL;

                if (memo && rl_incident_memo_is_retired(memo)) {
                    memo->skip_count++;
                    const char *descent_kind = memo->confirmed_stable ? "skipped(confirmed)" : "skipped(probabilistic)";
                    if (memo->skip_count == 1 || memo->skip_count == 50 ||
                        (memo->skip_count >= 200 && memo->skip_count % 500 == 0)) {
                        rl_log_message(RL_LOG_INFO,
                                       "[INCIDENT] construct=%s already characterized (minimal_steps=%d, "
                                       "repro_rate=%.1f%%) - skipping re-bisection (%" PRIu64 " skipped so far)",
                                       construct_name, memo->last_minimal_steps, memo->last_repro_rate_pct,
                                       memo->skip_count);
                    }
                    if (incidents_file) {
                        fprintf(incidents_file,
                               "%u,0x%x,%s,%d,%s,%d,%.1f,%d,%d,%s,%u,%s\n",
                               seed, (unsigned)effective_diag_flags, construct_name, steps, reason,
                               memo->last_minimal_steps, memo->last_repro_rate_pct,
                               RL_BISECT_REPRO_TRIALS, RL_BISECT_REPRO_TRIALS, descent_kind,
                               memo->last_attributed_op_id, rl_op_id_name(memo->last_attributed_op_id));
                        fflush(incidents_file);
                    }
                } else {
                    rl_bisect_result_t bisect_result = rl_bisect_incident(
                        &serial, options, seed, effective_diag_flags, construct_name,
                        steps, reason, incidents_file, line, (int)sizeof(line));
                    if (memo) {
                        /* v3.0: see RL_FINDING_BONUS's doc comment - this
                           branch only runs when bisection actually fired
                           (not a skipped(confirmed) re-hit), so every call
                           here is a genuinely new confirmed incident. */
                        rl_diag_update_arm(&construct_arms[construct_arm_index], RL_FINDING_BONUS);
                        rl_incident_memo_update(memo, bisect_result);
                        if (memo->confirmed_stable && memo->skip_count == 0) {
                            rl_log_message(RL_LOG_INFO,
                                           "[INCIDENT] construct=%s confirmed stable after %d identical "
                                           "bisections (minimal_steps=%d, repro_rate=100%%) - retired "
                                           "from the construct bandit for the rest of this run; campaign "
                                           "throughput goes to other constructs instead",
                                           construct_name, RL_INCIDENT_CONFIRM_THRESHOLD, bisect_result.minimal_steps);
                        } else if (memo->characterized_probabilistic && memo->skip_count == 0) {
                            rl_log_message(RL_LOG_INFO,
                                           "[INCIDENT] construct=%s characterized as probabilistic after %d "
                                           "bisection attempts (never reached a stable monotonic repro streak; "
                                           "mean repro_rate=%.1f%%, last=%.1f%%) - retired from the construct "
                                           "bandit for the rest of this run; campaign throughput goes to other "
                                           "constructs instead",
                                           construct_name, memo->bisect_attempts,
                                           memo->repro_rate_sum / memo->bisect_attempts, bisect_result.repro_rate_pct);
                        }
                    }
                }
            }
        }

        rl_log_message(RL_LOG_INFO,
                       "iter=%" PRIu64 " seed=%u steps=%d reward=%.2f digital=%.2f arm_steps=%d pulls=%" PRIu64 " mean=%.2f",
                       iteration,
                       seed,
                       steps,
                       reward,
                       digital,
                       arms[arm_index].steps,
                       arms[arm_index].pulls,
                       arms[arm_index].mean_reward);
        if (diag_arm_active) {
            rl_log_message(RL_LOG_INFO,
                           "  construct=%s diag_flags=0x%x pulls=%" PRIu64 " mean=%.2f",
                           construct_arms[construct_arm_index].name,
                           (unsigned)effective_diag_flags,
                           construct_arms[construct_arm_index].pulls,
                           construct_arms[construct_arm_index].mean_reward);
        }

        rl_results_write_row(iteration, &result, arms[arm_index].steps, arms[arm_index].pulls,
                             arms[arm_index].mean_reward, digital, reward, wave_summary_ptr,
                             effective_diag_flags,
                             diag_arm_active ? construct_arms[construct_arm_index].name : "FIXED",
                             diag_arm_active ? construct_arms[construct_arm_index].pulls : 0,
                             diag_arm_active ? construct_arms[construct_arm_index].mean_reward : 0.0);

        iteration++;

        if (options->checkpoint_path && (iteration % (uint64_t)checkpoint_interval) == 0) {
            rl_checkpoint_save(options->checkpoint_path, arms, RL_ARM_COUNT, iteration);
            if (diag_arm_active) {
                rl_construct_checkpoint_save(options->checkpoint_path, construct_arms, construct_arm_count);
                rl_incident_memo_checkpoint_save(options->checkpoint_path, incident_memo, construct_arms, construct_arm_count);
            }
        }
    }

    rl_results_close();
    if (incidents_file) {
        fclose(incidents_file);
    }
    serial_close(&serial);
    return 0;
}

/*
-------------------------------------------------------------------------------
Category-bisecting bandit (rl_diag mode)
-------------------------------------------------------------------------------
Kept entirely separate from rl_mode_loop/rl_arm_t/the results CSV above -
own arm type, own UCB helpers, own CSV writer - so the real research
campaign's arm space, checkpoint format, and CSV schema are never touched
by this mode's existence. Duplicates ~20 lines of UCB1 math from
rl_choose_ucb_arm/rl_update_arm rather than generalizing those for two
different arm types, which would have meant changing already-validated
code paths for the sake of this one.
-------------------------------------------------------------------------------
*/

/*
 * `retired` (nullable, parallel-indexed to arms) excludes an arm from
 * selection entirely - used by rl_mode_loop to stop UCB1 from re-pulling a
 * construct whose incident_memo is rl_incident_memo_is_retired(). A
 * confirmed fault is fully characterized (deterministic, 100% repro,
 * minimal_steps known) - pulling it again adds no information but its
 * enormous D_fault reward (~1e6/faulting board) keeps winning the UCB
 * argmax forever, which is exactly the "99.8% of iterations re-confirm the
 * same CSR fault" throughput problem the incident memo was built to fix
 * but didn't, since the memo only skipped the bisection follow-up, not the
 * arm pull itself. The same capture happens to a non-deterministic
 * construct (LRSC) whose repro rate never settles enough to confirm
 * deterministic - RL_PROBABILISTIC_CHARACTERIZE_THRESHOLD retires it too,
 * on sample count instead of a streak, once it's clear repeated pulls are
 * just re-measuring the same already-known repro-rate statistic.
 * rl_mode_diag's own loop has no memo concept and always passes NULL here,
 * so its behavior is unchanged.
 */
static int rl_diag_choose_ucb_arm(rl_diag_arm_t *arms, int arm_count, const bool *retired) {
    uint64_t total_pulls = 0;
    for (int i = 0; i < arm_count; ++i) {
        total_pulls += arms[i].pulls;
    }

    for (int i = 0; i < arm_count; ++i) {
        if (!(retired && retired[i]) && arms[i].pulls == 0) {
            return i;
        }
    }

    double reward_scale = 0.0;
    int live_count = 0;
    for (int i = 0; i < arm_count; ++i) {
        if (retired && retired[i]) {
            continue;
        }
        reward_scale += fabs(arms[i].mean_reward);
        live_count++;
    }
    reward_scale /= (live_count > 0 ? (double)live_count : 1.0);
    if (reward_scale < 1.0) {
        reward_scale = 1.0;
    }

    double best_value = -1e300;
    int best_index = -1;

    for (int i = 0; i < arm_count; ++i) {
        if (retired && retired[i]) {
            continue;
        }
        double bonus = reward_scale * sqrt(2.0 * log((double)total_pulls) / (double)arms[i].pulls);
        double value = arms[i].mean_reward + bonus;
        if (value > best_value) {
            best_value = value;
            best_index = i;
        }
    }

    if (best_index < 0) {
        /* Every arm retired - shouldn't happen in practice (would mean
           every construct is a fully deterministic fault), but fall back
           to the best-known mean rather than stalling the loop. */
        for (int i = 0; i < arm_count; ++i) {
            if (arms[i].mean_reward > best_value) {
                best_value = arms[i].mean_reward;
                best_index = i;
            }
        }
    }

    return best_index;
}

static void rl_diag_update_arm(rl_diag_arm_t *arm, double reward) {
    arm->pulls++;
    double alpha = 1.0 / (double)arm->pulls;
    arm->mean_reward = (1.0 - alpha) * arm->mean_reward + alpha * reward;
}

static FILE *g_diag_results_file = NULL;

static void rl_diag_results_open(const char *path) {
    if (!path || !*path) {
        return;
    }

    g_diag_results_file = fopen(path, "a");
    if (!g_diag_results_file) {
        rl_log_message(RL_LOG_WARN, "Failed to open diag results CSV: %s", path);
        return;
    }

    if (ftell(g_diag_results_file) == 0) {
        fprintf(g_diag_results_file,
                "iteration,seed,steps,diag_flags,arm_name,pulls,mean_reward,digital,reward,"
                "checksum0,checksum1,checksum2,flags0,flags1,flags2\n");
        fflush(g_diag_results_file);
    }

    rl_log_message(RL_LOG_INFO, "Diag results CSV: %s", path);
}

static void rl_diag_results_write_row(uint64_t iteration,
                                      const triple_result_t *result,
                                      int diag_flags,
                                      const char *arm_name,
                                      uint64_t pulls,
                                      double mean_reward,
                                      double reward) {
    if (!g_diag_results_file) {
        return;
    }

    fprintf(g_diag_results_file,
            "%" PRIu64 ",%u,%d,0x%x,%s,%" PRIu64 ",%.6f,%.6f,%.6f,"
            "%u,%u,%u,%u,%u,%u\n",
            iteration, result->seed, result->steps, (unsigned)diag_flags, arm_name,
            pulls, mean_reward, reward, reward,
            result->checksum[0], result->checksum[1], result->checksum[2],
            result->flags[0], result->flags[1], result->flags[2]);
    fflush(g_diag_results_file);
}

static void rl_diag_results_close(void) {
    if (g_diag_results_file) {
        fclose(g_diag_results_file);
        g_diag_results_file = NULL;
    }
}

int rl_mode_diag(const char *com_port,
                 uint32_t seed_lo,
                 uint32_t seed_hi,
                 const rl_diag_options_t *options) {
    if (seed_hi < seed_lo) {
        die("SEED_END must be >= SEED_START");
    }

    static const rl_diag_options_t default_options = {
        .rng_seed = 0,
        .results_path = NULL,
        .steps = 1024,
    };
    if (!options) {
        options = &default_options;
    }
    int steps = options->steps > 0 ? options->steps : 1024;

    rl_diag_arm_t arms[] = {
        { DIAG_ALU,         "ALU",         0, 0.0 },
        { DIAG_MEMORY,      "MEMORY",      0, 0.0 },
        { DIAG_AMO,         "AMO",         0, 0.0 },
        { DIAG_BRANCH,      "BRANCH",      0, 0.0 },
        { DIAG_FP,          "FP",          0, 0.0 },
        { DIAG_MISALIGN,    "MISALIGN",    0, 0.0 },
        { DIAG_CSR_CYCLE,   "CSR_CYCLE",   0, 0.0 },
        { DIAG_CSR_TIME,    "CSR_TIME",    0, 0.0 },
        { DIAG_CSR_INSTRET, "CSR_INSTRET", 0, 0.0 },
        { DIAG_AMO_D,       "AMO_D",       0, 0.0 },
        { DIAG_LRSC,        "LRSC",        0, 0.0 },
        { DIAG_DIV,         "DIV",         0, 0.0 },
        { DIAG_FP_SINGLE,   "FP_SINGLE",   0, 0.0 },
        { DIAG_BITMANIP,    "BITMANIP",    0, 0.0 },
        { DIAG_FRM,         "FRM",         0, 0.0 },
        { DIAG_VECTOR,      "VECTOR",      0, 0.0 },
    };
    int arm_count = (int)(sizeof(arms) / sizeof(arms[0]));

    serial_t serial = serial_open(com_port);

    uint32_t rng_state = options->rng_seed ? options->rng_seed : (uint32_t)time(NULL);
    if (rng_state == 0) {
        rng_state = 1; /* xorshift32 requires a nonzero state */
    }
    rl_log_message(RL_LOG_INFO, "RNG seed=%u (%s)", rng_state,
                   options->rng_seed ? "explicit" : "time-derived");

    rl_diag_results_open(options->results_path);

    char line[512];
    uint64_t iteration = 0;

    while (true) {
        int arm_index = rl_diag_choose_ucb_arm(arms, arm_count, NULL);
        int diag_flags = arms[arm_index].diag_flags;

        uint64_t span = (uint64_t)seed_hi - (uint64_t)seed_lo + 1;
        uint32_t seed = seed_lo + (uint32_t)(rl_rng_next(&rng_state) % span);

        triple_result_t result;
        memset(&result, 0, sizeof(result));
        result.steps = steps;

        bool any_timeout = false;
        bool any_parse_error = false;

        for (int b = 0; b < RL_BOARD_COUNT; ++b) {
            serial_send_run_diag(&serial, b, seed, steps, diag_flags);

            while (true) {
                if (!rl_read_one_response(&serial, line, (int)sizeof(line))) {
                    continue;
                }

                if (strcmp(line, "T\n") == 0 || strcmp(line, "T\r\n") == 0) {
                    rl_log_message(RL_LOG_WARN, "[TIMEOUT] board %d", b);
                    any_timeout = true;
                    break;
                }

                if (strncmp(line, "DONE", 4) == 0) {
                    if (!rl_parse_done_line(line, b, &result)) {
                        rl_log_message(RL_LOG_WARN, "[PARSE ERROR] board %d line=%s", b, line);
                        any_parse_error = true;
                    }
                    break;
                }
            }

            if (any_timeout || any_parse_error) {
                break;
            }
        }

        if (any_timeout || any_parse_error || !result.ok) {
            rl_log_message(RL_LOG_WARN,
                           "iter=%" PRIu64 " seed=%u arm=%s skipped",
                           iteration, seed, arms[arm_index].name);
            iteration++;
            continue;
        }

        double digital = rl_compute_digital_divergence(&result, -1);
        double reward = digital; /* no scope/power term in this mode */
        rl_diag_update_arm(&arms[arm_index], reward);

        rl_log_message(RL_LOG_INFO,
                       "iter=%" PRIu64 " seed=%u arm=%s reward=%.2f pulls=%" PRIu64 " mean=%.2f",
                       iteration, seed, arms[arm_index].name, reward,
                       arms[arm_index].pulls, arms[arm_index].mean_reward);

        rl_diag_results_write_row(iteration, &result, diag_flags, arms[arm_index].name,
                                  arms[arm_index].pulls, arms[arm_index].mean_reward, reward);

        iteration++;
    }

    rl_diag_results_close();
    serial_close(&serial);
    return 0;
}
