/*
===============================================================================
File        : main.c
Language    : C (C11-compatible style)
Target      : Windows host PC
Purpose     : Command-line entry point for the RL host controller

Description
-------------------------------------------------------------------------------
This file owns command-line parsing, usage text, top-level logging
configuration, and mode dispatch into the RL controller.

Modes
-------------------------------------------------------------------------------
  ping      - send PING to one board and wait for PONG
  run1      - execute one RUN command on one board
  rl        - run the architectural-only RL loop
  rl_scope  - run the RL loop with 4-channel Rigol capture, CH4 trigger
              alignment, and CH1-CH3 differential waveform analysis
  rl_diag   - category-bisecting bandit: explores which single DIAG_*
              construct (ALU/memory/AMO/branch/FP/misalign/CSR-*)
              correlates with cross-board divergence
===============================================================================
*/

#include "serial.h"
#include "rigol.h"
#include "rl.h"

#include <stdlib.h>
#include <string.h>

static void print_usage_and_exit(void) {
    die(
        "Usage:\n"
        "  rl_host.exe ping <COM_PORT> <BOARD>\n"
        "  rl_host.exe run1 <COM_PORT> <BOARD> <SEED> <STEPS> [DIAG_FLAGS] [LOAD_THREADS]\n"
        "  rl_host.exe rl <COM_PORT> <SEED_START> <SEED_END>\n"
        "  rl_host.exe rl_scope <COM_PORT> <SEED_START> <SEED_END> <SCOPE_IP> <SCOPE_PORT> "
        "[PRE_TRIGGER_SAMPLES] [WINDOW_SAMPLES] [TRIGGER_THRESHOLD_V] [TIMEBASE_SCALE_S] [TIMEBASE_OFFSET_S] [MEMORY_DEPTH]\n"
        "  rl_host.exe rl_diag <COM_PORT> <SEED_START> <SEED_END>\n\n"
        "MEMORY_DEPTH (rl_scope only, optional, requires both timebase args present) -\n"
        "points per channel to request via :ACQ:MDEP before arming. Needed because\n"
        "WINDOW_SAMPLES can only select a sub-range of what the scope actually\n"
        "acquired - requesting a window larger than the current memory depth just\n"
        "gets silently truncated. Check the \"Captured ...: samples=\" log line\n"
        "against what you requested; the scope may round to its nearest supported\n"
        "value rather than reject an unsupported one.\n\n"
        "rl_scope channel model:\n"
        "  CH1 = Board A power\n"
        "  CH2 = Board B power\n"
        "  CH3 = Board C power\n"
        "  CH4 = FPGA trigger (window alignment reference)\n\n"
        "Optional flags (apply to rl / rl_scope / rl_diag, must precede the mode name):\n"
        "  --debug                     enable debug-level logging\n"
        "  --log <FILE>                also log to FILE\n"
        "  --rng-seed <N>               seed the deterministic seed-selection PRNG\n"
        "                               (default: derived from the current time, i.e. not\n"
        "                               reproducible across runs)\n"
        "  --results <FILE>            append one CSV row per iteration to FILE\n"
        "  --checkpoint <FILE>         persist/restore UCB bandit state to FILE so a long\n"
        "                               campaign can resume after being interrupted\n"
        "  --checkpoint-interval <N>   iterations between checkpoint writes (default 20)\n"
        "  --skip-board <N>            exclude board N (0/1/2) from this session - not run,\n"
        "                              not compared - so the remaining boards can still be\n"
        "                              fuzzed/compared while board N is being debugged\n"
        "  --board-delay-ms <N>        pause N ms before addressing each board within an\n"
        "                              iteration - diagnostic for testing whether a link is\n"
        "                              being disturbed by insufficient settling time after\n"
        "                              the previous board's activity (default 0, no delay)\n"
        "  --diag-flags <N>            force every RUN command in this rl/rl_scope session to\n"
        "                              use bisection bitmask N (see DIAG_FLAGS table below)\n"
        "                              instead of the normal full workload - for validating\n"
        "                              the reward/bandit pipeline against a real, reproducible\n"
        "                              divergence, NOT for an actual research campaign\n"
        "                              (default 0, normal workload). Mutually exclusive with\n"
        "                              --adaptive-diag\n"
        "  --adaptive-diag             rl/rl_scope: a second UCB1 bandit picks diag_flags every\n"
        "                              iteration (DEFAULT + each single DIAG_* construct below),\n"
        "                              instead of diag_flags being fixed at 0 for the whole\n"
        "                              campaign. This is what lets a real campaign actually\n"
        "                              reach CSR/FP/misalign constructs; without it they are\n"
        "                              never tested no matter how long the campaign runs. The\n"
        "                              construct bandit is scored on D_semantic+D_fault only\n"
        "                              (no timing/power), so cross-board clock skew can't starve\n"
        "                              a rare construct the way it dominates step-count\n"
        "                              selection. Mutually exclusive with --diag-flags\n"
        "  --random-diag               rl/rl_scope: ablation baseline - like --adaptive-diag,\n"
        "                              diag_flags and step count are chosen fresh every\n"
        "                              iteration, but uniformly at random instead of via UCB1,\n"
        "                              with no retirement and no epsilon slice (every arm stays\n"
        "                              equally likely for the whole campaign). Same reward,\n"
        "                              incident, and bisection pipeline as --adaptive-diag - only\n"
        "                              the selection policy differs - for a direct, same-rig\n"
        "                              comparison against the adaptive bandit. Mutually exclusive\n"
        "                              with --adaptive-diag and --diag-flags\n"
        "  --load-threads <N>          rl/rl_scope: run N extra CPU-bound threads on each\n"
        "                              board alongside every measured workload (0-15, default\n"
        "                              0). A single measured core's current draw is too small\n"
        "                              to resolve on the shunt/scope the D_power reward term\n"
        "                              depends on; N=3 (matching a proven stress-ng --cpu 4\n"
        "                              validation) makes it measurable. Does not affect\n"
        "                              checksum/total_ns - see board/runner.c's RUN doc\n"
        "  --dump-waveform <DIR>       write raw per-channel waveform samples (time_s,volts\n"
        "                              CSV) to DIR for the first few valid rl_scope\n"
        "                              iterations, so a capture can be plotted and visually\n"
        "                              confirmed as a real workload-driven current burst\n"
        "                              instead of trusting only the reduced scalar metrics\n"
        "  --dump-waveform-count <N>   number of iterations to dump before stopping\n"
        "                              (default 5). Ignored without --dump-waveform\n\n"
        "DIAG_FLAGS (run1's 5th arg, --diag-flags; optional, default 0)\n"
        "-------------------------------------------------------------------------------\n"
        "0 is a reserved sentinel meaning the normal full workload (ALU + memory +\n"
        "AMO(1/32 steps) + branch(1/1024 steps)). Any nonzero value is an explicit\n"
        "bitwise-OR (sum, since the bits never overlap) of the flags below - combine any\n"
        "subset to isolate or test exactly what you want, no new modes ever needed:\n"
        "  DIAG_ALU           1  unconditional multiply/shift/rotate mixing\n"
        "  DIAG_MEMORY        2  load/modify/store into mem[], 4-byte aligned\n"
        "  DIAG_AMO           4  9 RISC-V AMO ops, fires on ~1/32 of steps\n"
        "  DIAG_BRANCH        8  branch-like XOR perturbation, ~1/1024 of steps\n"
        "  DIAG_FP           16  double-precision denormal/NaN/rounding-tie stress\n"
        "  DIAG_MISALIGN     32  deliberately misaligned 16/32-bit mem[] access\n"
        "  DIAG_CSR_CYCLE    64  rdcycle read\n"
        "  DIAG_CSR_TIME    128  rdtime read\n"
        "  DIAG_CSR_INSTRET 256  rdinstret read\n"
        "  DIAG_AMO_D       512  64-bit (.d) AMOs, the 9-op mirror of DIAG_AMO\n"
        "  DIAG_LRSC       1024  lr.w/sc.w + lr.d/sc.d, bounded-retry probe\n"
        "  DIAG_DIV        2048  DIV/DIVU/REM/REMU edge cases (div-by-zero, INT_MIN/-1)\n"
        "  DIAG_FP_SINGLE  4096  single-precision denormal/NaN/rounding-tie\n"
        "  DIAG_BITMANIP   8192  Zbb clz/ctz/cpop/ror (real opcode iff board's gcc\n"
        "                        target defines __riscv_zbb, portable fallback otherwise)\n"
        "  DIAG_FRM       16384  non-default FP rounding mode probe (self-restoring)\n"
        "  DIAG_VECTOR    32768  plain RVV vle32.v/vadd.vv/vse32.v (real opcode iff\n"
        "                        board's gcc target defines __riscv_vector, safe\n"
        "                        no-op otherwise - NOT a GhostWrite-class test)\n"
        "Example: 17 (=1+16) runs ALU+FP only; 448 (=64+128+256) runs all three CSR\n"
        "reads together. See board/runner.c's RUN command doc for full semantics,\n"
        "including LOAD_THREADS (run1's 6th arg / --load-threads), which is a plain\n"
        "thread count (0-15), unrelated to the DIAG_FLAGS bitmask.\n\n"
        "Examples:\n"
        "  rl_host.exe ping COM5 0\n"
        "  rl_host.exe run1 COM5 0 12345 256\n"
        "  rl_host.exe run1 COM5 0 12345 4096 17\n"
        "  rl_host.exe run1 COM5 0 12345 4096 0 3\n"
        "  rl_host.exe rl COM5 16 65536\n"
        "  rl_host.exe --rng-seed 42 --results run1.csv rl COM5 16 65536\n"
        "  rl_host.exe --load-threads 3 --results run1.csv rl_scope COM5 16 65536 192.168.1.178 5555\n"
        "  rl_host.exe rl_scope COM5 16 65536 192.168.1.178 5555\n"
        "  rl_host.exe rl_scope COM5 16 65536 192.168.1.178 5555 32 512 1.0\n"
        "  rl_host.exe --checkpoint run1.ckpt --results run1.csv rl_scope COM5 16 65536 192.168.1.178 5555 32 512 1.0 0.001 0.0\n"
        "  rl_host.exe --dump-waveform wavedump rl_scope COM5 16 65536 192.168.1.178 5555 200 50000 0.15\n"
        "  rl_host.exe rl_scope COM5 16 65536 192.168.1.178 5555 2000 500000 0.15 0.0 0.0 3000000\n"
        "  rl_host.exe --results diag.csv rl_diag COM5 16 65536\n"
        "  rl_host.exe --adaptive-diag --load-threads 3 --results run1.csv --checkpoint run1.ckpt "
        "rl_scope COM5 16 65536 192.168.1.178 5555\n"
    );
}

int main(int argc, char **argv) {
    int argi = 1;

    rl_run_options_t options;
    memset(&options, 0, sizeof(options));
    options.skip_board = -1;

    rl_diag_options_t diag_options;
    memset(&diag_options, 0, sizeof(diag_options));

    while (argi < argc) {
        if (strcmp(argv[argi], "--debug") == 0) {
            rl_log_set_level(RL_LOG_DEBUG);
            ++argi;
            continue;
        }
        if (strcmp(argv[argi], "--log") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            rl_log_set_file(argv[argi + 1]);
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--rng-seed") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.rng_seed = parse_u32_decimal(argv[argi + 1], "RNG_SEED");
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--results") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.results_path = argv[argi + 1];
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--checkpoint") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.checkpoint_path = argv[argi + 1];
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--checkpoint-interval") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.checkpoint_interval = parse_int_decimal(argv[argi + 1], "CHECKPOINT_INTERVAL");
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--skip-board") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.skip_board = parse_board_index(argv[argi + 1]);
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--board-delay-ms") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.board_delay_ms = parse_int_decimal(argv[argi + 1], "BOARD_DELAY_MS");
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--dump-waveform") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.dump_waveform_dir = argv[argi + 1];
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--dump-waveform-count") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.dump_waveform_count = parse_int_decimal(argv[argi + 1], "DUMP_WAVEFORM_COUNT");
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--diag-flags") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.diag_flags = parse_int_decimal(argv[argi + 1], "DIAG_FLAGS");
            if (options.diag_flags < 0 || (options.diag_flags & ~DIAG_ALL_BITS) != 0) {
                die("--diag-flags must be 0 or a bitwise-OR of the DIAG_FLAGS table (see usage)");
            }
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--load-threads") == 0) {
            if (argi + 1 >= argc) {
                print_usage_and_exit();
            }
            options.load_threads = parse_int_decimal(argv[argi + 1], "LOAD_THREADS");
            if (options.load_threads < 0 || options.load_threads > RL_MAX_LOAD_THREADS) {
                die("--load-threads must be between 0 and 15 (see usage)");
            }
            argi += 2;
            continue;
        }
        if (strcmp(argv[argi], "--adaptive-diag") == 0) {
            options.adaptive_diag = true;
            ++argi;
            continue;
        }
        if (strcmp(argv[argi], "--random-diag") == 0) {
            options.random_diag = true;
            ++argi;
            continue;
        }
        break;
    }

    if (options.adaptive_diag && options.diag_flags != 0) {
        die("--adaptive-diag and --diag-flags are mutually exclusive - adaptive mode selects "
            "diag_flags per iteration via its own bandit");
    }
    if (options.random_diag && options.diag_flags != 0) {
        die("--random-diag and --diag-flags are mutually exclusive - random-diag mode selects "
            "diag_flags per iteration uniformly at random");
    }
    if (options.random_diag && options.adaptive_diag) {
        die("--random-diag and --adaptive-diag are mutually exclusive - pick one construct-"
            "selection policy");
    }

    if (argc - argi < 1) {
        print_usage_and_exit();
    }

    int rc = 0;

    if (strcmp(argv[argi], "ping") == 0) {
        if (argc - argi != 3) {
            print_usage_and_exit();
        }
        rc = rl_mode_ping(argv[argi + 1], parse_board_index(argv[argi + 2]));
    } else if (strcmp(argv[argi], "run1") == 0) {
        if (argc - argi != 5 && argc - argi != 6 && argc - argi != 7) {
            print_usage_and_exit();
        }
        int diag_flags = (argc - argi >= 6) ? parse_int_decimal(argv[argi + 5], "DIAG_FLAGS") : 0;
        if (diag_flags < 0 || (diag_flags & ~DIAG_ALL_BITS) != 0) {
            die("DIAG_FLAGS must be 0 or a bitwise-OR of the DIAG_FLAGS table (see usage)");
        }
        int load_threads = (argc - argi == 7) ? parse_int_decimal(argv[argi + 6], "LOAD_THREADS") : 0;
        if (load_threads < 0 || load_threads > RL_MAX_LOAD_THREADS) {
            die("LOAD_THREADS must be between 0 and 15 (see usage)");
        }
        rc = rl_mode_run1(argv[argi + 1],
                          parse_board_index(argv[argi + 2]),
                          parse_u32_decimal(argv[argi + 3], "SEED"),
                          parse_int_decimal(argv[argi + 4], "STEPS"),
                          diag_flags,
                          load_threads);
    } else if (strcmp(argv[argi], "rl") == 0) {
        if (argc - argi != 4) {
            print_usage_and_exit();
        }
        rc = rl_mode_loop(argv[argi + 1],
                          parse_u32_decimal(argv[argi + 2], "SEED_START"),
                          parse_u32_decimal(argv[argi + 3], "SEED_END"),
                          NULL,
                          &options);
    } else if (strcmp(argv[argi], "rl_scope") == 0) {
        if ((argc - argi) != 6 && (argc - argi) != 9 && (argc - argi) != 11 && (argc - argi) != 12) {
            print_usage_and_exit();
        }

        rigol_config_t rigol;
        memset(&rigol, 0, sizeof(rigol));
        rigol.scope_ip = argv[argi + 4];
        rigol.scope_port = argv[argi + 5];
        rigol.power_channels[0] = "CHAN1";
        rigol.power_channels[1] = "CHAN2";
        rigol.power_channels[2] = "CHAN3";
        rigol.trigger_channel = "CHAN4";
        rigol.pre_trigger_samples = 32;
        rigol.window_samples = 512;
        rigol.trigger_threshold_v = 1.0;
        rigol.timebase_scale_s = 0.0;
        rigol.timebase_offset_s = 0.0;
        rigol.enabled = true;

        if ((argc - argi) >= 9) {
            rigol.pre_trigger_samples = (size_t)parse_u32_decimal(argv[argi + 6], "PRE_TRIGGER_SAMPLES");
            rigol.window_samples = (size_t)parse_u32_decimal(argv[argi + 7], "WINDOW_SAMPLES");
            rigol.trigger_threshold_v = strtod(argv[argi + 8], NULL);
        }

        if ((argc - argi) >= 11) {
            rigol.timebase_scale_s = strtod(argv[argi + 9], NULL);
            rigol.timebase_offset_s = strtod(argv[argi + 10], NULL);
        }

        if ((argc - argi) == 12) {
            rigol.memory_depth_points = (size_t)parse_u32_decimal(argv[argi + 11], "MEMORY_DEPTH");
        }

        rigol_net_init();
        rc = rl_mode_loop(argv[argi + 1],
                          parse_u32_decimal(argv[argi + 2], "SEED_START"),
                          parse_u32_decimal(argv[argi + 3], "SEED_END"),
                          &rigol,
                          &options);
        rigol_net_cleanup();
    } else if (strcmp(argv[argi], "rl_diag") == 0) {
        if (argc - argi != 4) {
            print_usage_and_exit();
        }
        diag_options.rng_seed = options.rng_seed;
        diag_options.results_path = options.results_path;
        rc = rl_mode_diag(argv[argi + 1],
                          parse_u32_decimal(argv[argi + 2], "SEED_START"),
                          parse_u32_decimal(argv[argi + 3], "SEED_END"),
                          &diag_options);
    } else {
        print_usage_and_exit();
    }

    rl_log_close();
    return rc;
}
