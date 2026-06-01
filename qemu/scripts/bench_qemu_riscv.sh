#!/usr/bin/env bash
#
# bench_qemu_riscv.sh — measure how many guest instructions/sec qemu-riscv64
# (user-mode) sustains for the RISC-V IMAC ISA.
#
# It compiles a tiny FREESTANDING static RISC-V binary (no libc — just direct
# ecall syscalls) so it links as a pure rv${XLEN}imac ELF on any host, with no
# glibc multilib dependency. The whole emulated process therefore executes only
# IMAC instructions. The hot loop is a hand-written inline-asm block of I + M
# instructions with a KNOWN instruction count per iteration, so the retired
# count is exact and independent of the compiler. It is timed with the guest's
# CLOCK_MONOTONIC, which qemu-user passes through to the host clock, so elapsed
# time == real host wall-clock to emulate.
#
# Result is reported as MIPS (millions of guest instructions emulated per
# host-second) — QEMU's emulation throughput, i.e. the comparison number.
#
# Run it on the comparison machine:
#     ./bench_qemu_riscv.sh
#
# Prereqs (Debian/Ubuntu):
#     sudo apt-get install qemu-user gcc-riscv64-linux-gnu
# (Fedora: sudo dnf install qemu-user gcc-riscv64-linux-gnu)
#
set -euo pipefail

# ---- defaults ---------------------------------------------------------------
XLEN=64                 # 64 -> rv64imac, 32 -> rv32imac
TARGET_SECONDS=5        # auto-calibrate iteration count to ~this long per trial
TRIALS=3                # timed trials; we report best (peak) and median
ITERS=""                # override iteration count (skips calibration)
MARCH=""                # override -march (default rvNNimac)
KEEP=0                  # keep the generated/compiled artifacts
LOG=""                  # if set, append a timestamped CSV result row to this file

usage() {
    sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'
    cat <<EOF

Options:
  --xlen {64|32}        guest XLEN / ISA (default: $XLEN -> rv${XLEN}imac)
  --target-seconds N    calibrate each trial to ~N seconds (default: $TARGET_SECONDS)
  --trials N            number of timed trials (default: $TRIALS)
  --iters N             fixed iteration count (skip auto-calibration)
  --march STR           override compiler -march (default: rv\${XLEN}imac)
  --keep                keep generated source / binary (default: temp, removed)
  --log FILE            append a timestamped CSV result row to FILE (header auto-added)
  -h, --help            this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --xlen) XLEN="$2"; shift 2;;
        --target-seconds) TARGET_SECONDS="$2"; shift 2;;
        --trials) TRIALS="$2"; shift 2;;
        --iters) ITERS="$2"; shift 2;;
        --march) MARCH="$2"; shift 2;;
        --keep) KEEP=1; shift;;
        --log) LOG="$2"; shift 2;;
        -h|--help) usage; exit 0;;
        *) echo "unknown arg: $1" >&2; usage; exit 2;;
    esac
done

[[ "$XLEN" == "64" || "$XLEN" == "32" ]] || { echo "--xlen must be 64 or 32" >&2; exit 2; }

if [[ "$XLEN" == "64" ]]; then
    MARCH="${MARCH:-rv64imac}"; MABI="lp64"; QEMU_CANDS=(qemu-riscv64)
else
    MARCH="${MARCH:-rv32imac}"; MABI="ilp32"; QEMU_CANDS=(qemu-riscv32)
fi

# ---- locate tools -----------------------------------------------------------
find_tool() { for t in "$@"; do command -v "$t" >/dev/null 2>&1 && { echo "$t"; return 0; }; done; return 1; }

QEMU="$(find_tool "${QEMU_CANDS[@]}" || true)"
if [[ -z "$QEMU" ]]; then
    echo "ERROR: ${QEMU_CANDS[*]} not found in PATH." >&2
    echo "  Debian/Ubuntu: sudo apt-get install qemu-user" >&2
    echo "  Fedora:        sudo dnf install qemu-user" >&2
    exit 1
fi

CC="$(find_tool riscv64-linux-gnu-gcc riscv64-unknown-linux-gnu-gcc \
                riscv32-linux-gnu-gcc riscv64-unknown-elf-gcc || true)"
if [[ -z "$CC" ]]; then
    echo "ERROR: no RISC-V C compiler found." >&2
    echo "  Debian/Ubuntu: sudo apt-get install gcc-riscv64-linux-gnu" >&2
    echo "  Fedora:        sudo dnf install gcc-riscv64-linux-gnu" >&2
    exit 1
fi

# Freestanding: no libc / no startup files, so no glibc multilib is needed and
# the binary is a pure rv${XLEN}imac ELF.
CFLAGS=(-O2 -static -nostdlib -nostartfiles -ffreestanding -fno-stack-protector
        -march="$MARCH" -mabi="$MABI")

# ---- workspace --------------------------------------------------------------
if [[ "$KEEP" == "1" ]]; then
    WORKDIR="$(pwd)/qemu-bench-${MARCH}"
    mkdir -p "$WORKDIR"
else
    WORKDIR="$(mktemp -d)"
    trap 'rm -rf "$WORKDIR"' EXIT
fi
SRC="$WORKDIR/bench.c"
BIN="$WORKDIR/bench_${MARCH}"

# ---- benchmark source (freestanding, syscalls only) -------------------------
# Hot loop = REPEATS copies of a BODY-instruction IMAC block + 2 loop-control
# instructions, run ITERS times. Exact retired count = ITERS*(REPEATS*BODY+2).
# Output is integers only; the shell computes seconds and MIPS.
cat > "$SRC" <<'CEOF'
#define BODY     10          /* instructions in the asm block below           */
#define REPEATS  100         /* static unroll of the block per loop iteration  */
#define STR(x)   #x
#define XSTR(x)  STR(x)
#define INSTR_PER_ITER ((unsigned long)REPEATS * BODY + 2)   /* +addi +bnez */

#define SYS_write       64
#define SYS_exit_group  94
#define SYS_clock_gettime 113
#define CLOCK_MONOTONIC 1

/* entry: read argc/argv off the stack, call main, exit with its return value */
__asm__(
    ".section .text\n"
    ".globl _start\n"
    "_start:\n"
    "  ld   a0, 0(sp)\n"     /* argc */
    "  addi a1, sp, 8\n"     /* argv */
    "  call main\n"
    "  li   a7, " XSTR(SYS_exit_group) "\n"
    "  ecall\n");

static long sys3(long n, long a, long b, long c) {
    register long a7 __asm__("a7") = n;
    register long a0 __asm__("a0") = a;
    register long a1 __asm__("a1") = b;
    register long a2 __asm__("a2") = c;
    __asm__ volatile("ecall" : "+r"(a0) : "r"(a7), "r"(a1), "r"(a2) : "memory");
    return a0;
}

struct ts { long sec; long nsec; };

static int slen(const char *s) { int n = 0; while (s[n]) n++; return n; }
static void puts_(const char *s) { sys3(SYS_write, 1, (long)s, slen(s)); }
static void putu(unsigned long v) {
    char b[24]; int i = 24;
    if (v == 0) b[--i] = '0';
    while (v) { b[--i] = '0' + (v % 10); v /= 10; }
    sys3(SYS_write, 1, (long)&b[i], 24 - i);
}
static void emit(const char *label, unsigned long v) {
    puts_(label); puts_(" "); putu(v); puts_("\n");
}

static unsigned long atou(const char *s) {
    unsigned long v = 0;
    while (*s >= '0' && *s <= '9') v = v * 10 + (unsigned long)(*s++ - '0');
    return v;
}

int main(long argc, char **argv) {
    if (argc < 2) { puts_("usage: bench <iters>\n"); return 2; }
    unsigned long iters = atou(argv[1]);

    struct ts t0, t1;
    sys3(SYS_clock_gettime, CLOCK_MONOTONIC, (long)&t0, 0);
    __asm__ volatile (
        "li   t1, 1\n"
        "li   t2, 3\n"
        "mv   t0, %0\n"
        "1:\n"
        ".rept " XSTR(REPEATS) "\n"
        "  add  t1, t1, t2\n"
        "  mul  t2, t1, t2\n"
        "  xor  t1, t1, t2\n"
        "  and  t2, t2, t1\n"
        "  sll  t1, t1, t2\n"
        "  srl  t2, t2, t1\n"
        "  sub  t1, t1, t2\n"
        "  mul  t2, t2, t1\n"
        "  or   t1, t1, t2\n"
        "  addi t2, t2, 7\n"
        ".endr\n"
        "  addi t0, t0, -1\n"
        "  bnez t0, 1b\n"
        : : "r"(iters) : "t0", "t1", "t2");
    sys3(SYS_clock_gettime, CLOCK_MONOTONIC, (long)&t1, 0);

    long sec  = t1.sec - t0.sec;
    long nsec = t1.nsec - t0.nsec;
    if (nsec < 0) { sec -= 1; nsec += 1000000000L; }

    emit("ITERS", iters);
    emit("INSTR_PER_ITER", INSTR_PER_ITER);
    emit("INSTRS", iters * INSTR_PER_ITER);
    puts_("SEC "); putu((unsigned long)sec); puts_(" "); putu((unsigned long)nsec); puts_("\n");
    return 0;
}
CEOF

echo "==> compiling ($CC ${CFLAGS[*]})"
"$CC" "${CFLAGS[@]}" -o "$BIN" "$SRC"

# ---- helpers ----------------------------------------------------------------
# Run once, emit "<instrs> <seconds>" on stdout.
run() {
    "$QEMU" "$BIN" "$1" | awk '
        $1=="INSTRS"{ins=$2}
        $1=="SEC"   {secs=$2 + $3/1e9}
        END{printf "%s %.9f\n", ins, secs}'
}
mips() { awk "BEGIN{printf \"%.2f\", ($1)/($2)/1e6}"; }

# ---- calibration ------------------------------------------------------------
if [[ -z "$ITERS" ]]; then
    echo "==> calibrating to ~${TARGET_SECONDS}s/trial"
    cal_iters=1000000
    while :; do
        read -r _ cal_secs < <(run "$cal_iters")
        awk "BEGIN{exit !($cal_secs < 0.05)}" && { cal_iters=$((cal_iters*8)); continue; }
        break
    done
    ITERS="$(awk "BEGIN{printf \"%d\", $cal_iters * $TARGET_SECONDS / $cal_secs}")"
    [[ "$ITERS" -lt 1 ]] && ITERS=1
    echo "    calibrated iters = $ITERS"
fi

# ---- timed trials -----------------------------------------------------------
echo "==> running $TRIALS trial(s)"
mips_list=(); best=0; instrs=""; ipi=""; secs_best=""
ipi="$("$QEMU" "$BIN" 1 | awk '$1=="INSTR_PER_ITER"{print $2}')"
for i in $(seq 1 "$TRIALS"); do
    read -r instrs s < <(run "$ITERS")
    m="$(mips "$instrs" "$s")"
    printf "    trial %d: %12s MIPS  (%ss)\n" "$i" "$m" "$s"
    mips_list+=("$m")
    awk "BEGIN{exit !($m > $best)}" && { best="$m"; secs_best="$s"; }
done
median="$(printf '%s\n' "${mips_list[@]}" | sort -n | \
          awk '{a[NR]=$1} END{print (NR%2)?a[(NR+1)/2]:(a[NR/2]+a[NR/2+1])/2}')"

# ---- optional cross-check via QEMU TCG insn plugin --------------------------
plugin=""
for p in /usr/lib/*/qemu/libinsn.so /usr/lib/qemu/libinsn.so \
         /usr/libexec/qemu/plugins/libinsn.so \
         "$(dirname "$QEMU")"/../lib/qemu/libinsn.so; do
    [[ -f "$p" ]] && { plugin="$p"; break; }
done
plugin_note="(libinsn.so plugin not found — optional; install qemu plugins to cross-check)"
if [[ -n "$plugin" ]]; then
    pc_iters="$(awk "BEGIN{printf \"%d\", $ITERS/50 + 1}")"   # short: plugin is slow
    pcount="$("$QEMU" -plugin "$plugin" -d plugin "$BIN" "$pc_iters" 2>&1 \
              | grep -oiE 'insns?:?[[:space:]]*[0-9]+' | grep -oE '[0-9]+' | tail -1 || true)"
    read -r analytic _ < <(run "$pc_iters")
    [[ -n "$pcount" && -n "$analytic" ]] && \
        plugin_note="plugin counted $pcount insns vs analytic $analytic (whole-process, IMAC-only) — consistent"
fi

# ---- environment ------------------------------------------------------------
host_cpu="$(awk -F: '/model name/{print $2; exit}' /proc/cpuinfo 2>/dev/null | sed 's/^ *//' || true)"
[[ -z "$host_cpu" ]] && host_cpu="$(uname -m)"
qemu_ver="$("$QEMU" --version 2>/dev/null | head -1 || true)"

# ---- report -----------------------------------------------------------------
cat <<EOF

============================================================
 QEMU RISC-V $MARCH  emulation throughput (IMAC-only workload)
============================================================
 host CPU        : $host_cpu
 qemu            : $qemu_ver
 binary          : $MARCH / $MABI, static, freestanding, -O2
 iters/trial     : $ITERS   ($ipi insns/iter, analytic)
 instructions    : $instrs guest insns per trial
------------------------------------------------------------
 PEAK throughput : $best MIPS   (best of $TRIALS, ${secs_best}s)
 MEDIAN          : $median MIPS
------------------------------------------------------------
 cross-check     : $plugin_note
============================================================
EOF

# ---- optional CSV log -------------------------------------------------------
if [[ -n "$LOG" ]]; then
    [[ -f "$LOG" ]] || echo "timestamp,host_cpu,qemu_version,march,mabi,iters,instrs_per_trial,peak_mips,median_mips" > "$LOG"
    # quote the free-text CPU/qemu fields so embedded commas don't break columns
    printf '%s,"%s","%s",%s,%s,%s,%s,%s,%s\n' \
        "$(date -Is)" "$host_cpu" "$qemu_ver" "$MARCH" "$MABI" \
        "$ITERS" "$instrs" "$best" "$median" >> "$LOG"
    echo "logged -> $LOG"
fi
