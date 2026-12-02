#!/usr/bin/env bash
# Runs one full_slam example app on TUM-VI corridor1 N times, strictly one at a
# time, and scores every trajectory with tools/ate.py.
#
# Usage: tools/corridor1_runs.sh <mono|stereo> <label> <count> [app flags...]
#
#   mono   monocular_full_slam, scored with `--align sim3`
#   stereo binocular_full_slam, scored with `--align se3`
#   label  names the output directory (letters, digits, '.', '_', '-')
#   count  number of runs (>= 1)
#   app flags are passed to the app after the fixed ones (--rate=0,
#   --vocabulary, --trajectory_out), e.g. --loop_closing or --max-frames=300.
#   The token RUNDIR in an app flag is replaced by the run's own directory
#   (<output root>/<label>/run<N>), so `--loop_csv RUNDIR/loops.csv` gives each
#   run its own CSV (for tools/loop_report.py).
#
# Environment (defaults in brackets):
#   VOYAHSLAM_CORRIDOR1    dataset root [$HOME/Downloads/dataset-corridor1_1024_16]
#   VOYAHSLAM_ORBVOC_BIN   binary vocabulary [$HOME/data/vocabulary/ORBvoc.bin]
#   VOYAHSLAM_RELEASE_DIR  Release build tree [build/build/Release, from the repository root]
#   VOYAHSLAM_RUNS         output root [$HOME/data/voyahslam-runs/phase3]
#
# Output, under $VOYAHSLAM_RUNS/<label>/:
#   run<N>/cmd.txt         command line, git revision, tracked-file status, date
#   run<N>/app.log         the app's stdout and stderr
#   run<N>/trajectory.txt  the app's trajectory
#   run<N>/time.txt        /usr/bin/time -v
#   run<N>/ate.txt         tools/ate.py output
#   summary.tsv            one row per run (the header is written once):
#     label run exit wall_s max_rss_kb ate_rmse_m matched total maps
#     loops_corrected loops_rejected merges merges_rejected loops_dry_run merges_dry_run
#     gba_runs gba_interrupted gba_budget gba_max_ms stop_ms reactivations
#   Column meaning (counted from the app's log): loops_corrected = "Loop
#   corrected:" lines; loops_rejected = "Loop rejected:" lines (loop corrections
#   only); merges = the Mapper's "Map N merged into map M" info lines;
#   merges_rejected = "Merge rejected:" lines; loops_dry_run / merges_dry_run = "Loop dry run:" /
#   "Merge dry run:" lines (with --loop_dry_run nothing is corrected or
#   rejected, every verified candidate is a dry-run line). All rejections are
#   loops_rejected + merges_rejected. Global BA (Phase 3): gba_runs = "Global BA
#   of map .. Frames, .. points in" lines (finished runs); gba_interrupted =
#   "interrupted after" lines; gba_budget = "budget reached after" lines;
#   gba_max_ms = the largest time of the finished and interrupted lines (n/a
#   with none); stop_ms = the number on the app's "Slam::Stop() took" line (n/a
#   when absent). Atlas (Phase 3): reactivations = "reactivated:" lines (an
#   inactive map made active again on a Tracker's request, with
#   --keep_lost_maps). The first twenty columns are unchanged; a summary.tsv
#   written by an older version of this tool has fewer columns, so use a new
#   label rather than appending to it (the tool refuses to).
#
# Runs are timing-sensitive: never start a build, a test or another app while
# this runs. The tool refuses to start while any monocular_full_slam or
# binocular_full_slam process exists (exit status 2). Exit status: 0 when every
# app exited with 0, 1 when one did not, 2 on a usage error or a busy machine.
#
# Needs bash, coreutils, procps, python3 and /usr/bin/time; nothing else.

set -euo pipefail

usage() {
    sed -n '2,/^$/p' "$0" | sed 's/^# \{0,1\}//' >&2
    exit 2
}

[ "$#" -ge 3 ] || usage
mode=$1
label=$2
count=$3
shift 3

case "$mode" in
    mono) app=monocular_full_slam align=sim3 ;;
    stereo) app=binocular_full_slam align=se3 ;;
    *) echo "unknown mode '$mode' (mono or stereo)" >&2; usage ;;
esac
if ! [[ "$label" =~ ^[A-Za-z0-9._-]+$ ]] || [ "$label" = "." ] || [ "$label" = ".." ]; then
    echo "bad label '$label' (letters, digits, '.', '_', '-')" >&2
    exit 2
fi
if ! [[ "$count" =~ ^[1-9][0-9]*$ ]]; then
    echo "bad count '$count' (a positive integer)" >&2
    exit 2
fi

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
dataset=${VOYAHSLAM_CORRIDOR1:-$HOME/Downloads/dataset-corridor1_1024_16}
vocabulary=${VOYAHSLAM_ORBVOC_BIN:-$HOME/data/vocabulary/ORBvoc.bin}
release=${VOYAHSLAM_RELEASE_DIR:-build/build/Release}
case "$release" in /*) ;; *) release=$repo/$release ;; esac
runs_root=${VOYAHSLAM_RUNS:-$HOME/data/voyahslam-runs/phase3}
binary=$release/examples/full_slam/$app
mocap=$dataset/mav0/mocap0/data.csv

[ -x "$binary" ] || { echo "no $binary (build the Release apps first)" >&2; exit 2; }
[ -f "$mocap" ] || { echo "no $mocap" >&2; exit 2; }
[ -f "$vocabulary" ] || { echo "no $vocabulary" >&2; exit 2; }
[ -x /usr/bin/time ] || { echo "no /usr/bin/time" >&2; exit 2; }

out_dir=$runs_root/$label
summary=$out_dir/summary.tsv
mkdir -p "$out_dir"
summary_header="label	run	exit	wall_s	max_rss_kb	ate_rmse_m	matched	total	maps	loops_corrected	loops_rejected	merges	merges_rejected	loops_dry_run	merges_dry_run	gba_runs	gba_interrupted	gba_budget	gba_max_ms	stop_ms	reactivations"
if [ ! -s "$summary" ]; then
    printf '%s\n' "$summary_header" >"$summary"
elif [ "$(head -n 1 "$summary")" != "$summary_header" ]; then
    echo "$summary has an older column layout; use a new label" >&2
    exit 2
fi

# The comm name is cut at 15 characters: "monocular_full_", "binocular_full_".
# Matching the name (not the command line) keeps this check from finding the
# shell that started this tool.
busy_check() {
    if pgrep -x '(monocular|binocular)_full_' >/dev/null; then
        echo "another monocular_full_slam / binocular_full_slam is running; runs must not overlap" >&2
        exit 2
    fi
}

count_matches() { # pattern file
    grep -c -- "$1" "$2" || true
}

any_failed=0
for ((i = 1; i <= count; i++)); do
    busy_check
    run_dir=$out_dir/run$i
    mkdir -p "$run_dir"
    app_flags=()
    for flag in "$@"; do app_flags+=("${flag//RUNDIR/$run_dir}"); done
    cmd=("$binary" "$dataset" --rate=0 --vocabulary "$vocabulary" --trajectory_out "$run_dir/trajectory.txt" "${app_flags[@]}")
    {
        printf '%q ' /usr/bin/time -v -o "$run_dir/time.txt" "${cmd[@]}"
        printf '\n'
        echo "git revision: $(git -C "$repo" rev-parse HEAD)"
        echo "git status (tracked files):"
        git -C "$repo" status --short --untracked-files=no
        echo "date: $(date -Is)"
    } >"$run_dir/cmd.txt"

    echo "[$label run$i/$count] $app $*" >&2
    status=0
    /usr/bin/time -v -o "$run_dir/time.txt" "${cmd[@]}" >"$run_dir/app.log" 2>&1 || status=$?

    ate_rmse=n/a matched=n/a total=n/a
    if python3 "$repo/tools/ate.py" "$run_dir/trajectory.txt" "$mocap" --align "$align" >"$run_dir/ate.txt" 2>&1; then
        ate_rmse=$(sed -n 's/^ATE RMSE: \([0-9.]*\) m.*/\1/p' "$run_dir/ate.txt")
    fi
    # The pose counts are printed before the alignment, so they exist even when the fit failed.
    pairs=$(sed -n 's/^matched poses: \([0-9]*\) of \([0-9]*\)$/\1 \2/p' "$run_dir/ate.txt" 2>/dev/null || true)
    [ -n "$pairs" ] && { matched=${pairs% *}; total=${pairs#* *}; }
    [ -n "$ate_rmse" ] || ate_rmse=n/a

    wall_s=n/a max_rss=n/a
    if [ -f "$run_dir/time.txt" ]; then
        elapsed=$(sed -n 's/.*Elapsed (wall clock) time (h:mm:ss or m:ss): //p' "$run_dir/time.txt")
        [ -z "$elapsed" ] || wall_s=$(awk -F: '{s = 0; for (k = 1; k <= NF; k++) s = s * 60 + $k; printf "%.2f", s}' <<<"$elapsed")
        max_rss=$(sed -n 's/.*Maximum resident set size (kbytes): //p' "$run_dir/time.txt")
        [ -n "$max_rss" ] || max_rss=n/a
    fi

    maps=$( (grep '^atlas:' "$run_dir/app.log" || true) | tail -n 1 | (grep -o ' map [0-9]* (' || true) | wc -l)
    corrected=$(count_matches 'Loop corrected:' "$run_dir/app.log")
    rejected=$(count_matches 'Loop rejected:' "$run_dir/app.log")
    # Only the Mapper's own line: the Tracker (info and debug) logs "Map N merged into map M" as well
    # since Phase 3, which counted every merge three times.
    merged=$(count_matches '\[Mapper\] \[info\] Map [0-9]* merged into map' "$run_dir/app.log")
    merges_rejected=$(count_matches 'Merge rejected:' "$run_dir/app.log")
    loops_dry_run=$(count_matches 'Loop dry run:' "$run_dir/app.log")
    merges_dry_run=$(count_matches 'Merge dry run:' "$run_dir/app.log")

    gba_runs=$(count_matches 'Global BA of map .* Frames, .* points in' "$run_dir/app.log")
    gba_interrupted=$(count_matches 'Global BA of map .* interrupted after' "$run_dir/app.log")
    gba_budget=$(count_matches 'Global BA of map .* budget reached after' "$run_dir/app.log")
    gba_max_ms=$( (grep -E 'Global BA of map .* (Frames, .* points in|interrupted after) ' "$run_dir/app.log" || true) |
        sed -E 's/.*(points in|interrupted after) ([0-9.]+) ms.*/\2/' |
        awk 'BEGIN { m = -1 } $1 + 0 > m { m = $1 + 0 } END { if (m < 0) print "n/a"; else printf "%.1f\n", m }')
    stop_ms=$( (grep 'Slam::Stop() took' "$run_dir/app.log" || true) | tail -n 1 | sed -E 's/.*took ([0-9.]+) ms.*/\1/')
    [ -n "$stop_ms" ] || stop_ms=n/a
    reactivations=$(count_matches 'reactivated:' "$run_dir/app.log")

    printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' \
        "$label" "$i" "$status" "$wall_s" "$max_rss" "$ate_rmse" "$matched" "$total" "$maps" \
        "$corrected" "$rejected" "$merged" "$merges_rejected" "$loops_dry_run" "$merges_dry_run" \
        "$gba_runs" "$gba_interrupted" "$gba_budget" "$gba_max_ms" "$stop_ms" "$reactivations" >>"$summary"
    [ "$status" -eq 0 ] || any_failed=1
done

echo "summary ($summary):"
cat "$summary"
[ "$any_failed" -eq 0 ] || { echo "at least one app exited with a non-zero status" >&2; exit 1; }
