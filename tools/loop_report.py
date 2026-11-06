#!/usr/bin/env python3
"""Loop-closing diagnosis report from full_slam runs on TUM-VI corridor1.

Usage: tools/loop_report.py <run_dir> [<run_dir> ...] --dataset <root>
           --reference <trajectory.txt> [--mode mono|stereo] [--markdown]
           [--max-list N]

<run_dir>: one run of tools/corridor1_runs.sh (<runs>/<label>/run<N>) holding
`loops.csv` (the app's --loop_csv RUNDIR/loops.csv) and `app.log` (the Mapper's
"Loop corrected:" / "merged into map" info lines are the accepted corrections;
the `atlas:` line gives the number of maps).

<root>: the dataset root; `mav0/cam0/data.csv` maps a timestamp to the image
index (the row number, 0-based; nearest row within 1 ms) and
`mav0/mocap0/data.csv` gives the start room: its timestamps are split into
intervals at gaps above 1 s, and a loop is the return to the start room when
its query lies in the last interval and its match in the first.

<reference>: a TUM trajectory (`t tx ty tz qx qy qz qw`, seconds) without
loop closing, normally the stereo baseline run 1. "ref" is the distance and the
rotation angle between the reference poses nearest the two Frames' timestamps
(within 50 ms). Class: true (ref at most 1 m), false (at least 2 m), between
otherwise (the 2026-10-09 smoke's classification, docs/DESIGN.md).

Sections per run, symptom first: (1) the documented look-alikes and the start
room return, corrected or not, and the number of maps; (2) every published loop
and merge; (3) true returns the normal gate rejected; (4) per class the
distributions the defaults are fitted from, and the (path, value) lists. With
several runs a combined section pools them. --markdown prints the tables in
Markdown. --max-list N thins the (path, value) lists to N rows (0: all).
Pure Python (standard library only).
"""

import argparse
import bisect
import csv
import math
import os
import re
import statistics
import sys

# The documented look-alikes: (name, query image range, match image range).
LOOK_ALIKES = [
    ('2215-2236 vs 692-807', (2215, 2236), (692, 807)),
    ('3210 to 792', (3210, 3210), (792, 792)),
    ('4666 to 4029', (4666, 4666), (4029, 4029)),
    ('5017 to 2950', (5017, 5017), (2950, 2950)),
    ('2262 to 1587', (2262, 2262), (1587, 1587)),
]
LOOK_ALIKE_MARGIN = 15  # image indices
TRUE_MAX_M = 1.0
FALSE_MIN_M = 2.0

CORRECTED_RE = re.compile(
    r'Loop corrected: Frame (\d+) \(t=([0-9.]+)\) with Frame (\d+) \(t=([0-9.]+)\).*?'
    r'outlier share ([0-9.]+) \(before ([0-9.]+)\) of (\d+) observations')
MERGED_RE = re.compile(
    r'Map (\d+) merged into map (\d+): Frame (\d+) \(t=([0-9.]+)\) with Frame (\d+) \(t=([0-9.]+)\).*?'
    r'outlier share weld ([0-9.]+) \(before ([0-9.]+)')


def fail(message):
    sys.exit('loop_report.py: ' + message)


# ---------------------------------------------------------------- inputs


def read_reference(path):
    """Returns sorted [(t, (x, y, z), (qx, qy, qz, qw))] of every map section."""
    poses = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            v = [float(x) for x in line.split()]
            poses.append((v[0], tuple(v[1:4]), tuple(v[4:8])))
    if not poses:
        fail('no poses in ' + path)
    poses.sort(key=lambda p: p[0])
    return poses


def read_timestamps(path):
    """Seconds of each data row of a EuRoC csv (first column in ns)."""
    times = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            times.append(int(line.split(',')[0]) * 1e-9)
    return times


def split_intervals(times, gap):
    intervals = []
    start = previous = times[0]
    for t in times[1:]:
        if t - previous > gap:
            intervals.append((start, previous))
            start = t
        previous = t
    intervals.append((start, previous))
    return intervals


class Dataset:
    def __init__(self, root, reference_path):
        self.image_times = read_timestamps(os.path.join(root, 'mav0', 'cam0', 'data.csv'))
        mocap = read_timestamps(os.path.join(root, 'mav0', 'mocap0', 'data.csv'))
        self.intervals = split_intervals(mocap, 1.0)
        self.reference = read_reference(reference_path)
        self.reference_times = [p[0] for p in self.reference]

    def image_index(self, t, tolerance=1e-3):
        """Nearest image row to t seconds within the tolerance, else None."""
        if t is None:
            return None
        i = bisect.bisect_left(self.image_times, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.image_times) and (best is None or abs(self.image_times[j] - t) < abs(self.image_times[best] - t)):
                best = j
        if best is not None and abs(self.image_times[best] - t) <= tolerance:
            return best
        return None

    def pose(self, t):
        i = bisect.bisect_left(self.reference_times, t)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.reference) and (best is None or abs(self.reference_times[j] - t) < abs(self.reference_times[best] - t)):
                best = j
        if best is not None and abs(self.reference_times[best] - t) <= 0.05:
            return self.reference[best]
        return None

    def ref(self, t_query, t_match):
        """(distance m, rotation deg) between the reference poses, or None."""
        if t_query is None or t_match is None:
            return None
        a, b = self.pose(t_query), self.pose(t_match)
        if a is None or b is None:
            return None
        distance = math.dist(a[1], b[1])
        dot = abs(sum(x * y for x, y in zip(a[2], b[2])))
        rotation = math.degrees(2.0 * math.acos(min(1.0, dot)))
        return distance, rotation

    def is_start_room_return(self, t_query, t_match):
        if t_query is None or t_match is None or len(self.intervals) < 2:
            return False
        first, last = self.intervals[0], self.intervals[-1]
        return last[0] - 0.05 <= t_query <= last[1] + 0.05 and first[0] - 0.05 <= t_match <= first[1] + 0.05


def classify(ref):
    if ref is None:
        return 'unknown'
    if ref[0] <= TRUE_MAX_M:
        return 'true'
    if ref[0] >= FALSE_MIN_M:
        return 'false'
    return 'between'


def num(text):
    return float(text) if text not in ('', None) else None


class Run:
    """One run directory: its rows and accepted corrections."""

    def __init__(self, path, dataset):
        self.path = path
        self.dataset = dataset
        self.name = os.path.join(os.path.basename(os.path.dirname(os.path.abspath(path))), os.path.basename(os.path.abspath(path)))
        loops_csv = os.path.join(path, 'loops.csv')
        app_log = os.path.join(path, 'app.log')
        if not os.path.isfile(loops_csv):
            fail('no ' + loops_csv)
        with open(loops_csv, newline='') as f:
            self.rows = list(csv.DictReader(f))
        self.log_lines = []
        if os.path.isfile(app_log):
            with open(app_log, errors='replace') as f:
                self.log_lines = f.read().splitlines()
        self.frame_time = {}
        for row in self.rows:
            for side in ('query', 'match'):
                t = num(row[side + '_t'])
                if t is not None:
                    self.frame_time[(row[side + '_map'], row[side + '_frame'])] = t
        self.corrections = self._read_corrections()
        self.num_maps = self._read_num_maps()

    def _read_corrections(self):
        """Accepted corrections from the Mapper's info lines."""
        found = []
        for line in self.log_lines:
            m = CORRECTED_RE.search(line)
            if m:
                found.append({'kind': 'Loop', 'query_frame': m.group(1), 'query_t': float(m.group(2)),
                              'match_frame': m.group(3), 'match_t': float(m.group(4)),
                              'share': float(m.group(5)), 'before': float(m.group(6)), 'n': int(m.group(7))})
                continue
            m = MERGED_RE.search(line)
            if m:
                found.append({'kind': 'Merge', 'query_frame': m.group(3), 'query_t': float(m.group(4)),
                              'match_frame': m.group(5), 'match_t': float(m.group(6)),
                              'share': float(m.group(7)), 'before': float(m.group(8)), 'n': None})
        return found

    def _read_num_maps(self):
        atlas = [line for line in self.log_lines if line.startswith('atlas:')]
        if not atlas:
            return None
        return len(re.findall(r' map \d+ \(', atlas[-1]))

    def rows_of(self, event):
        return [r for r in self.rows if r['event'] == event]

    def time_of(self, row, side):
        t = num(row[side + '_t'])
        if t is None:
            t = self.frame_time.get((row[side + '_map'], row[side + '_frame']))
        return t

    def published(self):
        """Every detected row with its timestamps, indices, ref, class, drift and verdict."""
        candidates = self.rows_of('candidate')
        rejected = self.rows_of('rejected')
        out = []
        for row in self.rows_of('detected'):
            tq, tm = self.time_of(row, 'query'), self.time_of(row, 'match')
            ref = self.dataset.ref(tq, tm)
            drift = self._published_drift(row, candidates)
            verdict = self._verdict(row, rejected)
            out.append({'row': row, 'tq': tq, 'tm': tm, 'iq': self.dataset.image_index(tq, 2e-3),
                        'im': self.dataset.image_index(tm, 2e-3), 'ref': ref, 'cls': classify(ref),
                        'start': self.dataset.is_start_room_return(tq, tm), 'drift': drift, 'verdict': verdict})
        return out

    @staticmethod
    def _published_drift(detected, candidates):
        """The candidate record of the Sim3 a LoopDetected published, or None.

        The published Sim3 is the one tested for the detection query itself:
        the Refinement record of that query (a later query confirming a pending
        region), else its Candidate record. A CovisibleConfirmation is a
        covisible Frame's own pair and path, so it is never taken, and neither
        is a record of another query or of another match Frame.
        """
        matching = [c for c in candidates
                    if c['query_map'] == detected['query_map'] and c['query_frame'] == detected['query_frame']
                    and c['match_map'] == detected['match_map'] and c['match_frame'] == detected['match_frame']
                    and c['confirming_frame'] == detected['query_frame']
                    and c['site'] in ('Refinement', 'Candidate')]
        for site in ('Refinement', 'Candidate'):
            of_site = [c for c in matching if c['site'] == site]
            if of_site:
                record = of_site[-1]
                return record if record['has_drift'] == '1' else None
        return None

    def _verdict(self, detected, rejected):
        for r in rejected:
            if r['query_frame'] == detected['query_frame'] and r['match_frame'] == detected['match_frame']:
                text = '%s %.3f (before %.3f) of %s' % (r['reason'], float(r['outlier_share']),
                                                         float(r['outlier_share_before']), r['num_observations'])
                if r['reason'] == 'DryRun':
                    return ('dry run', text)
                return ('rejected', text)
        for c in self.corrections:
            if c['query_frame'] == detected['query_frame'] and c['match_frame'] == detected['match_frame']:
                return ('corrected', 'share %.3f (before %.3f)' % (c['share'], c['before']))
        return ('none', 'no verdict (guards or still pending)')

    def correction_indices(self):
        """[(query index, match index, query t, match t, kind)] of the accepted corrections."""
        out = []
        for c in self.corrections:
            out.append((self.dataset.image_index(c['query_t'], 2e-3), self.dataset.image_index(c['match_t'], 2e-3),
                        c['query_t'], c['match_t'], c['kind']))
        return out


# ---------------------------------------------------------------- output


class Printer:
    def __init__(self, markdown):
        self.markdown = markdown

    def heading(self, level, text):
        if self.markdown:
            print('\n%s %s\n' % ('#' * level, text))
        else:
            print('\n%s%s' % ('' if level > 1 else '=== ', text))
            if level > 1:
                print('-' * len(text))

    def line(self, text=''):
        print(text)

    def table(self, headers, rows):
        rows = [[str(c) for c in r] for r in rows]
        if self.markdown:
            print('| ' + ' | '.join(headers) + ' |')
            print('|' + '|'.join(' --- ' for _ in headers) + '|')
            for r in rows:
                print('| ' + ' | '.join(r) + ' |')
            return
        widths = [max([len(h)] + [len(r[i]) for r in rows]) for i, h in enumerate(headers)]
        print('  '.join(h.ljust(w) for h, w in zip(headers, widths)))
        for r in rows:
            print('  '.join(c.ljust(w) for c, w in zip(r, widths)))


def fmt(value, digits=3):
    if value is None:
        return '-'
    return ('%.' + str(digits) + 'f') % value


def yes(flag):
    return 'yes' if flag else 'no'


def near(index, rng, margin=LOOK_ALIKE_MARGIN):
    return index is not None and rng[0] - margin <= index <= rng[1] + margin


def stats_text(values):
    if not values:
        return 'n=0'
    return 'n=%d min %.4g median %.4g max %.4g' % (len(values), min(values), statistics.median(values), max(values))


# ---------------------------------------------------------------- sections


def symptom_section(out, runs):
    out.heading(2, 'Symptom')
    for run in runs:
        published = run.published()
        corrected = run.correction_indices()
        rows = []
        for name, qrange, mrange in LOOK_ALIKES:
            hits = [c for c in corrected if near(c[0], qrange) and near(c[1], mrange)]
            attempted = [p for p in published if near(p['iq'], qrange) and near(p['im'], mrange)]
            detail = '; '.join('%s->%s %s' % (p['iq'], p['im'], p['verdict'][0] + ' ' + p['verdict'][1]) for p in attempted[:3])
            rows.append((name, yes(hits), yes(attempted), detail or '-'))
        out.line('%s' % run.name)
        out.table(['look-alike (query vs match image)', 'corrected', 'published', 'published as'], rows)
        start_published = [p for p in published if p['start']]
        start_corrected = [c for c in corrected
                           if run.dataset.is_start_room_return(c[2], c[3])]
        out.line()
        out.table(['start room return', 'answer'],
                  [('detected (published)', yes(start_published)),
                   ('corrected', yes(start_corrected)),
                   ('maps at the end', run.num_maps if run.num_maps is not None else 'n/a (no atlas line)'),
                   ('accepted corrections', len(run.corrections))])
        out.line()
    if len(runs) > 1:
        out.line('Over %d runs:' % len(runs))
        rows = []
        for name, qrange, mrange in LOOK_ALIKES:
            count = sum(1 for run in runs if any(near(c[0], qrange) and near(c[1], mrange) for c in run.correction_indices()))
            rows.append((name, '%d of %d' % (count, len(runs))))
        start = sum(1 for run in runs if any(run.dataset.is_start_room_return(c[2], c[3]) for c in run.correction_indices()))
        rows.append(('start room return corrected', '%d of %d' % (start, len(runs))))
        out.table(['pair', 'runs with the pair corrected'], rows)


def published_section(out, run):
    out.heading(2, 'Published loops and merges: %s' % run.name)
    published = run.published()
    rows = []
    for p in published:
        row, d = p['row'], p['drift']
        if d is not None:
            path = num(d['path_length'])
            trans = num(d['translation'])
            ratio = trans / path if path else None
            drift = [fmt(num(d['rotation_deg']), 2), fmt(trans, 2), fmt(path, 2), fmt(ratio, 3), fmt(abs(num(d['log_scale'])), 4)]
        else:
            drift = ['-'] * 5
        ref = p['ref']
        rows.append(['%s->%s' % (p['iq'], p['im']), row['kind'], fmt(ref[0], 2) if ref else '-',
                     fmt(ref[1], 1) if ref else '-', p['cls'], yes(p['start'])] + drift +
                    [p['verdict'][0], p['verdict'][1]])
    out.table(['query->match', 'kind', 'ref m', 'ref deg', 'class', 'start room', 'rot deg', 'trans m', 'path m',
               'trans/path', '|log s|', 'verdict', 'shares'], rows)
    out.line('\n%d published' % len(published))


def normals_section(out, runs, title):
    out.heading(2, title)
    rejected_true = []
    total = 0
    for run in runs:
        for row in run.rows_of('candidate'):
            if row['rejected_by'] != 'Normals':
                continue
            total += 1
            ref = run.dataset.ref(run.time_of(row, 'query'), run.time_of(row, 'match'))
            if ref is not None and ref[0] <= TRUE_MAX_M:
                rejected_true.append((run, row, ref))
    out.line('records rejected by the normal gate: %d; of them true returns (ref at most %.0f m): %d'
             % (total, TRUE_MAX_M, len(rejected_true)))
    rows = []
    for run, row, ref in rejected_true[:40]:
        rows.append((run.name, '%s->%s' % (run.dataset.image_index(run.time_of(row, 'query'), 2e-3),
                                          run.dataset.image_index(run.time_of(row, 'match'), 2e-3)),
                     row['site'], row['normal_pairs'], fmt(num(row['normal_disagreement']), 3), fmt(ref[0], 2)))
    if rows:
        out.table(['run', 'query->match', 'site', 'pairs', 'disagreement', 'ref m'], rows)
        if len(rejected_true) > 40:
            out.line('(first 40 of %d)' % len(rejected_true))


def thin(items, limit):
    if limit <= 0 or len(items) <= limit:
        return items
    if limit == 1:
        return [items[len(items) // 2]]
    step = (len(items) - 1) / (limit - 1)
    return [items[round(i * step)] for i in range(limit)]


def distributions_section(out, runs, title, max_list):
    out.heading(2, title)
    drift_rows = {'true': [], 'false': []}
    rejected_rows = {'true': [], 'false': []}
    counts = {'true': 0, 'false': 0, 'between': 0, 'unknown': 0}
    for run in runs:
        for row in run.rows_of('candidate'):
            cls = classify(run.dataset.ref(run.time_of(row, 'query'), run.time_of(row, 'match')))
            counts[cls] += 1
            if cls in drift_rows and row['kind'] == 'Loop' and row['has_drift'] == '1':
                drift_rows[cls].append(row)
        for row in run.rows_of('rejected'):
            cls = classify(run.dataset.ref(run.time_of(row, 'query'), run.time_of(row, 'match')))
            if cls in rejected_rows and row['evaluated'] == '1':
                rejected_rows[cls].append(row)
    out.line('candidate records by class: ' + ', '.join('%s %d' % (k, v) for k, v in counts.items()))
    table = []
    for cls in ('true', 'false'):
        rows = drift_rows[cls]
        paths = [num(r['path_length']) for r in rows]
        ratios = [num(r['translation']) / p for r, p in zip(rows, paths) if p]
        table.append((cls, 'rotation deg', stats_text([num(r['rotation_deg']) for r in rows])))
        table.append((cls, 'translation m', stats_text([num(r['translation']) for r in rows])))
        table.append((cls, 'translation / path', stats_text(ratios)))
        table.append((cls, '|log s|', stats_text([abs(num(r['log_scale'])) for r in rows])))
        rej = rejected_rows[cls]
        table.append((cls, 'outlier share', stats_text([num(r['outlier_share']) for r in rej])))
        table.append((cls, 'outlier share before', stats_text([num(r['outlier_share_before']) for r in rej])))
    out.table(['class', 'quantity', 'distribution'], table)
    for cls in ('true', 'false'):
        rows = sorted(drift_rows[cls], key=lambda r: num(r['path_length']))
        out.line('\n(path, value) of %s loops (%d records, path m, rotation deg, translation m, |log s|):' % (cls, len(rows)))
        listing = [(fmt(num(r['path_length']), 2), fmt(num(r['rotation_deg']), 2), fmt(num(r['translation']), 3),
                    fmt(abs(num(r['log_scale'])), 4)) for r in thin(rows, max_list)]
        if listing:
            out.table(['path', 'rotation', 'translation', '|log s|'], listing)


# ---------------------------------------------------------------- main


def main():
    parser = argparse.ArgumentParser(description='Loop-closing diagnosis report', add_help=True)
    parser.add_argument('runs', nargs='+', help='run directories (with loops.csv and app.log)')
    parser.add_argument('--dataset', required=True, help='dataset root (mav0/cam0, mav0/mocap0)')
    parser.add_argument('--reference', required=True, help='reference trajectory (TUM), normally the stereo baseline run 1')
    parser.add_argument('--mode', choices=('mono', 'stereo'), default=None, help='the runs\' mode (labels the report)')
    parser.add_argument('--markdown', action='store_true', help='print Markdown tables')
    parser.add_argument('--max-list', type=int, default=0, help='thin the (path, value) lists to N rows (0: all)')
    args = parser.parse_args()

    dataset = Dataset(args.dataset, args.reference)
    runs = [Run(path, dataset) for path in args.runs]
    out = Printer(args.markdown)
    out.heading(1, 'Loop diagnosis report')
    out.line('runs: ' + ', '.join(r.name for r in runs))
    out.line('mode: %s%s' % (args.mode or 'unspecified', ' (scale free: |log s| is the scale drift)' if args.mode == 'mono' else ''))
    out.line('reference: %s' % args.reference)
    out.line('classes: true = ref at most %.0f m, false = at least %.0f m, between otherwise' % (TRUE_MAX_M, FALSE_MIN_M))
    out.line('start room: mocap intervals %s' % ', '.join('%.1f..%.1f s' % (a - dataset.intervals[0][0], b - dataset.intervals[0][0]) for a, b in dataset.intervals))

    symptom_section(out, runs)
    for run in runs:
        published_section(out, run)
    normals_section(out, runs, 'Normal gate retest' + (' (all runs)' if len(runs) > 1 else ''))
    distributions_section(out, runs, 'Distributions for the defaults' + (' (all runs)' if len(runs) > 1 else ''), args.max_list)
    if len(runs) > 1:
        out.heading(2, 'Combined: published loops per class')
        counts = {}
        for run in runs:
            for p in run.published():
                key = (p['cls'], p['verdict'][0])
                counts[key] = counts.get(key, 0) + 1
        out.table(['class', 'verdict', 'published'], [(k[0], k[1], v) for k, v in sorted(counts.items())])


if __name__ == '__main__':
    main()
