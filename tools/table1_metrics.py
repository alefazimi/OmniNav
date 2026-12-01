"""Evaluation and publication of matched jungle trials. No ROS dependencies."""
import csv
import json
import math
from statistics import median, quantiles

METHODS = {'passthrough': 'Planner only', 'limiter': 'Circular safety limiter',
           'cbf': 'Oriented-box CBF (proposed)'}


def save_json(path, value):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    tmp.replace(path)


def arrival(path, goal):
    with path.open() as f:
        for line in f:
            s = json.loads(line)
            if (s['status'] == 'goal reached' and math.isfinite(s['stamp']) and
                    math.hypot(s['x']-goal[0], s['y']-goal[1]) < .30):
                return s
    return None


def measure(path, method, end_ns):
    """Exact prefix of contiguous physics samples, never include the shutdown tail."""
    with path.open() as f:
        header = f.readline().strip().split()
        if len(header) != 3 or header[:2] != ['#', 'filter='+method] or not header[2].startswith('dt_ns='):
            raise ValueError('missing or wrong runtime filter in trace')
        dt = int(header[2].split('=')[1]); prev = None
        for row in csv.DictReader(f):
            t, d, c, k = (int(row['stamp_ns']), float(row['path_m']),
                          float(row['min_clearance_m']), int(row['contact_samples']))
            if dt <= 0 or not all(math.isfinite(v) and v >= 0 for v in (d, c, k)):
                raise ValueError('invalid physics sample')
            if prev is None:
                if d != 0 or k != 0 or t != 0:
                    raise ValueError('missing mission start')
                start = t
            else:
                pt, pd, pc, pk = prev
                if t != pt+dt or d < pd or c > pc or not pk <= k <= pk+1:
                    raise ValueError('noncontiguous or inconsistent physics samples')
            if t >= end_ns:
                if end_ns <= start or t-end_ns >= dt:
                    raise ValueError('invalid end time')
                return dict(elapsed_sim_s=(end_ns-start)*1e-9, path_m=d,
                            min_clearance_m=c, contact_samples=k)
            prev = t, d, c, k
    raise ValueError('physics trace ended before trial endpoint')


def summarize(trials):
    def interval(xs):
        if not xs:
            return ''
        if len(xs) == 1:
            return f'{xs[0]:.3f} (n=1)'
        q1, _, q3 = quantiles(xs, n=4, method='inclusive')
        return f'{median(xs):.3f} [{q1:.3f}, {q3:.3f}]'

    rows = []
    for method, label in METHODS.items():
        group = [t for t in trials if t['method'] == method]
        valid = [t for t in group if t['outcome'] in ('arrived', 'sim_timeout')]
        successes = [t for t in valid if t['outcome'] == 'arrived' and t['contact_samples'] == 0]
        n = len(group); unknown = n-len(valid)
        contacts = sum(t['contact_samples'] > 0 for t in valid)
        rows.append([label, f'{len(successes)}/{n}' if n else '', (f'{contacts}/{n}' if n else '') +
                     (f' ({unknown} unknown)' if unknown else ''),
                     interval([t['min_clearance_m'] for t in valid]),
                     interval([t['elapsed_sim_s'] for t in successes]),
                     interval([t['path_m'] for t in successes])])
    return rows


def report(directory):
    plan = json.loads((directory/'plan.json').read_text())
    trials = []
    for entry in plan['trials']:
        p = directory/entry['id']/'trial.json'
        if p.is_file():  # absent = never attempted; a started marker survives interruption
            trial = json.loads(p.read_text())
            if any(trial.get(k) != v for k, v in entry.items()):
                raise ValueError(f'{p}: trial identity does not match plan')
            trials.append(trial)
    rows = summarize(trials)
    complete = (len(trials) == len(plan['trials']) and
                all(t['outcome'] in ('arrived', 'sim_timeout') for t in trials))
    title = 'Safety and navigation performance on matched jungle missions'
    if not complete:
        title = 'INCOMPLETE campaign: ' + title
    heads = ['Safety method', 'Contact-free arrivals / trials', 'Contact trials / trials',
             'Min. clearance (m)', 'Time to goal (sim s)', 'Executed path (m)']
    note = (f'{len(trials)} of {len(plan["trials"])} scheduled trials attempted. '
            'Continuous metrics: median [Q1, Q3]; time and path only for contact-free arrivals. '
            'Clearance uses all trials with complete physics evidence, including timeouts.')
    md = lambda row: '| ' + ' | '.join(row) + ' |\n'
    (directory/'table1.md').write_text('**Table I. '+title+'.**\n\n'+md(heads)+md(['---']*6)+
                                       ''.join(map(md, rows))+'\n'+note+'\n')
    tex = lambda row: ' & '.join(row) + r' \\' + '\n'
    tex_heads = [r'\shortstack{Safety\\method}', r'\shortstack{Contact-free\\arrivals / trials}',
                 r'\shortstack{Contact trials\\/ trials}', r'\shortstack{Min. clearance\\(m)}',
                 r'\shortstack{Time to goal\\(sim s)}', r'\shortstack{Executed path\\(m)}']
    (directory/'table1.tex').write_text(r'\begin{table*}[t]'+'\n'+r'\centering\small'+'\n'+
        '\\caption{'+title+'. '+note+'}\n'+r'\label{tab:jungle-safety}'+'\n'+
        r'\begin{tabular}{lccccc}\hline'+'\n'+tex(tex_heads)+r'\hline'+'\n'+''.join(map(tex, rows))+
        r'\hline\end{tabular}\end{table*}'+'\n')
    keys = ['id','method','scenario','seed','repeat','outcome','contact_samples','min_clearance_m',
            'elapsed_sim_s','path_m','error']
    with (directory/'trials.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, keys, extrasaction='ignore'); writer.writeheader(); writer.writerows(trials)
    return complete