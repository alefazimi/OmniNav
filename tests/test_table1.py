import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from table1 import prepare, scene_text
from table1_metrics import METHODS, arrival, measure, report, save_json, summarize


class TableOne(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.d = Path(self.tmp.name); self.p = self.d/'physics.csv'
        self.header = '# filter=limiter dt_ns=5000000\nstamp_ns,path_m,min_clearance_m,contact_samples\n'
        self.data = '0,0,1,0\n5000000,0.1,0.4,0\n10000000,0.2,0,1\n'
        self.p.write_text(self.header+self.data)

    def test_measured_interval_not_shutdown_tail(self):
        metrics = measure(self.p,'limiter',5000000)
        self.assertEqual(metrics, dict(elapsed_sim_s=.005, path_m=.1, min_clearance_m=.4, contact_samples=0))
        self.assertEqual(measure(self.p,'limiter',10000000)['contact_samples'],1)
        with self.assertRaises(ValueError): measure(self.p,'cbf',5000000)
        with self.assertRaises(ValueError): measure(self.p,'limiter',15000000)

    def test_reject_missing_or_corrupt_samples(self):
        for data in [self.data.split('\n',1)[1], self.data.replace('5000000,','6000000,'),
                     self.data.replace('0.4','NaN'), self.data.replace('0.2,0,1','0.0,2,4')]:
            self.p.write_text(self.header+data)
            with self.assertRaises(ValueError): measure(self.p,'limiter',10000000)

    def test_estimated_goal_conjunction_strict(self):
        samples = [dict(status=k,x=x,y=0,stamp=i,error=0) for i,(k,x) in enumerate(
                   [('following',0),('goal reached',.30),('goal reached',.299)])]
        self.p.write_text(''.join(json.dumps(s)+'\n' for s in samples))
        self.assertEqual(arrival(self.p,(0,0)),samples[-1])

    def test_counts_iqr_timeouts_contacts_missing(self):
        def trial(end,k,c,t):
            return dict(method='cbf',outcome=end,contact_samples=k,min_clearance_m=c,elapsed_sim_s=t,path_m=t/2)
        rows = summarize([trial('arrived',0,1,2),trial('arrived',0,3,4),trial('arrived',1,0,40),
                          trial('sim_timeout',0,2,300),dict(method='cbf',outcome='interrupted')])
        self.assertEqual(rows[-1][1:], ['2/5','1/5 (1 unknown)','1.500 [0.750, 2.250]',
                         '3.000 [2.500, 3.500]','1.500 [1.250, 1.750]'])
        self.assertEqual(rows[0][-1],'')

    def test_report_never_call_partial_campaign_complete(self):
        trials = [dict(id=m,method=m,seed=700,scenario='narrow_turn',repeat=1) for m in METHODS]
        save_json(self.d/'plan.json',dict(trials=trials))
        for e in trials:
            self.assertFalse(report(self.d))
            self.assertIn('INCOMPLETE',(self.d/'table1.tex').read_text())
            p=self.d/e['id']; p.mkdir()
            save_json(p/'trial.json',dict(e,outcome='sim_timeout',contact_samples=0,
                                         min_clearance_m=.2,elapsed_sim_s=30,path_m=0))
        self.assertTrue(report(self.d))
        self.assertEqual(len((self.d/'trials.csv').read_text().splitlines()),4)

    def test_seed_controls_actual_layout(self):
        self.assertEqual(scene_text('crossing',700),(ROOT/'robot/jungle_arena.xml').read_text())
        self.assertNotEqual(scene_text('crossing',700).split('jungle_tree_001')[1],
                            scene_text('crossing',701).split('jungle_tree_001')[1])
        self.assertIn('turn_wall_0',scene_text('narrow_turn',701))

    def test_matched_schedule_and_filter_only_configs(self):
        out = self.d/'study'
        args = SimpleNamespace(scenarios=['narrow_turn','crossing'],seeds=[700,701],repeats=2,
                               sim_seconds=30,wall_seconds=90,domain=77,sim_binary=Path(sys.executable))
        plan = prepare(out,args)
        self.assertEqual(len(plan['trials']),24)
        self.assertEqual(len({t['id'] for t in plan['trials']}),24)
        blocks = {}
        for t in plan['trials']:
            blocks.setdefault((t['scenario'],t['seed'],t['repeat']),[]).append(t['method'])
        self.assertTrue(all(set(arms)==set(METHODS) for arms in blocks.values()))
        base = (ROOT/'config/params.yaml').read_text()
        for method in METHODS:
            config = (out/'inputs'/f'{method}.yaml').read_text()
            self.assertEqual(config,base.replace('filter: cbf ', 'filter: '+method+' ',1))
        with self.assertRaises(FileExistsError): prepare(out,args)


if __name__ == '__main__':
    unittest.main()