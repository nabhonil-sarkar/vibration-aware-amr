"""Offline tests of run_trial.py against its SIMULATED Nucleo. Not robot results."""
import csv, glob, json, os, subprocess, sys, tempfile, unittest
import run_trial

HERE = os.path.dirname(os.path.abspath(__file__))


def run(args, fake=None):
    out = tempfile.mkdtemp()
    argv = ['run_trial.py', '--simulate', '--out', out] + args
    orig_fake, orig_argv = run_trial.FakeNucleo, sys.argv
    if fake:
        run_trial.FakeNucleo = fake
    sys.argv = argv
    try:
        code = run_trial.main()
    finally:
        run_trial.FakeNucleo, sys.argv = orig_fake, orig_argv
    meta = json.load(open(glob.glob(os.path.join(out, '*.json'))[0]))
    rows = list(csv.DictReader(open(glob.glob(os.path.join(out, '*.csv'))[0])))
    return code, meta, rows


class Tests(unittest.TestCase):
    def test_fixed_reaches_distance(self):
        code, meta, rows = run(['--mode', 'fixed', '--speed', '0.1', '--distance', '1.5', '--counts-per-rev', '1000'])
        self.assertEqual(code, 0); self.assertEqual(meta['end_reason'], 'distance_reached')
        self.assertTrue(all(float(r['speed_scale']) == 1.0 for r in rows))

    def test_adaptive_slows_on_bump(self):
        code, meta, rows = run(['--mode', 'adaptive', '--speed', '0.1', '--distance', '2.0', '--counts-per-rev', '1000'])
        self.assertEqual(meta['end_reason'], 'distance_reached')
        self.assertLess(min(float(r['speed_scale']) for r in rows), 0.6)

    def test_adaptive_slower_than_fixed(self):
        _, mf, _ = run(['--mode', 'fixed', '--speed', '0.1', '--distance', '2.0', '--counts-per-rev', '1000'])
        _, ma, _ = run(['--mode', 'adaptive', '--speed', '0.1', '--distance', '2.0', '--counts-per-rev', '1000'])
        self.assertGreater(ma['journey_time_s'], mf['journey_time_s'])

    def test_imu_failure_stops(self):
        class Fail(run_trial.FakeNucleo):
            def readline(self):
                line = super().readline().decode()
                if line.startswith('T,') and self.ms > 4000:
                    p = line.strip().split(','); p[8] = str(int(p[8]) | 8); line = ','.join(p) + '\n'
                return line.encode()
        code, meta, _ = run(['--mode', 'fixed', '--speed', '0.1', '--counts-per-rev', '1000'], Fail)
        self.assertEqual(code, 1); self.assertEqual(meta['end_reason'], 'imu2_read_failed')

    def test_stop_sent_at_end(self):
        sent = []
        class Rec(run_trial.FakeNucleo):
            def write(self, data):
                sent.append(data.decode().strip()); super().write(data)
        run(['--mode', 'fixed', '--speed', '0.1', '--distance', '0.5', '--counts-per-rev', '1000'], Rec)
        self.assertEqual(sent[-1], 'S')
        self.assertTrue(any(s.startswith('V,') for s in sent))

    def test_pwm_drive(self):
        sent = []
        class Rec(run_trial.FakeNucleo):
            def write(self, data):
                sent.append(data.decode().strip()); super().write(data)
        code, meta, _ = run(['--mode', 'fixed', '--speed', '0.1', '--distance', '0.5', '--counts-per-rev', '1000',
                             '--drive', 'pwm', '--pwm-at-speed', '400'], Rec)
        self.assertTrue(any(s.startswith('P,') for s in sent)); self.assertEqual(sent[-1], 'S')

    def test_speed_cap(self):
        with self.assertRaises(SystemExit):
            run(['--mode', 'fixed', '--speed', '0.5', '--counts-per-rev', '1000'])


if __name__ == '__main__':
    unittest.main()
