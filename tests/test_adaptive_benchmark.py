import unittest
from benchmark_adaptive_routing import run_experiment


class TestAdaptiveBenchmark(unittest.TestCase):
    def test_reproducible_paired_experiment(self):
        raw1, summary1 = run_experiment([4.0], trials=2, bits_per_trial=200, base_seed=7)
        raw2, summary2 = run_experiment([4.0], trials=2, bits_per_trial=200, base_seed=7)
        self.assertEqual(raw1, raw2)
        self.assertEqual(summary1, summary2)
        self.assertEqual(len(raw1), 4)
        self.assertGreater(summary1[0]["energy_saving_percent"], -100)

    def test_requires_multiple_trials(self):
        with self.assertRaises(ValueError):
            run_experiment([0.0], trials=1, bits_per_trial=100)


if __name__ == "__main__":
    unittest.main()
