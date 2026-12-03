import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from stage6 import forecast
from stage6.filter import UKF
from stage6.model import MODES, Limits

spec=importlib.util.spec_from_file_location('stage6.reference_forecast', Path(__file__).resolve().parents[1]/'verification/reference_forecast.py')
reference=importlib.util.module_from_spec(spec)
spec.loader.exec_module(reference)

class SamplingOptimizationTests(unittest.TestCase):
    def test_rejected_candidates_are_not_integrated(self):
        mean=np.zeros(8);mean[3]=20
        filt=UKF(mean,np.eye(8)*1e-12,MODES[0])
        with patch.object(forecast,'step',wraps=forecast.step) as integration:
            result=forecast.sample_paths(filt,np.array([.1,.2]),12,np.random.default_rng(7),Limits())
        self.assertEqual(result['trajectories'],[])
        self.assertEqual(integration.call_count,0)

    def test_seeded_outputs_and_random_stream_match_reference(self):
        for mode in MODES:
            for variance in [1e-10,.03,.2]:
                with self.subTest(mode=mode.name,variance=variance):
                    mean=np.array([0.,0.,3.1,1.,.1,.2,0.,0.])
                    filt=UKF(mean,np.eye(8)*variance,mode)
                    rng1=np.random.default_rng(23);rng2=np.random.default_rng(23)
                    old=reference.sample_paths(filt,np.arange(.1,2.01,.1),12,rng1,Limits())
                    new=forecast.sample_paths(filt,np.arange(.1,2.01,.1),12,rng2,Limits())
                    self.assertEqual(new,old)
                    np.testing.assert_array_equal(rng1.normal(size=20),rng2.normal(size=20))
