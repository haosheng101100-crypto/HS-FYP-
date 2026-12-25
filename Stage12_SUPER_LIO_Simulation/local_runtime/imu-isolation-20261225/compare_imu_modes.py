"""Same-version A/B replay of the real sensor loop, changing only IMU isolation."""
import json
from pathlib import Path
from test_imu_delivery_isolation import replay

legacy=replay(0)
independent=replay(1)
assert legacy['max_publish_gap_ms']>150
assert independent['max_publish_gap_ms']<50
assert legacy['injected_fault'] and independent['injected_fault']
data=dict(only_variable='STAGE12_IMU_WORKER=0 vs 1',
          input='same recorded truth, 20000-ray original geometry, no noise for equality/control',
          no_flight=True,legacy=legacy,independent=independent,
          both_faults_are_real_repeated_geometry_cpu_work=True,
          original_host_and_score_thresholds_unchanged=True)
target=Path(__file__).resolve().parents[1]/'outputs/IMU隔离同版本对照20261225.json'
target.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(data,ensure_ascii=False,indent=2))
