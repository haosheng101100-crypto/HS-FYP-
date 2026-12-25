"""Explicit validation-only CPU pulse; every extra cast computes the same exact geometry."""
import json
from pathlib import Path
import time


def install(caster, milliseconds, scan_index, output_path):
    original=caster.cast
    calls=0
    def injected(*args,**kwargs):
        nonlocal calls
        calls+=1
        result=original(*args,**kwargs)
        if calls==scan_index:
            cpu=time.thread_time();wall=time.monotonic();extra=0
            while (time.thread_time()-cpu)*1000<milliseconds:
                result=original(*args,**kwargs);extra+=1
            record=dict(kind='explicit_validation_cpu_pulse',requested_cpu_ms=milliseconds,
                scan_index=scan_index,extra_identical_geometry_calls=extra,
                wall_ms=(time.monotonic()-wall)*1000,thread_cpu_ms=(time.thread_time()-cpu)*1000)
            print('  VALIDATION ONLY CPU PULSE: '+json.dumps(record),flush=True)
            if output_path:Path(output_path).write_text(json.dumps(record,indent=2)+'\n')
        return result
    caster.cast=injected
