import json, subprocess, sys
from pathlib import Path

def run(script, report):
    return subprocess.run([sys.executable,str(script),str(report)],capture_output=True,text=True)

def test_performance_gate(tmp_path):
    report=tmp_path/'p.json'; report.write_text(json.dumps({'cpu_percent':100,'rss_mb':512,'p95_latency_ms':20,'stop_latency_ms':100}))
    assert run(Path(__file__).parents[2]/'scripts/performance_gate.py',report).returncode==0

def test_recovery_gate_is_fail_closed(tmp_path):
    report=tmp_path/'r.json'; report.write_text('{}')
    assert run(Path(__file__).parents[2]/'scripts/recovery_gate.py',report).returncode!=0
