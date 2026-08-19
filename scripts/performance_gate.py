#!/usr/bin/env python3
import argparse, json, sys
p=argparse.ArgumentParser(description="Enforce recorded performance budgets")
p.add_argument('report'); p.add_argument('--max-cpu-percent',type=float,default=300.0); p.add_argument('--max-rss-mb',type=float,default=4096.0)
p.add_argument('--max-p95-latency-ms',type=float,default=100.0); p.add_argument('--max-stop-latency-ms',type=float,default=500.0)
a=p.parse_args(); d=json.load(open(a.report,encoding='utf-8'))
limits={'cpu_percent':a.max_cpu_percent,'rss_mb':a.max_rss_mb,'p95_latency_ms':a.max_p95_latency_ms,'stop_latency_ms':a.max_stop_latency_ms}
missing=[k for k in limits if k not in d]
if missing: print('missing performance metrics:',missing,file=sys.stderr); raise SystemExit(2)
failed={k:(d[k],v) for k,v in limits.items() if float(d[k])>v}
if failed: print('performance gate failed:',failed,file=sys.stderr); raise SystemExit(3)
print('performance gate passed', {k:d[k] for k in limits})
