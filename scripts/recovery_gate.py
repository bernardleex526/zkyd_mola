#!/usr/bin/env python3
import argparse,json,sys
p=argparse.ArgumentParser(description='Enforce provider/TF/localization recovery evidence')
p.add_argument('report'); p.add_argument('--max-restart-ms',type=float,default=5000); p.add_argument('--max-tf-age-ms',type=float,default=500); p.add_argument('--max-stop-ms',type=float,default=500)
a=p.parse_args(); d=json.load(open(a.report,encoding='utf-8'))
checks={
 'provider_restarted': bool(d.get('provider_restarted',False)),
 'provider_restart_ms': float(d.get('provider_restart_ms',float('inf')))<=a.max_restart_ms,
 'tf_single_authority': bool(d.get('tf_single_authority',False)),
 'max_tf_age_ms': float(d.get('max_tf_age_ms',float('inf')))<=a.max_tf_age_ms,
 'localization_loss_stopped': bool(d.get('localization_loss_stopped',False)),
 'stop_latency_ms': float(d.get('stop_latency_ms',float('inf')))<=a.max_stop_ms,
}
failed=[k for k,v in checks.items() if not v]
if failed: print('recovery gate failed:',failed,file=sys.stderr); raise SystemExit(3)
print('recovery gate passed')
