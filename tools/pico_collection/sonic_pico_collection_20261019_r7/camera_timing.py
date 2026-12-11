"""Check capture-header ages at the SONIC action anchor, never rewrite timestamps."""
import hashlib
import json
import math
from pathlib import Path

def load_profile(path=None):
    path=Path(path) if path else Path(__file__).with_name('camera_timing_profile.json')
    raw=path.read_bytes();p=json.loads(raw)
    if p.get('schema')!='elf3_camera_latency_profile_v1':raise ValueError('Unknown camera timing profile')
    for camera in ('ego_view','left_wrist','right_wrist'):
        if p['cameras'][camera]['max_source_age_ms']<=0:raise ValueError('Invalid camera age limit')
    p=dict(p);p['sha256']=hashlib.sha256(raw).hexdigest()
    return p

def assess_snapshot(snapshot,anchor_unix,received_monotonic,profile):
    ages={};receipts={};reasons=[]
    if not math.isfinite(anchor_unix) or not math.isfinite(received_monotonic):
        return dict(ok=False,reasons=['invalid_anchor'],source_ages_ms={},receipt_ages_ms={},profile_id=profile['profile_id'])
    for key in (*profile['cameras'],'state','imu'):
        if key not in snapshot:
            reasons.append('missing:'+key);continue
        source=float(snapshot[key][1]);receipt=float(snapshot[key][2])
        age=(anchor_unix-source)*1000;ra=(received_monotonic-receipt)*1000
        ages[key]=age if math.isfinite(age) else None;receipts[key]=ra if math.isfinite(ra) else None
        if not math.isfinite(age) or not math.isfinite(ra):reasons.append('nonfinite:'+key);continue
        if key in profile['cameras']:
            if age < -profile['future_tolerance_ms']:reasons.append('camera_from_future:'+key)
            elif age > profile['cameras'][key]['max_source_age_ms']:reasons.append('old_camera_source:'+key)
            if ra < 0 or ra > profile['max_camera_receipt_age_ms']:reasons.append('camera_receipt_stale:'+key)
        elif abs(age)>profile['state_source_max_abs_age_ms']:reasons.append('state_anchor_skew:'+key)
    ca=[ages.get(k) for k in profile['cameras']]
    skew=max(ca)-min(ca) if all(x is not None for x in ca) else None
    if skew is not None and skew>profile['max_inter_camera_skew_ms']:reasons.append('cross_camera_skew')
    return dict(ok=not reasons,reasons=reasons,source_ages_ms=ages,receipt_ages_ms=receipts,
                inter_camera_skew_ms=skew,profile_id=profile['profile_id'],profile_sha256=profile['sha256'])
