from tools.motion_stop_guard import evaluate_stop_evidence

def rows():
    return [dict(sim_time_s=1+i*.1, wall_time_s=10+i*.1,
                 planar_speed_m_s=0.,physx_planar_speed_m_s=0.,
                 wheel_targets=dict.fromkeys(['fl','fr','rl','rr'],0.),
                 wheel_actual_rad_s=dict.fromkeys(['fl','fr','rl','rr'],0.),
                 state='STOPPED',control_status_age_s=0.,physx_age_s=0.)
            for i in range(6)]

def test_wall_interruption_cannot_confirm_stop():
    samples=rows()
    samples[-1]['wall_time_s']=100.
    assert evaluate_stop_evidence(samples)['status']!='PASS'

def test_final_wall_age_is_checked():
    assert evaluate_stop_evidence(rows(),evaluation_wall_time_s=10.5)['status']=='PASS'
    assert evaluate_stop_evidence(rows(),evaluation_wall_time_s=11.1)['reason']=='FINAL_WALL_EVIDENCE_STALE'

def test_partial_or_invalid_wall_records_rejected():
    for bad in [float('nan'),9.,10.4]:
        samples=rows();samples[-1]['wall_time_s']=bad
        assert evaluate_stop_evidence(samples)['status']=='FAIL'
    samples=rows();del samples[-1]['wall_time_s']
    assert evaluate_stop_evidence(samples)['status']=='FAIL'

def test_missing_final_clock_or_wall_samples_cannot_confirm():
    assert evaluate_stop_evidence(rows())['status']=='FAIL'
    samples=rows()
    for row in samples:del row['wall_time_s']
    assert evaluate_stop_evidence(samples,evaluation_wall_time_s=10.5)['status']=='FAIL'
