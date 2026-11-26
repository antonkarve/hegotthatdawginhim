"""P0-A5, P0-A9: aligner state machine against the contract (spec 5)."""

import math

import pytest

from lite3_launch_seq.core import aligner as al

W = 640
DT = 0.05


def make(cfg, **over) -> al.Aligner:
    """Aligner from the shipped config, with overrides."""
    keys = ('kp', 'max_w', 'min_w', 'tolerance_px', 'hold_s',
            'detection_timeout_s', 'min_confidence', 'max_align_s',
            'max_yaw_deg', 'yaw_margin_deg', 'zero_burst_s', 'near_px',
            'pulse_w', 'pulse_gain', 'pulse_max_s', 'settle_s')
    kw = {k: cfg[k] for k in keys}
    kw['fx_px'] = cfg['camera_fx_px']
    kw.update(over)
    return al.Aligner(al.AlignerParams(**kw))


def obs(t, err, conf=0.9):
    """Make an observation received at t."""
    return al.Observation(received_s=t, error_px=err, confidence=conf,
                          image_width=W)


def run(a, t0, t1, err_fn, yaw_fn=lambda t: 0.0, in_align=True):
    """Step from t0 to t1; err_fn(t) gives error or None for no detection."""
    outs = []
    t = t0
    while t < t1 - 1e-9:
        e = err_fn(t)
        o = None if e is None else obs(t, e)
        outs.append((t, a.step(t, in_align, o, yaw_fn(t))))
        t += DT
    return outs


def test_status_values_match_message():
    """Core constants equal lite3_interfaces/LaunchStatus."""
    msg = pytest.importorskip('lite3_interfaces.msg')
    m = msg.LaunchStatus
    assert (al.IDLE, al.SEARCHING, al.ALIGNING, al.ALIGNED, al.FAILED) == (
        m.STATUS_IDLE, m.STATUS_SEARCHING, m.STATUS_ALIGNING,
        m.STATUS_ALIGNED, m.STATUS_FAILED)


def test_idle_outside_launch_align(cfg):
    """IDLE and no command when the mission state is not LAUNCH_ALIGN."""
    a = make(cfg)
    for _, out in run(a, 0, 2, lambda t: 200.0, in_align=False):
        assert out.status == al.IDLE and not out.publish_cmd


def test_turn_direction_and_cap(cfg):
    """Target right (+err) turns clockwise (-z); abs(w) never above 0.3."""
    # A fresh aligner per check: a nudge in progress must not carry over.
    for err in (5000.0, 320.0, 100.0, 30.0):
        out = make(cfg).step(0.0, True, obs(0.0, err), 0.0)
        assert out.angular_z < 0.0 and abs(out.angular_z) <= 0.3
        out = make(cfg).step(0.0, True, obs(0.0, -err), 0.0)
        assert out.angular_z > 0.0 and abs(out.angular_z) <= 0.3


def test_min_rate_floor(cfg):
    """A small error outside tolerance still commands at least min_w."""
    # Proportional law only (no nudge zone), as this test checks its floor.
    a = make(cfg, near_px=cfg['tolerance_px'])
    out = a.step(0.0, True, obs(0.0, cfg['tolerance_px'] + 1.0), 0.0)
    assert abs(out.angular_z) == pytest.approx(cfg['min_w'])


def test_zero_without_detection(cfg):
    """SEARCHING with zero command when nothing is detected."""
    a = make(cfg)
    for _, out in run(a, 0, 3, lambda t: None):
        assert out.status == al.SEARCHING
        assert out.publish_cmd and out.angular_z == 0.0
        assert math.isnan(out.error_px) and out.confidence == 0.0


def test_zero_with_stale_detection(cfg):
    """A detection older than detection_timeout_s gives zero."""
    a = make(cfg)
    a.step(0.0, True, obs(0.0, 200.0), 0.0)
    out = a.step(cfg['detection_timeout_s'] + 0.01, True, obs(0.0, 200.0),
                 0.0)
    assert out.status == al.SEARCHING and out.angular_z == 0.0


def test_low_confidence_ignored(cfg):
    """A detection below min_confidence counts as no detection."""
    a = make(cfg)
    out = a.step(0.0, True, obs(0.0, 200.0, conf=0.1), 0.0)
    assert out.status == al.SEARCHING and out.angular_z == 0.0


def test_failed_after_timeout_searching(cfg):
    """FAILED after max_align_s in SEARCHING; zero burst, then silence."""
    a = make(cfg)
    outs = run(a, 0, cfg['max_align_s'] + 2.0, lambda t: None)
    failed = [(t, o) for t, o in outs if o.status == al.FAILED]
    assert failed, 'never FAILED'
    t_fail = failed[0][0]
    assert t_fail == pytest.approx(cfg['max_align_s'], abs=DT + 1e-6)
    for t, o in failed:
        assert o.angular_z == 0.0
        assert o.publish_cmd == (t - t_fail < cfg['zero_burst_s'])


def test_failed_after_timeout_aligning(cfg):
    """FAILED after max_align_s even while a target is seen but not centred."""
    a = make(cfg)
    outs = run(a, 0, cfg['max_align_s'] + 1.0, lambda t: 200.0)
    assert outs[-1][1].status == al.FAILED
    assert outs[-1][1].angular_z == 0.0


def test_failed_at_yaw_limit(cfg):
    """FAILED with zero command once abs(yaw) reaches max_yaw_deg."""
    for sign in (1.0, -1.0):
        a = make(cfg)
        out = a.step(0.0, True, obs(0.0, -sign * 200.0),
                     sign * math.radians(cfg['max_yaw_deg']))
        assert out.status == al.FAILED and out.angular_z == 0.0
        assert 'yaw' in out.reason


def test_no_outward_turn_in_margin(cfg):
    """Inside the yaw margin, turning further out is zero; back in is fine."""
    a = make(cfg)
    yaw = math.radians(cfg['max_yaw_deg'] - cfg['yaw_margin_deg'] / 2.0)
    out = a.step(0.0, True, obs(0.0, -200.0), yaw)    # wants +z: outward
    assert out.status == al.ALIGNING and out.angular_z == 0.0
    out = a.step(0.05, True, obs(0.05, 200.0), yaw)   # wants -z: inward
    assert out.angular_z < 0.0


def test_aligned_after_hold_then_latched(cfg):
    """ALIGNED after the hold; then zero, silence, and no re-align."""
    a = make(cfg)
    hold = cfg['hold_s']
    outs = run(a, 0, hold + 0.5, lambda t: 3.0)
    t_al = next(t for t, o in outs if o.status == al.ALIGNED)
    assert t_al == pytest.approx(hold, abs=DT + 1e-6)
    for t, o in outs:
        assert o.angular_z == 0.0
    # Target moves off centre: still ALIGNED, no command after the burst.
    later = run(a, hold + 0.5, hold + 3.0, lambda t: 200.0)
    for t, o in later:
        assert o.status == al.ALIGNED and o.angular_z == 0.0
        assert o.publish_cmd == (t - t_al < cfg['zero_burst_s'])


def test_hold_resets_when_off_centre(cfg):
    """Leaving the tolerance restarts the hold."""
    a = make(cfg)
    hold = cfg['hold_s']

    def err(t):
        return 3.0 if t < hold * 0.8 or t >= hold * 0.8 + 0.1 else 100.0
    outs = run(a, 0, hold * 1.6, err)
    assert all(o.status != al.ALIGNED for _, o in outs)


def test_reset_on_reentry(cfg):
    """Leaving and re-entering LAUNCH_ALIGN starts a new attempt."""
    a = make(cfg)
    run(a, 0, cfg['hold_s'] + 0.5, lambda t: 0.0)
    assert a.status == al.ALIGNED
    out = a.step(5.0, False, None, 0.0)
    assert out.status == al.IDLE and not out.publish_cmd
    out = a.step(6.0, True, obs(6.0, 200.0), 0.0)
    assert out.status == al.ALIGNING and out.angular_z < 0.0
    # The timeout counts from the new entry.
    out = a.step(6.0 + cfg['max_align_s'] - 1.0, True,
                 obs(6.0 + cfg['max_align_s'] - 1.0, 200.0), 0.0)
    assert out.status == al.ALIGNING


def test_inputs_stale_or_heading_unknown_gives_zero(cfg):
    """No command while camera/IMU are stale or the heading is unknown."""
    a = make(cfg)
    out = a.step(0.0, True, obs(0.0, 200.0), 0.0, inputs_ok=False)
    assert out.publish_cmd and out.angular_z == 0.0
    out = a.step(0.05, True, obs(0.05, 200.0), None)
    assert out.publish_cmd and out.angular_z == 0.0


def test_flicker_keeps_aligning(cfg):
    """P0-A9: detections missing every other frame for 0.2 s: no SEARCHING."""
    a = make(cfg)
    last = {'t': None}

    def err(t):
        # Frames at 15 Hz; within 1.0-1.2 s every other frame is missing.
        k = int(round(t / DT))
        if 1.0 <= t < 1.2 and k % 2:
            return None
        return 150.0
    t = 0.0
    while t < 2.0:
        e = err(t)
        if e is not None:
            last['t'] = t
        o = None if last['t'] is None else obs(last['t'], 150.0)
        out = a.step(t, True, o, 0.0)
        assert out.status == al.ALIGNING, f'{out.status} at {t:.2f}'
        assert abs(out.angular_z) <= 0.3
        t += DT


def test_only_valid_params():
    """Config above the contract caps is refused."""
    base = dict(kp=0.6, max_w=0.3, min_w=0.05, tolerance_px=10, hold_s=1,
                detection_timeout_s=0.3, min_confidence=0.5, max_align_s=30,
                max_yaw_deg=60, yaw_margin_deg=5, zero_burst_s=0.5,
                near_px=60, pulse_w=0.18, pulse_gain=0.8, pulse_max_s=0.5,
                settle_s=0.6, fx_px=460)
    al.Aligner(al.AlignerParams(**base))
    for k, v in (('max_w', 0.31), ('max_align_s', 31), ('max_yaw_deg', 61),
                 ('min_w', 0.4), ('yaw_margin_deg', 60), ('kp', 0),
                 ('near_px', 5), ('pulse_w', 0.31), ('pulse_gain', 0),
                 ('settle_s', 0), ('fx_px', 0)):
        with pytest.raises(ValueError):
            al.Aligner(al.AlignerParams(**{**base, k: v}))


def test_closed_loop_converges(cfg):
    """A simulated robot (camera lag 0.1 s) aligns from +-30 deg in 15 s."""
    fx = 460.0
    for start_deg in (-30.0, 30.0, 8.0):
        a = make(cfg)
        target_bearing = math.radians(start_deg)  # target left if positive
        yaw = 0.0
        history = []
        t = 0.0
        out = None
        while t < 20.0:
            history.append((t, yaw))
            lag = [y for (ht, y) in history if ht <= t - 0.1]
            seen_yaw = lag[-1] if lag else 0.0
            err = -fx * math.tan(target_bearing - seen_yaw)
            out = a.step(t, True, obs(t, err), yaw)
            if out.status in (al.ALIGNED, al.FAILED):
                break
            yaw += out.angular_z * DT
            t += DT
        assert out.status == al.ALIGNED, f'start {start_deg}: {out.reason}'
        assert t <= 15.0
        assert abs(math.degrees(yaw - target_bearing)) <= 2.0


def test_nudge_then_settle(cfg):
    """Near the target: one pulse sized to the error, then still."""
    a = make(cfg)
    err = 40.0                                  # right of centre, near
    out = a.step(0.0, True, obs(0.0, err), 0.0)
    assert out.reason == 'nudging'
    assert out.angular_z == pytest.approx(-cfg['pulse_w'])
    dur = min(cfg['pulse_max_s'], cfg['pulse_gain'] * err
              / cfg['camera_fx_px'] / cfg['pulse_w'])
    t, pulse_t = 0.0, 0.0
    while t < dur + cfg['settle_s'] - 1e-9:     # robot still turning in
        out = a.step(t, True, obs(t, err), 0.0)  # these older frames
        if out.angular_z != 0.0:
            pulse_t = t + DT
        t += DT
    assert pulse_t == pytest.approx(dur, abs=DT + 1e-6)
    assert out.reason == 'settling' and out.angular_z == 0.0


def test_old_frames_do_not_count_after_a_nudge(cfg):
    """After a nudge, only frames received after settling are judged."""
    a = make(cfg)
    a.step(0.0, True, obs(0.0, 40.0), 0.0)
    settle_end = a._settle_end
    # A centred frame received before the end of settling: no hold.
    t = settle_end + 0.05
    out = a.step(t, True, obs(settle_end - 0.1, 2.0), 0.0)
    assert out.reason == 'settling' and a._hold_start is None
    # Fresh centred frames: the hold runs and ALIGNED follows.
    outs = run(a, t, t + cfg['hold_s'] + 0.3, lambda tt: 2.0)
    assert any(o.status == al.ALIGNED for _, o in outs)


def test_second_nudge_uses_the_new_error(cfg):
    """A fresh frame after settling that is still off gives a new nudge."""
    a = make(cfg)
    a.step(0.0, True, obs(0.0, 40.0), 0.0)
    t = a._settle_end + 0.01
    out = a.step(t, True, obs(t, -30.0), 0.0)   # overshot to the left
    assert out.reason == 'nudging' and out.angular_z > 0.0


def test_far_error_is_proportional(cfg):
    """Beyond near_px the proportional law applies, capped."""
    a = make(cfg)
    out = a.step(0.0, True, obs(0.0, 200.0), 0.0)
    expect = cfg['kp'] * 200.0 / (W / 2.0)
    assert out.reason == 'turning'
    assert out.angular_z == pytest.approx(-min(expect, cfg['max_w']))


def test_nudge_respects_yaw_margin(cfg):
    """A nudge that would turn further out inside the margin is zero."""
    a = make(cfg)
    yaw = math.radians(cfg['max_yaw_deg'] - cfg['yaw_margin_deg'] / 2.0)
    out = a.step(0.0, True, obs(0.0, -40.0), yaw)  # wants +z: outward
    assert out.angular_z == 0.0 and out.reason == 'at yaw limit margin'


def test_nudge_stops_when_the_target_flips_side(cfg):
    """Mid-nudge, a frame with the target on the other side stops it."""
    a = make(cfg)
    out = a.step(0.0, True, obs(0.0, 40.0), 0.0)
    assert out.angular_z < 0.0
    out = a.step(0.05, True, obs(0.05, -15.0), 0.0)
    assert out.angular_z == 0.0 and out.reason == 'settling'
