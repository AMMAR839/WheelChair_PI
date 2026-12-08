"""Steering crosses center without pausing B; hard-stop gates stay intact."""
from dataclasses import replace

import pytest

from canbus_cmd_vel.manual_control import Config, ManualControl, NEUTRAL, encode


def profile(**changes):
    return replace(Config(enable_motion=True, allow_diagonal=True,
        automatic_direction_change=True, continuous_steering=True,
        soft_stop_seconds=.2, neutral_dwell_seconds=.1,
        slew_codes_per_second=2048., ramp_profile='s_curve', ramp_time_constant=.02,
        forward_start=0x0A00, forward_limit=0x0B80,
        reverse_start=0x0580, reverse_limit=0x0480,
        left_start=0x0AC0, left_limit=0x0B00,
        right_start=0x0560, right_limit=0x0500), **changes)


def acknowledge(control, payload, now):
    control.sent(payload, now)
    assert control.feedback(payload[:4]+bytes((0,0,0,1)),now+.001)


def ready(**changes):
    c=ManualControl(profile(**changes),0.)
    c.command(0.,(),0.)
    acknowledge(c,encode(),0.)
    return c


def step(c, linear, angular, now):
    c.command(linear,(),now,angular=angular)
    p=c.tick(now)
    acknowledge(c,p,now)
    return tuple(int.from_bytes(p[i:i+2],'little') for i in (0,2))


@pytest.mark.parametrize('linear',[-.25,0.,.25])
@pytest.mark.parametrize('old_sign',[-1,1])
@pytest.mark.parametrize('ramp',['linear','s_curve'])
def test_left_right_has_no_stop_or_dwell_and_preserves_longitudinal_request(linear,old_sign,ramp):
    c=ready(ramp_profile=ramp)
    for i in range(1,61):
        previous=step(c,linear,old_sign*.25,i*.02)
    b_before=previous[1]
    changed=False
    for i in range(61,141):
        now=i*.02
        output=step(c,linear,-old_sign*.25,now)
        assert c.stopping_since is None
        assert c.transition_neutral_since is None
        assert not c.vector_reversal
        assert c.armed and c.neutral_ack and c.fault is None
        assert output[1]==b_before
        assert all(abs(a-b)<=42 for a,b in zip(output,previous))
        assert 0x0500<=output[0]<=0x0B00
        assert 0x0480<=output[1]<=0x0B80
        changed |= (output[0]-NEUTRAL)*-old_sign>0
        previous=output
    assert changed
    assert output[0]==c.target_a()


def test_latest_steering_demand_is_not_queued_behind_old_reversal():
    c=ready()
    for i in range(1,121):
        output=step(c,.25,.25 if i%10<5 else -.25,i*.02)
        assert c.stopping_since is None and c.transition_neutral_since is None
        assert output[1]>NEUTRAL
    for i in range(121,181):
        output=step(c,.25,.25,i*.02)
    assert output==(c.target_a(),c.target_b())
    assert c.fault is None


def test_forward_reverse_still_requires_full_neutral_ack_and_dwell():
    c=ready()
    for i in range(1,61):step(c,.25,-.25,i*.02)
    neutral_at=None
    reversed_at=None
    for i in range(61,161):
        now=i*.02
        a,b=step(c,-.25,.25,now)
        if (a,b)==(NEUTRAL,NEUTRAL) and neutral_at is None:neutral_at=now
        if b<NEUTRAL:
            reversed_at=now
            break
    assert neutral_at is not None and reversed_at is not None
    assert reversed_at-neutral_at>=.1-1e-9


@pytest.mark.parametrize('angular',[-.25,0.,.25])
@pytest.mark.parametrize('old_sign',[-1,1])
@pytest.mark.parametrize('ramp',['linear','s_curve'])
def test_continuous_drive_changes_speed_polarity_without_stopping_steering(angular,old_sign,ramp):
    c=ready(continuous_drive=True,ramp_profile=ramp)
    for i in range(1,61):previous=step(c,old_sign*.25,angular,i*.02)
    a_before=previous[0]
    crossed=False
    for i in range(61,141):
        output=step(c,-old_sign*.25,angular,i*.02)
        assert c.stopping_since is None and c.transition_neutral_since is None
        assert not c.vector_reversal and c.armed and c.fault is None
        assert output[0]==a_before
        assert all(abs(a-b)<=42 for a,b in zip(output,previous))
        assert 0x0500<=output[0]<=0x0B00 and 0x0480<=output[1]<=0x0B80
        crossed |= (output[1]-NEUTRAL)*-old_sign>0
        previous=output
    assert crossed and output[1]==c.target_b()


def test_continuous_drive_follows_latest_demand_after_brief_center():
    c=ready(continuous_drive=True,ramp_profile='linear')
    for i in range(1,61):step(c,.25,.25,i*.02)
    step(c,0.,0.,1.22)
    for i in range(62,162):
        output=step(c,-.25,-.25,i*.02)
        assert c.stopping_since is None and c.transition_neutral_since is None
        assert not c.vector_reversal
    assert output==(c.target_a(),c.target_b())


@pytest.mark.parametrize('old,new,expected_seconds',[
    ((.5,0.),(-.5,0.),.44), ((-.5,0.),(.5,0.),.44),
    ((0.,-.5),(0.,.5),.38), ((0.,.5),(0.,-.5),.38),
    ((.25,-.25),(-.25,.25),.36),
])
def test_fast_direct_profile_has_bounded_response_and_keeps_tested_endpoints(old,new,expected_seconds):
    c=ready(continuous_drive=True,ramp_profile='linear',slew_codes_per_second=4096.)
    for i in range(1,61):previous=step(c,*old,i*.02)
    reached=None
    for i in range(61,101):
        output=step(c,*new,i*.02)
        assert all(abs(a-b)<=83 for a,b in zip(output,previous))
        assert 0x0500<=output[0]<=0x0B00 and 0x0480<=output[1]<=0x0B80
        assert c.stopping_since is None and c.transition_neutral_since is None
        assert not c.vector_reversal and c.fault is None
        if output==(c.target_a(),c.target_b()) and reached is None:
            reached=round(i*.02-1.2,2)
        previous=output
    assert reached==expected_seconds


def test_faster_slew_is_scoped_to_continuous_drive_and_remains_capped():
    with pytest.raises(ValueError):profile(slew_codes_per_second=4096.)
    with pytest.raises(ValueError):profile(continuous_drive=True,slew_codes_per_second=4097.)
    assert profile(continuous_drive=True,slew_codes_per_second=4096.).forward_limit==0x0B80


def test_continuous_drive_still_requires_initial_zero_and_neutral_readback():
    c=ManualControl(profile(continuous_drive=True),0.)
    c.command(.5,(),.01,angular=.5)
    assert c.tick(.02)==encode() and not c.armed
    c.command(0.,(),.03)
    assert c.tick(.04)==encode()
    c.command(.5,(),.05)
    assert c.tick(.06)==encode()
    acknowledge(c,encode(),.07)
    assert c.tick(.08)!=encode()


@pytest.mark.parametrize('continuous_drive',[False,True])
@pytest.mark.parametrize('cause',['disable','fault','stale','readback_loss'])
def test_continuous_steering_cannot_keep_motion_after_a_safety_stop(cause,continuous_drive):
    c=ready(continuous_drive=continuous_drive,
            slew_codes_per_second=4096. if continuous_drive else 2048.)
    for i in range(1,61):step(c,.25,-.25,i*.02)
    step(c,.25,.25,1.22)
    if cause=='disable':
        c.stop_immediately(1.23);now=1.24
    elif cause=='fault':
        c.fail('test bus fault');now=1.24
    elif cause=='stale':
        acknowledge(c,encode(),1.55);now=1.56
    else:
        now=1.60;c.command(.25,(),now,angular=.25)
    assert c.tick(now)==encode()
    assert not c.armed
    assert c.output_a==c.output_b==NEUTRAL
    assert all(r.output==r.first==r.driver==NEUTRAL for r in c.ramps)
    if cause=='readback_loss':assert c.fault is not None


def test_center_still_soft_stops_both_axes_with_lb_held():
    c=ready()
    for i in range(1,61):step(c,.25,-.25,i*.02)
    first=step(c,0.,0.,1.22)
    assert first!=(NEUTRAL,NEUTRAL)
    for i in range(62,121):output=step(c,0.,0.,i*.02)
    assert output==(NEUTRAL,NEUTRAL)


@pytest.mark.parametrize('changes',[dict(continuous_steering='yes'),dict(allow_diagonal=False),
    dict(continuous_drive='yes'),dict(continuous_drive=True,continuous_steering=False)])
def test_continuous_profile_must_be_explicit_and_valid(changes):
    with pytest.raises(ValueError):profile(**changes)
