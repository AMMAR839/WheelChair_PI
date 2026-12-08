"""Manual priority, explicit autonomous permission and source freshness; no CAN."""
from dataclasses import replace
import math

import pytest

from canbus_cmd_vel.joystick_control import JoystickConfig
from canbus_cmd_vel.mode_control import ModeConfig, ModeControl


def control(**changes):
    return ModeControl(JoystickConfig(flexible_directions=True, allow_diagonal=True),
                       replace(ModeConfig(allow_autonomy=True), **changes))


def joy(c, now, x=0., y=0., lb=False, auto=False, manual=False, stop=False):
    buttons = [0]*11
    for index, pressed in [(4, lb), (3, auto), (2, manual), (1, stop)]:
        buttons[index] = int(pressed)
    c.update_joy([x, y], buttons, now)
    return c.read(now)


def auto_active(**changes):
    c = control(**changes)
    joy(c, 0.)
    joy(c, .02, auto=True)  # No LB throughout autonomous activation.
    c.update_ready(True, .03)
    c.update_auto(.25, -.1, .03)
    assert c.read(.03).mode == 'AUTO_WAIT'
    joy(c, .16)
    c.update_ready(True, .16)
    c.update_auto(.25, -.1, .16)
    assert c.read(.16).mode == 'AUTO'
    return c


def test_auto_does_not_need_lb_and_requires_new_post_request_demand():
    c = control()
    joy(c, 0.)
    c.update_ready(True, .01)
    c.update_auto(.3, 0., .01)
    result = joy(c, .02, auto=True)
    assert result.mode == 'AUTO_WAIT' and not result.enabled
    c.update_auto(.3, 0., .04)
    assert c.read(.04).linear == 0.
    joy(c, .15)
    assert c.read(.15).linear == .3 and c.read(.15).enabled
    # Releasing LB in auto has no effect; it was never held.
    assert joy(c, .16).mode == 'AUTO'


def test_auto_zero_disables_bridge_until_a_fresh_neutral_handover():
    c = auto_active()
    c.update_auto(0., 0., .18)
    result = c.read(.18)
    assert (result.mode, result.linear, result.angular, result.enabled) == ('AUTO', 0., 0., False)
    assert c.auto_requested and c.cancel_generation == 0

    c.update_ready(True, .28)
    c.update_auto(.25, -.1, .28)
    result = joy(c, .28)
    assert (result.mode, result.linear, result.angular, result.enabled) == ('AUTO', 0., 0., True)
    assert c.read(.35).linear == 0.
    result = joy(c, .39)
    assert (result.linear, result.angular, result.enabled) == (.25, -.1, True)


def test_unhealthy_backend_during_neutral_pause_still_cancels_auto():
    c = auto_active()
    c.update_auto(0., 0., .18)
    assert not c.read(.18).enabled
    c.update_ready(False, .20)
    c.update_ready(True, .22)
    c.update_auto(.25, -.1, .22)
    result = joy(c, .22)
    assert (result.mode, result.linear, result.enabled) == ('MANUAL', 0., False)
    assert c.cancel_generation == 1


def test_default_requests_auto_but_cannot_forward_it_before_backend_enable():
    c = control(allow_autonomy=False)
    joy(c, 0.)
    joy(c, .02, auto=True)
    for t in (.04, .16, .25, .35):
        joy(c, t)
        c.update_ready(True, t)
        c.update_auto(.5, 0., t)
        r = c.read(t)
        assert r.mode == 'AUTO_WAIT' and r.linear == 0 and not r.enabled


@pytest.mark.parametrize('event', ['analog', 'x', 'stop'])
def test_operator_override_without_lb_stops_auto_and_does_not_resume(event):
    c = auto_active()
    r = joy(c, .18, x=1. if event=='analog' else 0., manual=event=='x', stop=event=='stop')
    assert (r.mode, r.linear, r.angular, r.enabled) == ('MANUAL', 0., 0., False)
    assert c.cancel_generation == 1 and not c.auto_requested
    c.update_ready(True, .19)
    c.update_auto(.4, 0., .19)
    assert joy(c, .20).mode == 'MANUAL'


def test_armed_lb_takeover_directly_follows_stick_with_no_release_rearm():
    c = auto_active()
    # Arm manual at center during AUTO, then move: select the fresh manual input.
    assert joy(c, .18, lb=True).mode == 'AUTO'
    r = joy(c, .20, lb=True, y=-1.)
    assert (r.mode, r.linear, r.angular, r.enabled) == ('MANUAL', -.5, 0., True)


def test_manual_always_has_priority_over_y_pressed_at_same_time():
    c = control()
    joy(c, 0.)
    assert joy(c, .02, auto=True, manual=True).mode == 'MANUAL'
    joy(c, .04)
    assert joy(c, .06, auto=True, x=.5).mode == 'MANUAL'


def test_held_y_at_startup_or_after_reconnect_cannot_activate():
    c = control()
    assert joy(c, 0., auto=True).mode == 'MANUAL'
    assert joy(c, .02, auto=True).mode == 'MANUAL'
    joy(c, .04)
    assert joy(c, .06, auto=True).mode == 'AUTO_WAIT'
    assert c.read(.4).mode == 'MANUAL'
    assert joy(c, .41, auto=True).mode == 'MANUAL'


@pytest.mark.parametrize('cause', ['joy_lost', 'auto_lost', 'ready_lost', 'not_ready',
                                 'invalid_auto', 'invalid_joy'])
def test_faults_drop_auto_and_require_an_explicit_new_request(cause):
    c = auto_active()
    if cause == 'joy_lost':
        c.update_ready(True, .38)
        c.update_auto(.3, 0., .38)
        r = c.read(.38)
    elif cause == 'auto_lost':
        joy(c, .38)
        c.update_ready(True, .38)
        r = c.read(.38)
    elif cause == 'ready_lost':
        joy(c, .25); c.update_auto(.3, 0., .25)
        joy(c, .40); c.update_auto(.3, 0., .40)
        joy(c, .48); c.update_auto(.3, 0., .48)
        r = c.read(.48)
    elif cause == 'not_ready':
        c.update_ready(False, .18); r = c.read(.18)
    elif cause == 'invalid_auto':
        assert not c.update_auto(math.nan, 0., .18)
        r = c.read(.18)
    else:
        c.update_joy([], [], .18); r = c.read(.18)
    assert r.mode == 'MANUAL' and not r.enabled and r.linear == r.angular == 0.
    c.update_ready(True, .49); c.update_auto(.3, 0., .49)
    assert joy(c, .50).mode == 'MANUAL'


@pytest.mark.parametrize('linear,angular', [(math.nan, 0.), (0., math.inf), (.5, .01), (-.6, 0.)])
def test_auto_demand_has_finite_shared_budget(linear, angular):
    assert not control().update_auto(linear, angular, 0.)


def test_manual_only_does_not_need_navigation_and_keeps_lb_interlock():
    c = control()
    joy(c, 0.)
    joy(c, .02, lb=True)
    r = joy(c, .04, lb=True, x=-1., y=1.)
    assert (r.linear, r.angular, r.enabled) == (.25, -.25, True)
    r = joy(c, .06, x=-1., y=1.)
    assert not r.enabled and r.linear == r.angular == 0.


@pytest.mark.parametrize('changes', [{'auto_button':4}, {'manual_button':1},
                                    {'auto_button':2}, {'allow_autonomy':'true'},
                                    {'auto_timeout':math.nan}])
def test_invalid_button_mapping_or_timeouts_rejected(changes):
    with pytest.raises(ValueError):
        control(**changes)
