"""Stationary projected-pink-track tests, no sockets or real motors."""
import cv2
import numpy as np
import pytest
from autonomy import Ground, Pilot, guide_center, straight_width_reference, cold_border_dropout
from rc_race import alignment_check, model_for, settings, motor_bytes
from race_log import draw_unverified_guide


def projected_track(model, width=1.28, center=0., bend=0., missing=None):
    frame=np.full((720,1280,3),(173,125,210),np.uint8)
    ground=Ground(dict(model,grid_half=290))
    ground.prepare(frame)
    z=np.linspace(.8,2.3,160)
    def mid(z):
        return center+bend*(z-.89)**2
    for side in (-1,1):
        if side==missing:
            continue
        pix=ground.project(np.column_stack((mid(z)+side*width/2,z)))
        cv2.polylines(frame,[pix.astype(np.int32)],False,(20,20,20),8)
    for a in np.arange(.9,2.3,.23):
        q=np.linspace(a,a+.12,8)
        pix=ground.project(np.column_stack((mid(q),q)))
        cv2.polylines(frame,[pix.astype(np.int32)],False,(20,20,20),7)
    return frame


@pytest.mark.parametrize("width",[.64,.8,1.,1.14,1.28])
def test_centered_projected_road_normalizes_and_arms(width):
    cfg=settings(True)
    model=model_for(True)
    pilot=Pilot(cfg,model)
    frame=projected_track(model,width)
    for i in range(16):
        cmd=pilot.update(frame,1.+i*.04)
    assert alignment_check(cmd,cfg)==(True,'aligned')
    assert abs(cmd.lane.error)<.03
    assert cmd.lane.clearance>.08
    assert abs(pilot.detector.lateral_scale-cfg.width/width)<.06
    assert pilot.detector.scale_locked
    # Steering remains near the configured neutral trim, not absolute 50%.
    assert abs(cmd.wheel-(50+cfg.trim))<3


@pytest.mark.parametrize("missing",[-1,1])
def test_guide_and_one_boundary_do_not_establish_full_road(missing):
    cfg=settings(True)
    model=model_for(True)
    pilot=Pilot(cfg,model)
    frame=projected_track(model,missing=missing)
    # A guide can be displayed but is not a replacement for verified edges.
    for i in range(16):
        cmd=pilot.update(frame,1.+i*.04)
    assert not alignment_check(cmd,cfg)[0]
    assert motor_bytes(cmd,cfg)==(128,128)


def test_cannot_estimate_scale_when_outside_boundary_clips_near_view():
    rows=[[-.28,.23]]*10+[[-1.08,-.28,.23]]*13
    assert straight_width_reference(rows,.64) is None
    assert straight_width_reference([[-.6,0,.6]]*23,.64)==pytest.approx(.64/1.2)


@pytest.mark.parametrize('bend',[-.22,.22])
def test_scale_is_locked_through_bends(bend):
    cfg=settings(True)
    model=model_for(True)
    pilot=Pilot(cfg,model)
    straight=projected_track(model,1.14)
    for i in range(15):
        cmd=pilot.update(straight,1.+i*.04)
    scale=pilot.detector.lateral_scale
    assert scale<.7 and cmd.speed>0
    # Curve geometry changes; keep the initial scale and track valid evidence.
    curved=projected_track(model,1.14,bend=bend)
    for i in range(15):
        cmd=pilot.update(curved,1.6+i*.04)
    assert pilot.detector.lateral_scale==scale
    assert cmd.lane is not None and cmd.speed>0
    assert (cmd.wheel-(50+cfg.trim))*bend>0


def test_guide_refines_center_but_does_not_override_corridor():
    fit=np.tile([-.32,.32],(9,1))
    rows=[[-.32,.045,.32] if i%2==0 else [-.32,.32] for i in range(9)]
    assert np.allclose(guide_center(fit,rows),.045)
    assert np.allclose(guide_center(fit,[[-.32,.30,.32]]*9),0)


def test_real_pilot_with_mock_motor_full_one_second_race():
    from unittest.mock import patch
    import rc_race
    cfg=settings(True)
    model=model_for(True)
    image=projected_track(model,1.14)
    t=[0.]
    def tick():
        t[0]+=.02
        return t[0]
    class Source:
        error=None
        fps=25.
        @property
        def latest(self):
            return t[0],image
    with patch.object(rc_race,'Motor') as motor, patch.object(rc_race,'perf_counter',side_effect=tick):
        result=rc_race.physical_race(Source(),1.,cfg,model,lambda *a:None,lambda:False)
        calls=motor.return_value.__enter__.return_value.update.call_args_list
        assert result['status']=='Time limit reached'
        assert result['seconds']>.85
        first_drive=next(i for i,c in enumerate(calls) if c.args[1][1]>128)
        assert first_drive>=12
        assert all(c.args[1]==(128,128) for c in calls[:first_drive])
        motor.return_value.__exit__.assert_called_once()


def test_interrupted_guide_is_not_a_cold_start_border_without_third_stripe():
    fit=np.tile([-.28,.23],(15,1))
    rows=[[-.28,.23] if i%6<3 else [.23] for i in range(15)]
    assert cold_border_dropout(fit,rows)
    assert not cold_border_dropout(fit,[[-.28,.23]]*15)


def test_inward_arming_uses_calibrated_steering_neutral():
    from autonomy import Lane, Command
    cfg=settings(True)
    z=np.array([1.,1.1])
    center=np.column_stack((np.full(2,.155),z))
    lane=Lane(center-[.32,0],center+[.32,0],center,.9,.12,.155,False)
    assert alignment_check(Command(lane=lane,speed=10,wheel=40),cfg)==(True,'aligned')
    assert alignment_check(Command(lane=lane,speed=10,wheel=30),cfg)==(False,'position_not_aligned')
