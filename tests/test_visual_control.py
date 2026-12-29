from dataclasses import replace
from unittest.mock import Mock
import numpy as np
import pytest
from autonomy import Pilot, Settings, camera_model
from rc_race import settings, model_for, motor_bytes
from visual_control import visual_bend
from steering_preflight import STEPS,run
from test_centerline_normalization import projected_track


@pytest.mark.parametrize('side',[-1,1])
def test_visual_bend_requires_corroboration(side):
    near=np.column_stack((np.full(8,.5),np.linspace(.97,.74,8)))
    far=np.column_stack((.5+side*np.linspace(.01,.12,6),np.linspace(.73,.68,6)))
    assert visual_bend(near,far,side*.6)*side>.8
    assert visual_bend(near,far,None) is None
    assert visual_bend(near,far,-side*.6) is None
    assert visual_bend(near,far[:2],side*.6) is None


def test_visual_steering_does_not_use_wheelbase_or_lock():
    cfg=settings(True,'visual'); model=model_for(True)
    a=Pilot(cfg,model); b=Pilot(replace(cfg,wheelbase=.12,lock=40),model)
    straight=projected_track(model,1.14)
    for i in range(15):
        ca=a.update(straight,i*.04); cb=b.update(straight,i*.04)
        assert ca.wheel==pytest.approx(cb.wheel)
    curve=projected_track(model,1.14,bend=-.22)
    for i in range(15,30):
        ca=a.update(curve,i*.04); cb=b.update(curve,i*.04)
        assert ca.wheel==pytest.approx(cb.wheel)
        assert ca.speed==cb.speed
        if ca.speed:
            assert motor_bytes(ca,cfg)[1]==128+cfg.throttle_min
    assert ca.speed>0 and ca.wheel<50+cfg.trim
    assert ca.visual_path


def test_visual_loss_and_stale_frame_are_neutral():
    cfg=settings(True,'visual');model=model_for(True);p=Pilot(cfg,model)
    frame=projected_track(model,1.14)
    for i in range(15):
        cmd=p.update(frame,i*.04)
    assert cmd.speed>0
    assert motor_bytes(p.update(frame,1.0),cfg)==(128,128)
    assert p.visual.bend==0
    p.detector.detect=Mock(return_value=None)
    assert motor_bytes(p.update(frame,1.04),cfg)==(128,128)


def test_visual_not_selected_in_simulation():
    with pytest.raises(ValueError):
        settings(False,'visual')


def test_stationary_check_only_neutral_throttle_and_finally_neutral():
    sender=Mock();sock=object()
    run(sock,send=sender,pause=lambda _:None,announce=lambda *a,**k:None)
    assert len(sender.call_args_list)==30*len(STEPS)+10
    assert all(c.args[2]==128 for c in sender.call_args_list)
    assert all(c.args[1:]==(128,128) for c in sender.call_args_list[-10:])
    calls=[]
    def cancel(sock,steer,throttle):
        calls.append((steer,throttle))
        if len(calls)==35:
            raise KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):
        run(sock,send=cancel,pause=lambda _:None,announce=lambda *a,**k:None)
    assert calls[-10:]==[(128,128)]*10


def test_dashboard_accepts_explicit_physical_visual_selection():
    from src.web.__main__ import Race
    race=Race(False)
    with pytest.raises(ValueError):
        race.action('/start','operator',1,{'algorithm':'visual'})
    race.physical=True
    race.hardware=Mock(side_effect=lambda limit: 'Stopped' if race.stop.wait(2) else 'Timeout')
    race.action('/start','operator',1,{'algorithm':'visual'})
    try:
        assert race.cfg.algorithm=='visual'
        assert race.run
    finally:
        race.action('/stop','operator',0)
        race.worker.join(3)
    assert race.estop and not race.run


@pytest.mark.parametrize("side", [-1, 1])
def test_supported_far_bend_is_not_weakened_by_foreshortening(side):
    near=np.column_stack((np.full(8,.5),np.linspace(.97,.74,8)))
    far=np.column_stack((.5+side*np.linspace(.007,.04,6),np.linspace(.73,.63,6)))
    assert visual_bend(near,far,side*.9)==pytest.approx(side*.9)
    assert visual_bend(near,far,-side*.9) is None


def test_visual_never_drives_on_inferred_corridor():
    cfg=settings(True,'visual')
    model=model_for(True)
    p=Pilot(cfg,model)
    frame=projected_track(model,1.14)
    for i in range(15):
        cmd=p.update(frame,i*.04)
    assert cmd.speed>0 and not cmd.lane.inferred
    p.detector.detect=Mock(return_value=replace(cmd.lane,inferred=True))
    p.visual.bend=-.9
    p.visual.last_seen=.56
    stopped=p.update(frame,.60)
    assert stopped.lane.inferred
    assert p.visual.bend==0
    assert motor_bytes(stopped,cfg)==(128,128)


@pytest.mark.parametrize("side",[-1,1])
def test_verified_corner_is_not_cancelled_by_opposing_near_offset(side):
    from autonomy import Command, Lane
    from visual_control import VisualSteering
    cfg=settings(True,'visual')
    # The guide starts to the outside of the turn, but its observed heading
    # still bends inward. Both boundaries remain verified with clearance.
    x=.5-side*np.linspace(.15,.04,9)
    points=np.column_stack((x*1280,np.linspace(.98,.68,9)*720))
    ground=Mock()
    ground.project.side_effect=lambda pts: pts
    lane=Lane(points-[200,0],points+[200,0],points,.95,.15,0.,False)
    p=VisualSteering()
    p.bend=side*.9
    p.last_seen=1.
    cmd=Command(lane)
    prev=Command(wheel=50+cfg.trim+side*20,speed=22)
    p.update(cmd,prev,ground,None,np.zeros((720,1280,3),np.uint8),cfg,1.04,.04)
    assert p.bend*side>.8
    assert (cmd.wheel-(50+cfg.trim))*side>0
    assert cmd.speed>0
