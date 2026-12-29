"""Corroborated far bend; no real motor or private footage in tests."""
from unittest.mock import Mock
import numpy as np
import pytest
from autonomy import Lane, Pilot, Settings, camera_model, witnessed_corner
from rc_race import motor_bytes


def lane():
    z=np.linspace(.89,1.967,23)
    mid=np.column_stack((np.zeros(23),z))
    return Lane(mid-[.32,0],mid+[.32,0],mid,1.,.205,0.,False)


def curve(side=1, guide=True):
    rows=[]
    for i in range(12):
        row=[-.32-.005*i*i,.32+.004*i]
        if guide and i%5 in (0,1,2):
            row.append(-.0025*i*i)
        rows.append(sorted(-side*np.asarray(row)))
    return rows


@pytest.mark.parametrize('side',[-1,1])
def test_asymmetric_corner_requires_paired_edges_and_interior_dashes(side):
    l=lane()
    rows=curve(side)
    cue=witnessed_corner(rows,l,.64)
    assert cue*side>.35
    assert witnessed_corner(curve(side,False),l,.64) is None
    assert witnessed_corner([r[1:] for r in rows],l,.64) is None
    assert witnessed_corner([r[:1] for r in rows],l,.64) is None
    l.inferred=True
    assert witnessed_corner(rows,l,.64) is None


def test_straight_perspective_widening_does_not_trigger_corner():
    rows=[[-.32-.02*i,.32+.02*i]+([0.] if i%5<3 else []) for i in range(12)]
    assert witnessed_corner([sorted(r) for r in rows],lane(),.64)==0


@pytest.mark.parametrize('side',[-1,1])
def test_cue_steers_early_and_brakes_but_cannot_override_loss(side):
    cfg=Settings(bend_approach=True,trim=-16,near=1.25,far=1.75,
                 throttle_min=15,throttle_max=17)
    model=camera_model(True);model['paper_edges']=True
    p=Pilot(cfg,model)
    l=lane()
    p.detector.detect=Mock(return_value=l)
    p.preview.stripes=Mock(return_value=curve(side))
    image=np.zeros((16,16,3),np.uint8)
    for i in range(28):
        cmd=p.update(image,i*.04)
    assert (cmd.wheel-34)*side>5
    assert motor_bytes(cmd,cfg)[1]==143
    l.inferred=True
    cmd=p.update(image,1.12)
    assert motor_bytes(cmd,cfg)[1]==143
    p.detector.detect.return_value=None
    cmd=p.update(image,1.16)
    assert motor_bytes(cmd,cfg)==(128,128)
    assert p.corner_bias==0
    assert p.corner_seen is None
