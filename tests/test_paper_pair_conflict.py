import cv2
import numpy as np
from autonomy import Detector, Settings, Ground, Pilot, paper_pair_conflict
from rc_race import alignment_check
from calibrate_camera import make_model


def test_dash_and_one_edge_are_not_two_borders():
    # Projected cross sections reproduce the observed false pair geometry.
    fit = np.tile([-.29,.225],(19,1))
    rows = [[-.29,.225] for _ in range(19)]
    for i in range(11,19):
        rows[i] = [-1.08-(i-11)*.006,-.29,.225]
    assert paper_pair_conflict(fit,rows,.64)
    assert paper_pair_conflict(-fit[:,::-1],
                               [[-x for x in row[::-1]] for row in rows],.64)
    rows = [[-.29,0.,.225] for _ in range(19)]
    assert not paper_pair_conflict(fit,rows,.64)


def test_paper_guard_keeps_two_real_edges_and_rejects_false_pair():
    model = dict(H=[[1,0,-320],[0,0,1],[0,1/200,-.9]],
                 first=.9,size=[640,360],paper_edges=True)
    cfg = Settings(width=.64)
    detector=Detector(model,cfg)
    near = [[-.28,.23] for _ in range(23)]
    wide = [row.copy() for row in near]
    for i in range(10,23):
        wide[i]=[-1.08,-.28,.23]
    detector.ground.stripes=lambda frame: iter(near)
    detector.start_view.stripes=lambda frame: iter(wide)
    assert detector.detect(object(),1.) is None
    assert detector.previous is None
    near = [[-.32,0.,.32] if i%5<3 else [-.32,.32] for i in range(23)]
    detector.ground.stripes=lambda frame: iter(near)
    detector.start_view.stripes=lambda frame: iter(near)
    lane=detector.detect(object(),2.)
    assert lane is not None and not lane.inferred
    assert abs(lane.error)<.01


def test_calibrated_straight_synthetic_camera_can_arm():
    # Four points define a measured rectangle and a synthetic pink track.
    pts = [[120,340],[520,340],[220,235],[420,235]]
    model=make_model(pts,[640,360],.64,.5,1.0)
    cfg=Settings(width=.64)
    g=Ground(model)
    frame=np.full((360,640,3),(170,125,210),np.uint8)
    g.prepare(frame)
    z=np.linspace(.4,1.5,80)
    for x in (-.32,.32):
        pix=g.project(np.column_stack((np.full(len(z),x),z)))
        cv2.polylines(frame,[pix.astype(np.int32)],False,(20,20,20),6)
    for a in np.arange(.50,1.4,.16):
        pix=g.project([[0,a],[0,a+.075]])
        cv2.line(frame,tuple(pix[0].astype(int)),tuple(pix[1].astype(int)),(20,20,20),5)
    pilot=Pilot(cfg,model)
    cmd=pilot.update(frame,1.)
    assert alignment_check(cmd,cfg)==(True,'aligned')
    assert abs(cmd.lane.error)<.02
