"""Physical dashboard stops are tested with mock motor transport."""
from threading import Event
from unittest.mock import patch,Mock
import pytest
from src.web.__main__ import Race


def physical_dashboard():
    race=Race(False)
    race.physical=True
    return race


def test_idle_stop_sends_neutral_latches_and_requires_reset():
    race=physical_dashboard()
    with patch('src.web.__main__.socket.socket') as sock:
        state=race.action('/stop','driver',0)
        assert state['estop']
        race.neutral_worker.join(2)
        state=race.action('/state','driver',0)
        assert not state['active'] and not state['stop_pending']
        assert not state['stop_failed'] and 'Neutral sent' in state['stop_status']
        calls=sock.return_value.__enter__.return_value.sendto.call_args_list
        assert len(calls)==10 and all(c.args[0][9:11]==bytes([128,128]) for c in calls)
        with pytest.raises(ValueError):
            race.action('/start','driver',1)
        assert not race.action('/reset-stop','driver',0)['estop']


def test_running_stop_blocks_restart_and_uses_current_motor_owner():
    race=physical_dashboard()
    release=Event()
    def hardware(limit):
        assert race.stop.wait(2)
        assert release.wait(2)
        return 'Stopped'
    race.hardware=Mock(side_effect=hardware)
    with patch('src.web.__main__.socket.socket') as sock:
        race.action('/start','driver',1)
        try:
            state=race.action('/stop','driver',0)
            assert state['estop'] and state['stop_pending']
            with pytest.raises(ValueError):
                race.action('/reset-stop','driver',0)
            with pytest.raises(ValueError):
                race.action('/start','driver',1)
        finally:
            release.set()
            race.worker.join(3)
        state=race.action('/state','driver',0)
        assert not state['active'] and state['estop'] and not state['stop_pending']
        assert 'Control ended' in state['stop_status']
        sock.assert_not_called()
        with pytest.raises(ValueError):
            race.action('/start','driver',1)
        race.action('/reset-stop','driver',0)


def test_neutral_socket_error_is_visible_and_blocks_reset_until_retry():
    race=physical_dashboard()
    with patch('src.web.__main__.rc_race.neutral',side_effect=OSError('network unavailable')):
        race.action('/stop','driver',0)
        race.neutral_worker.join(2)
    state=race.action('/state','driver',0)
    assert state['estop'] and state['stop_failed']
    assert 'Switch off' in state['stop_status']
    with pytest.raises(ValueError):
        race.action('/reset-stop','driver',0)
    with patch('src.web.__main__.rc_race.neutral') as stop:
        race.action('/stop','driver',0)
        race.neutral_worker.join(2)
        stop.assert_called_once()
    assert not race.action('/reset-stop','driver',0)['estop']


def test_follow_cancellation_exits_motor_context_after_first_drive():
    import rc_race as r
    import numpy as np
    from types import SimpleNamespace
    t=[0.]
    def tick():
        t[0]+=.02
        return t[0]
    class Source:
        error=None
        fps=25.
        @property
        def latest(self):
            return t[0],None
    z=np.linspace(.89,1.97,23)
    middle=np.column_stack((z*0,z))
    from autonomy import Lane
    l=Lane(middle-[.32,0],middle+[.32,0],middle,1.,.2,0.,False)
    with patch.object(r,'Motor') as motor, patch.object(r,'Pilot') as pilot, patch.object(r,'Gate') as gate, patch.object(r,'perf_counter',side_effect=tick):
        sender=motor.return_value.__enter__.return_value
        pilot.return_value.update.return_value=r.Command(lane=l,speed=30,wheel=50)
        gate.return_value.update.return_value=0
        gate.return_value.times=[]
        cancel=lambda: any(c.args[1][1]>128 for c in sender.update.call_args_list)
        result=r.physical_race(Source(),5.,r.Settings(),{},lambda *a:None,cancel)
        assert result['status']=='Stopped'
        assert sum(c.args[1][1]>128 for c in sender.update.call_args_list)==1
        motor.return_value.__exit__.assert_called_once()
