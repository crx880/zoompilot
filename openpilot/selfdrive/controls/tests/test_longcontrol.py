from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, long_control_state_trans


class TestLongControlStateTransition(OpenpilotTestCase):

  def test_stay_stopped(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.off
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid

  def test_stopping_to_starting_with_starting_state(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    next_state = long_control_state_trans(CP_SP, active, LongCtrlState.stopping,
                                          should_stop=False, brake_pressed=False, cruise_standstill=True,
                                          starting_state=True, v_ego=0.0, v_ego_starting=0.5)
    assert next_state == LongCtrlState.starting
    next_state = long_control_state_trans(CP_SP, active, LongCtrlState.starting,
                                          should_stop=False, brake_pressed=False, cruise_standstill=True,
                                          starting_state=True, v_ego=0.0, v_ego_starting=0.5)
    assert next_state == LongCtrlState.starting
    next_state = long_control_state_trans(CP_SP, active, LongCtrlState.starting,
                                          should_stop=False, brake_pressed=False, cruise_standstill=False,
                                          starting_state=True, v_ego=0.6, v_ego_starting=0.5)
    assert next_state == LongCtrlState.pid
    next_state = long_control_state_trans(CP_SP, active, LongCtrlState.starting,
                                          should_stop=True, brake_pressed=False, cruise_standstill=True,
                                          starting_state=True, v_ego=0.0, v_ego_starting=0.5)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, LongCtrlState.stopping,
                                          should_stop=False, brake_pressed=True, cruise_standstill=True,
                                          starting_state=True, v_ego=0.0, v_ego_starting=0.5)
    assert next_state == LongCtrlState.stopping
