"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# Home-screen one-tap switch between openpilot longitudinal and factory ACC. Offroad only.

import os

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

from opendbc.car.structs import car
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.home import (
  HOME_PADDING, LONG_TOGGLE_HEIGHT, LONG_TOGGLE_OFF_LABEL, LONG_TOGGLE_ON_LABEL, MiciHomeLayoutSP,
)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.tests.helpers import render
from openpilot.system.ui.lib.application import MousePos


def _home(params, monkeypatch, *, offroad=True, available=True, enabled=True):
  monkeypatch.setattr(ui_state, "CP", car.CarParams.new_message(alphaLongitudinalAvailable=available,
                                                                openpilotLongitudinalControl=True))
  monkeypatch.setattr(ui_state, "is_release", False)
  monkeypatch.setattr(ui_state, "started", not offroad)
  monkeypatch.setattr(ui_state, "has_longitudinal_control", enabled)
  params.put_bool("AlphaLongitudinalEnabled", enabled, block=True)
  return MiciHomeLayoutSP()


class TestHomeLongitudinalQuickToggle:
  def test_offroad_tap_toggles_param_and_label(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=True, enabled=True)
    render(home, 536, 240)
    toggle = home._long_toggle
    assert toggle.is_visible and toggle.enabled
    assert toggle.checked and toggle.label == LONG_TOGGLE_ON_LABEL

    toggle._handle_mouse_release(MousePos(0, 0))
    assert params.get_bool("AlphaLongitudinalEnabled") is False
    assert ui_state.has_longitudinal_control is False
    assert not toggle.checked and toggle.label == LONG_TOGGLE_OFF_LABEL

    toggle._handle_mouse_release(MousePos(0, 0))
    assert params.get_bool("AlphaLongitudinalEnabled") is True
    assert ui_state.has_longitudinal_control is True
    assert toggle.checked and toggle.label == LONG_TOGGLE_ON_LABEL

  def test_onroad_hides_disables_and_blocks_change(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=False, enabled=True)
    render(home, 536, 240)
    toggle = home._long_toggle
    assert not toggle.is_visible
    assert not toggle.enabled

    toggle._handle_mouse_release(MousePos(0, 0))
    assert params.get_bool("AlphaLongitudinalEnabled") is True
    assert ui_state.has_longitudinal_control is True

  def test_external_param_changes_sync_on_refresh(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=True, enabled=True)
    render(home, 536, 240)
    toggle = home._long_toggle
    assert toggle.checked and toggle.label == LONG_TOGGLE_ON_LABEL

    params.put_bool("AlphaLongitudinalEnabled", False, block=True)
    render(home, 536, 240)
    assert not toggle.checked and toggle.label == LONG_TOGGLE_OFF_LABEL

    params.put_bool("AlphaLongitudinalEnabled", True, block=True)
    render(home, 536, 240)
    assert toggle.checked and toggle.label == LONG_TOGGLE_ON_LABEL

  def test_hidden_when_alpha_longitudinal_unavailable(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=True, available=False, enabled=True)
    render(home, 536, 240)
    toggle = home._long_toggle
    assert not toggle.is_visible
    toggle._handle_mouse_release(MousePos(0, 0))
    assert params.get_bool("AlphaLongitudinalEnabled") is True

  def test_pill_tap_does_not_open_settings_or_alerts(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=True, enabled=True)
    pushed = []
    home.set_callbacks(on_settings=lambda: pushed.append("settings"),
                       on_alerts=lambda: pushed.append("alerts"),
                       alert_count_callback=lambda: 1)
    render(home, 536, 240)
    toggle = home._long_toggle
    home._handle_mouse_release(MousePos(toggle.rect.x + 2, toggle.rect.y + 2))
    assert pushed == []
    assert params.get_bool("AlphaLongitudinalEnabled") is True

  def test_pill_clears_alerts_footer_and_screen_edges(self, params, monkeypatch):
    home = _home(params, monkeypatch, offroad=True, enabled=True)
    render(home, 536, 240)
    pill = home._long_toggle.rect
    assert pill.width > 0 and pill.height == LONG_TOGGLE_HEIGHT
    assert pill.x >= 0 and pill.x + pill.width <= 536 - HOME_PADDING
    assert pill.y + pill.height <= home.rect.y + home.rect.height - 48  # above the footer row
    assert pill.y + pill.height <= home._alerts_pill.rect.y
