"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import raylib_nb as rl

from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout, HOME_PADDING
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_assist_badge import LongitudinalIcon, SpeedAssistIcon
from openpilot.selfdrive.ui.ui_state import ui_state, ChestnutState
from openpilot.system.ui.lib.application import FontWeight, MousePos, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

MODEL_FONT_SIZE = 32
MODEL_ROW_HEIGHT = 48  # upstream's footer row
MODEL_ICON_GAP = 24
MODEL_COLOR = rl.Color(255, 255, 255, int(255 * 0.9 * 0.65))

LONG_TOGGLE_ON_LABEL = "Long: openpilot"
LONG_TOGGLE_OFF_LABEL = "Long: Stock ACC"
LONG_TOGGLE_FONT_SIZE = 22
LONG_TOGGLE_HEIGHT = 42
LONG_TOGGLE_PADDING = 14
LONG_TOGGLE_MIN_WIDTH = 150
LONG_TOGGLE_Y = 90
LONG_TOGGLE_ACTIVE_BG = rl.Color(54, 77, 239, 255)
LONG_TOGGLE_ACTIVE_FG = rl.WHITE
LONG_TOGGLE_MUTED_BG = rl.Color(255, 255, 255, 45)
LONG_TOGGLE_MUTED_FG = rl.Color(255, 255, 255, int(255 * 0.65))


class LongitudinalQuickToggle(Widget):
  """Offroad-only one-tap switch between openpilot longitudinal and factory ACC.

  Hidden and disabled onroad, and the tap itself re-checks offroad, so the parameter cannot
  change mid-drive. Offroad, card reads AlphaLongitudinalEnabled when it starts on the next
  drive; no manager restart or onroad cycle is needed.
  """
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.MEDIUM)
    self._checked = False
    self._label = tr(LONG_TOGGLE_ON_LABEL)
    self._width = self._measure_width()
    self.set_rect(rl.Rectangle(0, 0, self._width, LONG_TOGGLE_HEIGHT))
    self.set_enabled(lambda: ui_state.is_offroad())
    self.set_visible(self._is_applicable)
    self.refresh()

  def _is_applicable(self) -> bool:
    CP = ui_state.CP
    return (ui_state.is_offroad() and CP is not None and CP.alphaLongitudinalAvailable and not ui_state.is_release)

  def _measure_width(self) -> int:
    widest = max(measure_text_cached(self._font, tr(text), LONG_TOGGLE_FONT_SIZE).x
                 for text in (LONG_TOGGLE_ON_LABEL, LONG_TOGGLE_OFF_LABEL))
    return max(LONG_TOGGLE_MIN_WIDTH, int(round(widest + 2 * LONG_TOGGLE_PADDING)))

  @property
  def checked(self) -> bool:
    return self._checked

  @property
  def label(self) -> str:
    return self._label

  def refresh(self):
    self._checked = ui_state.params.get_bool("AlphaLongitudinalEnabled")
    self._label = tr(LONG_TOGGLE_ON_LABEL) if self._checked else tr(LONG_TOGGLE_OFF_LABEL)

  def _update_state(self):
    self.refresh()

  def _render(self, _):
    background = LONG_TOGGLE_ACTIVE_BG if self._checked else LONG_TOGGLE_MUTED_BG
    foreground = LONG_TOGGLE_ACTIVE_FG if self._checked else LONG_TOGGLE_MUTED_FG
    rl.draw_rectangle_rounded(self._rect, 1.0, 8, background)
    gui_label(self._rect, self._label, LONG_TOGGLE_FONT_SIZE, foreground, FontWeight.MEDIUM, alignment=TextAlignment.CENTER)

  def _toggle(self):
    if not self._is_applicable():
      return
    new_state = not ui_state.params.get_bool("AlphaLongitudinalEnabled")
    ui_state.params.put_bool("AlphaLongitudinalEnabled", new_state, block=True)
    # mirror ui_state.set_alpha_longitudinal() on this frame; offroad request_car_setup_cycle is a no-op
    if ui_state.CP is not None and ui_state.CP.alphaLongitudinalAvailable:
      ui_state.has_longitudinal_control = new_state
    self.refresh()

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)
    self._toggle()


class MiciHomeLayoutSP(MiciHomeLayout):
  def __init__(self):
    super().__init__()
    self._openpilot_label = UnifiedLabel("zoompilot", font_size=88, font_weight=FontWeight.AUDIOWIDE, max_width=480, wrap_text=False)
    # upstream's retired long press, which switched experimental mode, switches Set Speed Assist
    self.set_long_press_callback(ui_state.toggle_speed_assist)
    # after the network icon, where upstream showed experimental mode: alpha longitudinal, then
    # Set Speed Assist, each 40 px of ink like upstream's footer icons
    self._long_icon = LongitudinalIcon()
    self._long_icon.set_visible(lambda: ui_state.has_longitudinal_control)
    self._speed_assist_icon = SpeedAssistIcon()
    self._speed_assist_icon.set_visible(lambda: ui_state.speed_assist_active)
    for i, icon in enumerate((self._long_icon, self._speed_assist_icon)):
      self._status_bar_layout.add_widget(icon)
      self._status_bar_layout.widgets.insert(2 + i, self._status_bar_layout.widgets.pop())
    self._long_toggle = LongitudinalQuickToggle()

  def _set_chestnut_visibility(self):
    usb_connected = ui_state.usb_connected
    usb_unknown = ui_state.usb_unknown
    chestnut_state = ui_state.chestnut_state
    loading = chestnut_state == ChestnutState.LOADING
    # ready, and only a swap window away: steady rather than the loading pulse,
    # dim rather than the solid green of a model that is driving
    waiting = chestnut_state == ChestnutState.WAITING

    # the port is known while Jetlink holds it, whatever enumerated
    failed = chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED)
    self._usb_icon.set_visible(usb_connected and usb_unknown and not ui_state.adb_blocked and not failed)
    self._chestnut_loading_icon.set_opacity(0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0)))
    self._chestnut_loading_icon.set_visible(not usb_unknown and loading)
    self._chestnut_icon.set_opacity(0.5 if waiting else 1.0)
    self._chestnut_icon.set_visible(not usb_unknown and not loading and
                                    chestnut_state in (ChestnutState.READY, ChestnutState.ACTIVE,
                                                       ChestnutState.WAITING))
    # a failed chestnut drops its USB, the icon stays (as upstream)
    self._chestnut_failed_icon.set_visible(failed)

  def _render(self, rect):
    super()._render(rect)
    self._render_long_toggle()
    if ui_state.home_model_name:
      self._render_model_name(ui_state.home_model_name.lower())

  def _version_text_right_reserve(self) -> float:
    # leave a gap for the offroad longitudinal pill when it is shown beside the version row
    return self._long_toggle.rect.width + HOME_PADDING * 2 + 4 if self._long_toggle.is_visible else 0.0

  def _render_long_toggle(self):
    if not self._long_toggle.is_visible:
      return
    x = self.rect.x + self.rect.width - HOME_PADDING - self._long_toggle.rect.width
    self._long_toggle.set_position(x, self.rect.y + LONG_TOGGLE_Y)
    self._long_toggle.render()

  def _handle_mouse_release(self, mouse_pos: MousePos):
    if self._long_toggle.is_visible and rl.check_collision_point_rec(
        rl.Vector2(mouse_pos.x, mouse_pos.y), self._long_toggle.rect):
      return
    super()._handle_mouse_release(mouse_pos)

  def _render_model_name(self, name: str):
    # right aligned in the footer between the last status icon (settings always shows) and the
    # alerts pill; it elides rather than overlap either
    last_icon = next(w for w in reversed(self._status_bar_layout.widgets) if w.is_visible)
    left = last_icon.rect.x + last_icon.rect.width + MODEL_ICON_GAP
    right = self.rect.x + self.rect.width - HOME_PADDING
    if self._alert_count_callback and self._alert_count_callback() > 0:
      right = self._alerts_pill.rect.x - HOME_PADDING
    if right > left:
      gui_label(rl.Rectangle(left, self.rect.y + self.rect.height - MODEL_ROW_HEIGHT, right - left, MODEL_ROW_HEIGHT),
                name, MODEL_FONT_SIZE, MODEL_COLOR, FontWeight.ROMAN, alignment=TextAlignment.RIGHT)
