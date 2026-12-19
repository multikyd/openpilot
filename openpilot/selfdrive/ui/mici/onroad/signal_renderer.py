# KYD UI: Traffic signal and pass-advice overlays.
"""Horizontal C4 signal bar; large timer and explicit estimated-time styling."""
import math
import raylib_nb as rl
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.selfdrive.ui.mici.onroad.hud_layout import signal_box
from openpilot.selfdrive.ui.mici.onroad.signal_presentation import signal_lamps, countdown_rows, next_green_wait, signal_panel_visible, signal_source_label


def draw_signal_panel(rect, font, display, stopped=False):
  box = signal_box(rect.x, rect.y, rect.width)
  if box is None or not signal_panel_visible(display):
    return
  x, y, width, height = box
  # Reuse the established 232x74 drawing in a smaller top-aligned viewport.
  scale = width/232
  width, height = 232, 74
  def rectangle(px, py, w, h):
    return rl.Rectangle(x+(px-x)*scale, y+(py-y)*scale, w*scale, h*scale)
  amber = rl.Color(255,205,80,255)
  red, green = rl.Color(255,82,88,255), rl.Color(100,240,78,255)
  rl.draw_rectangle_rounded(rectangle(x,y,width,height), .23, 10, rl.Color(43,47,55,245))
  rl.draw_rectangle_rounded_lines_ex(rectangle(x,y,width,height), .23, 10, 2, rl.Color(135,143,153,220))

  scale_view = scale

  def text(value, left, top, available, size, color, max_height=None):
    measured=measure_text_cached(font,value,size)
    scale=min(1.,available/max(1.,measured.x))
    if max_height is not None:
      scale=min(scale,max_height/max(1.,measured.y))
    size*=scale
    measured=measure_text_cached(font,value,size)
    ty=top+(max_height-measured.y)/2 if max_height is not None else top
    rl.draw_text_ex(font,value,rl.Vector2(x+(left+(available-measured.x)/2-x)*scale_view,
                                        y+(ty-y)*scale_view),size*scale_view,0,color)

  source=display.source
  live=source in ('TMAP','VISION')
  arrow_right=display.movement=='right'
  def state_color(state):
    return red if state==1 else green if state==2 else amber if state==3 else rl.WHITE

  # KYD: the timer belongs to the selected movement, independent of the last lamp.
  _, movement_state, value = countdown_rows(display)[0]
  waiting = next_green_wait(display, stopped, movement_state, value)
  lamps=signal_lamps(display)
  for i,state in enumerate(lamps):
    cx,cy=x+21+i*36,y+height/2
    background=state_color(state) if state and i!=1 else rl.Color(28,33,41,255)
    rl.draw_circle(int(x+(cx-x)*scale),int(y+(cy-y)*scale),16*scale,background)
    if i==1:
      # A turn stop state leaves the arrow dark, matching the physical signal.
      ink=state_color(state) if state else rl.Color(65,74,85,255)
      for a,b in (((9,0),(-9,0)),((-9,0),(-1,-8)),((-9,0),(-1,8))):
        flip=-1 if arrow_right else 1
        rl.draw_line_ex(rl.Vector2(x+(cx+flip*a[0]-x)*scale,y+(cy+a[1]-y)*scale),
                        rl.Vector2(x+(cx+flip*b[0]-x)*scale,y+(cy+b[1]-y)*scale),4*scale,ink)

  direction={'straight':'STRAIGHT','left':'LEFT','right':'RIGHT','observed':'OBS','other':'DIR ?'}.get(display.movement,'DIR ?')
  mode=display.operatingMode
  color=green if waiting else state_color(movement_state) if live else amber
  location=getattr(display,'locationKind','')
  distance='NO RANGE' if location=='unknown' else f'{"QUEUE" if location=="queue" else "PT"} ~{display.distance:.0f}m' if location in ('stop','queue') else f'~{display.distance:.0f}m' if location=='candidate' else f'{display.distance:.0f}m'
  detail=f'{signal_source_label(source)} / {direction} / {distance}'
  if mode in ('OFF','FLASH'):
    value=mode;color=amber
  elif source=='EST':
    value=f'~{round((display.estimateLow+display.estimateHigh)/2)}'
    detail=f'EST {"WAIT" if mode=="WAIT" else "RED" if display.predictionState==1 else "GREEN"} / {direction} / {distance}'
    text(f'{math.floor(display.estimateLow)}-{math.ceil(display.estimateHigh)}s',x,y+height+23,width,22,amber)
  text(value,x+113,y+5,width-121,64,color,max_height=height-10)
  text(detail,x+10,y+height+4,width-20,20,amber if source=='EST' else rl.WHITE)


def draw_overtake_advice(rect, font, countdown=0):
  """Render one recommendation in the existing signal header viewport."""
  box = signal_box(rect.x, rect.y, rect.width)
  if box is None:
    return
  x, y, width, height = box
  background = rl.Color(23, 30, 43, 245) if countdown else rl.Color(25, 48, 42, 245)
  ink = rl.Color(255, 208, 95, 255) if countdown else rl.Color(120, 235, 175, 255)
  viewport = rl.Rectangle(x, y, width, height)
  rl.draw_rectangle_rounded(viewport, .23, 10, background)
  rl.draw_rectangle_rounded_lines_ex(viewport, .23, 10, 1, ink)
  if countdown:
    # Keep the road center free. The number counts evidence time, not a steering command.
    for text, center, area, size in (('추월 판단', .34, .58, min(19., height*.43)),
                                    (str(countdown), .81, .29, height*.91)):
      measured = measure_text_cached(font, text, size)
      if measured.x > area*width:
        size *= area*width / measured.x
        measured = measure_text_cached(font, text, size)
      pos = rl.Vector2(x+width*center-measured.x/2, y+(height-size)/2)
      rl.draw_text_ex(font, text, pos, size, 0, ink)
    return
  label = 'PASS ADVISED'
  size = min(19., height*.48)
  measured = measure_text_cached(font, label, size)
  if measured.x > width-12:
    size *= (width-12)/max(measured.x, 1.)
    measured = measure_text_cached(font, label, size)
  rl.draw_text_ex(font, label, rl.Vector2(x+(width-measured.x)/2, y+(height-size)/2), size, 0, ink)
