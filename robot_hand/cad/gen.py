import math,os,shutil
import numpy as np
D=math.pi/180
O=os.path.expanduser('~/hand/p/')
shutil.rmtree(O,ignore_errors=True);os.makedirs(O)
def w(n,t):open(O+n+'.txt','w').write('partdown 3\n'+t.strip()+'\n')
MAT='material "PETG"';PR='''made by print(walls: 5, infill: 100)
  or made by print(process: "SLS"), material "PA12"'''
RED='#d0262e';LT='#dfe2e5';DK='#33373d'
# finger: x, knuckle height, first bone, second bone (joint to tip), width
F=dict(index=(30,92,41,40,18.4),middle=(10,92,45,43,18.4),ring=(-10,92,42,40,18.4),pinky=(-30,92,34,34,18.4))
KY=4.3;RODX=2.6;HR=9;DROP=30
AX,AY,AZ=46,8.4,54     # thumb swing axis, thumb pivot height
SX,SY,SZ=-2,-3,22
LR=7      # swing servo shaft, ear plane height
CX,CZ=37,16            # curl servo shaft
f3=lambda *v:'['+', '.join(f'{x:.3f} mm' for x in v)+']'
fr=lambda n,o,z,x:f'  frame {n} = place(origin: {f3(*o)}, z: [{", ".join(f"{q:.6f}" for q in z)}], x: [{", ".join(f"{q:.6f}" for q in x)}])\n'
# ---------------- bought parts
w('servo.part',f'''part "MG90S servo" {{
  bought
  designation "MG90S metal-gear micro servo, 180 deg"
  material "Servo case" (density: 1500 kg/m3)
  mass 13.4 g
  color "#2f5fa8"
  // rough: common MG90S sizes. Clones differ by up to 0.5 mm, so measure one before printing all the parts.
  param case_l = 22.8 mm in 22..24 mm "Case length"
  param case_w = 12.2 mm in 11..13 mm "Case width"
  param shaft_in = 6 mm in 5..7 mm "Shaft to the near end"
  param ear = 4.7 mm in 4..6 mm "Ear length"
  param hole_gap = 27.8 mm in 27..29 mm "Screw spacing"
  param below = 16 mm in 15..18 mm "Case behind the ears"
  param above = 6.8 mm in 5..8 mm "Ear face to gearbox top"
  let mid = case_l / 2 - shaft_in
  // Origin: on the shaft, at the ears' underside. Shaft toward +z.
  sketch case_plan on xy(-below) {{ outline = rect(case_l, case_w, center: [mid, 0], corner: 0.6 mm) }}
  case = extrude(case_plan, below + above)
  sketch ear_plan on xy {{ outline = rect(case_l + 2 * ear, case_w, center: [mid, 0], corner: 1 mm) }}
  ears = extrude(ear_plan, 2.4 mm)
  sketch tower_plan on xy(above) {{ outline = circle(d: 11.6 mm) + circle(d: 5 mm, center: [6.5 mm, 0]) }}
  tower = extrude(tower_plan, 1.2 mm)
  sketch shaft_plan on xy(above) {{ outline = circle(d: 4.8 mm) }}
  shaft = extrude(shaft_plan, 2.3 mm)
  ear_holes = hole(ears.end, at: [[mid - hole_gap / 2, 0], [mid + hole_gap / 2, 0]], d: 2.2 mm)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame shaft_seat = place(origin: [0, 0, above + 2.4 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame screw_a = place(origin: [mid - hole_gap / 2, 0, 2.4 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame screw_b = place(origin: [mid + hole_gap / 2, 0, 2.4 mm], z: [0, 0, 1], x: [1, 0, 0])
}}''')
w('horn.part','''part "Servo horn" {
  bought
  designation "Single-arm horn supplied with the MG90S, tip snipped off"
  material "PA12"
  color "#f4f1ea"
  // rough: measure the supplied horn. The rod goes in the hole nearest to 9 mm from the shaft. Snip the arm off just past that hole.
  sketch plan on xy { outline = circle(d: 7 mm) + slot(from: [0, 0], to: [9.6 mm, 0], width: 5.4 mm, end_width: 4 mm) - circle(d: 1.7 mm, center: [9 mm, 0]) - circle(d: 1.7 mm, center: [7 mm, 0]) - circle(d: 2.2 mm) }
  arm = extrude(plan, 1.6 mm)
  sketch hub_plan on xy { hub = circle(d: 7 mm) - circle(d: 4.9 mm) }
  hub = extrude(hub_plan, 1.2 mm, down: true)
  frame servo_side = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame pin_in = place(origin: [9 mm, 0, -0.8 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame pin_7 = place(origin: [7 mm, 0, 2.4 mm], z: [0, 0, 1], x: [1, 0, 0])
  frame pin = place(origin: [9 mm, 0, 2.4 mm], z: [0, 0, 1], x: [1, 0, 0])
}''')
w('screw.part','''part "Screw" {
  bought
  param d = 2 mm in 2..3 mm "Thread size"
  param length = 8 mm in 4..20 mm "Length"
  designation "ISO 7045 M{d:mm} x {length:mm}"
  material "304 stainless"
  color "#c9ced4"
  sketch head_plan on xy { outline = circle(d: 1.9 * d) }
  head = extrude(head_plan, 0.75 * d)
  sketch shank_plan on xy { outline = circle(d: 0.97 * d) }
  shank = extrude(shank_plan, length, down: true)
  sketch drive_plan on head.top { cross = rect(d, 0.25 * d) + rect(0.25 * d, d) }
  drive = cut(drive_plan, depth: 0.4 * d)
  frame under = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}''')
w('insert.part','''part "Brass insert" {
  bought
  param d = 2 mm in 2..3 mm "Thread size"
  param length = 4 mm in 3..6 mm "Length"
  designation "M{d:mm} heat-set insert"
  material "360 brass"
  color "#d2a94a"
  sketch plan on xy { outline = circle(d: 1.25 * d + 0.65 mm) - circle(d: d) }
  body = extrude(plan, length, down: true)
  frame mouth = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}''')
w('pin.part','''part "Steel pin" {
  bought
  param d = 3 mm in 2..3 mm "Diameter"
  param length = 14 mm in 8..80 mm "Length"
  designation "ISO 2338 {d:mm} x {length:mm}"
  material "304 stainless"
  color "#c9ced4"
  sketch plan on xy { outline = circle(d: d) }
  body = extrude(plan, length)
  frame base = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}''')
w('rod.part','''part "Push rod" {
  bought
  designation "1.5 mm steel wire, both ends bent"
  material "304 stainless"
  color "#c9ced4"
  param length = 30 mm in 20..60 mm "Between the bends"
  // Origin: on the horn's hole. The foot goes through the horn, the top end into the finger's lever.
  sketch shaft_plan on xy(-0.75 mm) { rod = circle(d: 1.5 mm, center: [0, 0]) }
  shaft = extrude(shaft_plan, length + 1.5 mm)
  sketch foot_plan on xz(-0.75 mm) { foot = circle(d: 1.5 mm) }
  foot = extrude(foot_plan, 4 mm)
  sketch top_plan on yz(-0.75 mm) { top_end = circle(d: 1.5 mm, center: [0, length]) }
  top_end = extrude(top_plan, 4.6 mm)
  frame foot_at = place(origin: [0, 0, 0], z: [0, 1, 0], x: [1, 0, 0])
  frame foot_back = place(origin: [0, 0, 0], z: [0, -1, 0], x: [1, 0, 0])
}''')
w('thumb_rod.part','''part "Thumb push rod" {
  bought
  designation "1.5 mm steel wire, one end bent, with two 1.5 mm wheel collars"
  material "304 stainless"
  color "#c9ced4"
  param length = 38 mm in 20..60 mm "Lever to horn"
  // The bottom stays straight, so the rod can turn in its connector as the thumb swings
  sketch shaft_plan on xy(-2.5 mm) { rod = circle(d: 1.5 mm) }
  shaft = extrude(shaft_plan, length + 3.25 mm)
  sketch top_plan on xz(-3.85 mm) { top_end = circle(d: 1.5 mm, center: [0, length]) }
  top_end = extrude(top_plan, 4.6 mm)
  frame foot_back = place(origin: [0, 0, 0], z: [0, -1, 0], x: [1, 0, 0])
}''')
w('swing_link.part',f'''part "Swing link" {{
  bought
  designation "1.5 mm steel wire, both ends bent"
  material "304 stainless"
  color "#c9ced4"
  let span = {math.hypot(AX-SX,AY-SY):.4f} mm
  sketch shaft_plan on yz(-0.75 mm) {{ rod = circle(d: 1.5 mm) }}
  shaft = extrude(shaft_plan, span + 1.5 mm)
  sketch end_plan on xy(0.75 mm) {{ end_a = circle(d: 1.5 mm) }}
  horn_foot = extrude(end_plan, 4 mm, down: true)
  sketch far_plan on xy(-0.75 mm) {{ end_b = circle(d: 1.5 mm, center: [span, 0]) }}
  lever_foot = extrude(far_plan, 5.4 mm)
  frame horn_end = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}}''')
w('board.part','''part "Controller board" {
  bought
  designation "XIAO ESP32-C3 on a small carrier with a 1000 uF capacitor"
  material "FR4" (density: 1900 kg/m3)
  color "#1f7a4d"
  // rough: a stand-in for a small soldered carrier board
  sketch plan on xy { outline = rect(50 mm, 36 mm, corner: 2 mm) - repeat(circle(d: 2.4 mm), at: grid(center: [0, 0], count: [2, 2], step: [44 mm, 30 mm])) }
  board = extrude(plan, 1.6 mm)
  sketch xiao_plan on board.top { xiao = rect(21 mm, 17.8 mm, center: [8 mm, 0], corner: 1.5 mm) }
  xiao = extrude(xiao_plan, 4 mm)
  sketch cap_plan on board.top { cap = circle(d: 8 mm, center: [-12 mm, 8 mm]) + rect(16 mm, 7.6 mm, center: [-13 mm, -8 mm]) }
  cap = extrude(cap_plan, 9 mm)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}''')
w('jack.part','''part "Power jack" {
  bought
  designation "5.5 x 2.1 mm panel-mount barrel jack"
  material "Jack" (density: 2000 kg/m3)
  color "#26282c"
  sketch flange_plan on xy { outline = circle(d: 11 mm) - circle(d: 5.5 mm) }
  flange = extrude(flange_plan, 1.5 mm)
  sketch body_plan on xy { outline = circle(d: 7.8 mm) - circle(d: 5.5 mm) }
  body = extrude(body_plan, 13 mm, down: true)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}''')
# ---------------- fingers.  x across, z along the finger, y toward its back
P=(-6*math.cos(30*D),-6*math.sin(30*D))   # (y,z) of the palm's fixed pin, seen from the knuckle
Q=(3.0,-5.196)                            # (y,z) of the tip's pin, seen from the middle joint
LB=-45*D
def bone(L,wd):return f'path([-8.5 mm, 0], arc([8.5 mm, 0], through: [0, -8.5 mm]), line([8.5 mm, {L} mm]), arc([-8.5 mm, {L} mm], through: [0, {L+8.5} mm]))'
def proximal(name,title,L,wd,lev_y,lev_z,top_joint=True):
    deep='width / 2 + 7.1 mm' if name=='pinky' else 'width + 2 mm'
    return f'''part "{title}" {{
  {MAT}
  color "{LT}"
  {PR}
  param length = {L} mm in 30..50 mm "Knuckle to middle joint"
  param width = {wd} mm in 16..19 mm "Width"
  // One smooth hollow bone. Its two cheeks close over the knuckle and the middle joint.
  bone = sculpt([slab(path([-8.5 mm, 0], arc([8.5 mm, 0], through: [0, -8.5 mm]), line([8 mm, length / 2]), line([8.5 mm, length]), arc([-8.5 mm, length], through: [0, length + 8.5 mm]), line([-8 mm, length / 2])), width, on: yz, round: 2.8 mm)], blend: 1 mm, detail: 0.3 mm)
  // Hollow inside, open at the ends for the joints
  sketch hollow_plan on yz(-6.2 mm) {{ room = (circle(r: 8.9 mm) + rect(30 mm, 20 mm, center: [0, -10 mm]) + rect(15 mm, 6 mm, center: [-7.5 mm, 3 mm]) + circle(r: 8.9 mm, center: [0, length]) + rect(30 mm, 20 mm, center: [0, length + 10 mm]) + rect(15 mm, 6 mm, center: [-7.5 mm, length - 3 mm]) + rect(12 mm, length, center: [0, length / 2]) + rect(10 mm, 17.8 mm, center: [9 mm, 0]) + rect(10 mm, 17.8 mm, center: [9 mm, length])) }}
  hollow = extrude_cut
  // A solid core ties the two cheeks together, beside the hidden link
  sketch core_plan on yz(-0.7 mm) {{ core = rect(15 mm, length, center: [0, length / 2]) - circle(r: 9.3 mm) - circle(r: 9.3 mm, center: [0, length]) - rect(16 mm, 18.6 mm, center: [-8 mm, 0]) - rect(16 mm, 18.6 mm, center: [-8 mm, length]) }}
  core = extrude(core_plan, 7.4 mm)
  // A slot down the inside for the hidden link
  sketch link_plan on yz(-0.9 mm) {{ link_way = rect(13.6 mm, length, center: [0, length / 2]) }}
  link_way = cut(link_plan, depth: 3.8 mm)
  // The lever that the push rod works, on the inside of one cheek
  sketch lever_plan on yz(3.6 mm) {{ lever = slot(from: [{lev_y*.55:.3f} mm, {lev_z*.55:.3f} mm], to: [{lev_y:.3f} mm, {lev_z:.3f} mm], width: 4.6 mm) - circle(r: 2.2 mm) }}
  lever = extrude(lever_plan, 3.4 mm)
  sketch rod_plan on yz(0 mm) {{ rod_hole = circle(d: 1.7 mm, center: [{lev_y:.3f} mm, {lev_z:.3f} mm]) }}
  rod_hole = cut(rod_plan, depth: 6.6 mm, from: -6.6 mm)
  // One long axle runs through all four knuckles. A short pin presses in at the middle joint, under a flush cap.
  sketch pin_plan on yz(width / 2) {{ pins = circle(d: 3.05 mm, center: [0, length]) }}
  pin_holes = cut(pin_plan, depth: width / 2 + 7.1 mm)
  sketch axle_plan on yz(width / 2) {{ axle = circle(d: 3.2 mm) }}
  axle_hole = cut(axle_plan, depth: {deep})
  // The link's pin goes in through this hole while the finger is curled right up
  sketch access_plan on yz(-5 mm) {{ access = circle(d: 2.5 mm, center: [{Q[0]*math.cos(80*D)-Q[1]*math.sin(80*D):.3f} mm, length + {Q[0]*math.sin(80*D)+Q[1]*math.cos(80*D):.3f} mm]) }}
  access = cut(access_plan, depth: 6 mm)
  sketch cap_plan on yz(width / 2) {{ caps = circle(d: 5 mm, center: [0, length]){' + circle(d: 5 mm)' if name=='index' else ''} }}
  cap_seats = cut(cap_plan, depth: 0.9 mm)
  frame knuckle = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame joint = place(origin: [0, 0, length], z: [1, 0, 0], x: [0, 1, 0])
  frame pin_a = place(origin: [-7 mm, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame pin_b = place(origin: [-7 mm, 0, length], z: [1, 0, 0], x: [0, 1, 0])
  frame cap_a = place(origin: [width / 2, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame cap_b = place(origin: [width / 2, 0, length], z: [1, 0, 0], x: [0, 1, 0])
  frame print_bed = place(origin: [-width / 2, 0, length / 2], z: [-1, 0, 0], x: [0, 1, 0])
}}'''.replace('hollow = extrude_cut','hollow = cut(hollow_plan, depth: 12.4 mm, from: -12.4 mm)')
def tip_shape(L,wd,z0=0):   # rounded, gently hooked fingertip
    a=wd
    return f'''limb([[0, 0, {z0+13} mm], [0, -0.3 mm, {L*.5:.1f} mm], [0, -1.6 mm, {L-7.5:.1f} mm]], d: [[{a} mm, 17 mm, 14 mm], [{a-.6} mm, 16 mm, 16 mm], [{a-2.6} mm, 12.5 mm, 15 mm]])'''
def distal(L,wd):
    pad=f'slab(rect({wd-5.5} mm, {L-19:.1f} mm, center: [0, {(L-19)/2+13.5:.2f} mm], corner: 5 mm), 14 mm, on: xz, at: [0, -9.6 mm, 0])'
    return pad,f'''part "Fingertip" {{
  {MAT}
  color "{LT}"
  {PR}
  param length = {L} mm in 30..48 mm "Joint to tip"
  // Rounded tip above the joint, with a pocket for the soft pad
  tip = sculpt([
    {tip_shape(L,wd)},
    slab(rect({wd} mm, 15 mm, center: [0, 12 mm], corner: 1 mm), 17 mm, on: xz, round: 2.4 mm),
    cut({pad}, blend: 0.2 mm)
  ], blend: 2.5 mm, detail: 0.3 mm)
  // Its foot is hollowed round, so the first bone turns in it with no gap to see through
  sketch round_plan on yz(-15 mm) {{ round_seat = circle(r: 9 mm) + rect(40 mm, 20 mm, center: [0, -10 mm]) + rect(20 mm, 20 mm, center: [-10 mm, -0.7 mm]) }}
  round_seat = cut(round_plan, depth: 30 mm, from: -30 mm)
  // The drum that fills the joint
  sketch drum_plan on yz(-5.9 mm) {{ drum = circle(r: 8 mm) + rect(11 mm, 13 mm, center: [0, 6.5 mm]) }}
  drum = extrude(drum_plan, 11.8 mm)
  bore_plan_x = 0
  sketch bore_plan on yz(-10 mm) {{ bore = circle(d: 3.2 mm) }}
  bore = cut(bore_plan, depth: 20 mm, from: -20 mm)
  // A slot for the hidden link that makes the tip curl with the first bone
  sketch link_plan on yz(-4.3 mm) {{ link_room = rect(20 mm, 12 mm, center: [-4.4 mm, -6.6 mm]) }}
  link_slot = cut(link_plan, depth: 3 mm, from: -3 mm)
  sketch link_pin_plan on yz(5.9 mm) {{ link_pin = circle(d: 2.05 mm, center: [{Q[0]} mm, {Q[1]} mm]) }}
  link_pin_hole = cut(link_pin_plan, depth: 12 mm)
  frame joint = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame link_pin_at = place(origin: [-5.5 mm, {Q[0]} mm, {Q[1]} mm], z: [1, 0, 0], x: [0, 1, 0])
  frame pad = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame print_bed = place(origin: [0, 0, length], z: [0, 0, 1], x: [1, 0, 0])
}}'''.replace('  bore_plan_x = 0\n','')
def padpart(L,wd,pad):
    return f'''part "Soft tip pad" {{
  material "TPU 95A" (density: 1210 kg/m3, modulus: 26 MPa, yield: 8 MPa)
  color "{DK}"
  made by print(walls: 3, infill: 30)
  // Grippy pad, glued into the fingertip's pocket
  soft_pad = sculpt([group([
    {tip_shape(L,wd)},
    keep({pad.replace(f'rect({wd-5.5} mm, {L-19:.1f} mm',f'rect({wd-5.8} mm, {L-19.3:.1f} mm').replace('14 mm, on','13.8 mm, on')}, blend: 0.6 mm)
  ], blend: 0.6 mm)], blend: 0.2 mm, detail: 0.3 mm)
  sketch groove_plan on yz(-15 mm) {{ grooves = repeat(ngon(3, across: 1 mm), at: row(from: [-8.6 mm, 19 mm], to: [-8.2 mm, {L-11} mm], count: 5)) }}
  frame pad = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame print_bed = place(origin: [0, -2.7 mm, {L/2+4}  mm], z: [0, 1, 0], x: [1, 0, 0])
}}'''.replace([l for l in f'''  sketch groove_plan on yz(-15 mm) {{ grooves = repeat(ngon(3, across: 1 mm), at: row(from: [-8.6 mm, 19 mm], to: [-8.2 mm, {L-11} mm], count: 5)) }}\n'''.split('|')][0],'')
ly,lz=8.5*math.cos(LB),8.5*math.sin(LB)
for n,(x,k,a,b,wd) in F.items():
    w(f'{n}_bone.part',proximal(n,f'{n.capitalize()} finger bone',a,wd,ly,lz))
    pad,t=distal(b,wd);w(f'{n}_tip.part',t.replace('"Fingertip"',f'"{n.capitalize()} fingertip"'));w(f'{n}_pad.part',padpart(b,wd,pad))
    LL=math.hypot(Q[0]-P[0],a+Q[1]-P[1])
    w(f'{n}_link.part',f'''part "{n.capitalize()} curl link" {{
  {MAT}
  color "{DK}"
  made by print(walls: 4, infill: 100)
  // Hidden in the finger: ties the palm's pin to the tip's pin, so the tip bends as far as the knuckle
  param length = {LL:.3f} mm in 25..50 mm "Between the pins"
  sketch plan on yz(-1.2 mm) {{ outline = slot(from: [0, 0], to: [0, length], width: 4.2 mm) - circle(d: 2.15 mm) - circle(d: 2.15 mm, center: [0, length]) }}
  bar = extrude(plan, 2.4 mm)
  frame palm_pin = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame print_bed = place(bar.start, at: [0, length / 2])
}}''')
w('cap.part',f'''part "Pin cap" {{
  {MAT}
  color "{LT}"
  made by print(walls: 3, infill: 100)
  sketch plan on xy {{ disc = circle(d: 4.95 mm) }}
  disc = extrude(plan, 0.85 mm, down: true)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}}''')
# ---------------- thumb
tl_y,tl_z=-9*math.cos(46*D),-9*math.sin(46*D)
TL=60;tw=18
tpad=f'slab(rect({tw-5.5} mm, 25 mm, corner: 5 mm), 14 mm, on: xz, turn: [0, 38 deg, 0], at: [16.6 mm, -10.6 mm, {TL-19.5} mm])'
tshape=f'limb([[0, 0, 0.5 mm], [0, 0.6 mm, 16 mm], [8.5 mm, 0, 31 mm], [25 mm, -2.2 mm, {TL-9} mm]], d: [[{tw} mm, 17 mm, 17 mm], [{tw} mm, 17.4 mm, 17 mm], [{tw} mm, 17.4 mm, 17 mm], [{tw-2.4} mm, 13 mm, 15 mm]])'
w('thumb.part',f'''part "Thumb" {{
  {MAT}
  color "{LT}"
  {PR}
  // One smooth thumb. Its cheeks close over the root's drum.
  thumb = sculpt([
    slab(circle(r: 8.6 mm), {tw} mm, on: yz, round: 4 mm),
    slab(rect(16.6 mm, 16 mm, center: [0, 8 mm], corner: 1 mm), {tw} mm, on: yz, round: 4 mm),
    limb([[0, 0.3 mm, 14 mm], [8.5 mm, 0, 31 mm], [25 mm, -2.2 mm, {TL-9} mm]], d: [[{tw} mm, 17 mm, 15 mm], [{tw} mm, 17.2 mm, 17 mm], [{tw-2.4} mm, 13 mm, 15 mm]]),
    cut({tpad}, blend: 0.2 mm)
  ], blend: 2 mm, detail: 0.3 mm)
  sketch hollow_plan on yz(-6.2 mm) {{ room = circle(r: 9 mm) + rect(40 mm, 20 mm, center: [0, -10 mm]) }}
  hollow = cut(hollow_plan, depth: 12.4 mm, from: -12.4 mm)
  sketch lever_plan on yz(3.6 mm) {{ lever = slot(from: [{tl_y*.55:.3f} mm, {tl_z*.55:.3f} mm], to: [{tl_y:.3f} mm, {tl_z:.3f} mm], width: 4.6 mm) - circle(r: 2.2 mm) }}
  lever = extrude(lever_plan, 3.4 mm)
  sketch rod_plan on yz(0 mm) {{ rod_hole = circle(d: 1.7 mm, center: [{tl_y:.3f} mm, {tl_z:.3f} mm]) }}
  rod_hole = cut(rod_plan, depth: 6.8 mm, from: -6.8 mm)
  sketch pin_plan on yz({tw/2} mm) {{ pin = circle(d: 3.05 mm) }}
  pin_hole = cut(pin_plan, depth: 16.1 mm)
  sketch cap_plan on yz({tw/2} mm) {{ cap = circle(d: 5 mm) }}
  cap_seat = cut(cap_plan, depth: 0.9 mm)
  frame pivot = place(origin: [0, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame pin_a = place(origin: [-7 mm, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame cap_a = place(origin: [{tw/2} mm, 0, 0], z: [1, 0, 0], x: [0, 1, 0])
  frame pad = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame print_bed = place(origin: [-{tw/2} mm, 0, {TL/2} mm], z: [-1, 0, 0], x: [0, 1, 0])
}}''')
w('thumb_pad.part',f'''part "Soft thumb pad" {{
  material "TPU 95A" (density: 1210 kg/m3, modulus: 26 MPa, yield: 8 MPa)
  color "{DK}"
  made by print(walls: 3, infill: 30)
  soft_pad = sculpt([group([
    {tshape},
    keep({tpad.replace(f'rect({tw-5.5} mm, 25 mm',f'rect({tw-5.8} mm, 24.7 mm').replace('14 mm, on','13.8 mm, on')}, blend: 0.6 mm)
  ], blend: 0.6 mm)], blend: 0.2 mm, detail: 0.3 mm)
  frame pad = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame print_bed = place(origin: [0, -3.7 mm, {TL-20} mm], z: [0, 1, 0], x: [1, 0, 0])
}}''')
# root: origin on the swing axis at the pivot's height; x is outward (m). The drum sits 2.6 mm to one side so the rod runs on the axis.
off=-RODX    # thumb centre along its own x; root y = -x_thumb
dy=RODX      # root y of the thumb's centre plane
SWA=math.atan2(AY-SY,AX-SX)      # direction of the swing link
LEV=-42*D              # lever angle in the palm at swing 0 (world), mid swing square to the link
z=lambda h:h-AZ
w('thumb_root.part',f'''part "Thumb root" {{
  {MAT}
  color "{DK}"
  made by print(walls: 6, infill: 100)
  or made by print(process: "SLS"), material "PA12"
  // A hollow post turns in the palm. The push rod runs up its middle, so swinging the thumb doesn't bend it.
  sketch post_plan on xy({z(27.5)} mm) {{ post = circle(d: 9.6 mm) }}
  post = extrude(post_plan, {46.5-27.5} mm)
  sketch upper_post_plan on xy({z(34.6)} mm) {{ post = circle(d: 11 mm) }}
  upper_post = extrude(upper_post_plan, {46.5-34.6} mm)
  // Collar and lever for the swing link, held between two walls of the palm
  sketch lever_plan on xy({z(34.6)} mm) {{ lever = circle(d: 15 mm) + slot(from: [0, 0], to: [{LR*math.cos(LEV):.3f} mm, {LR*math.sin(LEV):.3f} mm], width: 4.8 mm) }}
  lever = extrude(lever_plan, 3.4 mm)
  sketch lever_hole_plan on xy({z(30)} mm) {{ lever_hole = circle(d: 1.7 mm, center: [{LR*math.cos(LEV):.3f} mm, {LR*math.sin(LEV):.3f} mm]) }}
  lever_hole = cut(lever_hole_plan, depth: 10 mm, from: -10 mm)
  // Neck and drum
  sketch neck_plan on xz(-{dy+5.9} mm) {{ neck = polygon([[-5.5 mm, {z(44)} mm], [5.5 mm, {z(44)} mm], [14.6 mm, -4 mm], [9 mm, 6 mm], [2 mm, 3.6 mm], [-6.4 mm, -1 mm], [-6.4 mm, {z(44)} mm]]) + circle(r: 8 mm, center: [9 mm, 0]) }}
  neck = extrude(neck_plan, 11.8 mm)
  sketch foot_plan on xy({z(44)} mm) {{ foot = circle(d: 13 mm) }}
  foot = extrude(foot_plan, 2.2 mm)
  // The rod's way up: a bore on the swing axis, and an open side where the thumb's lever moves
  sketch rod_plan on xy({z(20)} mm) {{ rod_way = slot(from: [-1 mm, 0], to: [1 mm, 0], width: 3 mm) }}
  rod_way = cut(rod_plan, depth: 60 mm, from: -60 mm)
  sketch side_plan on xz(4.6 mm) {{ side_room = circle(r: 12 mm, center: [9 mm, 0]) & rect(14 mm, 19.4 mm, center: [0.2 mm, 3.3 mm]) }}
  side_room = cut(side_plan, depth: 5.8 mm)
  sketch bore_plan on xz(20 mm) {{ bore = circle(d: 3.2 mm, center: [9 mm, 0]) }}
  bore = cut(bore_plan, depth: 40 mm)
  frame swing = place(origin: [0, 0, 0], z: [0, 0, -1], x: [1, 0, 0])
  frame pivot = place(origin: [9 mm, {dy} mm, 0], z: [0, -1, 0], x: [1, 0, 0])
  frame print_bed = place(origin: [9 mm, {dy+5.9} mm, 0], z: [0, 1, 0], x: [1, 0, 0])
}}''')
# ---------------- palm
OUT='polygon([[-36 mm, 0], [38 mm, 0], [56 mm, 16 mm], [56 mm, 38 mm], [51 mm, 43.4 mm], [36 mm, 43.6 mm], [39.2 mm, 62 mm], [39.2 mm, 81.6 mm], [-39.2 mm, 81.6 mm], [-47.6 mm, 66 mm], [-47.6 mm, 28 mm]], corner: [10 mm, 9 mm, 11 mm, 7 mm, 3 mm, 2 mm, 5 mm, 2 mm, 3 mm, 8 mm, 12 mm])'
YF,YB,SPL=-18.6,17.2,6.0
hull=f'''let plan = formula(is: {OUT})
  let hull = formula(g, is: slab(offset(plan(), -g), {YB-YF} mm - 2 * g, on: xz, round: 8 mm - g, at: [0, {(YB+YF)/2:.3f} mm, 0]))'''
servos={}
for n,(x,k,a,b,wd) in F.items():servos[n]=(x+RODX-HR+1.2-(2 if n=='index' else 0),k-DROP)
drums=''.join(f' + circle(r: 8 mm, center: [{KY} mm, {k} mm])' for k in ())
fing=''
for n,(x,k,a,b,wd) in F.items():
    sx,sz=servos[n]
    fing+=f'''  // {n.capitalize()} knuckle: a drum on a neck, with a slot for the curl link and an open side for the push rod
  sketch {n}_drum_plan on yz({x-5.9} mm) {{ drum = circle(r: 8 mm, center: [{KY} mm, {k} mm]) + rect(12 mm, 16 mm, center: [{KY} mm, {k-8} mm]) }}
  {n}_drum = extrude({n}_drum_plan, 11.8 mm)
  sketch {n}_bore_plan on yz({x-10} mm) {{ bore = circle(d: 3.2 mm, center: [{KY} mm, {k} mm]) }}
  {n}_bore = cut({n}_bore_plan, depth: 20 mm, from: -20 mm)
  sketch {n}_link_plan on yz({x-4.3} mm) {{ room = rect(20 mm, 17.4 mm, center: [{KY-12} mm, {k} mm]) + rect(20 mm, 10 mm, center: [{KY-7.5} mm, {k+7} mm]) }}
  {n}_link_slot = cut({n}_link_plan, depth: 3 mm, from: -3 mm)
  sketch {n}_pin_plan on yz({x+5.9} mm) {{ pin = circle(d: 2.05 mm, center: [{KY+P[0]:.3f} mm, {k+P[1]:.3f} mm]) }}
  {n}_link_pin_hole = cut({n}_pin_plan, depth: 11.5 mm)
  sketch {n}_rod_plan on yz({x+.9} mm) {{ room = rect(20 mm, 40 mm, center: [{KY+12} mm, {k-10} mm]) + (circle(r: 12 mm, center: [{KY} mm, {k} mm]) & rect(30 mm, 30 mm, center: [{KY+13} mm, {k} mm])) }}
  {n}_rod_way = cut({n}_rod_plan, depth: 5.3 mm, from: -5.3 mm)
'''
def post(n,x,z0,wx,wz):return f'rect({wx} mm, {wz} mm, center: [{x} mm, {z0} mm])'
mid=22.8/2-6
epts=[]
for n,(sx,sz) in servos.items():epts+=[(sx,sz-mid+13.9),(sx,sz-mid-13.9)]
cur=[(CX-mid+13.9,CZ),(CX-mid-13.9,CZ)]
cov=[(20,77.6),(-20,70.6),(-41,24),(8,40)]
cov=[(-5.2,50),(-25.2,40),(-31,13),(11.4,28.2)]
wr=[(-24,-7),(24,-7),(-24,0),(24,0)]
bodies=''.join(f' + rect(12.7 mm, 23.3 mm, center: [{sx:.3f} mm, {sz-mid:.3f} mm])' for sx,sz in servos.values())[3:]+f' + rect(23.3 mm, 12.7 mm, center: [{CX-mid:.3f} mm, {CZ} mm])'
w('palm.part',f'''part "Palm" {{
  {MAT}
  color "{DK}"
  made by print(walls: 4, infill: 25)
  or made by print(process: "SLS"), material "PA12"
  use servo = part("servo.part")
  // The front half of the hand's hollow body. Origin: middle of the wrist. z runs to the fingers, -y is the palm's face.
  {hull}
  palm_body = sculpt([
    hull(0),
    cut(hull(2.4 mm), blend: 0.2 mm),
    // Posts for the servos' ears, a stiff foot under each cover screw, and the front half of the thumb's bearing
    group([
      slab({' + '.join(f'rect(12.6 mm, 8.4 mm, center: [{x:.3f} mm, {q:.3f} mm])' for x,q in epts)} + {' + '.join(f'rect(8.4 mm, 12.6 mm, center: [{x:.3f} mm, {q} mm])' for x,q in cur)}, 18.5 mm, on: xz, at: [0, -9.25 mm, 0]),
      keep(hull(1 mm))], blend: 0.3 mm),
    group([
      slab({' + '.join(f'circle(d: 7.2 mm, center: [{x} mm, {q} mm])' for x,q in cov)}, 30 mm, on: xz, at: [0, -5 mm, 0]),
      slab(rect(16 mm, 15.5 mm, center: [{AX} mm, 35.25 mm]), 20 mm, on: xz, at: [0, 5 mm, 0]),
      keep(hull(1 mm))], blend: 0.3 mm)
  ], blend: 0.4 mm, detail: 0.45 mm)
  sketch back_plan on xz(-{SPL} mm) {{ all = rect(300 mm, 300 mm) }}
  open_back = cut(back_plan, depth: 40 mm)
  sketch wrist_plan on xy(1 mm) {{ blocks = (rect(10 mm, 17 mm, center: [-24 mm, -6.5 mm]) + rect(10 mm, 17 mm, center: [24 mm, -6.5 mm])) }}
  wrist_blocks = extrude(wrist_plan, 7 mm)
  // The swing servo stands in a rack that its ears slide into; the back cover holds it there
  sketch rack_plan on xy({SZ-5} mm) {{ rack = rect(38 mm, 20 mm, center: [{SX-mid} mm, -8 mm]) - rect(23.4 mm, 30 mm, center: [{SX-mid} mm, {SY+15-6.35} mm]) }}
  rack = extrude(rack_plan, 11 mm)
  sketch rack_slot_plan on xy({SZ-.15} mm) {{ slot = rect(32.9 mm, 30 mm, center: [{SX-mid} mm, {SY+15-6.35} mm]) }}
  rack_slot = cut(rack_slot_plan, depth: 2.8 mm, from: -2.8 mm)
  // A gap in the thumb's bearing for its collar and lever
  sketch collar_plan on xy(34.3 mm) {{ gap = circle(r: 8.2 mm, center: [{AX} mm, {AY} mm]) }}
  collar_gap = cut(collar_plan, depth: 4 mm, from: -4 mm)
  sketch swing_plan on xy(32.6 mm) {{ gap = (circle(r: 11 mm, center: [{AX} mm, {AY} mm]) & rect(60 mm, 40 mm, center: [{AX} mm, {AY-20} mm]) & rect(40 mm, 80 mm, center: [{AX+5.6-20} mm, 0])) + rect(30 mm, 22 mm, center: [{AX-20} mm, {AY-8} mm]) + (circle(r: 10.3 mm, center: [{AX} mm, {AY} mm]) & rect(60 mm, 40 mm, center: [{AX} mm, {AY-20} mm])) }}
  swing_room = cut(swing_plan, depth: 5.7 mm, from: -5.7 mm)
  sketch thumb_plan on xy(60 mm) {{ post = circle(d: 11.3 mm, center: [{AX} mm, {AY} mm]) }}
  thumb_bore = cut(thumb_plan, depth: 25.7 mm)
  sketch thumb_low_plan on xy(35 mm) {{ post = circle(d: 9.9 mm, center: [{AX} mm, {AY} mm]) }}
  thumb_low_bore = cut(thumb_low_plan, depth: 9 mm)
  sketch head_plan on xy(60 mm) {{ head = circle(r: 7.3 mm, center: [{AX} mm, {AY} mm]) }}
  head_room = cut(head_plan, depth: 16.5 mm)
{fing}  // Round seats, so each finger bone turns close to the palm with no gap to see through
  // Servo pockets, down to the front wall
  sketch case_plan on xz(16.2 mm) {{ cases = {bodies} }}
  servo_pockets = cut(case_plan, depth: 60 mm)
  sketch ears_plan on xz(0 mm) {{ ears = {' + '.join(f'rect(12.8 mm, 32.8 mm, center: [{sx:.3f} mm, {sz-mid:.3f} mm])' for sx,sz in servos.values())} + rect(32.8 mm, 12.8 mm, center: [{CX-mid} mm, {CZ} mm]) }}
  ear_pockets = cut(ears_plan, depth: 30 mm)
  sketch insert_plan on xz(0 mm) {{ inserts = repeat(circle(d: 3.2 mm), at: [{', '.join(f'[{x:.3f} mm, {q:.3f} mm]' for x,q in epts+cur)}]) }}
  ear_inserts = cut(insert_plan, depth: 5 mm, from: -5 mm)
  // Cover screws go in from the palm's face, under the soft pad
  sketch pad_plan on xz(18.6 mm) {{ pad = offset(plan(), -8 mm) & rect(200 mm, 200 mm, center: [0, 104 mm]) }}
  pad_seat = cut(pad_plan, depth: 1.2 mm)
  sketch cover_hole_plan on xz(30 mm) {{ holes = repeat(circle(d: 2.4 mm), at: [{', '.join(f'[{x} mm, {q} mm]' for x,q in cov)}]) }}
  cover_holes = cut(cover_hole_plan, depth: 60 mm)
  sketch cover_head_plan on xz(30 mm) {{ heads = repeat(circle(d: 4.6 mm), at: [{', '.join(f'[{x} mm, {q} mm]' for x,q in cov)}]) }}
  cover_heads = cut(cover_head_plan, depth: 24 mm)
  // Four M3 inserts take the stand, or a robot arm. The leads leave between them.
  sketch wrist_hole_plan on xy(-5 mm) {{ holes = repeat(circle(d: 4.4 mm), at: [{', '.join(f'[{x} mm, {q} mm]' for x,q in wr)}]) }}
  wrist_inserts = cut(wrist_hole_plan, depth: 11.5 mm, from: -11.5 mm)
  sketch lead_plan on xy(-5 mm) {{ leads = slot(from: [-10 mm, -4 mm], to: [10 mm, -4 mm], width: 13 mm) }}
  lead_way = cut(lead_plan, depth: 12 mm, from: -12 mm)
{fr('body',(0,0,0),(0,0,1),(1,0,0))}{fr('axle',(-37,KY,92),(1,0,0),(0,1,0))}{fr('print_bed',(0,YF,40),(0,-1,0),(1,0,0))}{''.join(fr(f'{n}_knuckle',(x,KY,k),(1,0,0),(0,1,0))+fr(f'{n}_link_pin',(x-5.5,KY+P[0],k+P[1]),(1,0,0),(0,1,0))+fr(f'{n}_link_at',(x-2.8,KY+P[0],k+P[1]),(1,0,0),(0,1,0))+fr(f'{n}_servo',(servos[n][0],0,servos[n][1]),(0,1,0),(0,0,-1)) for n,(x,k,a,b,wd) in F.items())}{fr('curl_servo',(CX,0,CZ),(0,1,0),(-1,0,0))}{fr('swing_servo',(SX,SY,SZ),(0,0,1),(-1,0,0))}{fr('thumb_swing',(AX,AY,AZ),(0,0,-1),(1,0,0))}{''.join(fr(f'ear_{i}',(x,0,q),(0,1,0),(1,0,0)) for i,(x,q) in enumerate(epts+cur))}{''.join(fr(f'cover_screw_{i}',(x,-6,q),(0,-1,0),(1,0,0)) for i,(x,q) in enumerate(cov))}{''.join(fr(f'wrist_{i}',(x,q,0),(0,0,-1),(1,0,0)) for i,(x,q) in enumerate(wr))}}}''')
w('back_cover.part',f'''part "Back of the hand" {{
  {MAT}
  color "{RED}"
  made by print(walls: 4, infill: 20)
  or made by print(process: "SLS"), material "PA12"
  // One smooth cover with no screws in sight. It also closes the thumb's bearing.
  {hull}
  cover_body = sculpt([
    hull(0),
    cut(hull(2.4 mm), blend: 0.2 mm),
    group([slab({' + '.join(f'circle(d: 7.4 mm, center: [{x} mm, {q} mm])' for x,q in cov)}, 30 mm, on: xz, at: [0, 12 mm, 0]), keep(hull(1 mm))], blend: 0.3 mm),
    group([slab(rect(16 mm, 15.5 mm, center: [{AX} mm, 35.25 mm]), 40 mm, on: xz, at: [0, 12 mm, 0]), slab(rect(8 mm, 11 mm, center: [{SX-mid+13.5} mm, {SZ+.5} mm]) + rect(8 mm, 11 mm, center: [{SX-mid-13.5} mm, {SZ+.5} mm]), 30 mm, on: xz, at: [0, {15+2.6} mm, 0]), keep(hull(1 mm))], blend: 0.3 mm)
  ], blend: 0.4 mm, detail: 0.45 mm)
  sketch front_plan on xz(-{SPL} mm) {{ all = rect(300 mm, 300 mm) }}
  open_front = cut(front_plan, depth: 60 mm, from: -60 mm)
  sketch collar_plan on xy(34.3 mm) {{ gap = circle(r: 8.2 mm, center: [{AX} mm, {AY} mm]) }}
  collar_gap = cut(collar_plan, depth: 4 mm, from: -4 mm)
  sketch swing_plan on xy(32.6 mm) {{ gap = (circle(r: 11 mm, center: [{AX} mm, {AY} mm]) & rect(60 mm, 40 mm, center: [{AX} mm, {AY-20} mm]) & rect(40 mm, 80 mm, center: [{AX+5.6-20} mm, 0])) + rect(30 mm, 22 mm, center: [{AX-20} mm, {AY-8} mm]) + (circle(r: 10.3 mm, center: [{AX} mm, {AY} mm]) & rect(60 mm, 40 mm, center: [{AX} mm, {AY-20} mm])) }}
  swing_room = cut(swing_plan, depth: 5.7 mm, from: -5.7 mm)
  sketch thumb_plan on xy(60 mm) {{ post = circle(d: 11.3 mm, center: [{AX} mm, {AY} mm]) }}
  thumb_bore = cut(thumb_plan, depth: 25.7 mm)
  sketch thumb_low_plan on xy(35 mm) {{ post = circle(d: 9.9 mm, center: [{AX} mm, {AY} mm]) }}
  thumb_low_bore = cut(thumb_low_plan, depth: 9 mm)
  sketch head_plan on xy(60 mm) {{ head = circle(r: 7.3 mm, center: [{AX} mm, {AY} mm]) }}
  head_room = cut(head_plan, depth: 16.5 mm)
  // Room for the knuckles, close round each finger
{''.join(f"""  sketch {n}_neck_plan on yz({x-6.2} mm) {{ neck = rect(12.6 mm, 30 mm, center: [{KY} mm, {k-5} mm]) + circle(r: 9 mm, center: [{KY} mm, {k} mm]) }}
  {n}_neck = cut({n}_neck_plan, depth: 12.4 mm, from: -12.4 mm)
  sketch {n}_rod_plan on yz({x+.4} mm) {{ way = rect(14 mm, 30 mm, center: [7.4 mm, {k-10} mm]) }}
  {n}_rod_way = cut({n}_rod_plan, depth: 5.8 mm, from: -5.8 mm)
""" for n,(x,k,a,b,wd) in F.items())}  sketch insert_plan on xz(-{SPL} mm) {{ inserts = repeat(circle(d: 3.2 mm), at: [{', '.join(f'[{x} mm, {q} mm]' for x,q in cov)}]) }}
  inserts = cut(insert_plan, depth: 5 mm)
{fr('body',(0,0,0),(0,0,1),(1,0,0))}{fr('print_bed',(0,SPL,40),(0,-1,0),(1,0,0))}{''.join(fr(f'insert_{i}',(x,SPL,q),(0,-1,0),(1,0,0)) for i,(x,q) in enumerate(cov))}}}''')
w('palm_pad.part',f'''part "Soft palm pad" {{
  material "TPU 95A" (density: 1210 kg/m3, modulus: 26 MPa, yield: 8 MPa)
  color "#565c64"
  made by print(walls: 3, infill: 30)
  // Grips what the hand holds, and hides the cover's screws. It presses in, so it peels out for repairs.
  let plan = formula(is: {OUT})
  sketch pad_plan on xz(17.4 mm) {{ pad = offset(plan(), -8.4 mm) & rect(200 mm, 200 mm, center: [0, 104.4 mm]) }}
  pad = extrude(pad_plan, 2.4 mm)
  soft = fillet(edges(pad.end, pad.sides), 1 mm)
  sketch groove_plan on xz(19.8 mm) {{ grooves = repeat(rect(200 mm, 1.4 mm), at: row(from: [0, 16 mm], to: [0, 70 mm], count: 7)) & offset(plan(), -11 mm) }}
  grooves = cut(groove_plan, depth: 0.7 mm)
{fr('body',(0,0,0),(0,0,1),(1,0,0))}{fr('print_bed',(0,-17.4,40),(0,1,0),(1,0,0))}}}''')
# ---------------- stand
H=62
w('stand.part',f'''part "Stand" {{
  {MAT}
  color "{DK}"
  made by print(walls: 4, infill: 20)
  or made by print(process: "SLS"), material "PA12"
  // The wrist flares into a heavy round foot that holds the board. Origin: at the wrist.
  sketch top_plan on xy(-0.6 mm) {{ outline = rect(76 mm, 27 mm, center: [0.5 mm, -1.5 mm], corner: 9 mm) }}
  sketch mid_plan on xy(-20 mm) {{ outline = rect(68 mm, 42 mm, center: [0.5 mm, 0], corner: 13 mm) }}
  sketch low_plan on xy(-{H-20} mm) {{ outline = rect(104 mm, 104 mm, corner: 50 mm) }}
  sketch foot_plan on xy(-{H} mm) {{ outline = rect(124 mm, 124 mm, corner: 61 mm) }}
  body = loft([foot_plan_x])
  frame wrist = place(origin: [0, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
}}'''.replace('  body = loft([foot_plan_x])\n',f'''  neck = loft([top_plan, mid_plan, low_plan])
  foot = loft([low_plan, foot_plan])
  // Hollow for the board and the leads
  sketch in_top on xy(-6 mm) {{ outline = rect(62 mm, 21 mm, center: [0 mm, -2.5 mm], corner: 5 mm) }}
  sketch in_mid on xy(-24 mm) {{ outline = rect(58 mm, 30 mm, center: [0.5 mm, 0], corner: 7 mm) }}
  sketch in_low on xy(-{H-17} mm) {{ outline = rect(94 mm, 94 mm, corner: 45 mm) }}
  sketch in_foot on xy(-{H+1} mm) {{ outline = rect(113 mm, 113 mm, corner: 55 mm) }}
  neck_room = cut(loft: [in_top, in_mid, in_low])
  foot_room = cut(loft: [in_low, in_foot])
  sketch bolt_plan on xy(0 mm) {{ bolts = repeat(circle(d: 3.4 mm), at: [{', '.join(f'[{x} mm, {q} mm]' for x,q in wr)}]) + slot(from: [-10 mm, -4 mm], to: [10 mm, -4 mm], width: 13 mm) }}
  bolt_holes = cut(bolt_plan, depth: 7 mm)
  // Posts take the bottom plate's screws, and the jack goes in at the back
  sketch lug_plan on xy(-{H-3} mm) {{ lugs = repeat(rect(9 mm, 9 mm, corner: 2 mm), at: ring(center: [0, 0], d: 92 mm, count: 4, start: 45 deg)) }}
  lugs = extrude(lug_plan, 16 mm)
  sketch lug_hole_plan on xy(-{H-3} mm) {{ holes = repeat(circle(d: 4.4 mm), at: ring(center: [0, 0], d: 92 mm, count: 4, start: 45 deg)) }}
  lug_inserts = cut(lug_hole_plan, depth: 6 mm, from: -6 mm)
  sketch jack_plan on xz(-40 mm) {{ jack = circle(d: 8 mm, center: [0, -{H-10} mm]) }}
  jack_hole = cut(jack_plan, depth: 40 mm)
  sketch jack_face_plan on xz(-57 mm) {{ face = circle(d: 13 mm, center: [0, -{H-10} mm]) }}
  jack_face = cut(jack_face_plan, depth: 10 mm)
{fr('print_bed',(0,0,-H),(0,0,-1),(1,0,0))}{fr('jack_seat',(0,57,-H+10),(0,1,0),(1,0,0))}{fr('floor',(0,0,-H),(0,0,1),(1,0,0))}{''.join(fr(f'bolt_{i}',(x,q,-6),(0,0,-1),(1,0,0)) for i,(x,q) in enumerate(wr))}{''.join(fr(f'lug_{i}',(46*math.cos((45+90*i)*D),46*math.sin((45+90*i)*D),-H+3),(0,0,-1),(1,0,0)) for i in range(4))}'''))
w('bottom_plate.part',f'''part "Bottom plate" {{
  {MAT}
  color "{RED}"
  made by print(walls: 4, infill: 40)
  // Closes the foot. Origin: its middle, at the stand's lower rim.
  sketch plan on xy {{ outline = circle(d: 108 mm) }}
  plate = extrude(plan, 3 mm)
  sketch ring_plan on xy {{ ring = circle(d: 124 mm) }}
  rim = extrude(ring_plan, 2.4 mm, down: true)
  soft = chamfer(edges(rim.end, rim.sides), 1 mm)
  screws = hole(rim.end, at: ring(center: [0, 0], d: 92 mm, count: 4, start: 45 deg), d: 3.4 mm, counterbore_d: 6.4 mm, counterbore_depth: 2.4 mm)
  sketch post_plan on plate.end {{ posts = repeat(circle(d: 6 mm), at: grid(center: [0, 8 mm], count: [2, 2], step: [44 mm, 30 mm])) }}
  posts = extrude(post_plan, 5 mm)
  board_inserts = hole(posts.end, at: grid(center: [0, 8 mm], count: [2, 2], step: [44 mm, 30 mm]), d: 3.2 mm, depth: 5 mm)
{fr('floor',(0,0,0),(0,0,1),(1,0,0))}{fr('board_seat',(0,8,8),(0,0,1),(1,0,0))}{fr('print_bed',(0,0,-2.4),(0,0,-1),(1,0,0))}{''.join(fr(f'screw_{i}',(46*math.cos((45+90*i)*D),46*math.sin((45+90*i)*D),0),(0,0,-1),(1,0,0)) for i in range(4))}{''.join(fr(f'board_{i}',(sx*22,8+sy*15,9.6),(0,0,1),(1,0,0)) for i,(sx,sy) in enumerate(((1,1),(-1,1),(1,-1),(-1,-1))))}}}''')
# ---------------- assembly
SW=lambda *a:', same_way: true'
a='''assembly "Remote-controlled hand" {
  // The stand's wrist is the origin. Six servos: one for each finger, and two for the thumb.
  use palm = part("palm.part")
  use back_cover = part("back_cover.part")
  use palm_pad = part("palm_pad.part")
  joint cover_on = fixed(palm.body, back_cover.body, same_way: true)
  joint palm_pad_on = fixed(palm.body, palm_pad.body, same_way: true)
  use stand = part("stand.part")
  joint stand_on = fixed(palm.body, stand.wrist, same_way: true)
  use bottom_plate = part("bottom_plate.part")
  joint bottom_on = fixed(stand.floor, bottom_plate.floor, same_way: true)
  use board = part("board.part")
  joint board_on = fixed(bottom_plate.board_seat, board.seat, same_way: true)
  use jack = part("jack.part")
  joint jack_in = fixed(stand.jack_seat, jack.seat, same_way: true)
'''
def many(nm,kind,opts,frames):
    return f'  use {nm} = part("{kind}.part", copies: {len(frames)}{opts})\n'+''.join(f'  joint {nm}_{i} = fixed({q}, {nm}[{i}].{ {"screw":"under","insert":"mouth","pin":"base","cap":"seat"}[kind]}, same_way: true)\n' for i,q in enumerate(frames))
SWMAX=90
POSE=dict(index=22,middle=16,ring=20,pinky=26)
for n,(x,k,_,_,_) in F.items():
    c=POSE[n]
    # horn arm: pin at angle -42..42 from +x ; servo x axis is world -z, z is +y
    a+=f'''  // {n.capitalize()} finger
  param {n}_curl = {c} deg in 0..88 deg "{n.capitalize()} finger curl"
  use {n}_servo = part("servo.part")
  joint {n}_servo_in = fixed(palm.{n}_servo, {n}_servo.seat, same_way: true)
  use {n}_bone = part("{n}_bone.part")
  joint {n} = revolute(palm.{n}_knuckle, {n}_bone.knuckle, same_way: true, limit: 0..88 deg, at: {n}_curl)
  use {n}_tip = part("{n}_tip.part")
  joint {n}_tip_curl = revolute({n}_bone.joint, {n}_tip.joint, same_way: true, follows: {n}, ratio: 1, at: {n}_curl)
  use {n}_pad = part("{n}_pad.part")
  joint {n}_pad_on = fixed({n}_tip.pad, {n}_pad.pad, same_way: true)
  use {n}_horn = part("horn.part")
  joint {n}_horn_on = revolute({n}_servo.shaft_seat, {n}_horn.servo_side, same_way: true, follows: {n}, ratio: -0.955, at: -48 deg - 0.955 * {n}_curl)
'''
    a+=f'''  use {n}_rod = part("rod.part", length: 30 mm)
  joint {n}_rod_on = revolute({n}_horn.pin, {n}_rod.foot_at, same_way: true, follows: {n}, ratio: 0.955, at: -42 deg + 0.955 * {n}_curl)
'''
    def phi(t,L=F[n][2]):
        c1,s1=math.cos(t*D),math.sin(t*D);c2,s2=math.cos(2*t*D),math.sin(2*t*D)
        y=-L*s1+Q[0]*c2-Q[1]*s2-P[0];z=L*c1+Q[0]*s2+Q[1]*c2-P[1]
        return math.atan2(-y,z)/D
    m,b0=np.polyfit(range(0,89,4),[phi(t) for t in range(0,89,4)],1)
    print(n,'link',round(m,3),round(b0,2),'worst',round(max(abs(phi(t)-m*t-b0) for t in range(0,89)),2),'deg')
    a+=f'''  use {n}_link = part("{n}_link.part")
  joint {n}_link_on = revolute(palm.{n}_link_at, {n}_link.palm_pin, same_way: true, follows: {n}, ratio: {m:.4f}, at: {phi(c)-m*c:.3f} deg + {m:.4f} * {n}_curl)
'''
    a+=many(f'{n}_pins','pin','',[f'{n}_bone.pin_b'])+many(f'{n}_link_pins','pin',', d: 2 mm, length: 8 mm',[f'palm.{n}_link_pin',f'{n}_tip.link_pin_at'])+many(f'{n}_caps','cap','',[f'{n}_bone.cap_b']+([f'{n}_bone.cap_a'] if n=='index' else []))+many(f'{n}_screws','screw',', length: 6 mm',[f'{n}_servo.screw_a',f'{n}_servo.screw_b'])
a+=many('axle','pin',', length: 75 mm',['palm.axle'])
a+=f'''  // Thumb
  param thumb_swing = 15 deg in 0..82 deg "Thumb swing"
  param thumb_curl = -40 deg in -66..-30 deg "Thumb curl"
  use thumb_root = part("thumb_root.part")
  joint swing = revolute(palm.thumb_swing, thumb_root.swing, same_way: true, limit: 0..82 deg, at: thumb_swing)
  use thumb = part("thumb.part")
  joint thumb_joint = revolute(thumb_root.pivot, thumb.pivot, same_way: true, limit: -66..-30 deg, at: thumb_curl)
  use thumb_pad = part("thumb_pad.part")
  joint thumb_pad_on = fixed(thumb.pad, thumb_pad.pad, same_way: true)
  use swing_servo = part("servo.part")
  joint swing_servo_in = fixed(palm.swing_servo, swing_servo.seat, same_way: true)
  use curl_servo = part("servo.part")
  joint curl_servo_in = fixed(palm.curl_servo, curl_servo.seat, same_way: true)
  use swing_horn = part("horn.part")
  joint swing_horn_on = revolute(swing_servo.shaft_seat, swing_horn.servo_side, same_way: true, follows: swing, ratio: -1, at: 138 deg - thumb_swing)
  use swing_link = part("swing_link.part")
  joint swing_link_on = revolute(swing_horn.pin_7, swing_link.horn_end, same_way: true, follows: swing, ratio: 1, at: {42+SWA/D:.4f} deg + thumb_swing)
  use curl_horn = part("horn.part")
  joint curl_horn_on = revolute(curl_servo.shaft_seat, curl_horn.servo_side, same_way: true, follows: thumb_joint, ratio: 1, at: 226 deg + thumb_curl)
  use thumb_rod = part("thumb_rod.part")
  joint thumb_rod_on = revolute(curl_horn.pin_in, thumb_rod.foot_back, same_way: true, follows: thumb_joint, ratio: -1, at: 134 deg - thumb_curl)
'''+many('thumb_pins','pin','',['thumb.pin_a'])+many('thumb_caps','cap','',['thumb.cap_a'])+many('curl_screws','screw',', length: 6 mm',['curl_servo.screw_a','curl_servo.screw_b'])+many('ear_inserts','insert','',[f'palm.ear_{i}' for i in range(10)])+many('cover_inserts','insert','',[f'back_cover.insert_{i}' for i in range(4)])+many('cover_screws','screw',', length: 16 mm',[f'palm.cover_screw_{i}' for i in range(4)])+many('wrist_inserts','insert',', d: 3 mm, length: 5 mm',[f'palm.wrist_{i}' for i in range(4)])+many('wrist_screws','screw',', d: 3 mm, length: 10 mm',[f'stand.bolt_{i}' for i in range(4)])+many('lug_inserts','insert',', d: 3 mm, length: 5 mm',[f'stand.lug_{i}' for i in range(4)])+many('plate_screws','screw',', d: 3 mm, length: 8 mm',[f'bottom_plate.screw_{i}' for i in range(4)])+many('board_screws','screw',', length: 5 mm',[f'bottom_plate.board_{i}' for i in range(4)])
a+='''  pose open_hand = [index: 0 deg, middle: 0 deg, ring: 0 deg, pinky: 0 deg, swing: 20 deg, thumb_joint: -34 deg]
  pose fist = [index: 85 deg, middle: 85 deg, ring: 85 deg, pinky: 85 deg, swing: 60 deg, thumb_joint: -62 deg]
  pose point = [index: 0 deg, middle: 85 deg, ring: 85 deg, pinky: 85 deg, swing: 60 deg, thumb_joint: -62 deg]
}'''
w('main.asm',a)
