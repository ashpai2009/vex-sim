#!/usr/bin/env python3
"""Check actual CAD rest transforms and rail engagement across the full stroke."""
import json,math
from pathlib import Path
root=Path(__file__).resolve().parents[1]
audit=json.loads((root/'robots/1516X/articulation.json').read_text())
profile=json.loads((root/'robots/1516X/robot.json').read_text())
ids=[i for b in audit['bodies'] for i in b['components']]
assert len(ids)==len(set(ids))==776
bodies={b['name']:b for b in audit['bodies']}
assert {134,144}.issubset(bodies['lift_stage1']['components'])
assert {447}.issubset(bodies['gripper_lower_left']['components'])
assert {375}.issubset(bodies['gripper_lower_right']['components'])
assert {160,438}.issubset(bodies['lift']['components'])
assert {19,30,140,118,1}.issubset(bodies['wrist_mount']['components'])
assert not {160,438}.intersection(bodies['wrist_mount']['components'])
# Input pinion and rotating 60T gear retain their original center spacing.
# Both move on the extension; the motor/pinion do not rotate with the wrist.
source=json.loads((root/'assets/local/robot/render-v2/assembly.json').read_text())
parts={c['id']:c for c in source['components']}
centres={i:[(x+y)/2 for x,y in zip(*parts[i]['bounds_m'])] for i in (140,267)}
assert abs(centres[140][1]-centres[267][1])<.0001
assert abs(abs(centres[140][2]-centres[267][2])-.0381)<.0001
assert {209,306}.issubset(bodies['chassis']['components'])
assert {267,295,313,125,22,98,361}.issubset(bodies['claw']['components'])
offset=audit['cad_to_chassis_m'];lift=profile['mechanisms']['lift'];claw=profile['mechanisms']['claw']
extension=claw.get('reach_extension_m',0.)
assert 0<=extension<=.15
def rot(p,angle):
 c,s=math.cos(math.radians(angle)),math.sin(math.radians(angle))
 return [p[0],c*p[1]-s*p[2],s*p[1]+c*p[2]]
for name,b in bodies.items():
 for point in [[-.1,.11,.15],[.08,.05,.3],[0,0,0]]:
  local=[a+t for a,t in zip(rot(point,b['rotation_deg'][0]),b['translation_m'])]
  if name=='chassis':actual=local
  elif name.startswith('wheel'):continue # wheel fit is covered by assembly mapping tests
  elif name in ('lift','wrist_mount'):actual=[a+t for a,t in zip(local,lift['position_m'])]
  elif name=='lift_stage1':actual=[local[0]+lift['position_m'][0],local[1]+lift['position_m'][1],local[2]+lift['position_m'][2]-lift['size_m'][2]/2]
  else:
   if name=='claw':relative=local
   else:
    roller=next(r for r in profile['rollers']if r['name']==name)
    relative=[a+t for a,t in zip(local,roller['position_m'])]
   if name=='claw' or name.startswith('gripper'):
    relative=rot(relative,claw['start_angle_deg'])
    actual=[a+c+l for a,c,l in zip(relative,claw['position_m'],lift['position_m'])]
    actual[1]+=extension
   else:actual=relative
  if name=='wrist_mount':actual[1]+=extension
  expected=[a+t for a,t in zip(point,offset)]
  if name in ('claw','wrist_mount') or name.startswith('gripper'):expected[1]+=extension
  assert max(abs(a-b)for a,b in zip(actual,expected))<1e-8,(name,actual,expected)
reference=audit['grip_reference_cad_m']
actual=rot(claw['grip_position_m'],claw['start_angle_deg'])
actual=[a+c+l for a,c,l in zip(actual,claw['position_m'],lift['position_m'])]
actual[1]+=extension
expected=[a+t for a,t in zip(reference,offset)];expected[1]+=extension
assert max(abs(a-b) for a,b in zip(actual,expected))<1e-8, 'grip anchor must follow the source Pin placement'
travel=lift['travel_m'];engagement=audit['minimum_rail_engagement_m']
for fraction in [i/100 for i in range(101)]:
 middle=travel*fraction/2;final=travel*fraction
 assert .409014043-(.062386864+middle)>=engagement
 assert .430686829+middle-(.074024313+final)>=engagement
print('PASS: 776 unique components, source CAD rest pose plus configured wrist extension, 101 engaged lift poses, correct claw parent transforms')
