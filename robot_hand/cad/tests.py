import json,sys,math,glob,os
N=sys.argv[1]
for f in glob.glob(N+'/*.stress.txt')+glob.glob(N+'/*.test.txt'):os.remove(f)
ly=8.5*math.cos(math.radians(45))
def t(n,**k):json.dump(dict(format="5.0",loadDuration="1 h",down=[0,0,0],inputs=[],**k),open(f'{N}/{n}.test.txt','w'),indent=1)
mm=lambda *v:[f'{x:.3g} mm' for x in v]
t('finger_shove',title="Finger shoved sideways",body="index_bone",target=2,clamps=[{"name":"Knuckle pin","faces":[mm(7.6,0,0),mm(-6.7,0,0)]}],
  forces=[{"name":"Sideways shove","faces":[mm(7.6,0,41),mm(-6.7,0,41)],"force":["20 N","0 N","0 N"]}])
t('push_rod',title="Push rod at full pull",body="index_bone",target=2,clamps=[{"name":"Knuckle pin","faces":[mm(7.6,0,0),mm(-6.7,0,0)]}],
  forces=[{"name":"Push rod","faces":[mm(5.3,ly,-ly)],"force":["0 N","0 N","-20 N"]}])
t('thumb_shove',title="Thumb shoved",body="thumb_root",target=2,clamps=[{"name":"Palm bearing","faces":[mm(5.4,.9,-13),mm(4.8,0,-23)]}],
  forces=[{"name":"Thumb pin","faces":[mm(9,2,0)],"through":mm(20,0,45),"force":["0 N","10 N","0 N"]}])
