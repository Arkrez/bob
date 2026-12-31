import json,sys,os
OUT=sys.argv[1]; bz=sys.argv[2] if len(sys.argv)>2 else "70"; by=sys.argv[3] if len(sys.argv)>3 else "-56"; bx=sys.argv[4] if len(sys.argv)>4 else "4"
T="0.12 N·m"; CU=sys.argv[6] if len(sys.argv)>6 else "-40"; OD=(sys.argv[7] if len(sys.argv)>7 else "25")+" mm"; MS=(sys.argv[8] if len(sys.argv)>8 else "60")+" g"; SW=sys.argv[5] if len(sys.argv)>5 else "75"
F=['index','middle','ring','pinky']
def fingers(ex,sp="240 deg/s"): return [{"motor":f,"to":ex[i],"speed":sp,"most":T} for i,f in enumerate(F)]
def thumb(s,c,sp="200 deg/s"): return [{"motor":"swing","to":s,"speed":sp,"most":T},{"motor":"thumb_joint","to":c,"speed":sp,"most":T}]
# gestures: open, count 1-4, fist, thumbs out
g="step"
def pick(*v):  # value by gesture number
    e=v[-1]
    for i in range(len(v)-2,-1,-1): e=f"if(is(step, {i}), {v[i]}, {e})"
    return e
scenes=[
 {"title":"Follow the operator","duration":"12 s","expect":["design stays upright"],
  "electronics":{"loop":{"step":"mod(floor(time / 1.5 s), 7)"},
   "outputs":fingers([pick("4 deg","4 deg","4 deg","4 deg","4 deg","84 deg","4 deg"),pick("4 deg","82 deg","4 deg","4 deg","4 deg","84 deg","84 deg"),pick("4 deg","82 deg","82 deg","4 deg","4 deg","84 deg","84 deg"),pick("4 deg","82 deg","82 deg","82 deg","4 deg","84 deg","4 deg")])
    +thumb(pick("10 deg","80 deg","80 deg","80 deg","80 deg","85 deg","5 deg"),pick("-40 deg","-45 deg","-45 deg","-45 deg","-45 deg","-56 deg","-50 deg"))},
  "camera":{"from":["28 deg","10 deg"],"at":[0,0,"125 mm"],"span":"400 mm"},"steps":[]},
 {"title":"Pinch a block","duration":"7 s","expect":["block on design","rise of block over -30 mm","design stays upright"],
  "design":{"hollow":["thumb","thumb_pad"]+[f"{f}_{k}" for f in F for k in("bone","tip","pad")]},
  "props":{"block":{"shapes":[{**({"ball":OD} if len(sys.argv)>9 else {"cylinder":[OD,"70 mm"],"turn":[0,"90 deg",0]}),"color":"#e0a526"}],"material":"beech","mass":MS,"at":["150 mm","-120 mm","20 mm"]}},
  "electronics":{"loop":{"shut":"time > 2.2 s"},
   "outputs":fingers(["if(shut, 78 deg, 8 deg)"]*2+["if(shut, 78 deg, 8 deg)"]*2,"120 deg/s")+thumb("if(time > 0.1 s, "+SW+" deg, 70 deg)","if(shut, "+CU+" deg, -66 deg)","90 deg/s")},
  "grips":{"block":{"kind":"pinch","at":[0,0,0],"from":[0,-1,0],"thumb":[0,0,-1]}},
  "camera":{"from":["40 deg","12 deg"],"at":["20 mm","-30 mm","130 mm"],"span":"380 mm"},
  "steps":[{"t":"0.4 s","for":"1.4 s","carry":"block","to":["palm",bx+" mm",by+" mm",bz+" mm"],"hold":"1.8 s","button":"Hand it a peg"}]}]
json.dump({"title":"Try it","about":"Make gestures, then hold a peg","show":"world","format":"4.163","physics":8,"result":"simulated","place":"desk","scenes":scenes},open(OUT+'/try_it.tab.txt','w'),indent=1,ensure_ascii=False)
