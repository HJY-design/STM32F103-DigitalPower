"""生成 MaxPower 的理想 CCM 纹波表。实际 C 调度器另由 native 测试复核。

包括延长输入高侧、自举刷新、最小脉冲及两种调制的相对相位。
坐标是 VIN=1 时的电感伏秒（时钟 tick）；与输出送能期间的平均电流比较。
不含驱动延迟、MOS损耗、磁饱和、采样延迟及瞬态。
"""
from pathlib import Path
from math import gcd, lcm, ceil
import json

ROOT = Path(__file__).resolve().parents[1]
N, DT, MIN, OFF = 360, 22, 45, 58
REGULAR, MAX_A = N-OFF-DT, N-(OFF+DT+7)//8
MIN_B, MAX_B = (MIN+7)//8, 216

def pulses(a, b):
    pa = (OFF+DT)//gcd(N-a, OFF+DT) if a > REGULAR else (MIN//gcd(a, MIN) if 0<a<MIN else 1)
    pb = MIN//gcd(b, MIN) if 0<b<MIN else 1
    aa=[]; credit=0
    for _ in range(pa):
        if a > REGULAR:
            credit += N-a
            if credit >= OFF+DT:
                credit -= OFF+DT; aa.append(N-OFF)
            else: aa.append(N)
        elif a < MIN:
            credit += a
            if credit >= MIN: credit -= MIN; aa.append(MIN+DT)
            else: aa.append(0)
        else: aa.append(a+DT)
    bb=[]; credit=0
    for _ in range(pb):
        if b < MIN:
            credit += b
            if credit >= MIN: credit -= MIN; bb.append(MIN+DT)
            else: bb.append(0)
        else: bb.append(b+DT)
    return aa,bb

def curve(a, b):
    if a == 0: return [0,0]
    aa,bb = pulses(a,b); count=lcm(len(aa),len(bb))
    ratio=a/(N-b)
    high=low=0.0
    for phase in range(gcd(len(aa),len(bb))):
        current=delivered=0.0; max_i=min_i=0.0
        previous=aa[(phase-1)%len(aa)]
        for k in range(count):
            c2=aa[(k+phase)%len(aa)]; c1=bb[k%len(bb)]
            start=0 if previous == N else DT
            edges=sorted(set([0,DT,start,c1,c2,N]))
            for left,right in zip(edges,edges[1:]):
                t=(left+right)*0.5; ah=bool(c2) and start<=t<c2
                bl=bool(c1) and DT<=t<c1
                step=(int(ah)-ratio*int(not bl))*(right-left)
                if not bl: delivered += (current+step/2)*(right-left)
                current+=step
                max_i=max(max_i,current); min_i=min(min_i,current)
            previous=c2
        assert abs(current)<1e-7, (a,b,current)
        output_mean=delivered/(count*(N-b))
        high=max(high,max_i-output_mean); low=max(low,output_mean-min_i)
    return [ceil(high*256+1e-6),ceil(low*256+1e-6)]

def generate():
    buck=[curve(a,MIN_B) for a in range(MAX_A+1)]
    boost=[curve(MAX_A,b) for b in range(MIN_B,MAX_B+1)]
    lines=["/* 自动生成：tools/generate_ripple_table.py；单位 VIN=1 的 tick，Q8。 */",
           "#ifndef RIPPLE_TABLE_H", "#define RIPPLE_TABLE_H", "#include <stdint.h>",
           "static const uint16_t ripple_buck_q8[][2] = {"]
    lines += ["    {%dU, %dU},"%tuple(row) for row in buck]
    lines += ["};", "static const uint16_t ripple_boost_q8[][2] = {"]
    lines += ["    {%dU, %dU},"%tuple(row) for row in boost]
    lines += ["};", "#endif", ""]
    assert max(v for row in buck+boost for v in row)<65536
    (ROOT/"App/Inc/ripple_table.h").write_text("\n".join(lines),encoding="utf-8")
    (ROOT/"docs/ripple_table.json").write_text(json.dumps({"pwm_ticks":N,"dead_ticks":DT,
        "min_pulse":MIN,"refresh_off":OFF,"buck":buck,"boost":boost},indent=2),encoding="utf-8")
    print("Ripple table:",len(buck)+len(boost),"rows; exact ideal periodic volt-second balance")

if __name__ == "__main__": generate()
