"""擷取韌體中的純運算區塊，使用電腦上的 g++ 測試，不需 ESP32。"""
from pathlib import Path
import tempfile
import subprocess

src = (Path(__file__).resolve().parents[1] / 'src/main.cpp').read_text(encoding='utf-8')
def section(start, stop):
    i = src.index(start)
    return src[i:src.index(stop, i)]

code = """#include <stdint.h>
#include <algorithm>
#include <cmath>
#include <cassert>
using namespace std;
"""
code += section('const float HYSTERESIS', 'const bool DEBUG_ENCODER')
code += section('struct Config', 'Store db;')
code += section('int zoneOf(', 'struct Reading')
code += """
int main() {
    assert(getStableZone(95,22)==0);
    assert(getStableZone(100,22)==0);
    assert(getStableZone(102,22)==1);
    assert(getStableZone(98,22)==1);
    assert(getStableZone(96,22)==0);
    assert(getStableZone(0,22)==-1);
    TimerState w;
    w.toggle(100);
    w.add(130,2); w.add(80,0); w.add(0,-1);
    w.toggle(2600); w.add(100,1);
    assert(w.rec.n==2 && w.rec.sum==210 && w.rec.hit==1 && w.rec.peak==130);
    assert(w.shown(9000)==2);
    w.toggle(9000);
    assert(w.shown(9500)==3);
    w.rec.cfg.down=1; w.rec.cfg.minutes=1;
    assert(w.shown(66499)==1 && w.due(66500));
    Store db;
    for(int i=0;i<6;i++) db.push(w.rec);
    assert(db.count==5);
    for(int i=0;i<5;i++) assert(db.rows[i].id==6u-i);
    Pulse p;
    for(int i=0;i<1600;i++) p.feed(120000+200*sin(6.283185307*i/80));
    assert(p.n==5 && p.median()==80);
    p.feed(400);
    assert(!p.finger && p.n==0);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'check'
    subprocess.run(['g++','-std=c++11','-x','c++','-','-o',str(exe)],input=code.encode(),check=True)
    subprocess.run([str(exe)],check=True)
print('PASS')
