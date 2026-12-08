"""Exhaustive expected signed correction vectors for the isolated activation RTL."""
from pathlib import Path
import math
import sys

out=Path(sys.argv[1])
out.mkdir(parents=True,exist_ok=True)
def write(name,bits,values):
    (out/f'{name}_s{bits}.hex').write_text(''.join(
        f'{x&((1<<bits)-1):0{bits//4}x}\n' for x in values))
y=range(-512,512)
legacy=[int(math.floor(2457.6*math.tanh(x/64)+.5)) for x in y]
write('legacy16',16,legacy)
for k,shifts,low,high in [(4,(0,1,2),-128,127),(5,(0,1),-77,77)]:
    for s in shifts:
        code=[min(high,max(low,x<<s)) for x in y]
        write(f'clip{1<<k}_x{1<<s}',16,[v<<k for v in code])
for k in (4,5):
    code=[min(127,max(-128,int(math.floor(2457.6*math.tanh(x/64)/(1<<k)+.5)))) for x in y]
    write(f'qtanh{1<<k}',8,code)
    write(f'qtanh{1<<k}',16,[v<<k for v in code])
