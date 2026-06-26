import os
def w(p, c):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p,'w') as f: f.write(c)
    print(f'Ok {p} ({len(c)} chars)')
w('include/sto_timing.h', open('include/sto_timing.h','w').write('') or open('include/sto_timing.h','r').read())
