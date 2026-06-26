import os
def w(p,c):
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p,'w') as f: f.write(c)
    print(f'Ok {p} ({len(c)} chars)')

content = open('_sf_content.txt','r').read()
w('src/sto_safety_function.c', content)
