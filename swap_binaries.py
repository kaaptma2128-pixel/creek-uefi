# Ganti binary driver tapas dengan binary asli creek (hasil ekstrak xbl.img).
import os,re,sys,glob
root=sys.argv[1]            # folder mu/
src=sys.argv[2]             # folder creek_bin/
ONLY=set(x for x in (sys.argv[3] if len(sys.argv)>3 else '').split(',') if x)  # kosong = ganti semua
B=os.path.join(root,'Binaries','tapas')
def norm(n): return re.sub(r'(dxe|driver|la)','',n.lower())
ALIAS={'tlmmdxe':'DALTLMM'}
creek={}
for f in os.listdir(src):
    if f.endswith('.efi'): creek[f[:-4]]=f[:-4]
byn={norm(n):n for n in creek}
done=[];skip=[]
for inf in glob.glob(B+'/**/*.inf',recursive=True):
    t=open(inf,errors='ignore').read()
    m=re.search(r'BASE_NAME\s*=\s*(\S+)',t)
    if not m: continue
    base=m.group(1)
    name=ALIAS.get(base.lower()) or (base if base in creek else byn.get(norm(base)))
    if not name: skip.append(base); continue
    if ONLY and name not in ONLY: skip.append(base+' (sengaja tetap tapas)'); continue
    d=os.path.dirname(inf); ok=False
    for typ,fn in re.findall(r'^\s*(\w+)\s*\|\s*([^|\s]+)\s*\|',t,re.M):
        p=os.path.join(d,fn)
        if typ.upper() in ('PE32','TE') and os.path.exists(p):
            open(p,'wb').write(open(f'{src}/{name}.efi','rb').read()); ok=True
        elif 'DEPEX' in typ.upper() and os.path.exists(p) and os.path.exists(f'{src}/{name}.depex'):
            open(p,'wb').write(open(f'{src}/{name}.depex','rb').read())
    (done if ok else skip).append(f'{base}<-{name}' if ok else base)
for raw in glob.glob(B+'/RawFiles/*'):
    n=os.path.basename(raw)
    if os.path.exists(f'{src}/{n}') and (not ONLY or n in ONLY):
        open(raw,'wb').write(open(f'{src}/{n}','rb').read()); done.append('raw:'+n)
print('DIGANTI:',len(done)); [print('  ',x) for x in done]
print('TIDAK DIGANTI (tetap tapas):',len(skip)); [print('  ',x) for x in skip]
