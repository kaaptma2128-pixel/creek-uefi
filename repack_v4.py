import struct,sys
d=open(sys.argv[1],'rb').read()
assert d[:8]==b'ANDROID!'
ksize=struct.unpack_from('<I',d,8)[0]
page=struct.unpack_from('<I',d,36)[0]
kernel=d[page:page+ksize]
hdr=struct.pack('<8s4I16sI1536sI',b'ANDROID!',len(kernel),0,0,1584,b'',4,b'',0)
pad=lambda b:b+bytes(-len(b)%4096)
open(sys.argv[2],'wb').write(pad(hdr)+pad(kernel))
print('OK',sys.argv[2],len(kernel))
