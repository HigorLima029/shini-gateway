import os, sys, tty, time
def crc(b):
    c=0xFFFF
    for x in b:
        c^=x
        for _ in range(8): c=(c>>1)^0xA001 if c&1 else c>>1
    return c
regs={0:2,3:15,4:3,6:3,7:10,14:2,16:15,19:3,23:10,24:3,25:3,27:1,30:3,31:3,34:30}
m,s=os.openpty(); tty.setraw(m)
print(os.ttyname(s),flush=True)
buf=b''; funcs=set(); start=time.time()
while time.time()-start<float(sys.argv[1]):
    import select
    if not select.select([m],[],[],0.5)[0]: continue
    buf+=os.read(m,64)
    while len(buf)>=8:
        f=buf[:8]; buf=buf[8:]
        funcs.add(f[1])
        a=(f[2]<<8)|f[3]; n=(f[4]<<8)|f[5]
        if any(r in (15,28,33,38) for r in range(a,a+n)):
            r=bytes([1,0x83,2]); os.write(m,r+crc(r).to_bytes(2,'little')); continue
        if int(time.time()-start)%10==5: regs[14]=4; regs[13]=0x10
        else: regs[14]=2; regs[13]=0
        d=b''.join(regs.get(i,0).to_bytes(2,'big') for i in range(a,a+n))
        r=bytes([1,3,2*n])+d; os.write(m,r+crc(r).to_bytes(2,'little'))
print("FUNCOES RECEBIDAS:",sorted(funcs),flush=True)
