r"""One clean engine cycle per 500 rpm, from clips of the car driving.

    python build_tables.py --clip a.wav=a_analysis/frames.csv@0.3-2.35,4.4-6.55 \
        --clip b.wav=b_analysis/frames.csv@3.5-5.4 --idle idle-bank.bin \
        -o ../../data/engine-cycles.bin

Each clip is a WAV, the rpm track analyze.py made of it, and the stretches where
the car is alone and on the power. The crank phase is recovered from the firing
harmonics, every 720 degrees becomes L samples, and at each rpm the steadiest
stretch is averaged. The average loses the upper harmonics' level (they wander
from cycle to cycle), so they are put back at the level the cycles really had,
above 2.5 kHz lined up into a pulse per firing, with an envelope for the noise
in between. --idle is a bank from build_bank.py; only its idle is used.

The stretches it was made from are in README.md.

File: "ENG3", u32 1, u32 tables, u32 L, u32 envelope length, f32 rpm[],
f32 tables[n*L], f32 envelopes[n*64]. Played by src/audio/recordedEngine.js.
"""
import argparse, csv, struct, warnings
import numpy as np
from scipy.io import wavfile
from scipy.signal import butter,sosfiltfilt,medfilt,welch
from scipy.ndimage import map_coordinates
warnings.filterwarnings("ignore")
SR, L, NREV = 48000, 1024, 24
ORD = np.arange(0.5, 48.01, 0.25)          # crank orders
SPREAD, NZ, D = 1.4, 0.45, 0.6             # phase scatter, noise level, depth of the noise's pulsing
CLIPS = []                                 # (samples, (t, rpm))

def load(p):
    sr, x = wavfile.read(p); assert sr == SR, f"{p}: resample to {SR} Hz first"
    x = x / 32768 if x.dtype == np.int16 else x.astype(float)
    return x.mean(1) if x.ndim > 1 else x

def track(p):
    R = list(csv.DictReader(open(p))); return tuple(np.array([float(r[k] or "nan") for r in R]) for k in ("t", "rpm"))

def dft(x,th,w,o):
    return np.abs(np.exp(-2j*np.pi*np.outer(o,th))@(x*w))

def blocks(x,t,rpm,t0,t1,step=12,thmask=None):
    """yield (tc, rpm, amps over ORD) for blocks of NREV crank revs in [t0,t1]"""
    n=np.arange(int(t0*SR),min(int(t1*SR),len(x))); r=np.interp(n/SR,t,rpm); rev=np.cumsum(r)/60/SR
    k=0
    while k+NREV<=rev[-1]:
        i0,i1=np.searchsorted(rev,[k,k+NREV]); k+=step
        seg=x[n[i0:i1]]; th=rev[i0:i1]-rev[i0]; tau=(np.arange(len(seg))-len(seg)/2)/SR
        w=np.hanning(len(seg))
        base=rpm_at=r[i0:i1]
        best=(-1,0,0)
        d=max(1,len(seg)//4000)
        def score(a,b):
            th2=np.cumsum(base*(1+a+b*tau))/60/SR
            return dft(seg,th2,w,np.arange(2,17,2)).sum()
        for a in np.arange(-.04,.0401,.004):
            s=score(a,0)
            if s>best[0]: best=(s,a,0)
        a0=best[1]
        for a in a0+np.arange(-.003,.0031,.001):
            for b in np.arange(-.3,.31,.075):
                s=score(a,b)
                if s>best[0]: best=(s,a,b)
        _,a,b=best
        th2=np.cumsum(base*(1+a+b*tau))/60/SR
        rm=np.mean(base*(1+a+b*tau))
        amp=dft(seg,th2,w,ORD)*2/w.sum()
        amp[ORD*rm/60>16000]=np.nan
        yield (n[i0]/SR,rm,amp,seg,th2)

def segment(cl,t0,t1):
    x0,(t,r)=CLIPS[cl]; r=medfilt(np.nan_to_num(r,nan=8000),9)
    x=sosfiltfilt(butter(3,70,'hp',fs=SR,output='sos'),x0)
    a,b=int((t0-.1)*SR),int((t1+.1)*SR); a=max(a,0); b=min(b,len(x)); seg=x[a:b]
    # refined rpm from blocks
    B=[(tc+12*60/rm,rm,amp) for tc,rm,amp,_,_ in blocks(x,t,r,max(t0-.1,0),t1+.1,step=6)]
    bt=np.array([v[0] for v in B]); br=np.array([v[1] for v in B])
    n=np.arange(a,b)/SR
    if len(B)>2: rr=np.interp(n,bt,br); 
    else: rr=np.interp(n,t,r)
    rev=np.cumsum(rr)/60/SR
    P=np.nanmean([v[2]**2 for v in B],0)
    k=1+int(np.argmax([P[ORD==2*h][0] for h in range(1,7)])); o=2*k
    for bw in (14.,9.,7.):
        z=seg*np.exp(-2j*np.pi*o*rev); sos=butter(2,bw,fs=SR,output='sos')
        z=sosfiltfilt(sos,z.real)+1j*sosfiltfilt(sos,z.imag)
        rev=rev+sosfiltfilt(sos,np.unwrap(np.angle(z)))/(2*np.pi*o)
    k0,k1=int(np.ceil(np.interp(t0,n,rev)/2)),int(np.floor(np.interp(t1,n,rev)/2))
    grid=np.arange((k1-k0)*L)*(2/L)+2*k0
    at=np.interp(grid,rev,np.arange(len(seg)))
    cyc=map_coordinates(seg,[at],order=3,mode='nearest').reshape(-1,L)
    edge=np.interp(2*np.arange(k0,k1+1),rev,np.arange(len(seg)))/SR
    return cyc,120/np.diff(edge),k

def align(cyc,ref):
    cc=np.fft.irfft(np.conj(np.fft.rfft(cyc.mean(0)))*np.fft.rfft(ref),L); s=int(np.argmax(cc)); return np.roll(cyc.ravel(),s).reshape(cyc.shape),s
def third(x):
    f,p=welch(x,SR,nperseg=4096); fc=1000*2.0**(np.arange(-9,11)/3)
    return fc,np.array([10*np.log10(p[(f>=c/1.122)&(f<c*1.122)].mean()+1e-15) for c in fc])

def split(X,rpm_,mean):
    'every harmonic at the level the cycles really had; above 2.5 kHz the firing harmonics lined up into a pulse per firing'
    F=np.fft.rfft(X,axis=1); mag=np.sqrt((np.abs(F)**2).mean(0)); ph=np.angle(np.fft.rfft(mean))
    k=np.arange(len(mag)); hz=k*rpm_/120
    hf=np.where(k>0,mag*(hz>2500)*(k%4==0),0); p=np.fft.irfft(hf*np.exp(1j*ph),L)**2
    th0=-np.angle((p*np.exp(2j*np.pi*4*np.arange(L)/L)).sum())/(2*np.pi*4)   # where in the cycle the pulse falls
    r_=np.random.RandomState(int(rpm_))
    lined=-2*np.pi*k*th0+SPREAD*r_.randn(len(k))
    ph=np.where((hz>2500)&(k%4==0),lined,ph)
    mag=mag*np.clip((9500-hz)/1500,0,1); mag[0]=0
    y=np.fft.irfft(mag*np.exp(1j*ph),L)
    e=NZ*np.sqrt((y**2).mean())*np.sqrt(1+D*np.cos(2*np.pi*4*(np.arange(64)/64-th0)))
    return y,e

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--clip", action="append", required=True); ap.add_argument("--idle", required=True); ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args(); SEGS = []
    for c in a.clip:
        files, spans = c.rsplit("@", 1); w, f = files.split("=")
        SEGS += [(len(CLIPS), *map(float, s.split("-"))) for s in spans.split(",")]; CLIPS.append((load(w), track(f)))
    raw=[segment(*s) for s in SEGS]
    shapes=[]
    for cl,t0,t1 in SEGS:
        fc,b=third(CLIPS[cl][0][int(t0*SR):int(t1*SR)]); shapes.append(b-b.mean())
    target=np.median(shapes,0)
    out=[];rp=[];sg=[];ref=None
    for i,((cl,t0,t1),(cyc,rpm,k)) in enumerate(zip(SEGS,raw)):
        d=np.clip(np.convolve(np.pad(target-shapes[i],2,mode='edge'),[.1,.2,.4,.2,.1],'valid'),-7,7)*0.6
        sr_c=np.median(rpm)/120*L
        fr=np.fft.rfftfreq(cyc.size,1/sr_c); g=10**(np.interp(np.log(fr+1),np.log(fc),d)/20)
        flat=np.fft.irfft(np.fft.rfft(cyc.ravel())*g,cyc.size).reshape(-1,L)
        if ref is None: ref=flat.mean(0); al_=flat
        else: al_,_=align(flat,ref)
        cons=np.median([np.corrcoef(al_[j],al_[j+1])[0,1] for j in range(len(al_)-1)])
        print(f'clip {cl} {t0}-{t1}: {len(al_)} cycles {rpm.min():.0f}-{rpm.max():.0f} rpm, locked on h{k}, neighbour corr {cons:.2f}')
        rms=np.sqrt((al_**2).mean(1)); w=min(21,len(rms))
        sm=np.sqrt(np.convolve(np.pad(rms**2,w//2,mode='edge'),np.ones(w)/w,'valid'))[:len(rms)]
        out.append(al_/sm[:,None]*.16); rp.append(rpm); sg.append(np.full(len(al_),i))
    cyc=np.vstack(out); rp=np.r_[tuple(rp)]; sg=np.r_[tuple(sg)]
    pcm=np.clip(np.round(cyc*32767),-32768,32767); r,s,cy=rp.astype(np.float32),sg,pcm/32768
    b=open(a.idle,'rb').read(); _,_,n0,_,ni=struct.unpack('<4sIIII',b[:20])
    ic=np.frombuffer(b,'<i2',n0*L,20+4*n0).reshape(n0,L)[:ni]/32768
    t0_,e0_=split(ic,2690,ic.mean(0)); tab=[t0_]; env=[e0_]; rp=[2690]; prev=None
    for c in np.arange(5000,13501,500):
        best=None
        for g in np.unique(s):
            m=np.where((s==g)&(np.abs(r-c)<350))[0]
            if len(m)<8: continue
            m=m[np.argsort(np.abs(r[m]-c))][:32]
            X=cy[m]; mean=X.mean(0)
            coh=(mean**2).mean()/(X**2).mean()      # share of the power that repeats cycle after cycle
            if best is None or coh>best[0]: best=(coh,g,X,mean)
        if best is None: continue
        coh,g,X,mean=best
        mean,e=split(X,c,mean)
        # line the tables up so neighbours crossfade without cancelling
        if prev is not None:
            cc=np.fft.irfft(np.conj(np.fft.rfft(mean))*np.fft.rfft(prev),L); k=int(np.argmax(cc)); k=(k//16)*16
            mean=np.roll(mean,k); e=np.roll(e,k//16)
        prev=mean
        tab.append(mean); env.append(e); rp.append(c)
        print(int(c),'seg',g,'n',len(X),'coherent share',round(float(coh),2))
    tab=np.array(tab); env=np.array(env)
    # same loudness everywhere: periodic + noise = 0.16 rms
    k=.16/np.sqrt((tab**2).mean(1)+(env**2).mean(1)); tab*=k[:,None]; env*=k[:,None]

    with open(a.out,'wb') as f:
        f.write(struct.pack('<4sIIII',b'ENG3',1,len(tab),L,64)); f.write(np.array(rp,'<f4').tobytes()); f.write(tab.astype('<f4').tobytes()); f.write(env.astype('<f4').tobytes())
    print('tables',len(tab))
