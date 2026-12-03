"""Espreitadela rápida à Tarefa 6: orientação (giroscópio) e posição (dupla integração
com ZUPT nos troços de mão quieta) de ensaios F1/F2 à mão. NÃO é a análise final.

Uso, a partir de Lab3/:  .venv\Scripts\python src\ver_soco.py data\<F2>.csv [...]
"""
import sys, numpy as np
sys.path.insert(0,'src')
from imu_io import ler
from calibracao import troços_parados
from scipy.spatial.transform import Rotation as Rot
G = 9.81  # m/s² por g
for f in sys.argv[1:]:
    r=ler(f); dt=1/r.fs
    tr=troços_parados(r,lim_w=8,lim_a=0.06,dur_min=1.0)
    if len(tr)<2: print(f[-22:],'sem troços parados nas pontas'); continue
    a0,b0=tr[0]; bg=r.gyro[a0:b0].mean(0)
    # orientação pelo giroscópio, referencial do início (gravidade medida no 1.º troço)
    q=[Rot.identity()]
    for w in (r.gyro[1:]-bg):
        q.append(q[-1]*Rot.from_rotvec(np.radians(w)*dt))
    R=Rot.concatenate(q)
    g0=r.acc[a0:b0].mean(0)
    aw=(R.apply(r.acc)-g0)*G
    v=np.cumsum(aw,0)*dt
    # ZUPT: em cada troço parado v=0; entre troços tirar a deriva linear
    parado=np.zeros(len(v),bool)
    for a,b in tr: parado[a:b]=True
    idx=np.flatnonzero(parado)
    vc=v.copy()
    for k in range(3):
        vc[:,k]=v[:,k]-np.interp(np.arange(len(v)),idx,v[idx,k])
    p=np.cumsum(vc,0)*dt; pr=np.cumsum(v,0)*dt
    d=np.linalg.norm(p,axis=1); i=d.argmax()
    ang=np.degrees(np.linalg.norm(R.as_rotvec(),axis=1)).max()
    print(f"{f[-24:]}: troços {[(round(r.t[a],1),round(r.t[b-1],1)) for a,b in tr]}")
    print(f"   rotação máx {ang:.0f}°, deslocamento máx {100*d[i]:.1f} cm aos {r.t[i]:.1f} s (vetor {np.round(100*p[i],1)} cm), posição final {100*np.linalg.norm(p[-1]):.1f} cm")
    print(f"   sem correção ZUPT: final {100*np.linalg.norm(pr[-1]):.1f} cm")
