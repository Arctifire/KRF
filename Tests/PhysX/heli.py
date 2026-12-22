import math
L=[];add=lambda n,par,k,m,d,p,q=(0,0,0,1),an=():(L.append((n,par,k,m,*d,*p,*q,len(an),*an)),len(L)-1)[1]
b=add('fuselage',-1,0,3,(1.5,1.5,5),(0,0,0)); t=add('tail',b,0,.5,(.5,.5,4),(0,0,-4.5)); m=add('mast',b,0,.3,(.4,.6,.4),(0,1.05,0),an=(b,))
r=add('rotor',m,5,.4,(.5,.3,.5),(0,1.5,0))
for i in range(4):
    a=math.pi/2*i; par=r
    for s in range(3):
        R=.6+s*1.2+.3;an=() if s<1 else ((r,) if s==1 else (L.__len__()-2,))
        par=add('blade%d%d'%(i,s),par,0,.05,(1.2,.03,.3),(R*math.cos(a),1.6,-R*math.sin(a)),(0,math.sin(a/2),0,math.cos(a/2)),an)
f=open('heli.txt','w');print(len(L),file=f)
for l in L: print(*l,file=f)
