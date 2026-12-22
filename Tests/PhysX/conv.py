"""Turns a .craft file into the body list craft_test.cpp reads. Usage: conv.py <file.craft>. Part masses and sizes are estimates."""
import re,sys
C=sys.argv[1]
base={'BD.PanelArmor':.01,'BD.PanelArmorTri':.005,'BD.PanelArmorIsoTri':.005,'wheelMed':.105,'trussPiece3x':.375,'miniFuselage':.025,'FuelCell':.05,'miniLandingLeg':.055,'structuralIBeam1':.08,'hinge.03.s':.53,'rotoServo.03':.08}
dim={'wheelMed':(.5,.6,.6),'trussPiece3x':(1,3,1),'miniFuselage':(.6,1.2,.6),'structuralIBeam1':(.4,1.3,.4),'hinge.03.s':(.2,.9,.2)}
P=[];cur=None
for l in open(C,encoding='utf8',errors='replace'):
    if l.startswith('PART'): cur={'link':[],'sym':[],'W':None,'L':None,'n':[]};P.append(cur);continue
    if cur is None: continue
    m=re.match(r'\s*(part|pos|rot|modMass|link|sym|autostrutMode|attPos0|Width|Length|srfN|attN|attRot0) = (.*?)\s*$',l)
    if not m: continue
    k,v=m.groups()
    if k in('link','sym'): cur[k].append(v)
    elif k in('srfN','attN'): cur['n'].append(v)
    elif k=='Width': cur['W']=cur['W'] or float(v)
    elif k=='Length': cur['L']=cur['L'] or float(v)
    elif k not in cur: cur[k]=v
ix={p['part']:i for i,p in enumerate(P)}
par=[-1]*len(P)
for i,p in enumerate(P):
    for c in p['link']: par[ix[c]]=i
name=lambda p:p['part'].rsplit('_',1)[0]
serv={i for i,p in enumerate(P) if name(p) in('hinge.03.s','rotoServo.03')}
out=open('craft.txt','w');print(len(P),file=out);tot=0
for i,p in enumerate(P):
    n=name(p);m=max(.004,base.get(n,.05)+float(p['modMass']));tot+=m
    d=(p['W'],.05,p['L']) if p['W'] else dim.get(n,(.4,.4,.4))
    f=[float(x) for x in p['pos'].split(',')+p['rot'].split(',')]
    q=par[i];g=-1
    if p['autostrutMode']=='Grandparent' and q>=0:
        g=par[q] if par[q]>=0 and q not in serv else q
    anchors=[g] if g>=0 else []
    # KSP also struts to the anchor's symmetry twins
    if g>=0 and i not in serv and g not in serv and p['part'] not in P[g]['sym']: anchors+=[ix[s] for s in P[g]['sym'] if s in ix]
    kind=1 if n=='rotoServo.03' else 2 if n=='hinge.03.s' else 3 if n=='wheelMed' else 4 if n=='miniLandingLeg' else 0
    # surface attachments join at the child's own attach node; without one use its centre
    print(n,q,kind,m,*d,*f,len(anchors),*anchors,file=out)
print('mass',tot,'struts',sum(1 for _ in P),'servos',[(name(P[i]),i,par[i],len(P[i]['link'])) for i in serv])
import collections;print(collections.Counter(p['autostrutMode'] for p in P))
