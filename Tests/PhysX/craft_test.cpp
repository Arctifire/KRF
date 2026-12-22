#include <PxPhysicsAPI.h>
#include <cstdio>
#include <vector>
#include <fstream>
#include <string>
#include <map>
#include <algorithm>
#include <cstdlib>
using namespace physx; using namespace std;
const float dt0=.02f;struct P{string n;int par,kind;float m;PxVec3 d,p;PxQuat q;vector<int>an;PxRigidDynamic*b,*hub;};
PxDefaultAllocator al;PxDefaultErrorCallback er;
double LIM=8;
struct Sv{bool lk=false;PxRigidDynamic*A,*B;PxVec3 a,b,ax;PxQuat q0;bool fr;int part;vector<int>S;float cmd,rate;double ang,mm;};
struct Bd{float m;PxVec3 c,v,w;PxMat33 I;int in;};
bool gs(double M[6][7],int n){for(int i=0;i<n;i++){int p=i;for(int k=i+1;k<n;k++)if(fabs(M[k][i])>fabs(M[p][i]))p=k;if(fabs(M[p][i])<1e-12)return false;for(int k=0;k<=n;k++)swap(M[i][k],M[p][k]);for(int k=0;k<n;k++)if(k!=i){double f=M[k][i]/M[i][i];for(int j=i;j<=n;j++)M[k][j]-=f*M[i][j];}}for(int i=0;i<n;i++)M[i][n]/=M[i][i];return true;}
struct Co{float m;PxVec3 c,P,L;PxMat33 I,J;};
Co comp(vector<Bd>&b,int in){Co o;o.m=0;o.c=o.P=o.L=PxVec3(0);o.I=PxMat33(PxZero);for(auto&x:b)if(x.in==in){o.m+=x.m;o.c+=x.c*x.m;}o.c/=o.m;for(auto&x:b)if(x.in==in){PxVec3 d=x.c-o.c;PxMat33 D(PxVec3(d.y*d.y+d.z*d.z,-d.x*d.y,-d.x*d.z),PxVec3(-d.x*d.y,d.x*d.x+d.z*d.z,-d.y*d.z),PxVec3(-d.x*d.z,-d.y*d.z,d.x*d.x+d.y*d.y));o.I+=x.I+D*x.m;}o.J=o.I.getInverse();return o;}
float env(const char*k,float d){auto s=getenv(k);return s?atof(s):d;}
int main(){
 int IT=env("IT",50),BR=env("BR",0),T=env("T",20),MV=env("MV",0),SV=env("SV",0);float D=env("D",0),V=env("V",5),BUMP=env("BUMP",.03),PD=env("PD",1e6),PS=env("PS",1e7),SDM=env("SDM",1),TURN=env("TURN",0);
 auto F=PxCreateFoundation(PX_PHYSICS_VERSION,al,er);auto X=PxCreatePhysics(PX_PHYSICS_VERSION,*F,PxTolerancesScale());PxInitExtensions(*X,nullptr);
 PxSceneDesc sd(X->getTolerancesScale());sd.gravity=PxVec3(0,env("G",-9.81),0);sd.cpuDispatcher=PxDefaultCpuDispatcherCreate(0);sd.filterShader=PxDefaultSimulationFilterShader;sd.bounceThresholdVelocity=2;auto S=X->createScene(sd);
 ifstream f(getenv("CR")?getenv("CR"):"craft.txt");int n;f>>n;vector<P>p(n);int rot=0;float SPIN=env("SPIN",0);
 for(auto&a:p){int c;float x,y,z,w;f>>a.n>>a.par>>a.kind>>a.m>>a.d.x>>a.d.y>>a.d.z>>a.p.x>>a.p.y>>a.p.z>>x>>y>>z>>w>>c;a.q=PxQuat(x,y,z,w).getNormalized();a.an.resize(c);for(int&i:a.an)f>>i;if(a.kind==5){a.kind=1;rot=1;}}
 vector<PxRigidDynamic*>all;
 auto mk=[&](P&a,float m){auto b=X->createRigidDynamic(PxTransform(a.p,a.q));b->setMass(m);float k=max(1.f,m)/12;auto d=a.d;b->setMassSpaceInertiaTensor(PxVec3(k*(d.y*d.y+d.z*d.z),k*(d.x*d.x+d.z*d.z),k*(d.x*d.x+d.y*d.y)));b->setAngularDamping(0);b->setMaxAngularVelocity(31.4f);b->setSolverIterationCounts(IT,1);b->setSleepThreshold(0);b->setLinearVelocity(PxVec3(0,0,V));S->addActor(*b);all.push_back(b);return b;};
 for(auto&a:p){bool s=a.kind==1||a.kind==2;a.b=mk(a,s?a.m/2:a.m);a.hub=s?mk(a,a.m/2):a.b;}
 auto D6=[&](PxRigidDynamic*a,PxRigidDynamic*b,PxVec3 at,PxVec3 ax){PxVec3 u=fabs(ax.x)<.8?PxVec3(1,0,0):PxVec3(0,1,0);PxVec3 y=ax.cross(u).getNormalized(),z=ax.cross(y);PxQuat q(PxMat33(ax,y,z));PxTransform w(at,q);
  auto j=PxD6JointCreate(*X,b,b->getGlobalPose().transformInv(w),a,a->getGlobalPose().transformInv(w));return j;};
 auto part=[&](PxRigidDynamic*a,PxRigidDynamic*b,PxVec3 at,float k){auto j=D6(a,b,at,PxVec3(0,1,0));for(int i=0;i<6;i++)j->setMotion((PxD6Axis::Enum)i,PxD6Motion::eFREE);
  for(int i=0;i<3;i++)j->setDrive((PxD6Drive::Enum)i,PxD6JointDrive(1e20f,0,1e20f));j->setDrive(PxD6Drive::eTWIST,PxD6JointDrive(k,k*D,1e20f));j->setDrive(PxD6Drive::eSWING,PxD6JointDrive(k,k*D,1e20f));return j;};
 vector<Sv>sv,lks;int nj=0;vector<PxD6Joint*>pins,stock;vector<int>pinS;vector<PxD6Joint*>srv(n,nullptr);
 auto lock=[&](PxRigidDynamic*a,PxRigidDynamic*b,PxVec3 at,PxVec3 ax){auto j=D6(a,b,at,ax);return j;};
 for(int i=0;i<n;i++){auto&a=p[i];
  if(a.par>=0){auto&q=p[a.par];PxVec3 at=a.p;if(!a.kind||a.kind>2){PxVec3 dd=q.p-a.p;PxVec3 l=a.q.rotateInv(dd);for(int k=0;k<3;k++)l[k]=PxClamp(l[k],-a.d[k]/2,a.d[k]/2);at=a.p+a.q.rotate(l);}
   part(a.b,q.hub,at,1.2e4);nj++;if(BR&&(a.kind==1||a.kind==2||q.kind==1||q.kind==2))lock(a.b,q.hub,q.hub->getGlobalPose().p,PxVec3(1,0,0));}
  for(int g:a.an){auto&q=p[g];part(a.b,q.hub,a.p,1.2e4);nj++;}
  if(a.kind==1||a.kind==2){PxVec3 ax=a.q.rotate(a.kind==1?PxVec3(0,1,0):PxVec3(1,0,0));auto j=lock(a.hub,a.b,a.p,ax);j->setMotion(PxD6Axis::eTWIST,PxD6Motion::eFREE);srv[i]=j;}}
 // the first turntable-type servo in part order nearest the root is the free hitch
 int hitch=-1;for(int i=0;i<n;i++)if(p[i].kind==1&&hitch<0)hitch=i;
 for(int i=0;i<n;i++)if(srv[i]){bool fr=i==hitch;float k=p[i].kind==1?3e5:1.5e5,fm=env("FM",3e4);if(!fr)srv[i]->setDrive(PxD6Drive::eTWIST,PxD6JointDrive(k,k*.2f*SDM,fm));
  if(BR==1){PxRigidDynamic*A=p[i].hub,*B=p[p[i].par].b;float best=A->getMass()*2;for(auto&c:p)if(c.par==i&&c.kind!=1&&c.kind!=2&&c.b->getMass()>best){best=c.b->getMass();A=c.b;}if(p[p[i].par].kind==1||p[p[i].par].kind==2||B->getMass()<=p[i].b->getMass()*2)B=p[i].b;
   PxVec3 ax=p[i].q.rotate(p[i].kind==1?PxVec3(0,1,0):PxVec3(1,0,0));auto j=lock(A,B,p[i].p,ax);j->setMotion(PxD6Axis::eTWIST,PxD6Motion::eFREE);if(!fr)j->setDrive(PxD6Drive::eTWIST,PxD6JointDrive(PS,PD,PX_MAX_F32));pins.push_back(j);if(!fr&&p[i].kind==1)stock.push_back(j);}
  if(!fr&&p[i].kind==1)stock.push_back(srv[i]);
  {PxRigidDynamic*A=p[i].hub,*B=p[p[i].par].b;float best=A->getMass()*2;for(auto&c:p)if(c.par==i&&c.kind!=1&&c.kind!=2&&c.b->getMass()>best){best=c.b->getMass();A=c.b;}if(p[p[i].par].kind==1||p[p[i].par].kind==2||B->getMass()<=p[i].b->getMass()*2)B=p[i].b;
   if(env("LK",0)){A=p[i].hub;B=p[i].b;}Sv q;q.A=A;q.B=B;q.a=A->getGlobalPose().transformInv(p[i].p);q.b=B->getGlobalPose().transformInv(p[i].p);q.ax=B->getGlobalPose().q.rotateInv(p[i].q.rotate(p[i].kind==1?PxVec3(0,1,0):PxVec3(1,0,0)));q.q0=B->getGlobalPose().q.getConjugate()*A->getGlobalPose().q;q.fr=fr;q.part=i;q.cmd=q.rate=0;q.ang=q.mm=0;
   for(int k=0;k<n;k++){int u=k;while(u>=0&&p[u].par!=i)u=p[u].par;if(u>=0)q.S.push_back(k);}sv.push_back(q);}}
 if(env("LK",0))for(int i=0;i<n;i++)if(p[i].par>=0){int u=p[i].par;bool a=p[i].hub!=p[i].b,b=p[u].hub!=p[u].b;if(!a&&!b)continue;Sv q;q.lk=true;q.A=p[i].b;q.B=p[u].hub;PxVec3 at=a?p[i].p:p[u].p;q.a=q.A->getGlobalPose().transformInv(at);q.b=q.B->getGlobalPose().transformInv(at);q.ax=PxVec3(1,0,0);q.q0=q.B->getGlobalPose().q.getConjugate()*q.A->getGlobalPose().q;q.fr=false;q.part=i;q.cmd=q.rate=q.ang=q.mm=0;
  q.S.push_back(i);for(int k=0;k<n;k++){int w=k;while(w>=0&&p[w].par!=i)w=p[w].par;if(w>=0)q.S.push_back(k);}lks.push_back(q);}
 if(SPIN>0){for(auto&q:sv){auto spin=[&](PxRigidDynamic*x,PxVec3 c){PxVec3 w(0,SPIN,0);x->setAngularVelocity(w);x->setLinearVelocity(x->getLinearVelocity()+w.cross(x->getGlobalPose().p-c));};PxVec3 c=p[q.part].p;spin(p[q.part].hub,c);for(int k:q.S)spin(p[k].b,c);}}
 sort(sv.begin(),sv.end(),[](const Sv&a,const Sv&b){return a.S.size()>b.S.size();});sv.insert(sv.end(),lks.begin(),lks.end());for(auto&q:sv)if(q.lk){vector<int>t;for(int k:q.S)t.push_back(k);}
 // root to leaf
 for(size_t a=0;a<sv.size();a++)for(size_t b=a+1;b<sv.size();b++)if(sv[b].S.size()>sv[a].S.size())swap(sv[a],sv[b]);
 int EX=env("EX",0),SW=env("SW",4);float BETA=env("BETA",.3);
 auto err=[&](Sv&q,PxVec3&dp,PxVec3&dr,PxVec3&at){auto A=q.A->getGlobalPose(),B=q.B->getGlobalPose();at=B.transform(q.b);dp=A.transform(q.a)-at;PxQuat want=B.q*PxQuat(q.cmd,q.ax)*q.q0;PxQuat e=A.q*want.getConjugate();if(e.w<0)e=PxQuat(-e.x,-e.y,-e.z,-e.w);PxVec3 v(e.x,e.y,e.z);float l=v.magnitude();dr=l>1e-9f?v*(2*atan2(l,e.w)/l):v*2;if(q.fr){PxVec3 x=B.q.rotate(q.ax);dr-=x*x.dot(dr);}};
 vector<pair<PxRigidDynamic*,int>>bl;for(int i=0;i<n;i++){bl.push_back({p[i].b,i});if(p[i].hub!=p[i].b)bl.push_back({p[i].hub,-1-i});}
 vector<int>grp(bl.size());{for(size_t i=0;i<bl.size();i++){int u=bl[i].second>=0?bl[i].second:-1-bl[i].second;bool hubb=bl[i].second<0;int g=0;
   // walk to the root, stopping at a free servo
   if(hubb&&(u==hitch))g=u+1;else{int c=u;while(p[c].par>=0){int q=p[c].par;if(q==hitch){g=q+1;break;}c=q;}}grp[i]=g;}}
 stable_sort(sv.begin(),sv.end(),[](const Sv&a,const Sv&b){return a.fr<b.fr;});
 auto solve=[&](bool pos){vector<Bd>b(bl.size());vector<PxVec3>v0,w0;for(size_t i=0;i<bl.size();i++){auto*x=bl[i].first;auto T=x->getGlobalPose();PxMat33 Rm(T.q);auto I=x->getMassSpaceInertiaTensor();b[i]={x->getMass(),T.p,pos?PxVec3(0):x->getLinearVelocity(),pos?PxVec3(0):x->getAngularVelocity(),Rm*PxMat33::createDiagonal(I)*Rm.getTranspose(),false};v0.push_back(b[i].v);w0.push_back(b[i].w);}
  vector<vector<char>>in;vector<Co>cs,cr;for(auto&q:sv){vector<char>m(bl.size(),0);vector<char>t(n,0);for(int k:q.S)t[k]=1;for(size_t i=0;i<bl.size();i++)m[i]=bl[i].second>=0?t[bl[i].second]:(t[-1-bl[i].second]||-1-bl[i].second==q.part);in.push_back(m);if(!q.fr){int gA=-1;for(size_t i=0;i<bl.size();i++)if(bl[i].first==q.A)gA=grp[i];for(size_t i=0;i<bl.size();i++)if(grp[i]!=gA)m[i]=2;in.back()=m;}
   for(size_t i=0;i<bl.size();i++)b[i].in=m[i];cs.push_back(comp(b,1));cr.push_back(comp(b,0));}
  map<PxRigidDynamic*,int>ix;for(size_t i=0;i<bl.size();i++)ix[bl[i].first]=i;
  if(!pos&&env("RO",1))for(size_t s=0;s<sv.size();s++)if(sv[s].fr){auto&q=sv[s];Bd&A=b[ix[q.A]],B=b[ix[q.B]];PxVec3 x=q.B->getGlobalPose().q.rotate(q.ax);float w=(A.w-B.w).dot(x);if(fabs(w)<1)continue;PxQuat R(w*dt0,x);for(size_t i=0;i<bl.size();i++)if(in[s][i]==1){PxVec3 vb=B.v+B.w.cross(b[i].c-B.c);b[i].v=vb+R.rotate(b[i].v-vb);}}
  for(int it=0;it<SW;it++)for(size_t s=0;s<sv.size();s++){auto&q=sv[s];PxVec3 dp,dr,at;err(q,dp,dr,at);Bd&a=b[ix[q.A]],&c=b[ix[q.B]];
   PxVec3 rv=a.v+a.w.cross(at-a.c)-c.v-c.w.cross(at-c.c),rw=a.w-c.w;PxVec3 x=q.B->getGlobalPose().q.rotate(q.ax);PxVec3 u=(fabs(x.x)<.8?PxVec3(1,0,0):PxVec3(0,1,0)).cross(x).getNormalized(),z=x.cross(u);PxVec3 E[6]={{1,0,0},{0,1,0},{0,0,1},u,z,x};
   if(pos){rv+=dp;rw+=dr;}else{rv+=dp*(BETA/dt0);rw+=dr*(BETA/dt0)-x*q.rate;}
   int N=q.fr?5:6;double M[6][7];Co&S1=cs[s],&R1=cr[s];PxVec3 rs=at-S1.c,rr=at-R1.c;
   for(int k=0;k<N;k++){PxVec3 P=k<3?E[k]:PxVec3(0),L=k<3?PxVec3(0):E[k];PxVec3 ws=S1.J*(L+rs.cross(P)),wr=-(R1.J*(L+rr.cross(P)));PxVec3 vs=P/S1.m+ws.cross(rs),vr=-P/R1.m+wr.cross(rr);for(int j=0;j<N;j++)M[j][k]=j<3?E[j].dot(vs-vr):E[j].dot(ws-wr);}
   for(int j=0;j<N;j++)M[j][N]=-(j<3?E[j].dot(rv):E[j].dot(rw));if(!gs(M,N))continue;PxVec3 P(0),L(0);for(int k=0;k<N;k++)(k<3?P:L)+=E[k]*(float)M[k][N];
   PxVec3 ws=S1.J*(L+rs.cross(P)),wr=-(R1.J*(L+rr.cross(P)));for(size_t i=0;i<bl.size();i++){if(in[s][i]==2)continue;bool i1=in[s][i];Co&o=i1?S1:R1;PxVec3 w=i1?ws:wr;b[i].v+=(i1?P/S1.m:-P/R1.m)+w.cross(b[i].c-o.c);b[i].w+=w;}}
  for(size_t i=0;i<bl.size();i++){auto*x=bl[i].first;if(!pos){x->setLinearVelocity(b[i].v);x->setAngularVelocity(b[i].w);}else{auto T=x->getGlobalPose();T.p+=b[i].v;float l=b[i].w.magnitude();if(l>1e-9f)T.q=(PxQuat(l,b[i].w/l)*T.q).getNormalized();x->setGlobalPose(T);}}};
 float M=0;for(auto b:all)M+=b->getMass();int nw=0;float gy=1e9;for(auto&a:p)if(a.kind==3||a.kind==4)nw++,gy=min(gy,a.p.y);
 float k=M*9.81f/12/.06f,c=2*sqrt(k*M/12)*.6f;double worst=0,first=-1;string wn;float dt=.02;float SGN=env("SGN",1);PxVec3 p0=p[0].p;double sag=0,trip=0;vector<PxVec3>pre(n);double jit=0;int tr=0;
 vector<PxVec3>r0;PxTransform rt0=p[0].b->getGlobalPose();for(auto&a:p)r0.push_back(rt0.transformInv(a.p));double hs=0;
 for(int s=0;s<T*50;s++){float t=s*dt;PxVec3 vm(0);for(auto b:all)vm+=b->getLinearVelocity()*b->getMass();vm/=M;
  for(auto&a:p)if(a.kind==3){PxVec3 q=a.b->getGlobalPose().p,v=a.b->getLinearVelocity();float g=a.p.y-.06f+BUMP*sin(q.z*2.3f+(q.x>0?1.f:0))*min(1.f,t/2);float x=g+.06f*2-q.y-.06f;float N=k*(x)-c*v.y;if(q.y<g+.06f&&N>0){N=min(N,k*.3f);a.b->addForce(PxVec3(-v.x*N/9.81f*2,N,0));}}
  if(TURN>0&&t>4){static float cur=0,vel=0;float RATE=env("RATE",45);float goal=min(TURN,(t-4)*RATE);float st=env("ST",0);if(t>10)goal=max(0.f,TURN-(t-10)*RATE);
   if(st>0){float o=2/st,x=o*dt,e=1/(1+x+.48f*x*x+.235f*x*x*x);float ch=cur-goal,tmp=(vel+o*ch)*dt;vel=(vel-o*tmp)*e;cur=goal+(ch+tmp)*e;}else cur=goal;
   for(auto&q:sv)if(!q.lk&&!q.fr&&p[q.part].kind==1){float g=SGN*cur*PxPi/180;q.rate=(g-q.cmd)/dt;q.cmd=g;}
   for(auto j:stock)j->setDrivePosition(PxTransform(PxQuat(cur*PxPi/180,PxVec3(1,0,0))));}
  if(EX&4)solve(false);S->simulate(dt);S->fetchResults(true);{static double ma=0,mm=0;if(t>1)for(auto&q:sv){PxVec3 a,b,c;err(q,a,b,c);ma=max(ma,b.magnitude()*57.3);mm=max(mm,a.magnitude()*1000.);}if(s==int(T*50)-1)printf("rendered err %.3fdeg %.2fmm | ",ma,mm);}bool DU=getenv("DUMP")&&(s==20||s==230||s==260||s==400);FILE*fd=0;auto vv=[&](PxVec3 v){fprintf(fd,"%.9g %.9g %.9g ",v.x,v.y,v.z);};auto qq=[&](PxQuat v){fprintf(fd,"%.9g %.9g %.9g %.9g ",v.x,v.y,v.z,v.w);};
  if(DU){fd=fopen(getenv("DUMP"),s==20?"w":"a");fprintf(fd,"%d %d\n",(int)bl.size(),(int)sv.size());map<PxRigidDynamic*,int>ix;for(size_t i=0;i<bl.size();i++){auto*x=bl[i].first;ix[x]=i;auto T=x->getGlobalPose();fprintf(fd,"%.9g ",x->getMass());vv(T.p);qq(T.q);vv(x->getMassSpaceInertiaTensor());vv(x->getLinearVelocity());vv(x->getAngularVelocity());fprintf(fd,"\n");}
   for(auto&q:sv){fprintf(fd,"%d %d %d ",ix[q.A],ix[q.B],(int)q.fr);vv(q.a);vv(q.b);vv(q.ax);qq(q.q0);fprintf(fd,"%.9g %.9g\n",q.cmd*180/PxPi,q.rate);vector<char>t(n,0);for(int k:q.S)t[k]=1;int g=grp[ix[q.A]];for(size_t i=0;i<bl.size();i++){int u=bl[i].second;int m=u>=0?t[u]:(t[-1-u]||-1-u==q.part);if(!q.fr&&grp[i]!=g)m=2;fprintf(fd,"%d ",m);}fprintf(fd,"\n");}}
  if(EX&1)solve(false);if(EX&2)solve(true);if(DU){for(auto&x:bl){vv(x.first->getLinearVelocity());vv(x.first->getAngularVelocity());auto T=x.first->getGlobalPose();vv(T.p);qq(T.q);}fclose(fd);}if(t>1)for(auto&q:sv){PxVec3 a,b,c;err(q,a,b,c);q.ang=max(q.ang,b.magnitude()*57.3);q.mm=max(q.mm,a.magnitude()*1000.);}
  for(int i=0;i<n;i++){if(p[i].par<0)continue;auto*Q=p[p[i].par].hub;PxVec3 rr=p[i].b->getGlobalPose().p-Q->getGlobalPose().p;double v=(p[i].b->getLinearVelocity()-Q->getLinearVelocity()-Q->getAngularVelocity().cross(rr)).magnitude();if(v>worst){worst=v;wn=p[i].n+"#"+to_string(i);}if(v>env("LIM",8)&&first<0){first=t;wn=p[i].n+"#"+to_string(i);tr=1;}}
  for(int i=0;i<n;i++)if(srv[i]&&i!=hitch&&p[i].kind==2){auto h=p[i].hub->getGlobalPose().q,b=p[i].b->getGlobalPose().q;PxQuat r=b.getConjugate()*h;float a=2*acos(min(1.f,fabs(r.w)))*57.3;if(t>3)hs=max(hs,(double)a);}
  if(getenv("TR")&&s%10==0){int tt=-1;for(int i=0;i<n;i++)if(srv[i]&&i!=hitch&&p[i].kind==1)tt=i;auto r=p[tt].b->getGlobalPose().q.getConjugate()*p[tt].hub->getGlobalPose().q;auto up=p[tt].b->getGlobalPose().q.getConjugate();PxQuat r0=(p[tt].q.getConjugate()*p[tt].q);auto tq=p[tt].b->getGlobalPose().q*p[tt].q.getConjugate();float tilt=acos(min(1.f,tq.rotate(PxVec3(0,1,0)).y))*57.3;printf("t%.1f tt %.1f tilt %.1f worst %.1f %s\n",t,2*atan2(r.y,r.w)*57.3,tilt,worst,wn.c_str());}
  if(rot&&s%200==199){PxVec3 w=sv.back().A->getAngularVelocity(),wb=p[0].b->getAngularVelocity();float fl=0;auto H=sv[0].A->getGlobalPose();static vector<PxVec3>r0;if(r0.empty())for(int k:sv[0].S)r0.push_back(PxTransform(p[sv[0].part].p).transformInv(p[k].p));int z=0;auto HH=p[sv[0].part].hub->getGlobalPose();for(int k:sv[0].S)fl=max(fl,(HH.transformInv(p[k].b->getGlobalPose().p)-r0[z++]).magnitude()*1000);printf("t%.0f w %.1f,%.1f,%.1f body %.2f,%.2f,%.2f flex %.0fmm; ",t,w.x,w.y,w.z,wb.x,wb.y,wb.z,fl);}
  if(tr)break;}
 {double a=0,b=0;for(auto&q:sv)a=max(a,q.fr&&0?0:q.ang),b=max(b,q.mm);printf("worst joint err %.3f/%.2f n%d ",a,b,(int)sv.size());}printf("deg/mm | ");
 printf("IT%d damp%.2f brace%d turn%.0f v%.0f bump%.2f: joints %d mass %.1f | max part speed %.1f m/s (%s) blew up at %.2fs | hinge give %.2f deg\n",IT,D,BR,TURN,V,BUMP,nj,M,worst,wn.c_str(),first,hs);
}
