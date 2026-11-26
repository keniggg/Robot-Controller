// Directed first-order Taylor forms for a ball sliced perpendicular to the finger sum.
// All floating roundoff in this analytic enclosure is inflated. It is a real mechanics
// enclosure; native solver exits and implementation error have separate evidence.
#include <Eigen/Dense>
#include <array>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <cmath>
#include <cfloat>
#include <iomanip>
#include <stdexcept>
using LD=long double;
constexpr int n=24; int splitAxis=-1; LD lower2=-1, upper2=1;
static_assert(LDBL_MANT_DIG>=64, "requires extended precision");
LD up(LD x){return x*(1+1e-15L)+1e-100L;}
struct T{
 LD c=0,r=0; std::array<LD,n> l{};
 T(){} T(LD x):c(x){}
 LD linear()const{LD v=0;for(int i=1;i<n;i++)if(i!=splitAxis)v+=l[i]*l[i]; return up(fabsl(l[0])+(splitAxis>=1?fabsl(l[splitAxis]):0)+sqrtl(up(v)));}
 LD amp()const{return up(linear()+r);}
};
T operator+(const T&a,const T&b){T t(a.c+b.c);LD m=fabsl(a.c)+fabsl(b.c);
 for(int k=0;k<n;k++){t.l[k]=a.l[k]+b.l[k];m+=fabsl(a.l[k])+fabsl(b.l[k]);}
 t.r=up(a.r+b.r+1e-16L*m);return t;}
T operator-(T a){a.c=-a.c;for(auto&v:a.l)v=-v;return a;}
T operator-(const T&a,const T&b){return a+(-b);}
T operator*(const T&a,const T&b){T t(a.c*b.c);LD m=fabsl(t.c);
 for(int k=0;k<n;k++){LD x=a.c*b.l[k],y=b.c*a.l[k]; t.l[k]=x+y;m+=fabsl(x)+fabsl(y);}
 t.r=up(fabsl(a.c)*b.r+fabsl(b.c)*a.r+a.amp()*b.amp()+1e-16L*m);return t;}
T inverse(const T&a){LD s=a.amp(),c=fabsl(a.c);
 if(c<=1.00000001L*s||c<1e-60L)throw std::runtime_error("reciprocal crosses zero");
 T delta=a;delta.c=0;LD y=1/a.c;T t=T(y)+T(-y*y)*delta;
 t.r=up(t.r+(s*s)/(c*c*(c-s))+1e-16L*(fabsl(y)+y*y*s));return t;}
T operator/(const T&a,const T&b){return a*inverse(b);}
using Vec=std::array<T,3>;using Mat=std::array<Vec,3>;
Vec add(Vec a,const Vec&b){for(int i=0;i<3;i++)a[i]=a[i]+b[i];return a;}
Vec mul(const Vec&a,const T&k){return {a[0]*k,a[1]*k,a[2]*k};}
Vec cross(const Vec&a,const Vec&b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
T dot(const Vec&a,const Vec&b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
Vec mv(const Mat&m,const Vec&v){return {dot(m[0],v),dot(m[1],v),dot(m[2],v)};}
Mat tr(const Mat&m){Mat a;for(int i=0;i<3;i++)for(int j=0;j<3;j++)a[i][j]=m[j][i];return a;}
Mat mm(const Mat&a,const Mat&b){Mat c,bt=tr(b);for(int i=0;i<3;i++)for(int j=0;j<3;j++)c[i][j]=dot(a[i],bt[j]);return c;}
Mat eye(){Mat a{};for(int i=0;i<3;i++)a[i][i]=1;return a;}
using V8=std::array<T,8>;using M8=std::array<V8,8>;
using Num=Eigen::Matrix<LD,8,8>;using Col=Eigen::Matrix<LD,8,1>;
V8 solve(const M8&m,const V8&b){
 Num cm;Col cb;for(int i=0;i<8;i++){cb(i)=b[i].c;for(int j=0;j<8;j++)cm(i,j)=m[i][j].c;}
 Num Y=cm.inverse();Col x0=Y*cb;V8 x;for(int i=0;i<8;i++){x[i].c=x0[i];
 for(int k=0;k<n;k++){LD v=0;for(int j=0;j<8;j++){LD u=b[j].l[k];for(int h=0;h<8;h++)u-=m[j][h].l[k]*x0[h];v+=Y(i,j)*u;}x[i].l[k]=v;}}
 // Use the computed affine solution only as a guess. Enclose the actual residual using it literally.
 V8 res;for(int i=0;i<8;i++){T v=b[i];for(int j=0;j<8;j++)v=v-m[i][j]*x[j];res[i]=v;}
 Num E;Col rr;
 for(int i=0;i<8;i++){T pre;for(int j=0;j<8;j++)pre=pre+T(Y(i,j))*res[j];rr(i)=up(fabsl(pre.c)+pre.amp());
 for(int j=0;j<8;j++){T err(i==j?1:0);for(int k=0;k<8;k++)err=err-T(Y(i,k))*m[k][j];E(i,j)=up(fabsl(err.c)+err.amp());}}
 LD gamma=up(E.rowwise().sum().maxCoeff());if(gamma>=.999999L)throw std::runtime_error("preconditioner not contractive");
 Col radius=Col::Constant(up(rr.maxCoeff()/(1-gamma)));
 for(int k=0;k<5;k++){Col next=rr+E*radius;for(int i=0;i<8;i++)radius[i]=up(next[i]);}
 for(int i=0;i<8;i++)x[i].r=up(x[i].r+radius[i]);return x;
}
struct Model{
 int parent[8];Vec axis[8],pos[8],ipos[8],inertia[8],gravity;T mass[8],kp[8],kd[8],q0[8],ref[8],sol[5],tc,zeta,diag,h,sin0[6],cos0[6];Mat rot[8],irot[8];LD G[n][n],D[n],A[n][n],W[n][n],rad,rho;
 void load(const char*file){
 std::ifstream f(file);auto num=[&](){double d;if(!(f>>d)||!std::isfinite(d))throw std::runtime_error("bad model");return (LD)d;};
 auto bound=[&](){LD lo=num(),hi=num();T t((lo+hi)/2);t.r=up(std::max(t.c-lo,hi-t.c));return t;};
 for(auto&i:parent)i=(int)num();for(auto ar:{axis,pos,ipos})for(int i=0;i<8;i++)for(auto&x:ar[i])x=num();
 for(auto&x:mass)x=num();for(auto&v:inertia)for(auto&x:v)x=num();
 for(auto ar:{rot,irot})for(int i=0;i<8;i++)for(auto&v:ar[i])for(auto&x:v)x=bound();
 for(int i=0;i<6;i++){sin0[i]=bound();cos0[i]=bound();}
 for(auto&x:gravity)x=num();for(auto a:{kp,kd,q0,ref})for(int i=0;i<8;i++)a[i]=num();
 for(auto&x:sol)x=num();tc=num();zeta=num();diag=num();h=num();
 for(auto&v:G)for(auto&x:v)x=num();for(auto&x:D)x=num();
 for(auto a:{A,W})for(int i=0;i<n;i++)for(auto&x:a[i])x=num();rad=num();rho=num();}
};
struct Frame{Mat rot=eye();Vec w{},alpha{},a{};std::array<Vec,8> jv{},jw{};};
struct Result{LD cost, margin, scale, support_a;};
Result cell(const Model&m,LD lo,LD hi){
 LD mid=(lo+hi)/2,span=up(std::max(mid-lo,hi-mid)); LD ma=(lo>0?lo:(hi<0?-hi:0));LD cap=up(sqrtl(std::max((LD)0,1-ma*ma)+1e-17L));
 LD mid2=(lower2+upper2)/2, span2=up(std::max(mid2-lower2,upper2-mid2));
 LD ma2=splitAxis>=1?(lower2>0?lower2:(upper2<0?-upper2:0)):0;
 cap=up(sqrtl(std::max((LD)0,1-ma*ma-ma2*ma2)+1e-17L));
 std::array<T,n> z{};
 for(int i=0;i<n;i++){z[i].c=m.G[i][0]*mid+(splitAxis>=1?m.G[i][splitAxis]*mid2:0);z[i].l[0]=m.G[i][0]*span;LD mag=fabsl(m.G[i][0]*mid)+(splitAxis>=1?fabsl(m.G[i][splitAxis]*mid2):0)+fabsl(z[i].l[0]);
 for(int k=1;k<n;k++){z[i].l[k]=m.G[i][k]*(k==splitAxis?span2:cap);mag+=fabsl(z[i].l[k]);}z[i].r=up(mag*1e-16L);}
 Frame frames[8],world;M8 M{};V8 bias{},free{},rhs{};T J[8]={0,0,0,0,0,0,1,1};
 for(int j=0;j<8;j++){Frame f=m.parent[j]<0?world:frames[m.parent[j]];Mat base=mm(f.rot,m.rot[j]);Vec ax=mv(base,m.axis[j]),lever=mv(f.rot,m.pos[j]);Vec w=f.w,al=f.alpha;
 if(j>=6)lever=add(lever,mul(ax,m.q0[j]+z[j]));
 Vec ao=add(add(f.a,cross(al,lever)),cross(w,cross(w,lever)));
 if(j>=6)ao=add(ao,mul(cross(w,ax),T(2)*z[8+j]));
 for(int i=0;i<8;i++)f.jv[i]=add(f.jv[i],cross(f.jw[i],lever));
 if(j<6){T delta=z[j];if(j==0)delta=T(0);T sn=m.sin0[j]+m.cos0[j]*delta,cs=m.cos0[j]-m.sin0[j]*delta;LD u=up(fabsl(delta.c)+delta.amp());sn.r=up(sn.r+u*u/2);cs.r=up(cs.r+u*u/2);
 Mat Q=eye();Q[0][0]=Q[1][1]=cs;Q[1][0]=m.axis[j][2]*sn;Q[0][1]=-Q[1][0];
 f.rot=mm(base,Q);f.jw[j]=ax;f.w=add(w,mul(ax,z[8+j]));f.alpha=add(al,mul(cross(w,ax),z[8+j]));}
 else{f.rot=base;f.jv[j]=ax;}
 f.a=ao;frames[j]=f;Vec rc=mv(f.rot,m.ipos[j]);Mat rt=tr(mm(f.rot,m.irot[j]));
 Vec acc=add(add(ao,cross(f.alpha,rc)),cross(f.w,cross(f.w,rc)));
 Vec force=mul(add(acc,mul(m.gravity,T(-1))),m.mass[j]); Vec om=mv(rt,f.w),alpha=mv(rt,f.alpha),im{},ial{};
 for(int t=0;t<3;t++){im[t]=om[t]*m.inertia[j][t];ial[t]=alpha[t]*m.inertia[j][t];}
 Vec torque=add(ial,cross(om,im));Vec jvc[8],jwp[8];
 for(int i=0;i<8;i++){jvc[i]=add(f.jv[i],cross(f.jw[i],rc));jwp[i]=mv(rt,f.jw[i]);
 bias[i]=bias[i]+dot(jvc[i],force)+dot(jwp[i],torque);}
 for(int i=0;i<8;i++)for(int k=0;k<=i;k++){
 T v=m.mass[j]*dot(jvc[i],jvc[k]);for(int t=0;t<3;t++)v=v+m.inertia[j][t]*jwp[i][t]*jwp[k][t];M[i][k]=M[i][k]+v;}
 }
 for(int i=0;i<8;i++){for(int k=i+1;k<8;k++)M[i][k]=M[k][i];free[i]=m.kp[i]*(m.ref[i]-m.q0[i]-z[i])-m.kd[i]*z[8+i]-bias[i];}
 T e=m.q0[6]+m.q0[7]+(z[6]+z[7]),ed=z[14]+z[15],imp=m.sol[0]+(m.sol[1]-m.sol[0])*T(2)*e*e/(m.sol[2]*m.sol[2]);
 T rr=(T(1)-imp)*m.diag/imp,di=inverse(rr);
 T tb=m.sol[1]*m.tc;T aref=-T(2)*ed/tb-imp*e/(tb*tb*m.zeta*m.zeta);
 M8 K=M,H=M;
 for(int i=0;i<8;i++){rhs[i]=free[i]+J[i]*aref*di;H[i][i]=H[i][i]+m.h*m.kd[i];for(int j=0;j<8;j++)K[i][j]=K[i][j]+J[i]*J[j]*di;}
 V8 w1=solve(K,rhs);T lam=(aref-w1[6]-w1[7])*di;
 for(int i=0;i<8;i++)rhs[i]=free[i]+J[i]*lam;
 V8 acc=solve(H,rhs);std::array<T,n> image,rem;
 for(int i=0;i<8;i++){T v=z[i+8]+m.h*acc[i];image[i]=z[i]+m.h*v;image[8+i]=v;image[16+i]=w1[i];}
 // Remainder relative to the same finite Jacobian used by the exact Schur certificate.
 LD absrem[n],peak=0;
 for(int i=0;i<n;i++){T v=image[i];for(int k=0;k<n;k++)v=v-T(m.A[i][k])*z[k];rem[i]=v/T(m.D[i]);absrem[i]=up(fabsl(rem[i].c)+rem[i].amp());peak=std::max(peak,absrem[i]);}
 LD cost=0;for(int i=0;i<n;i++)for(int j=0;j<n;j++)cost+=fabsl(m.W[i][j])*absrem[i]*absrem[j];
 cost=up(cost);LD budget=(1-m.rho*m.rho)*m.rad*m.rad;
 std::cout<<"OK "<<std::nextafter((double)cost,INFINITY);
 for(int i=0;i<n;i++)std::cout<<" "<<std::nextafter((double)absrem[i],INFINITY);
 for(auto v:{w1,acc})for(int i=0;i<8;i++)std::cout<<" "<<std::nextafter((double)up(fabsl(v[i].c)+v[i].amp()),INFINITY);
 std::cout<<std::endl;
 return {cost,budget-cost,peak,up(fabsl(acc[0].c)+acc[0].amp())};
}
int main(int argc,char**argv){if(argc!=2)return 2;Model m;m.load(argv[1]);double l,h,rscale;std::cout<<std::setprecision(17);
 while(std::cin>>l>>h>>rscale>>splitAxis>>lower2>>upper2){try{Model local=m;for(auto& row:local.G)for(auto& g:row)g*=rscale;local.rad*=rscale;cell(local,l,h);}
 catch(const std::exception&e){std::cout<<"UNKNOWN "<<e.what()<<std::endl;}}}
