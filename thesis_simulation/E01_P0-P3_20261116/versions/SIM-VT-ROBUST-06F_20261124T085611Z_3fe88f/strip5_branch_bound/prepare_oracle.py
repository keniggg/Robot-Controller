"""Extend the pinned real 06E Taylor kernel to two correlated latent coordinates and individual ranges."""
from pathlib import Path
import hashlib,json,subprocess
HERE=Path(__file__).resolve().parent
E=next(HERE.parents[1].glob('SIM-VT-ROBUST-06E_20261124T065303Z_32d678'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
src=E/'interval_branch_bound/taylor.cpp'; s=src.read_text()
assert f'{sha(src)}  interval_branch_bound/taylor.cpp' in (E/'SHA256SUMS').read_text().splitlines()
def rep(a,b):
    global s
    assert s.count(a)==1,a
    s=s.replace(a,b)
rep('constexpr int n=24;', 'constexpr int n=24; int splitAxis=-1; LD lower2=-1, upper2=1;')
rep('for(int i=1;i<n;i++)v+=l[i]*l[i]; return up(fabsl(l[0])+sqrtl(up(v)));','for(int i=1;i<n;i++)if(i!=splitAxis)v+=l[i]*l[i]; return up(fabsl(l[0])+(splitAxis>=1?fabsl(l[splitAxis]):0)+sqrtl(up(v)));')
rep('std::array<T,n> z{};', '''LD mid2=(lower2+upper2)/2, span2=up(std::max(mid2-lower2,upper2-mid2));
 LD ma2=splitAxis>=1?(lower2>0?lower2:(upper2<0?-upper2:0)):0;
 cap=up(sqrtl(std::max((LD)0,1-ma*ma-ma2*ma2)+1e-17L));
 std::array<T,n> z{};''')
rep('z[i].c=m.G[i][0]*mid;','z[i].c=m.G[i][0]*mid+(splitAxis>=1?m.G[i][splitAxis]*mid2:0);')
rep('LD mag=fabsl(z[i].c)+fabsl(z[i].l[0]);','LD mag=fabsl(m.G[i][0]*mid)+(splitAxis>=1?fabsl(m.G[i][splitAxis]*mid2):0)+fabsl(z[i].l[0]);')
rep('z[i].l[k]=m.G[i][k]*cap;','z[i].l[k]=m.G[i][k]*(k==splitAxis?span2:cap);')
rep('return {cost,budget-cost,peak,up(fabsl(acc[0].c)+acc[0].amp())};','''std::cout<<"OK "<<std::nextafter((double)cost,INFINITY);
 for(int i=0;i<n;i++)std::cout<<" "<<std::nextafter((double)absrem[i],INFINITY);
 for(auto v:{w1,acc})for(int i=0;i<8;i++)std::cout<<" "<<std::nextafter((double)up(fabsl(v[i].c)+v[i].amp()),INFINITY);
 std::cout<<std::endl;
 return {cost,budget-cost,peak,up(fabsl(acc[0].c)+acc[0].amp())};''')
rep('while(std::cin>>l>>h>>rscale)', 'while(std::cin>>l>>h>>rscale>>splitAxis>>lower2>>upper2)')
rep('auto r=cell(local,l,h);std::cout<<"OK "<<std::nextafter((double)r.cost,INFINITY)<<" "<<(double)r.scale<<" "<<std::nextafter((double)r.support_a,INFINITY)<<std::endl;', 'cell(local,l,h);')
cpp=HERE/'tail_oracle.cpp';cpp.write_text(s)
opt=['-O2','-std=c++17','-fno-fast-math','-ffp-contract=off','-I/usr/include/eigen3']
binary=HERE/'tail_oracle'
subprocess.run(['g++',*opt,str(cpp),'-o',str(binary)],check=True)
(HERE/'oracle_build.json').write_text(json.dumps({'parent_source':str(src),'parent_sha256':sha(src),'cpp_sha256':sha(cpp),'binary_sha256':sha(binary),'compiler':subprocess.check_output(['g++','--version'],text=True).splitlines()[0],'options':opt,'model_sha256':sha(E/'interval_branch_bound/model_A.dat'),'native_integrations':0},indent=2)+'\n')
