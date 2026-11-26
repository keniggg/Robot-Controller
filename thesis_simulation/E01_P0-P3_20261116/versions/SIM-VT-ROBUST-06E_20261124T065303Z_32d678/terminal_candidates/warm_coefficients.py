"""Materialize the inherited coupled ideal coefficient model at radius 1/32, before any linear solve."""
from base import *
import subprocess
def main():
 src=E/'interval_branch_bound/taylor.cpp';s=src.read_text()
 anchor=' M8 K=M,H=M;'
 assert s.count(anchor)==1
 extra=r''' auto emit=[](const char*tag,int i,int j,const T& a){
 LD e=a.amp(); std::cout<<tag<<" "<<i<<" "<<j<<" "<<std::nextafter((double)(a.c-e),-INFINITY)<<" "<<std::nextafter((double)(a.c+e),INFINITY)<<"\n";};
 for(int i=0;i<8;i++){for(int j=0;j<8;j++)emit("M",i,j,M[i][j]);emit("free",i,0,free[i]);emit("warm",i,0,z[16+i]);}emit("R",0,0,rr);emit("aref",0,0,aref);
 return {0,0,0,0};
'''
 dst=T/'warm_coefficients.cpp';dst.write_text(s.replace(anchor,extra+anchor))
 exe=T/'warm_coefficients';subprocess.run(['g++','-O2','-std=c++17','-fno-fast-math','-ffp-contract=off','-I/usr/include/eigen3',str(dst),'-o',str(exe)],check=True)
 r=subprocess.run([str(exe),str(E/'interval_branch_bound/model_A.dat')],input='-1 1 0.03125\n',capture_output=True,text=True,check=True)
 rows=[]
 for line in r.stdout.splitlines():
  if line.startswith('OK '):continue
  tag,i,j,lower,upper=line.split();rows.append(dict(quantity=tag,i=int(i),j=int(j),lower=float(lower),upper=float(upper)))
 assert len(rows)==82
 table(T/'warm_model_coefficients.csv',rows)
 save(T/'warm_coefficients_identity.json',dict(template=sha(src),model=sha(E/'interval_branch_bound/model_A.dat'),frozen_generator=sha(E/'interval_branch_bound/generators.json'),generated=sha(dst),binary=sha(exe),scope='full correlated 24D real model A_R/32; constants outward; binary native model transfer separate'))
if __name__=='__main__':main()
