// CPU forward-only adaptation of the vendored GraspNet PointNet2 CUDA loops.
// Sampling/ball query/interpolation: Copyright (c) Facebook, Inc. and affiliates,
// MIT license retained in the downloaded upstream source package.
// Cylinder query: original author chenxi-wang, GraspNet license retained.
// No network architecture, weights, candidate score or task gate is changed.
// CUDA/CPU numerical equivalence is a separate unperformed qualification.
#include <algorithm>
#include <vector>
#include <cmath>

extern "C" {
void cpu_fps(int b, int n, int m, const float* xyz, int* out) {
  int threads = 1;
  while (threads * 2 <= std::min(n, 512)) threads *= 2;
  for (int batch=0; batch<b; ++batch) {
    const float* p=xyz+batch*n*3; int* idx=out+batch*m;
    std::vector<float> temp(n, 1e10f), best(threads);
    std::vector<int> besti(threads);
    int old=0; idx[0]=0;
    for (int j=1; j<m; ++j) {
      std::fill(best.begin(), best.end(), -1.f);
      std::fill(besti.begin(), besti.end(), 0);
      const float x=p[old*3], y=p[old*3+1], z=p[old*3+2];
      for (int k=0; k<n; ++k) {
        const float a=p[k*3],c=p[k*3+1],d=p[k*3+2];
        if (a*a+c*c+d*d<=1e-3f) continue;
        const float dx=a-x,dy=c-y,dz=d-z;
        const float v=std::min(dx*dx+dy*dy+dz*dz,temp[k]);
        temp[k]=v; const int tid=k%threads;
        if (v>best[tid]) { best[tid]=v; besti[tid]=k; }
      }
      // Preserve upstream strided-thread tie order and strict comparisons.
      for (int half=threads/2; half; half/=2)
        for (int tid=0;tid<half;++tid)
          if (best[tid+half]>best[tid]) {
            best[tid]=best[tid+half]; besti[tid]=besti[tid+half];
          }
      old=besti[0]; idx[j]=old;
    }
  }
}

void cpu_query(int b,int n,int m,int samples,float radius,float hmin,float hmax,
               const float* center,const float* xyz,const float* rotations,int* out) {
  const float radius2=radius*radius;
  for (int batch=0;batch<b;++batch) for (int j=0;j<m;++j) {
    const float* q=center+(batch*m+j)*3;
    const float* rot=rotations ? rotations+(batch*m+j)*9 : nullptr;
    int* idx=out+(batch*m+j)*samples; int count=0;
    for (int k=0;k<n && count<samples;++k) {
      const float* p=xyz+(batch*n+k)*3;
      const float x=p[0]-q[0],y=p[1]-q[1],z=p[2]-q[2];
      bool inside;
      if (rot) {
        const float a=rot[0]*x+rot[3]*y+rot[6]*z;
        const float c=rot[1]*x+rot[4]*y+rot[7]*z;
        const float d=rot[2]*x+rot[5]*y+rot[8]*z;
        inside=c*c+d*d<radius2 && a>hmin && a<hmax;
      } else inside=x*x+y*y+z*z<radius2;
      if (inside) {
        if (!count) std::fill(idx,idx+samples,k);
        idx[count++]=k;
      }
    }
  }
}

void cpu_three_nn(int b,int n,int m,const float* unknown,const float* known,
                  float* dist,int* idx) {
  for (int batch=0;batch<b;++batch) for (int j=0;j<n;++j) {
    const float* p=unknown+(batch*n+j)*3;
    double best[3]={1e40,1e40,1e40};int ids[3]={0,0,0};
    for (int k=0;k<m;++k) {
      const float* q=known+(batch*m+k)*3;
      const float x=p[0]-q[0],y=p[1]-q[1],z=p[2]-q[2];
      const float d=x*x+y*y+z*z;
      for (int s=0;s<3;++s) if (d<best[s]) {
        for (int t=2;t>s;--t) {best[t]=best[t-1];ids[t]=ids[t-1];}
        best[s]=d;ids[s]=k;break;
      }
    }
    for (int s=0;s<3;++s) {dist[(batch*n+j)*3+s]=best[s];idx[(batch*n+j)*3+s]=ids[s];}
  }
}
}
