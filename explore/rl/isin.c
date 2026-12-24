// Isinlar eksenlere paralel kutulara ve z=0 zeminine carpiyor mu. f: 0..1 yol orani, carpmazsa 1.
// s: ortak baslangic degil, isin basina baslangic (nose+0.12 d); e: bitis. n isin, m kutu (lo,hi).
#include <math.h>
void isin(const float*restrict ox,const float*restrict oy,const float*restrict oz,
          const float*restrict dx,const float*restrict dy,const float*restrict dz,int n,
          const float*lo,const float*hi,int m,float cx,float cy,float range,float*restrict f){
  for(int i=0;i<n;i++){ float t=dz[i]<0?-oz[i]/dz[i]:2.f; f[i]=(t>=0&&t<1.f)?t:1.f; }
  for(int k=0;k<m;k++){
    float ax=lo[3*k],ay=lo[3*k+1],az=lo[3*k+2],bx=hi[3*k],by=hi[3*k+1],bz=hi[3*k+2];
    float gx=fmaxf(fmaxf(ax-cx,cx-bx),0),gy=fmaxf(fmaxf(ay-cy,cy-by),0);
    if(gx*gx+gy*gy>range*range) continue;
    for(int i=0;i<n;i++){
      float ix=1.f/dx[i],iy=1.f/dy[i],iz=1.f/dz[i];
      float a=(ax-ox[i])*ix,b=(bx-ox[i])*ix,c=(ay-oy[i])*iy,d=(by-oy[i])*iy,g=(az-oz[i])*iz,h=(bz-oz[i])*iz;
      float t0=a<b?a:b,t1=a<b?b:a,u0=c<d?c:d,u1=c<d?d:c,v0=g<h?g:h,v1=g<h?h:g;
      float in=t0>u0?t0:u0; in=in>v0?in:v0; float out=t1<u1?t1:u1; out=out<v1?out:v1;
      f[i]=(in<=out&&in>=0.f&&in<f[i])?in:f[i];
    }
  }
}
