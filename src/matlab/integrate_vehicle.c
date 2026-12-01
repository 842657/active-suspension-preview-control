#include "mex.h"
#include <math.h>
#include <string.h>
/* One zero-order hold, sampled dense Fourier road with 160 half-step nodes. */
static double rhs(const double*x,double z,double f,const double*p,double*d){
 double s=p[2]*(x[0]-x[2])+p[3]*(x[1]-x[3]);
 double l=p[5]-p[4]*(x[2]-z);
 d[0]=x[1];d[1]=(f-s)/p[0];d[2]=x[3];d[3]=(s-f+fmax(0,l)-p[5])/p[1];return l;
}
void mexFunction(int nout,mxArray **out,int nin,const mxArray **in){
 if(nin!=5||nout!=2||mxGetM(in[0])!=4||mxGetNumberOfElements(in[2])!=161||mxGetNumberOfElements(in[3])!=6)mexErrMsgTxt("Invalid arguments");
 size_t n=mxGetN(in[0]);if(mxGetNumberOfElements(in[1])!=n)mexErrMsgTxt("Force size");
 const double *f=mxGetPr(in[1]),*z=mxGetPr(in[2]),*p=mxGetPr(in[3]);int sub=(int)mxGetScalar(in[4]);if(sub!=40&&sub!=80)mexErrMsgTxt("Use 40 or 80 substeps");
 int step=160/sub;double dt=.01/sub;
 out[0]=mxDuplicateArray(in[0]);out[1]=mxCreateDoubleMatrix(12,n,mxREAL);
 for(size_t j=0;j<n;j++){
 double*x=mxGetPr(out[0])+4*j,*m=mxGetPr(out[1])+12*j;double a[4],b[4],c[4],d[4],u[4],e[4];m[4]=1e99;
 double run=0,prefix=0;int initial=1;
 for(int h=0;h<sub;h++){int i=h*step;double ds0=x[0]-x[2],tire0=x[2]-z[i];double L=rhs(x,z[i],f[j],p,a);m[3]=fmax(m[3],fabs(x[0]-x[2]));
 for(int k=0;k<4;k++)u[k]=x[k]+.5*dt*a[k];rhs(u,z[i+step/2],f[j],p,b);
 for(int k=0;k<4;k++)u[k]=x[k]+.5*dt*b[k];rhs(u,z[i+step/2],f[j],p,c);
 for(int k=0;k<4;k++)u[k]=x[k]+dt*c[k];rhs(u,z[i+step],f[j],p,d);
 for(int k=0;k<4;k++)x[k]+=dt*(a[k]+2*b[k]+2*c[k]+d[k])/6;
 double R=rhs(x,z[i+step],f[j],p,e),off=0;
 if(L<=0&&R<=0)off=dt;else if((L<=0)!=(R<=0))off=dt*(L<=0?-L/(R-L):-R/(L-R));
 double ds1=x[0]-x[2],tire1=x[2]-z[i+step];
 double tireL=fmax(0,L)-p[5],tireR=fmax(0,R)-p[5];
 m[9]+=.5*dt*(ds0*ds0+ds1*ds1);m[10]+=.5*dt*(tireL*tireL+tireR*tireR);m[11]+=.5*dt*(tire0*tire0+tire1*tire1);
 m[0]+=.5*dt*(a[1]*a[1]+e[1]*e[1]);m[1]+=off;m[2]=fmax(m[2],fmax(fabs(a[1]),fabs(e[1])));m[3]=fmax(m[3],fabs(x[0]-x[2]));m[4]=fmin(m[4],fmin(L,R));
 if(L>0){initial=0;run=0;}run+=off;if(initial)prefix+=off;m[5]=fmax(m[5],run);if(R>0){initial=0;run=0;}m[8]+=(L>0&&R<=0);
 }m[6]=prefix;m[7]=run;
 }}
