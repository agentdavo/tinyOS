// SPDX-License-Identifier: MIT OR Apache-2.0
// Batched active-set condensation of c44_contact.py. N, radians, mm and MPa.
#include <cmath>
#include <algorithm>
#include <vector>
#include <array>
#include <omp.h>
using namespace std;
constexpr double pi=3.141592653589793,px=11.65,pz=36.5,sl=.1227845609029046;
constexpr int N=MERID,M=SIDE,L=N*M,LD=2*L+4;
using Vec=array<double,L>;
struct Cell {double xx,xz,zx,zz,h;};
struct Grid {
    const double *D,*grid;
    vector<Cell> mat;
    Grid(const double*d,const double*g,const double*k):D(d),grid(g),mat(L*L){
        for(int i=0;i<L;i++)for(int j=0;j<L;j++)
            mat[i*L+j]={D[i*LD+j],D[i*LD+L+j],D[(L+i)*LD+j],D[(L+i)*LD+L+j],
                          k[abs(i/M-j/M)*M+abs(i%M-j%M)]};
    }
};
inline void elim(double* a,int h,int w,int b,bool pivot){
    for(int i=0;i<h;i++){
        double *p=a+i*w;
        if(pivot){
            int k=i;
            for(int u=i+1;u<h;u++)if(abs(a[u*w+i])>abs(a[k*w+i]))k=u;
            if(i!=k) for(int j=i;j<h+b;j++)swap(p[j],a[k*w+j]);
        }
        double inv=1./p[i];
        for(int j=i+1;j<h+b;j++)p[j]*=inv;
        for(int r=i+1;r<h;r++){
            double *q=a+r*w;
            double f=q[i];
            #pragma omp simd
            for(int j=i+1;j<h+b;j++)q[j]-=f*p[j];
        }
    }
    for(int i=h-1;i>=0;i--)for(int k=0;k<b;k++){
        double v=0;
        for(int j=i+1;j<h;j++)v+=a[i*w+j]*a[j*w+h+k];
        a[i*w+h+k]-=v;
    }
}
struct Jaw {
    Vec R0,Z0,X,az,rx,rz,cx,cz,last,c,s,H,P,hx,f,freegap,tr,ang,dr,dz,gap;
    array<int,L> ids;
    array<bool,L> on,inside;
    double mu,mc,mp,mg,spin,own,R,pinX,pinZ,dirX,dirY,area,Fx,Fz,B,T,tilt,q;
    double A[3][4];
    int n;
    void init(const Grid&G,const double *row,const double *initial,int j,const double *profile,double err){
        mu=row[0];mc=tan(7*pi/180+atan(row[15]));mp=row[16];mg=row[17];
        spin=row[1];R=row[6];own=err*((int(row[12])>>j)&1);
        pinX=initial[3];pinZ=initial[4];dirX=cos(j*pi/3);dirY=sin(j*pi/3);
        area=G.grid[5];
        for(int i=0;i<L;i++){
            const double *p=G.grid+6*i;
            az[i]=p[2];R0[i]=p[0]-profile[i]*p[3];Z0[i]=p[1]-profile[i]*p[4];
            X[i]=R0[i]*cos(az[i]);rx[i]=cos(az[i])*(Z0[i]-pz);rz[i]=px-X[i];
            double a=j*pi/3+az[i];
            double b=row[3]+(row[14]>.5?.025*cos(row[14]*a+row[11]):0);
            double g=row[4]+(row[13]>.5?.025*cos(row[13]*a+row[10]):0);
            double l=row[5]+(row[8]>.5?.015*cos(row[8]*a+row[9]):0);
            double e=b+row[7]/sqrt(3.);
            for(int k=0;k<15;k++)e=b+(row[7]+1-sqrt(1-(e-g+1)*(e-g+1)))/sqrt(3.);
            cx[i]=g-R;
            cz[i]=l+1+sqrt(1-(e-g+1)*(e-g+1))-sqrt(R*R-(e-cx[i])*(e-cx[i]));
            last[i]=acos((e-cx[i])/R);
            dr[i]=initial[1];dz[i]=initial[2];geom(i);
            on[i]=inside[i]&&abs((i/M+.5)*pi/2/N-initial[0])<.23;
        }
    }
    inline void geom(int i){
        double x=R0[i]+dr[i]-cx[i],z=Z0[i]+dz[i]-cz[i],r=sqrt(x*x+z*z);
        c[i]=x/r;s[i]=z/r;ang[i]=atan2(z,x);inside[i]=ang[i]>=0&&ang[i]<=last[i];
        hx[i]=c[i]+mu*s[i]; H[i]=hx[i]*cos(az[i]); P[i]=s[i]-mu*c[i];
        freegap[i]=R-r+dr[i]*c[i]+dz[i]*s[i];
        tr[i]=rx[i]*c[i]+rz[i]*s[i];
    }
    vector<double> buf;
    bool block(const Grid&G){
        n=0;for(int i=0;i<L;i++)if(on[i])ids[n++]=i;
        if(!n)return false;
        int w=n+4; buf.resize(n*w);
        const double *dc=G.D+2*L*LD;
        for(int a=0;a<n;a++){
            int i=ids[a];double *v=&buf[a*w];auto K=&G.mat[i*L];
            double co=c[i],si=s[i];
            for(int k=0;k<n;k++){
                int b=ids[k];auto &d=K[b];
                v[k]=(co*d.xx+si*d.zx)*hx[b]+(co*d.xz+si*d.zz)*P[b]+d.h;
            }
            auto proj=[&](int m){return co*dc[m*LD+i]+si*dc[m*LD+L+i];};
            v[n]=-freegap[i]-12*proj(2)+spin*proj(3);
            v[n+1]=si;v[n+2]=tr[i];v[n+3]=proj(0)+mc*proj(1);
        }
        elim(buf.data(),n,w,4,false);
        double norm=hypot(pinX,pinZ),ux=pinX/norm,uz=pinZ/norm;
        double side=copysign(mg*(1+4./21),pinX-349*spin);
        double W=114.15*spin,pin=12-W;
        auto cam=[&](int i){return dc[i]+sl*dc[LD+i];};
        A[0][0]=own+(side*(pin-349*spin)-1900)/6500;A[0][1]=1;A[0][2]=0;A[0][3]=(-mc-side)/6500;
        A[1][0]=-12*cam(2*L+2)+spin*cam(2*L+3);A[1][1]=sl;A[1][2]=-22+sl*(px-4.1);A[1][3]=cam(2*L)+mc*cam(2*L+1);
        A[2][0]=12*8.6-W*7.26534446+1.9*mp*ux*pin;A[2][1]=0;A[2][2]=0;A[2][3]=-(22+(4.1-px)*mc)-1.9*mp*(ux+uz*mc);
        for(int k=0;k<n;k++){
            int i=ids[k];
            double J[]={(P[i]+side*H[i])/6500,-cam(i)*hx[i]-cam(i+L)*P[i],
                         (pz-Z0[i])*H[i]+(X[i]-px)*P[i]+1.9*mp*(ux*H[i]+uz*P[i])};
            for(int u=0;u<3;u++)for(int j=0;j<4;j++)A[u][j]+=J[u]*buf[k*w+n+j];
        }
        return true;
    }
    double update(const Grid&G,double *y,double u,int &changes,double relax){
        q=y[0];tilt=y[1];B=y[2];Fx=Fz=0;T=1900+6500*(u-q-own);
        const double *dc=G.D+2*L*LD;
        auto base=[&](int i){return B*(dc[i]+mc*dc[LD+i])-12*dc[2*LD+i]+spin*dc[3*LD+i];};
        Vec dx,dz1,holder{};
        for(int i=0;i<L;i++){dx[i]=base(i)+tilt*rx[i];dz1[i]=base(i+L)+q+tilt*rz[i];}
        f.fill(0);
        for(int k=0;k<n;k++){
            int i=ids[k]; double *v=&buf[k*(n+4)+n];
            double a=f[i]=v[0]+q*v[1]+tilt*v[2]+B*v[3];
            Fx+=a*H[i];Fz+=a*P[i];
            auto K=&G.mat[i*L];double fx=a*hx[i],fz=a*P[i];
            #pragma omp simd
            for(int j=0;j<L;j++){
                dx[j]-=fx*K[j].xx+fz*K[j].zx;
                dz1[j]-=fx*K[j].xz+fz*K[j].zz;
                holder[j]+=a*K[j].h;
            }
        }
        double x1=Fx+12-114.15*spin-B,z1=Fz-mc*B;
        double err=hypot(x1-pinX,z1-pinZ)*.000001;
        pinX=x1;pinZ=z1;
        for(int i=0;i<L;i++){
            gap[i]=freegap[i]-c[i]*dx[i]-s[i]*dz1[i]+holder[i];
            double e=max(abs(dx[i]-dr[i]),abs(dz1[i]-dz[i]));
            err=max(err,e);
            dr[i]+=relax*(dx[i]-dr[i]);dz[i]+=relax*(dz1[i]-dz[i]);
            geom(i);
            bool next=inside[i]&&f[i]-gap[i]/G.mat[0].h>1e-7;
            changes+=(on[i]!=next);on[i]=next;
        }
        return err;
    }
    void write(double *z){
        double pressure=0,upper=0,lower=0,side=0,clear=9,edge=0,cent=0,normal=0,close=0,penetration=0;
        for(int i=0;i<L;i++)if(inside[i]){
            double p=f[i]/area;
            if(i+M>=L||!inside[i+M]){upper=max(upper,p);edge+=f[i];}
            if(i<M||!inside[i-M])lower=max(lower,p);
            if(i%M==0||i%M==M-1)side=max(side,p);
            pressure=max(pressure,p);
            if(f[i]>1e-6)clear=min(clear,R*(last[i]-ang[i]));
            if(R*(last[i]-ang[i])<.05)close+=f[i];
            cent+=az[i]*R0[i]*f[i];normal+=f[i];
            penetration=max(penetration,-gap[i]);
        }
        double out[]={Fz,Fx,T,B,normal,pressure,upper,lower,side,clear,edge,close,cent/normal,q,tilt,penetration};
        copy(out,out+16,z);
    }
};
extern "C" __declspec(dllexport) void batch(int count,int threads,const double *D,const double *grid,const double *K,
                               const double *rows,const double *seeds,const double *profiles,const int *which,double own,double *res){
    Grid G(D,grid,K);
    #pragma omp parallel num_threads(threads)
    {
        vector<Jaw> jaws(6);
        #pragma omp for schedule(dynamic,4)
        for(int r=0;r<count;r++){
            const double *row=rows+r*18;double *v=res+r*102;
            for(int j=0;j<6;j++)jaws[j].init(G,row,seeds+r*30+j*5,j,profiles+which[r]*L,own);
            v[0]=-1;
            for(int it=0;it<65;it++){
                double A[22][23]={};bool ok=true;
                A[18][18]=1750+6*6500;A[19][19]=270;A[20][20]=A[21][21]=552-10*row[1];
                A[18][22]=11700*row[2]-11400;A[19][22]=2300*row[2];
                for(int j=0;j<6;j++){
                    auto &g=jaws[j];int h=3*j;
                    if(!g.block(G)){ok=false;break;}
                    for(int u=0;u<3;u++){
                        A[h+u][22]=-g.A[u][0];
                        for(int k=0;k<3;k++)A[h+u][h+k]=g.A[u][k+1];
                    }
                    A[h][18]=-1;A[h+1][19]=-sl;A[h+1][20]=-g.dirX;A[h+1][21]=-g.dirY;
                    A[18][h]=-6500;A[18][22]+=6500*g.own;
                    A[19][h+2]=g.mc;A[20][h+2]=g.dirX;A[21][h+2]=g.dirY;
                }
                if(!ok)break;
                elim(&A[0][0],22,23,1,true);
                int changes=0;double err=0;
                for(int j=0;j<6;j++){
                    double y[]={A[j*3][22],A[j*3+1][22],A[j*3+2][22]};
                    err=max(err,jaws[j].update(G,y,A[18][22],changes,it<14?1.:.55));
                }
                if((!changes&&err<1.e-7)||it==64){
                    v[0]=it==64?-65:it+1;v[1]=err;for(int j=0;j<4;j++)v[2+j]=A[18+j][22];
                    for(int j=0;j<6;j++)jaws[j].write(v+6+16*j);
                    break;
                }
            }
        }
    }
}
