// SPDX-License-Identifier: MIT OR Apache-2.0
// Tiled displacement submodel. g++ -O3 -march=native -fopenmp -std=c++17
// Input from mill_voxel_prepare.py. SI-derived units N, mm, MPa.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <vector>
#include <omp.h>
using namespace std;
constexpr int B=8,L=B+1,N=L*L*L, X=448,Y=544,Z=984,S=X*Y;
int start[3]={-436,-352,-624}, stride[3]={1,X,S};
int corner(int a,int x,int xy){return (a&1)+((a>>1)&1)*x+(a>>2)*xy;}
int off[8],step8[8],mat[64];
struct Tet {
    double p[4][3],inv[3][3],u[9],grad[3][9];
    double quality(const double *r) const {
        double sum=1,lo=1;
        for(int i=0;i<3;i++){
            double t=0;
            for(int j=0;j<3;j++) t+=(r[j]-p[0][j])*inv[j][i];
            sum-=t;lo=min(lo,t);
        }
        return min(sum,lo);
    }
};
vector<Tet> tet;
vector<int> tags,id;
struct V {
    double a,b,c;
    V operator+(V v) const{return {a+v.a,b+v.b,c+v.c};}
    V operator-(V v) const{return {a-v.a,b-v.b,c-v.c};}
    V operator*(double s) const{return {a*s,b*s,c*s};}
    double dot(V v) const{return a*v.a+b*v.b+c*v.c;}
    double norm2() const{return dot(*this);}
};
// Stress-free displacement with symmetric gradient alpha * (5 + g*x) I.
// The linear temperature gradient has a compatible quadratic expansion.
// Subtract it per material for PCG and restore motion and spin for output.
bool thermal=false;
double cte(int m){return m==2?12e-6:m==3?20e-6:11.5e-6;}
V expansion(int axis,int m,V pos){
    V r=pos-V{0,185,-600};
    double g=axis==2?1./388:0;
    return (r*(5+g*r.a)-V{.5*g*r.norm2(),0,0})*cte(m);
}
struct Link { V k[3];int d; };
struct Stencil { Link item[27];int count;double scale; };
Stencil st[4][256];
void coefficients(ifstream &in){
    for(int a=0;a<8;a++){off[a]=corner(a,L,L*L); step8[a]=corner(a,X,S);}
    for(int m=1;m<=3;++m){
        double K[8][3][8][3];
        in.read((char*)K,sizeof K);
        for(int mask=1;mask<256;++mask){
            auto &s=st[m][mask];
            for(int dz=-1;dz<=1;dz++)for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                int d=dx+L*(dy+L*dz);
                double w[3][3]={};bool used=false;
                for(int a=0;a<8;a++)if(mask&(1<<a))for(int b=0;b<8;b++)if(off[b]-off[a]==d){
                    used=true;
                    for(int i=0;i<3;i++)for(int j=0;j<3;j++)w[i][j]+=K[a][i][b][j];
                }
                if(!used)continue;
                auto &v=s.item[s.count++];v.d=d;
                for(int i=0;i<3;i++)v.k[i]={w[i][0],w[i][1],w[i][2]};
                if(!d)s.scale=1/w[0][0];
            }
        }
    }
}
struct Row{ int i; const Stencil *s; };
V applyRow(const Row &r,const V *x){
    V t={};
    for(int l=0;l<r.s->count;l++){
        auto &e=r.s->item[l];auto v=x[r.i+e.d];
        t.a+=e.k[0].dot(v);t.b+=e.k[1].dot(v);t.c+=e.k[2].dot(v);
    }
    return t;
}
struct Cell{int n,tag;V pos;};
struct Out { // 24 float32 numbers per material, tile and load
    float tag,axis,count,x,y,z,ux,uy,uz,rx,ry,rz,rotSpread,vmRms,strainRms,vmMax,px,py,pz,work,iterations,residual,unknown,initial;
};
static_assert(sizeof(Out)==24*4);
struct Bin {
    int n=0; V pos={},u={},rot={},peak={};
    double sq=0,vm=0,eps=0,hi=-1,work=0,initial=0;
};
struct Tile {
    V init[3][N],u[N],r[N],p[N],ap[N];
    Row rows[N]; Cell cells[B*B*B]; int count,nr;
    double residual=0;
    void setup(int x0,int y0,int z0,int domain){
        nr=count=0;
        for(int z=0;z<=B;z++)for(int y=0;y<=B;y++)for(int x=0;x<=B;x++){
            const int g=x0+x+X*(y0+y+Y*(z0+z)), n=x+L*(y+L*z);
            double pos[3]={double(start[0]+2*(x0+x)),double(start[1]+2*(y0+y)),double(start[2]+2*(z0+z))};
            int mask=0,k=-1,m=0;bool fixed=x==0||x==B||y==0||y==B||z==0||z==B;
            double best=-1e30;
            for(int a=0;a<8;a++){
                int i=id[g-step8[a]];if(i<0)continue;
                int tag=tags[i],material=mat[tag];
                if(!material){fixed=true;continue;}
                // Independent nodes on opposite faces of unresolved clearance gaps.
                // Coupled mineral and wall seams are tied to the parent field.
                if(tag!=domain){
                    if((domain==6||domain==10||domain==14||domain==15) &&
                       (tag==6||tag==10||tag==14||tag==15))fixed=true;
                    if((domain==11&&tag==16)||(domain==16&&tag==11))fixed=true;
                    continue;
                }
                m=material;mask|=1<<a;
                if(!a && x<B && y<B && z<B)
                    cells[count++]={n,tag,{pos[0]+1,pos[1]+1,pos[2]+1}};
                double q=tet[i].quality(pos);
                if(q>best){best=q;k=i;}
                // Retain parent load and support patches, including free surfaces
                // at the two loaded faces and the spring-supported floor.
                if((tag==12 && pos[2]==120)||(tag==13 && pos[2]==0)||
                   (tag==6 && pos[2]==-600))fixed=true;
            }
            if(!mask)continue;
            auto &e=tet[k];
            for(int a=0;a<3;a++){
                double v[3];
                for(int j=0;j<3;j++){
                    int t=a*3+j;v[j]=e.u[t];
                    for(int d=0;d<3;d++)v[j]+=e.grad[d][t]*(pos[d]-e.p[0][d]);
                }
                init[a][n]={v[0],v[1],v[2]};
                if(thermal)init[a][n]=init[a][n]-expansion(a,m,{pos[0],pos[1],pos[2]});
            }
            if(!fixed)rows[nr++]={n,&st[m][mask]};
        }
    }
    int solve(int axis){
        copy(init[axis],init[axis]+N,u);
        double startNorm=0,beta=0;
        for(int j=0;j<nr;j++){
            auto &row=rows[j];int i=row.i;
            r[i]=applyRow(row,u)*-1;
            p[i]=r[i]*row.s->scale;
            startNorm+=r[i].norm2();beta+=r[i].dot(p[i]);
        }
        int it=0;double norm=startNorm;
        while(norm>max(1e-17,startNorm*1e-10) && it<260){
            double den=0;
            for(int j=0;j<nr;j++){
                auto &row=rows[j];int i=row.i;
                ap[i]=applyRow(row,p);
                den+=p[i].dot(ap[i]);
            }
            if(!(den>0))abort();
            double alpha=beta/den,nb=0;norm=0;
            for(int j=0;j<nr;j++){
                auto &row=rows[j];int i=row.i;
                u[i]=u[i]+p[i]*alpha;
                r[i]=r[i]-ap[i]*alpha;
                double s=r[i].norm2();norm+=s;nb+=s*row.s->scale;
            }
            for(int j=0;j<nr;j++){
                auto &row=rows[j];int i=row.i;
                p[i]=r[i]*row.s->scale+p[i]*(nb/beta);
            }
            beta=nb;it++;
        }
        residual=norm<1e-17?0:sqrt(norm/startNorm);
        for(int j=0;j<nr;j++)p[rows[j].i]={};
        return it;
    }
    void collect(int a,int it,vector<Out> &result){
        Bin bins[64];
        for(int j=0;j<count;j++){
            auto &c=cells[j];auto &b=bins[c.tag];
            V avg={},gx={},gy={},gz={};
            for(int l=0;l<8;l++){
                V v=u[c.n+off[l]];
                avg=avg+v;gx=gx+v*((l&1)?1:-1);gy=gy+v*((l&2)?1:-1);gz=gz+v*((l&4)?1:-1);
            }
            gx=gx*.125;gy=gy*.125;gz=gz*.125;
            V omega=V{gy.c-gz.b,gz.a-gx.c,gx.b-gy.a}*5e5;
            double tr=(gx.a+gy.b+gz.c)/3;
            auto sq=[](double x){return x*x;};
            double dev=sq(gx.a-tr)+sq(gy.b-tr)+sq(gz.c-tr)+.5*(sq(gy.a+gx.b)+sq(gx.c+gz.a)+sq(gz.b+gy.c));
            int m=mat[c.tag];double E=m==1?210000:m==2?42500:70000,nu=m==2?.22:.30;
            double G=E/(2*(1+nu)),vm=6*G*G*dev;
            if(thermal){
                avg=avg+expansion(a,m,c.pos)*8;
                if(a==2)omega=omega+V{0,-(c.pos.c+600),c.pos.b-185}*(1e6*cte(m)/388);
            }
            b.n++;b.pos=b.pos+c.pos;b.u=b.u+avg*125;b.rot=b.rot+omega;
            b.sq+=omega.norm2();b.eps+=2*dev/3*1e12;b.vm+=vm;
            if(vm>b.hi){b.hi=vm;b.peak=c.pos;}
            // Exact u^T K u in N mm for pre- and post-relaxation.
            for(int l=0;l<8;l++){
                Row row={c.n+off[l],&st[m][1<<l]};
                b.work+=u[row.i].dot(applyRow(row,u));
                b.initial+=init[a][row.i].dot(applyRow(row,init[a]));
            }
        }
        for(int tag=0;tag<64;tag++){
            auto &b=bins[tag];if(!b.n)continue;
            double f=1./b.n;auto q=b.pos*f,v=b.u*f,w=b.rot*f;
            Out o{};
            o.tag=tag;o.axis=a;o.count=b.n;o.x=q.a;o.y=q.b;o.z=q.c;
            o.ux=v.a;o.uy=v.b;o.uz=v.c;o.rx=w.a;o.ry=w.b;o.rz=w.c;
            o.rotSpread=sqrt(max(0.,b.sq*f-w.norm2()));o.vmRms=sqrt(b.vm*f);o.strainRms=sqrt(b.eps*f);
            o.vmMax=sqrt(b.hi);o.px=b.peak.a;o.py=b.peak.b;o.pz=b.peak.c;
            o.work=b.work;o.initial=b.initial;o.iterations=it;o.residual=residual;o.unknown=nr;
            result.push_back(o);
        }
    }
};
int main(int argc,char**argv){
    if(argc<2)return 1;
    string stem=argv[1];thermal=stem.size()>=5&&stem.substr(stem.size()-5)=="_warm";ifstream f(stem+".bin",ios::binary);
    bool gpu=argc>2&&string(argv[2])=="--gpu";bool shift=argc>2&&!gpu;for(auto &v:start)v-=shift?8:0;
    int n,t;f.read((char*)&n,4);f.read((char*)&t,4);
    if(!f||t!=17||n>2000000)return 2;
    f.read((char*)mat,t*4);coefficients(f);
    tags.resize(n);tet.resize(n);
    f.read((char*)tags.data(),n*4);f.read((char*)tet.data(),n*sizeof(Tet));if(!f)return 3;
    id.assign(S*Z,-1);
    for(int i=0;i<n;i++){
        auto &e=tet[i];int lo[3],hi[3];
        for(int j=0;j<3;j++){
            double l=1e6,h=-1e6;
            for(auto &q:e.p){l=min(l,q[j]);h=max(h,q[j]);}
            lo[j]=ceil((l-start[j]-1)/2-1e-8);hi[j]=floor((h-start[j]-1)/2+1e-8);
            if(lo[j]<B||hi[j]>=(j==0?X:j==1?Y:Z)-B)return 4;
        }
        for(int z=lo[2];z<=hi[2];z++)for(int y=lo[1];y<=hi[1];y++)for(int x=lo[0];x<=hi[0];x++){
            double r[3]={double(start[0]+2*x+1),double(start[1]+2*y+1),double(start[2]+2*z+1)};
            int &k=id[x+X*y+S*z];if(k<0&&e.quality(r)>=-1e-8)k=i;
        }
    }
    vector<array<int,4>> active;
    long cells=0,interface=0;
    for(int z=B;z<Z-B;z+=B)for(int y=B;y<Y-B;y+=B)for(int x=B;x<X-B;x+=B){
        unsigned occupied=0;
        for(int k=0;k<B;k++)for(int j=0;j<B;j++)for(int i=0;i<B;i++){
            int e=id[x+i+X*(y+j)+S*(z+k)];
            if(e>=0){if(mat[tags[e]]){occupied|=1u<<tags[e];cells++;}else interface++;}
        }
        for(int j=6;j<t;j++)if(occupied&(1u<<j))active.push_back({x,y,z,j});
    }
    cout<<cells<<" solid cubes, "<<interface<<" parent interface cells, "<<active.size()<<" tiles"<<endl;
    if(gpu){
        // Sparse right-hand sides on the 7^3 interior nodes. Record index,
        // stencil ID and the three residual vectors in N. Boundary motion is
        // already included in the residual. K is shared by every tile.
        vector<char> cache(16*1024*1024);
        ofstream data,kern(stem+".kernel",ios::binary);
        data.rdbuf()->pubsetbuf(cache.data(),cache.size());
        data.open(stem+".rhs",ios::binary);
        for(int m=0;m<=3;m++)for(int mask=0;mask<256;mask++){
            auto &s=st[m][mask];
            for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
                float w[12]={};
                for(int l=0;l<s.count;l++)if(s.item[l].d==x+L*(y+L*z))
                    for(int i=0;i<3;i++){
                        V r=s.item[l].k[i];w[i*4]=r.a;w[i*4+1]=r.b;w[i*4+2]=r.c;
                    }
                kern.write((char*)w,sizeof w);
            }
        }
        Tile block{};
        for(auto b:active){
            block.setup(b[0],b[1],b[2],b[3]);
            int n=block.nr;
            int h[2]={n,b[3]};data.write((char*)h,sizeof h);
            for(int j=0;j<n;j++){
                auto &r=block.rows[j];int i=r.i;
                int key=i+1024*(int(mat[b[3]]*256)+int(r.s-st[mat[b[3]]]));
                data.write((char*)&key,4);
                for(int a=0;a<3;a++){
                    V v=applyRow(r,block.init[a])*-1;
                    float f[3]={float(v.a),float(v.b),float(v.c)};
                    data.write((char*)f,12);
                }
            }
        }
        return data&&kern?0:6;
    }
    vector<vector<Out>> results(active.size());
    long nodes=0;int done=0;
    #pragma omp parallel reduction(+:nodes)
    {
        Tile block{};
        #pragma omp for schedule(dynamic,8)
        for(int i=0;i<(int)active.size();i++){
            auto b=active[i];block.setup(b[0],b[1],b[2],b[3]);nodes+=block.nr;
            for(int a=0;a<3;a++)block.collect(a,block.solve(a),results[i]);
            int v;
            #pragma omp atomic capture
            v=++done;
            if(v%10000==0)cout<<v<<" solved"<<endl;
        }
    }
    ofstream out(stem+(shift?".shift":".tiles"),ios::binary);
    for(auto &v:results)out.write((char*)v.data(),v.size()*sizeof(Out));
    cout<<nodes<<" free nodes per load"<<endl;
    return out?0:5;
}
