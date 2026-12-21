// main.c - FPS Surf PS2 (PS2SDK + gsKit)
// Base conservada: movimiento surf, rampas en V, escopeta procedural y HUD.
// Mejoras: dt estable, recorte con limites, particulas de disparo y HUD de velocidad.

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <libpad.h>
#include <dma.h>
#include <gsKit.h>
#include <dmaKit.h>

#define GRAVITY 800.0f
#define MAXSPEED 250.0f
#define ACCEL 10.0f
#define AIRACCEL 100.0f
#define AIRCAP 30.0f
#define FRICTION 4.0f
#define STOPSPEED 75.0f
#define JUMP_V 268.33f
#define MAXVEL 3500.0f
#define DUCK_MUL 0.333f
#define EYE_STAND 64.0f
#define EYE_DUCK 28.0f

#define PLAT_Y 900.0f
#define GAP_HALF 72.0f
#define RAMP_Z0 -500.0f
#define RAMP_L 4800.0f
#define RAMP_W 400.0f
#define RAMP_SEG 400.0f
#define RAMP_DESC 0.15f
#define TILE 1024.0f
#define GRID 8

#define NEAR_Z 1.0f
#define TURN_RATE 2.8f
#define PITCH_LIM 1.50f
#define FIRE_DELAY 0.85f
#define PUMP_TRAVEL 4.5f
#define DEADZONE 0.20f
#define PAD_PORT 0
#define PAD_SLOT 0
#define PBUF 160
#define MAX_PARTICLES 24
#define PI_F 3.14159265f
#define CYL_SIDES 10

typedef struct { float x,y,z; } V3;
typedef struct {
    float px,py,pz, fx,fy,fz, rx,ry,rz, ux,uy,uz;
    float f,cx,cy,tx,ty;
} Cam;
typedef struct { float lx,ly,rx,ry; unsigned int btn; } Input;
typedef struct { V3 pos,vel; float yaw,pitch,eye; } Player;
typedef struct { float sx[16],sy[16]; int n; float key; u64 color; } Poly;
typedef struct { V3 o,r,c,n,ku,kv; } SurfRamp;
typedef struct { float x0,x1,z0,z1,y; } FloorRect;
typedef struct { int cyl; float cx,cy,cz,hx,hy,hz; int r,g,b,pump; } GunBox;
typedef struct { V3 p,v; float life; } Particle;

static char padBuf[256] __attribute__((aligned(64)));
static GSGLOBAL *gs;
static Poly pbuf[PBUF];
static SurfRamp ramps[2];
static Particle particles[MAX_PARTICLES];
static unsigned int rng_state = 0x13579BDFu;
static const FloorRect rects[2] = {
    {-4096,4096,-2048,6144,0},
    {-GAP_HALF,GAP_HALF,-500,0,PLAT_Y}
};

static const GunBox gun[] = {
    {0,0,-0.9f,15,0.65f,0.65f,9.5f,36,38,44,0},
    {0,0,-0.9f,24.8f,0.85f,0.85f,0.5f,84,86,94,0},
    {0,0,-1.3f,13,1.5f,1.1f,4.5f,122,74,34,1},
    {0,0,0.075f,9,0.5f,0.275f,0.6f,70,72,80,0},
    {0,0,0.075f,15.5f,0.5f,0.275f,0.6f,70,72,80,0},
    {0,0,0.075f,21.5f,0.5f,0.275f,0.6f,70,72,80,0},
    {1,0,1.1f,17,0.75f,0,12,44,46,52,0},
    {1,0,1.1f,29.3f,0.95f,0,0.4f,96,98,106,0},
    {0,0,2.05f,26,0.25f,0.25f,0.6f,70,72,80,0},
    {0,0,2.55f,26.5f,0.15f,0.25f,0.15f,235,235,200,0},
    {0,0,0,0,1.7f,1.9f,5.5f,58,60,66,0},
    {0,0,2.05f,-0.5f,0.9f,0.15f,4.5f,40,42,48,0},
    {0,-0.45f,2.35f,-3.5f,0.15f,0.3f,0.4f,30,30,34,0},
    {0,0.45f,2.35f,-3.5f,0.15f,0.3f,0.4f,30,30,34,0},
    {0,-1.9f,0.95f,-3.3f,0.2f,0.35f,0.45f,200,40,40,0},
    {0,-1.9f,0.95f,-1.9f,0.2f,0.35f,0.45f,200,40,40,0},
    {0,-1.9f,0.95f,-0.5f,0.2f,0.35f,0.45f,200,40,40,0},
    {0,-1.9f,0.35f,-3.3f,0.2f,0.25f,0.45f,200,170,60,0},
    {0,-1.9f,0.35f,-1.9f,0.2f,0.25f,0.45f,200,170,60,0},
    {0,-1.9f,0.35f,-0.5f,0.2f,0.25f,0.45f,200,170,60,0},
    {0,-1.75f,-0.9f,3.5f,0.08f,0.2f,0.2f,160,160,168,0},
    {0,-1.75f,0.9f,3.5f,0.08f,0.2f,0.2f,160,160,168,0},
    {0,0,-2.6f,1.2f,0.3f,0.8f,0.25f,50,52,58,0},
    {0,0,-2.6f,-3,0.3f,0.8f,0.25f,50,52,58,0},
    {0,0,-3.35f,-0.9f,0.3f,0.25f,2.4f,50,52,58,0},
    {0,0,-2.5f,-0.9f,0.12f,0.6f,0.12f,150,150,155,0},
    {0,0,-3.9f,-5.5f,1.1f,2,1.4f,122,74,34,0},
    {0,0,-3,-14.95f,1,1.5f,1.95f,122,74,34,0},
    {0,0,0.2f,-11.45f,1,1.7f,5.45f,122,74,34,0},
    {0,0,-1.3f,-17.2f,1.05f,3.2f,0.3f,25,25,28,0}
};
#define GUN_N ((int)(sizeof(gun)/sizeof(gun[0])))

static float cyl_c[CYL_SIDES+1], cyl_s[CYL_SIDES+1];
static float cyl_mc[CYL_SIDES], cyl_ms[CYL_SIDES];
static float vm_ox,vm_oy,vm_oz,vm_ca,vm_sa;

static V3 v3(float x,float y,float z){V3 v={x,y,z};return v;}
static V3 vadd(V3 a,V3 b){return v3(a.x+b.x,a.y+b.y,a.z+b.z);}
static V3 vsub(V3 a,V3 b){return v3(a.x-b.x,a.y-b.y,a.z-b.z);}
static V3 vmul(V3 a,float s){return v3(a.x*s,a.y*s,a.z*s);}
static float vdot(V3 a,V3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static V3 vcross(V3 a,V3 b){return v3(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
static V3 vnorm(V3 a){float l=sqrtf(vdot(a,a));return l<1e-6f?a:vmul(a,1.0f/l);}
static float clampf(float x,float a,float b){return x<a?a:(x>b?b:x);}
static unsigned int rnd(void){rng_state^=rng_state<<13;rng_state^=rng_state>>17;rng_state^=rng_state<<5;return rng_state;}
static float randf(void){return (float)(rnd()&65535u)/65535.0f;}

static float dzone(int v){
    float f=((float)v-128.0f)/128.0f;
    if(fabsf(f)<DEADZONE)return 0;
    return f;
}
static void pad_update(Input *in){
    static int mode_set=0;
    struct padButtonStatus b;
    int st;
    in->lx=in->ly=in->rx=in->ry=0;in->btn=0;
    st=padGetState(PAD_PORT,PAD_SLOT);
    if(st!=PAD_STATE_STABLE && st!=PAD_STATE_FINDCTP1)return;
    if(!mode_set){padSetMainMode(PAD_PORT,PAD_SLOT,PAD_MMODE_DUALSHOCK,PAD_MMODE_LOCK);mode_set=1;return;}
    if(padRead(PAD_PORT,PAD_SLOT,&b)==0)return;
    in->btn=0xffffu ^ b.btns;
    if((b.mode>>4)==7){
        in->lx=dzone(b.ljoy_h);in->ly=dzone(b.ljoy_v);
        in->rx=dzone(b.rjoy_h);in->ry=dzone(b.rjoy_v);
    }
    if(in->btn&PAD_UP)in->ly-=1;if(in->btn&PAD_DOWN)in->ly+=1;
    if(in->btn&PAD_LEFT)in->lx-=1;if(in->btn&PAD_RIGHT)in->lx+=1;
    in->lx=clampf(in->lx,-1,1);in->ly=clampf(in->ly,-1,1);
}
static void ramp_init(SurfRamp *k,V3 o,V3 c){
    V3 cn,nr;k->o=o;k->c=c;k->r=v3(0,-RAMP_DESC,1);
    k->n=vnorm(vcross(c,k->r));if(k->n.y<0)k->n=vmul(k->n,-1);
    cn=vcross(c,k->n);nr=vcross(k->n,k->r);
    {float det=vdot(k->r,cn);if(fabsf(det)<1e-6f)det=1;
     k->ku=vmul(cn,1/det);k->kv=vmul(nr,1/det);}
}
static V3 ramp_point(const SurfRamp *k,float u,float v){return vadd(k->o,vadd(vmul(k->r,u),vmul(k->c,v)));}
static int on_ground(const V3 *p,float vy){
    int i;if(vy>180)return 0;
    for(i=0;i<2;i++){const FloorRect *r=&rects[i];
        if(p->x>=r->x0&&p->x<=r->x1&&p->z>=r->z0&&p->z<=r->z1&&p->y-r->y>=-0.1f&&p->y-r->y<=2)return 1;}
    return 0;
}
static void friction(V3 *v,float dt){
    float s=sqrtf(v->x*v->x+v->z*v->z),ctl,drop,ns;
    if(s<0.1f)return;ctl=s<STOPSPEED?STOPSPEED:s;drop=ctl*FRICTION*dt;
    ns=s-drop;if(ns<0)ns=0;ns/=s;v->x*=ns;v->z*=ns;
}
static void accelerate(V3 *v,V3 d,float ws,float accel,float cap,float dt){
    float w=ws>cap?cap:ws,cur=v->x*d.x+v->z*d.z,add=w-cur,as;
    if(add<=0)return;as=accel*ws*dt;if(as>add)as=add;
    v->x+=as*d.x;v->z+=as*d.z;
}
static void player_reset(Player *p){p->pos=v3(0,PLAT_Y,-300);p->vel=v3(0,0,0);p->yaw=0;p->pitch=0;p->eye=EYE_STAND;}
static void player_move(Player *p,const Input *in,int jump,int duck,float dt){
    float sy=sinf(p->yaw),cy=cosf(p->yaw),fm=-in->ly*400,sm=in->lx*400;
    float wx=sy*fm+cy*sm,wz=cy*fm-sy*sm,ws=sqrtf(wx*wx+wz*wz);
    float maxspd=MAXSPEED*(duck?DUCK_MUL:1);V3 d=v3(0,0,0),old;int ground,i;
    if(ws>0.001f){d.x=wx/ws;d.z=wz/ws;}if(ws>maxspd)ws=maxspd;
    ground=on_ground(&p->pos,p->vel.y);
    if(ground&&jump){p->vel.y=JUMP_V;ground=0;}
    if(ground){p->vel.y=0;friction(&p->vel,dt);accelerate(&p->vel,d,ws,ACCEL,1e9f,dt);}
    else {p->vel.y-=GRAVITY*dt;accelerate(&p->vel,d,ws,AIRACCEL,AIRCAP,dt);}
    {float sp=sqrtf(vdot(p->vel,p->vel));if(sp>MAXVEL)p->vel=vmul(p->vel,MAXVEL/sp);}
    old=p->pos;p->pos=vadd(p->pos,vmul(p->vel,dt));
    for(i=0;i<2;i++){
        const SurfRamp *k=&ramps[i];V3 dn=vsub(p->pos,k->o);float dist=vdot(k->n,dn);
        if(dist<0){float dold=vdot(k->n,vsub(old,k->o));
            if(dold>=-0.5f){float u=vdot(dn,k->ku),v=vdot(dn,k->kv);
                if(u>=0&&u<=RAMP_L&&v>=0&&v<=RAMP_W){
                    float back;p->pos=vadd(p->pos,vmul(k->n,-dist+0.03f));
                    back=vdot(p->vel,k->n);if(back<0)p->vel=vsub(p->vel,vmul(k->n,back));
                }}
        }
    }
    for(i=0;i<2;i++){const FloorRect *r=&rects[i];
        if(p->pos.x>=r->x0&&p->pos.x<=r->x1&&p->pos.z>=r->z0&&p->pos.z<=r->z1&&old.y>=r->y-0.5f&&p->pos.y<r->y){
            p->pos.y=r->y;if(p->vel.y<0)p->vel.y=0;}}
}
static void make_cam(Cam *c,V3 e,float yaw,float pitch,float th){
    float sy=sinf(yaw),cy=cosf(yaw),sp=sinf(pitch),cp=cosf(pitch);
    c->px=e.x;c->py=e.y;c->pz=e.z;c->fx=sy*cp;c->fy=sp;c->fz=cy*cp;
    c->rx=cy;c->ry=0;c->rz=-sy;c->ux=-sp*sy;c->uy=cp;c->uz=-sp*cy;
    c->cx=gs->Width*0.5f;c->cy=gs->Height*0.5f;c->tx=th;c->f=c->cx/th;c->ty=c->cy/c->f;
}
static void w2c(const Cam *c,V3 w,V3 *o){
    float x=w.x-c->px,y=w.y-c->py,z=w.z-c->pz;
    o->x=x*c->rx+y*c->ry+z*c->rz;o->y=x*c->ux+y*c->uy+z*c->uz;o->z=x*c->fx+y*c->fy+z*c->fz;
}
static int clip_plane(const V3 *in,int n,V3 *out,float a,float b,float c,float d){
    int i,m=0;for(i=0;i<n;i++){
        V3 p=in[i],q=in[(i+1)%n];float dp=a*p.x+b*p.y+c*p.z+d,dq=a*q.x+b*q.y+c*q.z+d;
        if(dp>=0&&m<15)out[m++]=p;
        if((dp>=0)!=(dq>=0)&&m<15){float t=dp/(dp-dq);out[m++]=v3(p.x+(q.x-p.x)*t,p.y+(q.y-p.y)*t,p.z+(q.z-p.z)*t);}
    }return m;
}
static int build_poly(const Cam *c,const V3 *cv,u64 color,Poly *o){
    V3 a[16],b[16];int n=4,i;float zs=0;
    for(i=0;i<4;i++)a[i]=cv[i];
    n=clip_plane(a,n,b,0,0,1,-NEAR_Z);if(n<3)return 0;
    n=clip_plane(b,n,a,1,0,c->tx,0);if(n<3)return 0;
    n=clip_plane(a,n,b,-1,0,c->tx,0);if(n<3)return 0;
    n=clip_plane(b,n,a,0,1,c->ty,0);if(n<3)return 0;
    n=clip_plane(a,n,b,0,-1,c->ty,0);if(n<3)return 0;
    if(n>16)n=16;
    for(i=0;i<n;i++){float iz=1.0f/b[i].z;o->sx[i]=c->cx+c->f*b[i].x*iz;o->sy[i]=c->cy-c->f*b[i].y*iz;zs+=b[i].z;}
    o->n=n;o->key=zs/n;o->color=color;return 1;
}
static int push_quad(const Cam *c,V3 a,V3 b,V3 d,V3 e,u64 col,Poly *arr,int n){
    V3 cv[4];if(n>=PBUF-1)return n;w2c(c,a,&cv[0]);w2c(c,b,&cv[1]);w2c(c,d,&cv[2]);w2c(c,e,&cv[3]);
    return build_poly(c,cv,col,&arr[n])?n+1:n;
}
static int cmp_far(const void *a,const void *b){float x=((const Poly*)a)->key,y=((const Poly*)b)->key;return (x<y)-(x>y);}
static void flush_polys(const Poly *p,int n){
    int k,i;for(k=0;k<n;k++)for(i=1;i<p[k].n-1;i++)
        gsKit_prim_triangle_3d(gs,p[k].sx[0],p[k].sy[0],1,p[k].sx[i],p[k].sy[i],1,p[k].sx[i+1],p[k].sy[i+1],1,p[k].color);
}
static void rect2d(float x0,float y0,float x1,float y1,u64 c){
    gsKit_prim_triangle_3d(gs,x0,y0,1,x1,y0,1,x1,y1,1,c);
    gsKit_prim_triangle_3d(gs,x0,y0,1,x1,y1,1,x0,y1,1,c);
}
static void draw_world(const Cam *c){
    const u64 fa=GS_SETREG_RGBAQ(46,85,34,0x80,0),fb=GS_SETREG_RGBAQ(58,112,46,0x80,0);
    const u64 ra=GS_SETREG_RGBAQ(74,111,165,0x80,0),rb=GS_SETREG_RGBAQ(51,80,130,0);
    const u64 pc=GS_SETREG_RGBAQ(154,154,162,0x80,0);
    int n=0,gx,gz,i,s,k;
    for(gz=0;gz<GRID;gz++)for(gx=0;gx<GRID;gx++){
        float x=-4096+gx*TILE,z=-2048+gz*TILE;
        n=push_quad(c,v3(x,0,z),v3(x+TILE,0,z),v3(x+TILE,0,z+TILE),v3(x,0,z+TILE),((gx+gz)&1)?fa:fb,pbuf,n);
    }
    flush_polys(pbuf,n);n=0;
    n=push_quad(c,v3(-GAP_HALF,PLAT_Y,-500),v3(GAP_HALF,PLAT_Y,-500),v3(GAP_HALF,PLAT_Y,0),v3(-GAP_HALF,PLAT_Y,0),pc,pbuf,n);
    for(k=0;k<2;k++)for(i=0;i<(int)(RAMP_L/RAMP_SEG);i++)for(s=0;s<2;s++){
        float u=i*RAMP_SEG,v=s*(RAMP_W*0.5f);
        n=push_quad(c,ramp_point(&ramps[k],u,v),ramp_point(&ramps[k],u+RAMP_SEG,v),
          ramp_point(&ramps[k],u+RAMP_SEG,v+RAMP_W*0.5f),ramp_point(&ramps[k],u,v+RAMP_W*0.5f),
          ((i+s)&1)?ra:rb,pbuf,n);
    }
    qsort(pbuf,n,sizeof(Poly),cmp_far);flush_polys(pbuf,n);
}
static V3 vm_T(V3 p){return v3(p.x+vm_ox,p.y*vm_ca+p.z*vm_sa+vm_oy,-p.y*vm_sa+p.z*vm_ca+vm_oz);}
static V3 vm_R(V3 n){return v3(n.x,n.y*vm_ca+n.z*vm_sa,-n.y*vm_sa+n.z*vm_ca);}
static int push_face(const Cam *gc,int n,V3 fc,V3 nl,const V3 *p,int r,int g,int b){
    V3 center=vm_T(fc),normal=vm_R(nl),cv[4];float sh;int q;
    if(n>=PBUF-8||vdot(normal,center)>=0)return n;
    for(q=0;q<4;q++)cv[q]=vm_T(p[q]);
    sh=clampf(0.45f+0.55f*(normal.x*0.356f+normal.y*0.814f-normal.z*0.458f),0.45f,1);
    return build_poly(gc,cv,GS_SETREG_RGBAQ((int)(r*sh),(int)(g*sh),(int)(b*sh),0x80,0),&pbuf[n])?n+1:n;
}
static int add_box(const Cam *gc,int n,float cx,float cy,float cz,float hx,float hy,float hz,int r,int g,int b){
    static const int sg[4][2]={{1,1},{1,-1},{-1,-1},{-1,1}};
    float c[3]={cx,cy,cz},h[3]={hx,hy,hz};int ax,s,q;
    for(ax=0;ax<3;ax++)for(s=-1;s<=1;s+=2){
        float f[3]={c[0],c[1],c[2]},normal[3]={0,0,0};int a=(ax+1)%3,d=(ax+2)%3;V3 p[4];
        f[ax]+=s*h[ax];normal[ax]=(float)s;
        for(q=0;q<4;q++){float t[3]={f[0],f[1],f[2]};t[a]+=sg[q][0]*h[a];t[d]+=sg[q][1]*h[d];p[q]=v3(t[0],t[1],t[2]);}
        n=push_face(gc,n,v3(f[0],f[1],f[2]),v3(normal[0],normal[1],normal[2]),p,r,g,b);
    }return n;
}
static void cyl_init(void){
    int i;for(i=0;i<=CYL_SIDES;i++){float a=2*PI_F*i/CYL_SIDES;cyl_c[i]=cosf(a);cyl_s[i]=sinf(a);}
    for(i=0;i<CYL_SIDES;i++){float a=2*PI_F*(i+0.5f)/CYL_SIDES;cyl_mc[i]=cosf(a);cyl_ms[i]=sinf(a);}
}
static int add_cyl(const Cam *gc,int n,float cx,float cy,float cz,float rad,float hl,int r,int g,int b){
    int k;for(k=0;k<CYL_SIDES;k++){
        V3 p[4],normal=v3(cyl_mc[k],cyl_ms[k],0),fc=v3(cx+normal.x*rad,cy+normal.y*rad,cz);
        p[0]=v3(cx+rad*cyl_c[k],cy+rad*cyl_s[k],cz-hl);p[1]=v3(cx+rad*cyl_c[k],cy+rad*cyl_s[k],cz+hl);
        p[2]=v3(cx+rad*cyl_c[k+1],cy+rad*cyl_s[k+1],cz+hl);p[3]=v3(cx+rad*cyl_c[k+1],cy+rad*cyl_s[k+1],cz-hl);
        n=push_face(gc,n,fc,normal,p,r,g,b);
    }return n;
}
static void particles_spawn(void){
    int i;for(i=0;i<MAX_PARTICLES;i++){
        float a=randf()*6.28318f,s=30+randf()*90;
        particles[i].p=v3((randf()-0.5f)*3,1.1f,29.5f);
        particles[i].v=v3(cosf(a)*s,(randf()-0.25f)*s,sinf(a)*s);
        particles[i].life=0.12f+randf()*0.18f;
    }
}
static void particles_update(float dt){
    int i;for(i=0;i<MAX_PARTICLES;i++)if(particles[i].life>0){
        particles[i].p=vadd(particles[i].p,vmul(particles[i].v,dt));
        particles[i].v.y-=180*dt;particles[i].life-=dt;
    }
}
static void draw_gun(const Cam *gc,float pump,float flash){
    int n=0,i;for(i=0;i<GUN_N;i++){const GunBox *b=&gun[i];float z=b->cz-(b->pump?pump:0);
        if(b->cyl)n=add_cyl(gc,n,b->cx,b->cy,z,b->hx,b->hz,b->r,b->g,b->b);
        else n=add_box(gc,n,b->cx,b->cy,z,b->hx,b->hy,b->hz,b->r,b->g,b->b);}
    flush_polys(pbuf,n);
    if(flash>0){
        V3 m=vm_T(v3(0,1.1f,30.4f)),cv[4];float r=7;
        cv[0]=v3(m.x-r,m.y,m.z);cv[1]=v3(m.x,m.y+r,m.z);cv[2]=v3(m.x+r,m.y,m.z);cv[3]=v3(m.x,m.y-r,m.z);
        if(build_poly(gc,cv,GS_SETREG_RGBAQ(255,150,30,0x80,0),&pbuf[0]))flush_polys(pbuf,1);
    }
    // Chispas cortas alrededor de la boca del cañón.
    n=0;for(i=0;i<MAX_PARTICLES&&n<PBUF-1;i++)if(particles[i].life>0){
        V3 cv[4],m=vm_T(particles[i].p);float r=0.35f+particles[i].life*1.5f;
        cv[0]=v3(m.x-r,m.y-r,m.z);cv[1]=v3(m.x-r,m.y+r,m.z);
        cv[2]=v3(m.x+r,m.y+r,m.z);cv[3]=v3(m.x+r,m.y-r,m.z);
        if(build_poly(gc,cv,GS_SETREG_RGBAQ(255,190,70,0x80,0),&pbuf[n]))n++;
    }flush_polys(pbuf,n);
}
static void draw_hud(float ads,float speed){
    float w=gs->Width,h=gs->Height,cx=w*0.5f,cy=h*0.5f,frac=clampf(speed/2000,0,1);
    if(ads<0.5f){u64 green=GS_SETREG_RGBAQ(0,255,0,0x80,0);
        rect2d(cx-11,cy-1,cx-4,cy+1,green);rect2d(cx+4,cy-1,cx+11,cy+1,green);
        rect2d(cx-1,cy-11,cx+1,cy-4,green);rect2d(cx-1,cy+4,cx+1,cy+11,green);}
    rect2d(cx-102,h-36,cx+102,h-24,GS_SETREG_RGBAQ(20,20,24,0x80,0));
    rect2d(cx-100,h-34,cx-100+200*frac,h-26,GS_SETREG_RGBAQ((int)(255*frac),(int)(255*(1-frac)),40,0x80,0));
    // Marcas laterales se intensifican al ganar velocidad.
    if(speed>600){float a=clampf((speed-600)/1400,0,1);
        rect2d(12,h*0.35f,15,h*0.65f,GS_SETREG_RGBAQ(80,(int)(120+100*a),255,0x80,0));
        rect2d(w-15,h*0.35f,w-12,h*0.65f,GS_SETREG_RGBAQ(80,(int)(120+100*a),255,0x80,0));}
}
int main(void){
    Input in;Player pl;float ads=0,kick=0,punch=0,flash=0,pump_t=FIRE_DELAY,dt;
    unsigned int prev_btn=0;const u64 sky=GS_SETREG_RGBAQ(0x28,0x6A,0xB5,0x80,0);
    ramp_init(&ramps[0],v3(-GAP_HALF,PLAT_Y,RAMP_Z0),v3(-1,1.5f,0));
    ramp_init(&ramps[1],v3(GAP_HALF,PLAT_Y,RAMP_Z0),v3(1,1.5f,0));cyl_init();
    SifInitRpc(0);SifLoadModule("rom0:SIO2MAN",0,NULL);SifLoadModule("rom0:PADMAN",0,NULL);
    padInit(0);padPortOpen(PAD_PORT,PAD_SLOT,padBuf);
    gs=gsKit_init_global();if(!gs)return 1;gs->ZBuffering=GS_SETTING_OFF;
    dmaKit_init(D_CTRL_RELE_OFF,D_CTRL_MFD_OFF,D_CTRL_STS_UNSPEC,D_CTRL_STD_OFF,D_CTRL_RCYC_8,1<<DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);gsKit_init_screen(gs);gsKit_mode_switch(gs,GS_ONESHOT);
    dt=(gs->Mode==GS_MODE_PAL)?0.02f:1.0f/60.0f;player_reset(&pl);
    printf("PS2 SURF FPS ready (%dx%d)\n",gs->Width,gs->Height);
    while(1){
        Cam c,gc;V3 eye;float turn,k,th,ang,ph,pump_off,speed,tgt_eye;unsigned int edge;int duck;
        pad_update(&in);edge=in.btn&~prev_btn;prev_btn=in.btn;
        if(in.btn&PAD_START)player_reset(&pl);if(pl.pos.y < -1500)player_reset(&pl);
        k=clampf(10*dt,0,1);ads+=(((in.btn&PAD_L1)?1.0f:0.0f)-ads)*k;
        turn=TURN_RATE*dt*(1-0.45f*ads);pl.yaw+=in.rx*turn;pl.pitch=clampf(pl.pitch-in.ry*turn,-PITCH_LIM,PITCH_LIM);
        duck=(in.btn&PAD_CIRCLE)?1:0;tgt_eye=duck?EYE_DUCK:EYE_STAND;
        k=clampf(12*dt,0,1);pl.eye+=(tgt_eye-pl.eye)*k;
        player_move(&pl,&in,(edge&PAD_CROSS)?1:0,duck,dt);
        if(pump_t<FIRE_DELAY)pump_t+=dt;
        if((in.btn&PAD_R1)&&pump_t>=FIRE_DELAY){pump_t=0;kick=1;punch+=0.08f;flash=0.07f;particles_spawn();}
        k=clampf(9*dt,0,1);kick-=kick*k;k=clampf(5*dt,0,1);punch-=punch*k;
        if(flash>0)flash-=dt;particles_update(dt);
        ph=clampf(pump_t/FIRE_DELAY,0,1);pump_off=0;
        if(ph>0.25f&&ph<=0.5f)pump_off=(ph-0.25f)*4*PUMP_TRAVEL;
        else if(ph>0.5f&&ph<0.75f)pump_off=(0.75f-ph)*4*PUMP_TRAVEL;
        eye=v3(pl.pos.x,pl.pos.y+pl.eye,pl.pos.z);th=1+(0.72f-1)*ads;
        make_cam(&c,eye,pl.yaw,clampf(pl.pitch+punch,-1.55f,1.55f),th);
        make_cam(&gc,eye,0,0,1);
        ang=kick*0.13f;vm_ca=cosf(ang);vm_sa=sinf(ang);
        vm_ox=7.5f*(1-ads);vm_oy=-7.5f+4.5f*ads+kick*0.4f;vm_oz=20-ads-kick*2;
        speed=sqrtf(pl.vel.x*pl.vel.x+pl.vel.z*pl.vel.z);
        gsKit_clear(gs,sky);draw_world(&c);draw_gun(&gc,pump_off,flash);draw_hud(ads,speed);
        gsKit_queue_exec(gs);gsKit_sync_flip(gs);
    }
    return 0;
}
