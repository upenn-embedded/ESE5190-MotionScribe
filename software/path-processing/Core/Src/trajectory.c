#include "motion.h"
#include <math.h>

/* Cubic Hermite in normalized segment time. q' is quadratic; q'' is linear. */
typedef struct {float a,b,c,d;} Poly;
static Poly poly(const Node *l,const Node *r,int j)
{
    float dt=r->t-l->t,delta=r->q[j]-l->q[j],v=l->v[j]*dt,w=r->v[j]*dt;
    return (Poly){v+w-2*delta,3*delta-2*v-w,v,l->q[j]};
}
static float dq(Poly p,float u) {return (3*p.a*u+2*p.b)*u+p.c;}
static void bounds(Poly p,float *v,float *a)
{
    *v=fmaxf(fabsf(p.c),fabsf(dq(p,1)));
    if (fabsf(p.a)>1e-12f) {
        float u=-p.b/(3*p.a);
        if (u>0&&u<1) *v=fmaxf(*v,fabsf(dq(p,u)));
    }
    *a=fmaxf(fabsf(2*p.b),fabsf(6*p.a+2*p.b));
}
static void evaluate(const Node *l,const Node *r,float u,float *q,float *v,float *a)
{
    float dt=r->t-l->t;
    for (int j=0;j<AXES;j++) {
        Poly p=poly(l,r,j);
        q[j]=u==1 ? r->q[j] : ((p.a*u+p.b)*u+p.c)*u+p.d;
        if (v) v[j]=dq(p,u)/dt;
        if (a) a[j]=(6*p.a*u+2*p.b)/(dt*dt);
    }
}

MotionStatus sample_trajectory(const Trajectory *t,Cursor *cursor,float sec,
                               float q[AXES],float *v,float *a)
{
    if (!t||!t->ready||!cursor||!q||!isfinite(sec)||sec<0||t->count<2||
        t->count>NODE_LIMIT||cursor->segment>=t->count-1) return BAD_INPUT;
    size_t i=cursor->segment;
    if (sec<t->node[i].t) return BAD_TIMING;
    while (i+2<t->count && sec>=t->node[i+1].t) ++i;
    cursor->segment=i;
    const Node *l=&t->node[i],*r=&t->node[i+1];
    float u=fminf(1,(sec-l->t)/(r->t-l->t));
    evaluate(l,r,u,q,v,a);
    return MOTION_OK;
}

static float square(float x) {return x*x;}
static MotionStatus verify_span(const Model *m,const Node *l,const Node *r)
{
    float v[3],a[3];
    for (int j=0;j<3;j++) bounds(poly(l,r,j),&v[j],&a[j]);
    /* Bound |P''(u)| for both rotating links in yaw/pitch. Linear interpolation
     * error on an interval h is <= max|P''| h^2/8. Distance to a convex chord
     * at any point on the interpolant is bounded by its endpoint distances. */
    float bound=m->upper_link*(square(v[0]+v[1])+a[0]+a[1])+
        hypotf(m->fore_link+m->tool_along,m->tool_normal)*
        (square(v[0]+v[1]+v[2])+a[0]+a[1]+a[2]);
    float pieces=ceilf(sqrtf(bound/(4*m->fk_error)));
    if (!isfinite(pieces)||pieces>64) return TIP_ERROR;
    unsigned n=(unsigned)fmaxf(1,pieces);
    for (unsigned k=0;k<=n;k++) {
        float q[AXES];evaluate(l,r,(float)k/n,q,NULL,NULL);
        Tip p=fk_tip(m,q);
        float error=chord_distance(p,l->tip,r->tip);
        if (!isfinite(error)||error+bound/(8*n*n)>m->fk_error) return TIP_ERROR;
    }
    return MOTION_OK;
}

MotionStatus time_trajectory(const Model *m,Trajectory *t)
{
    if (!m||!t) return BAD_INPUT;
    t->ready=false;
    if (t->count<2||t->count>NODE_LIMIT) return BAD_INPUT;
    float period=m->period_us*1e-6f;
    t->node[0].t=0;
    for (size_t i=0;i<t->count;i++) {
        Node *r=&t->node[i];
        uint16_t us[AXES];
        MotionStatus e=pulses(m,r->q,us);
        if (e) return e;
        if (!i) continue;
        const Node *l=r-1;
        float dt=period;
        for (int j=0;j<AXES;j++) {
            float d=fabsf(r->q[j]-l->q[j]);
            dt=fmaxf(dt,1.5f*d/m->axis[j].speed);
            if (r->stop||l->stop) dt=fmaxf(dt,sqrtf(6*d/m->axis[j].accel));
        }
        r->t=l->t+ceilf(dt/period)*period;
        if (!isfinite(r->t)||r->t<=l->t) return BAD_TIMING;
    }
    for (size_t i=0;i<t->count;i++) {
        Node *p=&t->node[i];
        for (int j=0;j<AXES;j++) {
            p->v[j]=0;
            if (!i||i+1==t->count||p->stop) continue;
            float left=(p->q[j]-p[-1].q[j])/(p->t-p[-1].t);
            float right=(p[1].q[j]-p->q[j])/(p[1].t-p->t);
            if (left*right>0) p->v[j]=copysignf(fminf(fabsf(left),fabsf(right)),left);
        }
    }
    float scale=0;
    for (size_t i=1;i<t->count;i++) {
        Node *r=&t->node[i],*l=r-1;
        float dt=r->t-l->t;
        for (int j=0;j<AXES;j++) {
            float v,a;bounds(poly(l,r,j),&v,&a);
            scale=fmaxf(scale,v/(dt*m->axis[j].speed));
            scale=fmaxf(scale,sqrtf(a/m->axis[j].accel)/dt);
        }
        MotionStatus e=verify_span(m,l,r);
        if (e) return e;
    }
    /* An integer dilation preserves frame-aligned exact corners. Hermite
     * tangents shrink proportionally, leaving the checked spatial path intact. */
    /* Retain 0.1% headroom before frame quantization. The real fixture has
     * a limiting acceleration ratio whose square root straddles 5.0 across
     * host and MCU libm; never round down through a constraint boundary. */
    scale=fmaxf(1,ceilf(scale*1.001f));
    if (!isfinite(scale)||scale*t->node[t->count-1].t/period>1000000) return BAD_TIMING;
    for (size_t i=0;i<t->count;i++) {
        t->node[i].t*=scale;
        for (int j=0;j<AXES;j++) t->node[i].v[j]/=scale;
    }
    t->ready=true;
    return MOTION_OK;
}
