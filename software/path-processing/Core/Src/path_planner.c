#include "preset_library.h"
#include "preik_capture.h"
#include <math.h>
#include <string.h>

static Tip knots[KNOT_LIMIT]; /* foreground only */
static Tip add(Tip a,Tip b) {return (Tip){a.x+b.x,a.y+b.y,a.z+b.z};}
static Tip sub(Tip a,Tip b) {return (Tip){a.x-b.x,a.y-b.y,a.z-b.z};}
static Tip mul(Tip a,float k) {return (Tip){a.x*k,a.y*k,a.z*k};}
static float dot(Tip a,Tip b) {return a.x*b.x+a.y*b.y+a.z*b.z;}
static Tip mix(Tip a,Tip b,float t) {return add(a,mul(sub(b,a),t));}
static uint32_t now(StageTimes *p) {return p && p->clock ? p->clock() : 0;}

MotionStatus segment_records(const StrokeRecord *r,size_t n,Segments *s)
{
    if (!s) return BAD_INPUT;
    s->count=0;
    if (!r||!n) return BAD_INPUT;
    if (n>RAW_LIMIT) return FULL;
    size_t count=0;
    for (size_t i=0;i<n;i++) {
        if (!i || r[i].stroke_id!=r[i-1].stroke_id) {
            if (r[i].stroke_id!=(int32_t)count) return BAD_STROKE_ID;
            if (count==STROKE_LIMIT) return FULL;
            s->offset[count++]=i;
        }
    }
    s->offset[count]=n;
    s->count=count;
    return MOTION_OK;
}

float chord_distance(Tip p,Tip a,Tip b)
{
    Tip d=sub(b,a);
    float den=dot(d,d);
    float t=den>0 ? fmaxf(0,fminf(1,dot(sub(p,a),d)/den)) : 0;
    return tip_distance(p,mix(a,b,t));
}

Tip cubic_point(const Cubic *b,float t)
{
    Tip u=mix(b->p[0],b->p[1],t),v=mix(b->p[1],b->p[2],t),w=mix(b->p[2],b->p[3],t);
    return mix(mix(u,v,t),mix(v,w,t),t);
}

static bool corner(const Tip *p,size_t n,size_t i,float threshold)
{
    if (!i||i+1==n) return true;
    Tip a=sub(p[i],p[i-1]),b=sub(p[i+1],p[i]);
    return dot(a,b)<=threshold*sqrtf(dot(a,a)*dot(b,b));
}

/* dP/dt of nonuniform Catmull-Rom; knot increments are sqrt(chord length). */
static Tip tangent(Tip a,Tip b,Tip c)
{
    float l=sqrtf(tip_distance(a,b)),r=sqrtf(tip_distance(b,c));
    return mul(add(mul(sub(b,a),r/l),mul(sub(c,b),l/r)),1/(l+r));
}

/* Two nonadjacent spans can meet only when their expanded XY boxes overlap.
 * In that case retain both original chords, including real input crossings. */
static bool near_other_span(const Tip *p,size_t n,size_t i,float padding)
{
    Tip a=p[i],b=p[i+1];
    for (size_t j=0;j+1<n;j++) {
        if (j+1>=i && j<=i+1) continue;
        Tip c=p[j],d=p[j+1];
        if (fminf(a.x,b.x)>fmaxf(c.x,d.x)+padding ||
            fminf(c.x,d.x)>fmaxf(a.x,b.x)+padding ||
            fminf(a.y,b.y)>fmaxf(c.y,d.y)+padding ||
            fminf(c.y,d.y)>fmaxf(a.y,b.y)+padding) continue;
        return true;
    }
    return false;
}

Cubic curve_segment(const Tip *p,size_t n,size_t i,const Model *m,bool *corner_end)
{
    Tip a=p[i],b=p[i+1],d=sub(b,a);
    float dt=sqrtf(tip_distance(a,b));
    *corner_end=corner(p,n,i+1,m->corner_cos);
    Tip left=corner(p,n,i,m->corner_cos) ? d : mul(tangent(p[i-1],a,b),dt);
    Tip right=*corner_end ? d : mul(tangent(a,b,p[i+2]),dt);
    Cubic curve={{a,add(a,mul(left,1.0f/3)),sub(b,mul(right,1.0f/3)),b}};
    /* The Bezier convex hull lies inside the chord capsule. Ordered control
     * projections also prevent reversing on a segment. Use the chord if either
     * condition fails, preserving both raw knots and sharp turns. */
    float u=dot(sub(curve.p[1],a),d),v=dot(sub(curve.p[2],a),d);
    if (u<0||v<u||v>dot(d,d)||chord_distance(curve.p[1],a,b)>m->curve_error||
        chord_distance(curve.p[2],a,b)>m->curve_error || near_other_span(p,n,i,2*m->curve_error)) {
        curve.p[1]=mix(a,b,1.0f/3);
        curve.p[2]=mix(a,b,2.0f/3);
    }
    return curve;
}

typedef struct {
    const Model *m;
    StageTimes *times;
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    Tip last;
    size_t count;
#else
    Trajectory *path;
#endif
} Builder;

static MotionStatus append(Builder *b,Tip p,Phase phase,bool stop)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    if (b->count == NODE_LIMIT) return FULL;
    MotionStatus e = preik_capture_point(p,b->times->stroke,phase,stop);
    if (e) return e;
    b->last=p;
    b->count++;
    return MOTION_OK;
#else
    Trajectory *t=b->path;
    if (t->count==NODE_LIMIT) return FULL;
    Node *node=&t->node[t->count];
    uint32_t start=now(b->times);
    MotionStatus e=ik_tip(b->m,p,t->node[t->count-1].q,node->q);
    if (b->times) b->times->ik+=now(b->times)-start;
    if (e) return e;
    const float *old=t->node[t->count-1].q;
    /* Do not connect distinct elbow branches through joint interpolation. */
    float tool_angle=atan2f(b->m->tool_normal,b->m->fore_link+b->m->tool_along);
    float offset=tool_angle-2*b->m->shoulder_offset-b->m->elbow_offset-3.14159265f;
    float old_bend=sinf(2*old[1]-old[2]+offset);
    float new_bend=sinf(2*node->q[1]-node->q[2]+offset);
    if (old_bend*new_bend < -1e-6f) return JOINT_LIMIT;
    for (int j=0;j<AXES;j++) if (fabsf(node->q[j]-old[j])>3.14159265f) return JOINT_LIMIT;
    node->tip=p; node->phase=phase; node->stop=stop; t->count++;
    return MOTION_OK;
#endif
}

static MotionStatus line_to(Builder *b,Tip dest,Phase phase)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    Tip start=b->last;
    size_t count=b->count;
#else
    Tip start=b->path->node[b->path->count-1].tip;
    size_t count=b->path->count;
#endif
    float distance=tip_distance(start,dest);
    if (distance==0) {
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
        b->path->node[b->path->count-1].stop=true;
#endif
        return MOTION_OK;
    }
    float steps=ceilf(distance/b->m->spacing);
    if (!isfinite(steps)||steps>NODE_LIMIT-count) return FULL;
    size_t n=(size_t)steps;
    for (size_t i=1;i<=n;i++) {
        MotionStatus e=append(b,i==n ? dest : mix(start,dest,(float)i/n),phase,i==n);
        if (e) return e;
    }
    return MOTION_OK;
}

/* At most one pending right sibling per depth. Foreground scratch keeps the
 * subdivision bound independent of the MCU interrupt/call stack. */
typedef struct { Cubic c; unsigned depth; } Subdivision;
static Subdivision pending[11];

static MotionStatus flatten(Builder *builder,const Cubic *curve,bool stop)
{
    size_t used=1;
    pending[0]=(Subdivision){*curve,0};
    while (used) {
        Subdivision current=pending[--used];
        const Tip *p=current.c.p;
        float length=tip_distance(p[0],p[1])+tip_distance(p[1],p[2])+tip_distance(p[2],p[3]);
        if (length<=builder->m->spacing && chord_distance(p[1],p[0],p[3])<=builder->m->chord_error &&
            chord_distance(p[2],p[0],p[3])<=builder->m->chord_error) {
            StageTimes *t=builder->times;
            if(t && t->observe && !t->observe(p[3],t->stroke,(!used?2:0)|(!used && stop?1:0)))return FULL;
            MotionStatus e=append(builder,p[3],DRAW,!used && stop);
            if (e) return e;
            continue;
        }
        if (current.depth==10 || used+2>sizeof pending/sizeof *pending) return FULL;
        Tip a=mix(p[0],p[1],.5f),m=mix(p[1],p[2],.5f),z=mix(p[2],p[3],.5f);
        Tip u=mix(a,m,.5f),v=mix(m,z,.5f),mid=mix(u,v,.5f);
        pending[used++]=(Subdivision){.c={{mid,v,z,p[3]}},.depth=current.depth+1};
        pending[used++]=(Subdivision){.c={{p[0],a,u,mid}},.depth=current.depth+1};
    }
    return MOTION_OK;
}

static MotionStatus plan_input(const Model *m,const StrokeRecord *r,const PresetPlane *plane,
                         const PresetXY *packed,size_t n,Tip start,
                         const float seed[AXES],Trajectory *path,StageTimes *times)
{
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    (void)seed;
    (void)path;
    if (!times) return BAD_INPUT;
#else
    if (!path) return BAD_INPUT;
    path->ready=false; path->count=0;
#endif
    MotionStatus e=validate_model(m);
    if (e) return e;
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
    if (!seed||!n||(!r && !packed)||(r && r[0].stroke_id<0)) return BAD_INPUT;
#else
    if (!n||(!r && !packed)||(r && r[0].stroke_id<0)) return BAD_INPUT;
#endif
    if (packed && (!plane || !isfinite(plane->mm_per_pixel) || plane->mm_per_pixel<=0))
        return BAD_CONFIG;
    if (n>RAW_LIMIT) return FULL;
#ifndef MOTIONSCRIBE_PREIK_CAPTURE
    uint16_t initial[AXES];
    if ((e=pulses(m,seed,initial))) return e;
    if (!isfinite(start.x)||!isfinite(start.y)||!isfinite(start.z)||
        start.x<m->lower.x||start.x>m->upper.x||start.y<m->lower.y||start.y>m->upper.y||
        fabsf(start.z-(m->paper_z+m->lift_mm))>.001f||
        tip_distance(fk_tip(m,seed),start)>m->fk_error||
        seed[3]!=m->fixed[0]||seed[4]!=m->fixed[1]) return TIP_ERROR;
#endif
    size_t count=0;
    for (size_t i=0;i<n;i++) {
        if (r && r[i].stroke_id!=r[0].stroke_id) return BAD_STROKE_ID;
        Tip p=packed ? preset_tip(m,plane,packed[i]) : map_point(m,r[i]);
        if (!isfinite(p.x)||!isfinite(p.y)||p.x<m->lower.x||p.x>m->upper.x||
            p.y<m->lower.y||p.y>m->upper.y) return OUTSIDE;
        if (count && p.x==knots[count-1].x && p.y==knots[count-1].y) continue;
        if (count==KNOT_LIMIT) return FULL;
        knots[count++]=p;
    }
    if(times && times->observe && !times->observe(knots[0],times->stroke,3))return FULL;
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    Builder b={.m=m,.times=times,.last=start,.count=1};
#else
    Builder b={.m=m,.times=times,.path=path};
    path->node[0]=(Node){.tip=start,.phase=TRAVEL_UP,.stop=true};
    memcpy(path->node[0].q,seed,sizeof path->node[0].q); path->count=1;
#endif
    Tip raised=knots[0]; raised.z+=m->lift_mm;
    if ((e=line_to(&b,raised,TRAVEL_UP)) || (e=line_to(&b,knots[0],LOWER))) return e;
    if (count==1 && (e=append(&b,knots[0],DRAW,true))) return e;
    for (size_t i=0;i+1<count;i++) {
        bool stop=false;
        uint32_t tick=now(times);
        Cubic c=curve_segment(knots,count,i,m,&stop);
        if (times) times->spline+=now(times)-tick;
        uint32_t before_ik=times ? times->ik : 0;
        tick=now(times);
        e=flatten(&b,&c,stop);
        if (times) times->sampling+=now(times)-tick-(times->ik-before_ik);
        if (e) return e;
    }
    raised=knots[count-1];raised.z+=m->lift_mm;
    if ((e=line_to(&b,raised,LIFT))) return e;
#ifdef MOTIONSCRIBE_PREIK_CAPTURE
    return MOTION_OK;
#else
    return time_trajectory(m,path);
#endif
}

MotionStatus plan_stroke(const Model *m,const StrokeRecord *r,size_t n,Tip start,
                         const float seed[AXES],Trajectory *path,StageTimes *times)
{
    return plan_input(m,r,NULL,NULL,n,start,seed,path,times);
}

MotionStatus plan_preset_stroke(const Model *m,const PresetPlane *plane,const PresetXY *p,
                               size_t n,Tip start,const float seed[AXES],Trajectory *path,StageTimes *times)
{
    return plan_input(m,NULL,plane,p,n,start,seed,path,times);
}
