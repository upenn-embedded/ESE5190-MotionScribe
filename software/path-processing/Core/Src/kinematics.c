#include "motion.h"
#include <math.h>
#include <string.h>
#define PI 3.14159265358979323846f

/* Only a software fixture. Link model and servo angle convention adapted from
 * Fangdong/STM32F411RE_BareMetal/tests/coordinate_ik_bench.c (V5).
 * The paper transform, speed/acceleration, parked axes and pulse tables below
 * are deliberately synthetic. They cannot authorize physical output. */
const Model reference_model = {
    .origin_x=125,.origin_y=18,.xx=.07f,.yy=-.10f,.paper_z=95,.lift_mm=4,
    .lower={115,-20,90},.upper={185,25,110},.base_height=110,.upper_link=70,.fore_link=140,
    .base_zero=PI/2,.shoulder_offset=PI/12,.elbow_offset=PI/2,.fixed={1.42f,1.55f},
    .spacing=1,.curve_error=.12f,.chord_error=.035f,.fk_error=.16f,.corner_cos=.6f,
    .period_us=20000,
    .axis={{0,PI,1.5f,6, PI/2,1500,480,700,2300},
           {0,PI,1.2f,5, PI/2,1505,-470,700,2300},
           {0,PI,1.4f,5, PI/2,1490,460,700,2300},
           {0,PI,1,4, PI/2,1510,-425,700,2300},
           {0,PI,1,4, PI/2,1485,445,700,2300}}
};

float tip_distance(Tip a,Tip b)
{
    float x=a.x-b.x,y=a.y-b.y,z=a.z-b.z;
    return sqrtf(x*x+y*y+z*z);
}

MotionStatus validate_model(const Model *m)
{
    if (!m) return BAD_CONFIG;
    const float fields[]={m->origin_x,m->origin_y,m->xx,m->xy,m->yx,m->yy,m->paper_z,
        m->lift_mm,m->lower.x,m->lower.y,m->lower.z,m->upper.x,m->upper.y,m->upper.z,
        m->base_height,m->upper_link,m->fore_link,m->tool_along,m->tool_normal,
        m->shoulder_offset,m->elbow_offset,m->base_zero,m->fixed[0],m->fixed[1],
        m->spacing,m->curve_error,m->chord_error,m->fk_error,m->corner_cos};
    for (size_t i=0;i<sizeof fields/sizeof *fields;i++) if (!isfinite(fields[i])) return BAD_CONFIG;
    if (fabsf(m->xx*m->yy-m->xy*m->yx)<1e-9f || m->upper_link<=0 || m->fore_link<=0 ||
        m->fore_link+m->tool_along<=0 || m->lift_mm<=0 || m->spacing<=0 || m->fk_error<=0 ||
        m->curve_error<=0 || m->chord_error<=0 || fabsf(m->corner_cos)>=1 ||
        m->lower.x>=m->upper.x || m->lower.y>=m->upper.y || m->lower.z>m->paper_z ||
        m->paper_z+m->lift_mm>m->upper.z || m->period_us<2 || m->period_us>65535) return BAD_CONFIG;
    for (int j=0;j<AXES;j++) {
        const Axis *a=&m->axis[j];
        if (!isfinite(a->low)||!isfinite(a->high)||!isfinite(a->speed)||!isfinite(a->accel)||
            !isfinite(a->zero_rad)||!isfinite(a->zero_us)||!isfinite(a->us_per_rad)||
            a->low>=a->high||a->speed<=0||a->accel<=0||a->us_per_rad==0||
            !a->min_us||a->min_us>=a->max_us||a->max_us>=m->period_us) return BAD_CONFIG;
    }
    return MOTION_OK;
}

Tip map_point(const Model *m,StrokeRecord p)
{
    return (Tip){m->origin_x+m->xx*p.x+m->xy*p.y,m->origin_y+m->yx*p.x+m->yy*p.y,m->paper_z};
}

Tip fk_tip(const Model *m,const float q[AXES])
{
    float yaw=m->base_zero-q[0], a=q[1]-m->shoulder_offset, b=q[2]+m->elbow_offset;
    float u=PI-a,v=a-b,L=m->fore_link+m->tool_along;
    float r=m->upper_link*cosf(u)+L*cosf(v)-m->tool_normal*sinf(v);
    return (Tip){r*cosf(yaw),r*sinf(yaw),
        m->base_height+m->upper_link*sinf(u)+L*sinf(v)+m->tool_normal*cosf(v)};
}

MotionStatus ik_tip(const Model *m,Tip p,const float previous[AXES],float q[AXES])
{
    if (!m||!previous||!q) return BAD_INPUT;
    if (!isfinite(p.x)||!isfinite(p.y)||!isfinite(p.z)||p.x<m->lower.x||p.x>m->upper.x||
        p.y<m->lower.y||p.y>m->upper.y||p.z<m->lower.z||p.z>m->upper.z) return OUTSIDE;
    float r=hypotf(p.x,p.y),h=p.z-m->base_height, L=m->upper_link;
    float distal=hypotf(m->fore_link+m->tool_along,m->tool_normal);
    float c=(r*r+h*h-L*L-distal*distal)/(2*L*distal);
    if (r<.001f||!isfinite(c)||fabsf(c)>1.000002f) return UNREACHABLE;
    float bend=acosf(fmaxf(-1,fminf(1,c)));
    float best=INFINITY;
    for (int branch=-1;branch<=1;branch+=2) {
        float delta=branch*bend;
        float u=atan2f(h,r)-atan2f(distal*sinf(delta),L+distal*cosf(delta));
        float a=PI-u,v=u+delta-atan2f(m->tool_normal,m->fore_link+m->tool_along);
        float trial[AXES]={m->base_zero-atan2f(p.y,p.x),a+m->shoulder_offset,
                           a-v-m->elbow_offset,m->fixed[0],m->fixed[1]};
        float cost=0;
        for (int j=0;j<AXES;j++) {
            if (!isfinite(trial[j])||trial[j]<m->axis[j].low||trial[j]>m->axis[j].high) {cost=INFINITY;break;}
            float diff=trial[j]-previous[j];
            cost+=diff*diff;
        }
        if (cost<best) {best=cost;memcpy(q,trial,sizeof trial);}
    }
    if (!isfinite(best)) return JOINT_LIMIT;
    return tip_distance(fk_tip(m,q),p)<=m->fk_error ? MOTION_OK : TIP_ERROR;
}

MotionStatus pulses(const Model *m,const float q[AXES],uint16_t us[AXES])
{
    if (!m||!q||!us) return BAD_INPUT;
    uint16_t candidate[AXES];
    for (int j=0;j<AXES;j++) {
        const Axis *a=&m->axis[j];
        if (!isfinite(q[j])||q[j]<a->low||q[j]>a->high) return JOINT_LIMIT;
        float value=a->zero_us+(q[j]-a->zero_rad)*a->us_per_rad;
        if (!isfinite(value)||value<a->min_us||value>a->max_us) return PULSE_LIMIT;
        candidate[j]=(uint16_t)floorf(value+.5f);
    }
    memcpy(us,candidate,sizeof candidate);
    return MOTION_OK;
}
