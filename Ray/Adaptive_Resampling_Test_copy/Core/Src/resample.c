#include "resample.h"
#include <math.h>
#include <string.h>

/* Cast before subtraction: full int32 range cannot overflow integer math.
 * Distance to the finite segment (clamped projection), not infinite line. */
static double distance2(rs_point p, rs_point a, rs_point b)
{
    double dx=(double)b.x-a.x, dy=(double)b.y-a.y;
    double px=(double)p.x-a.x, py=(double)p.y-a.y;
    double length2=dx*dx+dy*dy, t=0.0;
    if (length2>0.0) t=(px*dx+py*dy)/length2;
    if (t<0.0) t=0.0;
    if (t>1.0) t=1.0;
    px-=t*dx; py-=t*dy;
    return px*px+py*py;
}
rs_status rs_simplify(const rs_point *p, size_t n,
    const size_t *off, size_t strokes, double epsilon,
    size_t *indices, size_t capacity, size_t *out_off, size_t off_capacity,
    rs_workspace *w, rs_metrics *metrics)
{
    size_t s,i,count=0,top=0;
    double max2=0.0;
    if (!p || !off || !indices || !out_off || !w || !metrics || !n ||
        !strokes || !isfinite(epsilon) || epsilon<0.0) return RS_INVALID;
    if (n>RS_MAX_POINTS || strokes>RS_MAX_STROKES) return RS_CAPACITY;
    if (off[0]!=0 || off[strokes]!=n) return RS_INVALID;
    for (s=0;s<strokes;s++)
        if (off[s]>=off[s+1] || off[s+1]>n) return RS_INVALID;
    if (off_capacity<strokes+1) return RS_CAPACITY;
    memset(w->keep,0,n);
    for (s=0;s<strokes;s++) {
        size_t a=off[s], b=off[s+1]-1;
        w->keep[a]=1; w->keep[b]=1;
        w->stack[top++]=(rs_range){a,b};
        while (top) {
            rs_range r=w->stack[--top];
            size_t split=r.first;
            double far2=0.0;
            for (i=r.first+1;i<r.last;i++) {
                double d=distance2(p[i],p[r.first],p[r.last]);
                if (d>far2) { far2=d; split=i; }
            }
            /* Compare lengths, avoiding epsilon-squared overflow. */
            if (sqrt(far2)>epsilon) {
                if (top+2>RS_MAX_POINTS) return RS_CAPACITY;
                w->keep[split]=1;
                w->stack[top++]=(rs_range){split,r.last};
                w->stack[top++]=(rs_range){r.first,split};
            }
        }
    }
    for (i=0;i<n;i++) count+=w->keep[i];
    if (capacity<count) return RS_CAPACITY;
    count=0;
    for (s=0;s<strokes;s++) {
        size_t previous=off[s];
        out_off[s]=count;
        for (i=off[s];i<off[s+1];i++) if (w->keep[i]) {
            size_t j;
            indices[count++]=i;
            for (j=previous;j<=i;j++) {
                double d=distance2(p[j],p[previous],p[i]);
                if (d>max2) max2=d;
            }
            previous=i;
        }
    }
    out_off[strokes]=count;
    metrics->input_count=n; metrics->output_count=count;
    metrics->reduction_percent=100.0*(1.0-(double)count/(double)n);
    metrics->max_deviation=sqrt(max2);
    return RS_OK;
}
