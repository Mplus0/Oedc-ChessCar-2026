/* Optional CPython kernel: finite segments against the four real P1E rectangles.
 * Truly tangent or numerically borderline queries go back to the existing Python
 * narrow phase. No geometry, margins or object order are chosen by this module. */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

enum { MAYBE=-2, CLEAR=-3, WALL=-1 };
#define NAME "P1E.geometry.snapshot"
#define EPS 2e-10
typedef struct { double l,r,b,t; } Rect;
typedef struct { Py_ssize_t n; int count; Rect env,parts[16]; double xy[]; } Snapshot;

static int readrow(PyObject *v,double *x,int n){
    PyObject *s=PySequence_Fast(v,"a coordinate tuple is required");
    if(!s)return 0;
    if(PySequence_Fast_GET_SIZE(s)!=n){Py_DECREF(s);PyErr_SetString(PyExc_ValueError,"coordinate size");return 0;}
    for(int i=0;i<n;i++){x[i]=PyFloat_AsDouble(PySequence_Fast_GET_ITEM(s,i));
        if(PyErr_Occurred()){Py_DECREF(s);return 0;}}
    Py_DECREF(s);return 1;
}
static int rect(PyObject *o,Rect *r){
    double z[4];if(!readrow(o,z,4))return 0;
    *r=(Rect){z[0],z[1],z[2],z[3]};return 1;
}
static void dispose(PyObject *obj){PyMem_Free(PyCapsule_GetPointer(obj,NAME));}
static PyObject *prepare(PyObject *unused,PyObject *args){
    PyObject *positions,*parts,*env;
    if(!PyArg_ParseTuple(args,"O!O!O",&PyTuple_Type,&positions,&PyTuple_Type,&parts,&env))return NULL;
    Py_ssize_t n=PyTuple_GET_SIZE(positions),k=PyTuple_GET_SIZE(parts);
    if(n>65536||k<1||k>16){PyErr_SetString(PyExc_ValueError,"invalid snapshot size");return NULL;}
    Snapshot *w=PyMem_Malloc(sizeof(*w)+(size_t)n*2*sizeof(double));
    if(!w)return PyErr_NoMemory();
    w->n=n;w->count=(int)k;
    if(!rect(env,&w->env))goto failure;
    for(int i=0;i<k;i++)if(!rect(PyTuple_GET_ITEM(parts,i),&w->parts[i]))goto failure;
    for(Py_ssize_t i=0;i<n;i++)if(!readrow(PyTuple_GET_ITEM(positions,i),w->xy+2*i,2))goto failure;
    {PyObject *cap=PyCapsule_New(w,NAME,dispose);if(!cap)goto failure;return cap;}
failure:PyMem_Free(w);return NULL;
}
static inline double dbox(double x,double y,Rect r){
    double a=x<r.l?r.l-x:(x>r.r?x-r.r:0.),b=y<r.b?r.b-y:(y>r.t?y-r.t:0.);return a*a+b*b;
}
static inline int slab(double x,double d,double lo,double hi,double *near,double *far){
    if(d==0.)return x>=lo&&x<=hi;
    double l=(lo-x)/d,r=(hi-x)/d;
    if(l>r){double v=l;l=r;r=v;}
    if(l>*near)*near=l;
    if(r<*far)*far=r;
    return *near<=*far;
}
static inline double cornerdist(double x,double y,double dx,double dy,double len2,double a,double b){
    double f=((a-x)*dx+(b-y)*dy)/len2;if(f<0.)f=0.;else if(f>1.)f=1.;
    double u=x+f*dx-a,v=y+f*dy-b;return u*u+v*v;
}
static inline double segbox(double x,double y,double dx,double dy,double len2,Rect r){
    double d=dbox(x,y,r);if(d==0.||len2==0.)return d;
    double e=dbox(x+dx,y+dy,r);if(e==0.)return 0.;if(e<d)d=e;
    double lo=0.,hi=1.;
    if(slab(x,dx,r.l,r.r,&lo,&hi)&&slab(y,dy,r.b,r.t,&lo,&hi))return 0.;
    /* For two disjoint closed segments the nearest endpoint is on one of them. */
    double u=cornerdist(x,y,dx,dy,len2,r.l,r.b);if(u<d)d=u;
    u=cornerdist(x,y,dx,dy,len2,r.l,r.t);if(u<d)d=u;
    u=cornerdist(x,y,dx,dy,len2,r.r,r.b);if(u<d)d=u;
    u=cornerdist(x,y,dx,dy,len2,r.r,r.t);return u<d?u:d;
}
static int first(const Snapshot *w,double sx,double sy,double ex,double ey,double yaw,double radius,double gap,uint64_t *mask){
    if(!(radius>EPS&&isfinite(sx)&&isfinite(sy)&&isfinite(ex)&&isfinite(ey)&&isfinite(yaw)&&isfinite(gap)))return MAYBE;
    const double c=cos(yaw),s=sin(yaw),ac=fabs(c),as=fabs(s);const Rect e=w->env;
    const double h=(e.r-e.l)*.5,ox=c*(e.l+e.r)*.5,oy=s*(e.l+e.r)*.5;
    const double xr=ac*h+as*e.t,yr=as*h+ac*e.t;
    const double xbound=fmax(fabs(sx+ox),fabs(ex+ox))+xr-(1.5-gap),ybound=fmax(fabs(sy+oy),fabs(ey+oy))+yr-(1.-gap);
    const double margin=fmax(xbound,ybound);
    if(margin>EPS)return WALL;
    if(margin>=-EPS)return MAYBE;
    const double dx=c*(sx-ex)+s*(sy-ey),dy=c*(sy-ey)-s*(sx-ex),len2=dx*dx+dy*dy;
    const double radius_hi=radius+EPS,lo2=(radius-EPS)*(radius-EPS),hi2=radius_hi*radius_hi;
    const double lx=e.l-radius_hi-fmax(0.,dx),rx=e.r+radius_hi-fmin(0.,dx),by=e.b-radius_hi-fmax(0.,dy),ty=e.t+radius_hi-fmin(0.,dy);
    for(Py_ssize_t i=0;i<w->n;i++){
        double xx=w->xy[i*2]-sx,yy=w->xy[i*2+1]-sy,x=c*xx+s*yy,y=c*yy-s*xx;
        if(x<lx||x>rx||y<by||y>ty)continue;
        int ambiguous=0,hit=0;
        for(int j=0;j<w->count;j++){
            Rect b=w->parts[j];
            if(x<b.l-radius_hi-fmax(0.,dx)||x>b.r+radius_hi-fmin(0.,dx)||y<b.b-radius_hi-fmax(0.,dy)||y>b.t+radius_hi-fmin(0.,dy))continue;
            double d=segbox(x,y,dx,dy,len2,b);
            if(d<lo2){hit=1;break;}
            if(d<=hi2)ambiguous=1;
        }
        if(hit){if(!mask)return (int)i;*mask|=((uint64_t)1)<<i;continue;}
        if(ambiguous)return MAYBE;
    }
    return CLEAR;
}
static PyObject *sweep(PyObject *unused,PyObject *args){
    PyObject *cap;double x,y,ex,ey,a,r,g;
    if(!PyArg_ParseTuple(args,"Oddddddd",&cap,&x,&y,&ex,&ey,&a,&r,&g))return NULL;
    Snapshot *w=PyCapsule_GetPointer(cap,NAME);if(!w)return NULL;
    return PyLong_FromLong(first(w,x,y,ex,ey,a,r,g,NULL));
}
static PyObject *hits(PyObject *unused,PyObject *args){
    PyObject *cap;double x,y,ex,ey,a,r,g;uint64_t mask=0;
    if(!PyArg_ParseTuple(args,"Oddddddd",&cap,&x,&y,&ex,&ey,&a,&r,&g))return NULL;
    Snapshot *w=PyCapsule_GetPointer(cap,NAME);if(!w)return NULL;
    if(w->n>62)return PyLong_FromLong(MAYBE);
    int status=first(w,x,y,ex,ey,a,r,g,&mask);
    if(status==WALL||status==MAYBE)return PyLong_FromLong(status);
    return PyLong_FromUnsignedLongLong(mask);
}
static PyObject *spin(PyObject *unused,PyObject *args){
    PyObject *cap;double x,y,a,da,r,g;int n;
    if(!PyArg_ParseTuple(args,"Oddddidd",&cap,&x,&y,&a,&da,&n,&r,&g))return NULL;
    if(n<1||n>1000){PyErr_SetString(PyExc_ValueError,"invalid angular sample count");return NULL;}
    Snapshot *w=PyCapsule_GetPointer(cap,NAME);if(!w)return NULL;
    for(int i=0;i<=n;i++){int h=first(w,x,y,x,y,a+da*i/n,r,g,NULL);if(h!=CLEAR)return PyLong_FromLong(h);}
    return PyLong_FromLong(CLEAR);
}
static PyMethodDef methods[]={{"prepare",prepare,METH_VARARGS,NULL},{"first",sweep,METH_VARARGS,NULL},{"hits",hits,METH_VARARGS,NULL},{"spin",spin,METH_VARARGS,NULL},{NULL,NULL,0,NULL}};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_chess_geometry","R14 optional geometry broad/narrow filter",-1,methods};
PyMODINIT_FUNC PyInit__chess_geometry(void){return PyModule_Create(&module);}
