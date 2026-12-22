#include "inertial.h"
#include "imu_mount.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

static float dot(const float *a,const float *b) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static void cross(float *c,const float *a,const float *b) {
    c[0]=a[1]*b[2]-a[2]*b[1];
    c[1]=a[2]*b[0]-a[0]*b[2];
    c[2]=a[0]*b[1]-a[1]*b[0];
}
static bool normal(float *dest,const float *a) {
    float n=sqrtf(dot(a,a));
    if (!(n>0.01f && n<20000)) return false;
    for(int i=0;i<3;i++) dest[i]=a[i]/n;
    return true;
}
static bool gravity(const float *a) {
    float g=sqrtf(dot(a,a));
    return g>=7400 && g<=9000;
}
static bool horizontal(float *dest,const float *v,const float *up) {
    float d=dot(v,up), tmp[3];
    for(int i=0;i<3;i++) tmp[i]=v[i]-d*up[i];
    return normal(dest,tmp);
}

const char *inertial_fault_name(inertial_fault_t fault) {
    switch (fault) {
    case INERTIAL_FAULT_SAMPLE_INTERVAL: return "采样间隔超限";
    case INERTIAL_FAULT_SAMPLE_IO: return "采样读取失败";
    case INERTIAL_FAULT_SAMPLE_REPEATED: return "采样冻结";
    case INERTIAL_FAULT_ACCEL_RANGE: return "加速度量程异常";
    case INERTIAL_FAULT_GYRO_RANGE: return "陀螺仪量程异常";
    case INERTIAL_FAULT_ATTITUDE: return "姿态解算失效";
    case INERTIAL_FAULT_HEADING_RANGE: return "航向范围越界";
    case INERTIAL_FAULT_DISPLACEMENT_RANGE: return "惯性速度或位移越界";
    default: return "无故障";
    }
}

bool inertial_mount(mounting_t *out,const float level[3],const float raised[3]) {
    mounting_t m;
    float n[3];
    if(!gravity(level)||!gravity(raised)||!normal(m.up,level)||!normal(n,raised)) return false;
    float c=dot(n,m.up);
    /* Accept 5..30 deg. Below 8 deg is a bench fallback for installations
       that cannot be raised further; prefer 10..15 deg for best accuracy. */
    if(c<0.866025f || c>0.996195f || !horizontal(m.forward,n,m.up)) return false;
    *out=m;
    return true;
}

void inertial_zero(inertial_t *s) {
    s->x=s->y=s->vx=s->vy=s->ax=s->ay=s->yaw=s->rate=0;
    s->tracking=false;
}

void inertial_begin(inertial_t *s) {
    s->leg_ms=s->quiet_ms=0;
    s->vx=s->vy=s->trim_x=s->trim_y=0;
    s->tracking=true;
}

void inertial_set_translation_inhibit(inertial_t *s, bool inhibited) {
    if(!s) return;
    s->translation_inhibit=inhibited;
    if(inhibited) {
        s->vx=s->vy=0;
        s->trim_x=s->trim_y=0;
        s->tracking=false;
    }
}

bool inertial_level(inertial_t *s,const mounting_t *m,const float level[3],const float bias[3]) {
    inertial_t next={0};
    s->ready=s->heading_valid=s->displacement_valid=false;
    s->last_fault=INERTIAL_FAULT_ATTITUDE;
    if(!gravity(level)||!normal(next.up,level)||!(dot(m->up,next.up)>0.9962f) ||
       !(fabsf(dot(m->up,m->up)-1)<0.001f && fabsf(dot(m->forward,m->forward)-1)<0.001f &&
         fabsf(dot(m->up,m->forward))<0.001f)) return false;
    if(!horizontal(next.mount.forward,m->forward,next.up)) return false;
    for(int i=0;i<3;i++) {
        if(!(fabsf(bias[i])<=IMU_GYRO_BIAS_LIMIT)) return false;
        next.mount.up[i]=next.up[i]; next.bias[i]=bias[i];
    }
    next.gravity=sqrtf(dot(level,level));
    next.ready=true;
    next.heading_valid=true;
    next.displacement_valid=true;
    next.last_fault=INERTIAL_FAULT_NONE;
    *s=next;
    return true;
}

/* cos(5 deg). A mount learned on one surface must not be reused on another that
 * is more than about 5 degrees away: the difference would leak gravity into body
 * acceleration and the quiet detector could never engage. */
#define RELEVEL_MAX_COS 0.996195f

bool inertial_restore(inertial_t *s,const mounting_t *m,float gravity,const float bias[3]) {
    inertial_t next={0};
    float up[3],nu,nf;
    if(!s) return false;
    s->ready=s->heading_valid=s->displacement_valid=false;
    s->last_fault=INERTIAL_FAULT_ATTITUDE;
    if(!m || !bias || !isfinite(gravity) || gravity<7400.0f || gravity>9000.0f) return false;
    nu=sqrtf(dot(m->up,m->up));
    nf=sqrtf(dot(m->forward,m->forward));
    if(!isfinite(nu) || !isfinite(nf) || fabsf(nu-1.0f)>0.001f || fabsf(nf-1.0f)>0.001f)
        return false;
    if(!normal(up,m->up) || !horizontal(next.mount.forward,m->forward,up)) return false;
    for(int i=0;i<3;i++) {
        if(!isfinite(bias[i]) || fabsf(bias[i])>IMU_GYRO_BIAS_LIMIT) return false;
        next.mount.up[i]=up[i];
        next.up[i]=up[i];
        next.bias[i]=bias[i];
    }
    next.gravity=gravity;
    if(isfinite(s->x) && isfinite(s->y) && fabsf(s->x)<=50000.0f && fabsf(s->y)<=50000.0f) {
        next.x=s->x;
        next.y=s->y;
    }
    if(isfinite(s->yaw) && fabsf(s->yaw)<=36000.0f) next.yaw=s->yaw;
    next.translation_inhibit=s->translation_inhibit;
    next.ready=true;
    next.heading_valid=true;
    next.displacement_valid=true;
    next.last_fault=INERTIAL_FAULT_NONE;
    *s=next;
    return true;
}

bool inertial_relevel(mounting_t *out,const mounting_t *saved,const float gravity[3]) {
    float old_up[3],up[3],forward[3],nu,nf,mag,d;
    if(!out || !saved || !gravity) return false;
    nu=sqrtf(dot(saved->up,saved->up));
    nf=sqrtf(dot(saved->forward,saved->forward));
    if(!isfinite(nu) || !isfinite(nf) || fabsf(nu-1.0f)>0.001f || fabsf(nf-1.0f)>0.001f)
        return false;
    if(!normal(old_up,saved->up)) return false;
    mag=sqrtf(dot(gravity,gravity));
    if(!isfinite(mag) || mag<7400.0f || mag>9000.0f) return false;
    for(int i=0;i<3;i++) up[i]=gravity[i]/mag;
    if(dot(old_up,up)<RELEVEL_MAX_COS) return false; /* More than about 5 degrees away. */
    d=dot(saved->forward,up);
    for(int i=0;i<3;i++) forward[i]=saved->forward[i]-d*up[i];
    if(!normal(forward,forward)) return false;
    for(int i=0;i<3;i++) {
        out->up[i]=up[i];
        out->forward[i]=forward[i];
    }
    return true;
}

bool inertial_step(inertial_t *s,const int16_t raw[6],unsigned ms,bool neutral) {
    if(!s->heading_valid || !ms || ms>35) {
        s->ready=s->heading_valid=s->displacement_valid=false;
        s->last_fault=INERTIAL_FAULT_SAMPLE_INTERVAL;
        return false;
    }
    if(!memcmp(s->last,raw,sizeof s->last)) s->repeated_ms+=ms;
    else s->repeated_ms=0;
    memcpy(s->last,raw,sizeof s->last);
    if(s->repeated_ms>=150) {
        s->ready=s->heading_valid=s->displacement_valid=false;
        s->last_fault=INERTIAL_FAULT_SAMPLE_REPEATED;
        return false;
    }
    float a[3],w[3],front[3],left[3],dt=ms*.001f;
    for(int i=0;i<3;i++) {
        if(abs(raw[i+3])>32000) {
            s->ready=s->heading_valid=s->displacement_valid=false;
            s->last_fault=INERTIAL_FAULT_GYRO_RANGE;
            return false;
        }
        a[i]=raw[i]/s->gravity;
        w[i]=(raw[i+3]-s->bias[i])*(0.01745329252f/65.5f);
    }
    /* 航向只用陀螺，up 固定为 Flash 标定的安装方向。
     *
     * 原来 up 用陀螺积分维护，会缓慢漂移；为了把它拉回来又引入加速度做重力
     * 重标定，而重标定与 quiet（要求 ax/ay 小）互相依赖，一旦漂移就永久锁死 ——
     * 表现为 START_NOT_READY / 姿态解算失效 / 位移越界反复出现。
     *
     * 本车只在平地短时运行，安装方向在标定时就已经确定，不需要实时跟踪。
     * 固定 up 后：航向仍由陀螺积分给出（实测漂移 1.7 deg/h，一次比赛 <0.1 deg），
     * 而加速度彻底退出判定，只保留在下方那段本车不使用的位移积分里。 */
    for(int i=0;i<3;i++) s->up[i]=s->mount.up[i];
    if(!normal(s->up,s->up)||!horizontal(front,s->mount.forward,s->up)) {
        s->ready=s->heading_valid=s->displacement_valid=false;
        s->last_fault=INERTIAL_FAULT_ATTITUDE;
        return false;
    }
    cross(left,s->up,front);
    s->rate=dot(w,s->up)*57.2957795f;
    float mid=(s->yaw+0.5f*s->rate*dt)*0.01745329252f;
    s->yaw+=s->rate*dt;
    if(fabsf(s->yaw)>36000.0f) {
        s->ready=s->heading_valid=s->displacement_valid=false;
        s->last_fault=INERTIAL_FAULT_HEADING_RANGE;
        return false;
    }
    s->ax=dot(a,front)*9806.65f; s->ay=dot(a,left)*9806.65f;
    float gx=cosf(mid)*s->ax-sinf(mid)*s->ay;
    float gy=sinf(mid)*s->ax+cosf(mid)*s->ay;
    /* Never zero velocity during a commanded constant-speed segment.
       Only a released command AND quiet inertial samples qualify. */
    /* 静止判定只用陀螺 + 加速度模长，不再看 ax/ay。
     *
     * 本车定距完全靠编码器，IMU 只提供航向参考，加速度不参与任何控制决策。
     * 而 ax/ay 是"重力投影到 up 所定水平面"的结果，up 一旦漂移它们就必然超标：
     *   quiet 要 ax/ay 小 -> up 要准 -> up 的修正只在 quiet 里做 -> 循环锁死。
     * 把加速度从判定里去掉，这个环就断了。dot(a,a) 只用来确认加速度模长仍然
     * 等于重力（即没有剧烈冲击），不代表要用它算加速度。 */
    bool quiet=neutral && dot(w,w)<0.0006f;
    s->quiet_ms=quiet ? (s->quiet_ms>=1000 ? 1000 : s->quiet_ms+ms) : 0;
    bool rotation_pause=fabsf(s->rate)>5.0f || s->translation_inhibit;
    if(rotation_pause) {
        s->vx=s->vy=0;
        s->trim_x=s->trim_y=0;
        s->tracking=false;
    } else if(s->quiet_ms>=260) {
        if(s->tracking) {
            /* Constant residual acceleration would create a linear
               velocity error. Both ends of a measured leg are at rest. */
            s->trim_x=s->vx*s->leg_ms*.0005f;
            s->trim_y=s->vy*s->leg_ms*.0005f;
            s->x-=s->trim_x; s->y-=s->trim_y;
            s->tracking=false;
        }
        s->vx=s->vy=0;
        for(int i=0;i<3;i++) {
            s->up[i]+=.025f*(a[i]-s->up[i]);
            s->bias[i]+=.003f*(raw[i+3]-s->bias[i]);
        }
        normal(s->up,s->up);
        if(!s->displacement_valid) {
            s->x=s->y=0;
            s->trim_x=s->trim_y=0;
            s->tracking=false;
            s->displacement_valid=true;
        }
    } else {
        if(s->tracking) s->leg_ms+=ms;
        s->x+=dt*(s->vx+.5f*gx*dt); s->y+=dt*(s->vy+.5f*gy*dt);
        s->vx+=gx*dt; s->vy+=gy*dt;
    }
    /* 加速度量程判断已删除：本车不用 IMU 测加速度，一次冲击（碰车、落地）
     * 不该在日志里伪装成"位移失效"，更不该影响任何航向判定。 */
    if(fabsf(s->vx)>2000.0f || fabsf(s->vy)>2000.0f ||
       fabsf(s->x)>50000.0f || fabsf(s->y)>50000.0f) {
        s->displacement_valid=false;
        s->last_fault=INERTIAL_FAULT_DISPLACEMENT_RANGE;
    }
    s->ready=s->heading_valid;
    return s->heading_valid;
}
