/* 普通急弯的连续二维控制路径。
 * 仅复用本模块的白段只读查询；绝不写原红色中线、边线或元素状态。
 * 进入仍由原来的单侧横臂实测判据负责，进入后每帧重新测量真实路径。
 */
/* 总开关 CFG_CORNER_PATH_ENABLE 在 vision_corner_boost.inc 顶部统一定义。 */
#define CFG_CORNER_PATH_MIN_LENGTH   (24.0f)
#define CFG_CORNER_PATH_MIN_POINTS   (9)
#define CFG_CORNER_PATH_MAX_POINTS   (80)
#define CFG_CORNER_PATH_STEP         (3.0f)
#define CFG_CORNER_PATH_WIDTH_MAX    (20)
#define CFG_CORNER_PATH_SEED_ROWS    (28)
#define CFG_CORNER_PATH_SEED_DX      (24)
#define CFG_CORNER_PATH_HEADING_W    (24.0f)
#define CFG_CORNER_PATH_HANDOFF      (2)
#define CFG_CORNER_PATH_MAX_MISSES   (2)

/* 0未接管，1实测入弯，2连续测线，3交接确认，4测线暂失效。
 * control_valid 只表示本帧有实测路径，不把历史方向伪装成本帧有效。 */
int g_corner_path_state = 0;
int g_corner_control_points = 0;
int g_corner_control_valid = 0;
static int s_path_active = 0;
static int s_path_seed_x = V_W/2;
static int s_path_heading = 0;
static int s_path_side = 0;
static int s_path_handoff = 0;
static int s_path_misses = 0;
static int s_path_ambiguous = 0;

/* 16个方向，0向上、4向右、8向下、12向左。 */
static const float s_path_dx[16] = {
    0.0f,0.382683f,0.707107f,0.923880f,1.0f,0.923880f,0.707107f,0.382683f,
    0.0f,-0.382683f,-0.707107f,-0.923880f,-1.0f,-0.923880f,-0.707107f,-0.382683f};
static const float s_path_dy[16] = {
    -1.0f,-0.923880f,-0.707107f,-0.382683f,0.0f,0.382683f,0.707107f,0.923880f,
    1.0f,0.923880f,0.707107f,0.382683f,0.0f,-0.382683f,-0.707107f,-0.923880f};

static int path_round(float x) { return (int)(x+(x>=0.0f?0.5f:-0.5f)); }

static void phase_reset_extra(void);
static int s_path_trace_reason=0;

static void path_release(void)
{
    phase_reset_extra();
    s_path_active=0;s_path_handoff=0;s_path_misses=0;
    g_corner_path_state=0;g_corner_control_points=0;g_corner_control_valid=0;
    g_corner_boost_dir=0;g_corner_boost_points=0;s_boost_count=0;
}

/* 当前白线法向上的中心，允许图像边界裁掉一部分线宽；
 * 沿法向走满12像素仍是白色则拒绝，避免沿线方向被误当成线宽。 */
static int path_center(float x,float y,int h,float *cx,float *cy,int *width)
{
    float nx=-s_path_dy[h],ny=s_path_dx[h];
    int sign,n,p=0,m=0,limit=0;
    if(!boost_white(path_round(x),path_round(y)))return 0;
    for(sign=-1;sign<=1;sign+=2){
        int count=0;
        for(n=1;n<=12;++n){
            int xx=path_round(x+(float)(sign*n)*nx);
            int yy=path_round(y+(float)(sign*n)*ny);
            if(xx<0||xx>=V_W||yy<0||yy>=V_H)break;
            if(!boost_white(xx,yy))break;
            count=n;
        }
        if(n>12)limit=1;
        if(sign<0)m=count;else p=count;
    }
    *width=m+p+1;
    if(limit||*width<2||*width>CFG_CORNER_PATH_WIDTH_MAX)return 0;
    *cx=x+0.5f*(float)(p-m)*nx;*cy=y+0.5f*(float)(p-m)*ny;
    return boost_white(path_round(*cx),path_round(*cy));
}

/* 从上一帧近端位置附近找本帧白线，不要求旧逐行路径有10行。
 * 只看近端28行，且限制横向位置变化，不从远端重新跳选一条线。 */
static int path_seed(int *sx,int *sy)
{
    int y,i,best=100000,found=0;
    for(y=V_H-1;y>=V_H-CFG_CORNER_PATH_SEED_ROWS;--y){
        for(i=0;i<g_run_num[y];++i){
            int l=g_runs[y][i].l,r=g_runs[y][i].r,w=r-l+1,x,cost;
            if(w<CFG_RUN_W_MIN||w>CFG_RUN_W_MAX_WIDE)continue;
            x=(l+r)/2;
            if(w>CFG_RUN_W_MAX_NARROW){
                x=s_path_seed_x;if(x<l+1)x=l+1;if(x>r-1)x=r-1;
            }
            if(iabs(x-s_path_seed_x)>CFG_CORNER_PATH_SEED_DX)continue;
            cost=2*(V_H-1-y)+iabs(x-s_path_seed_x);
            if(cost<best){best=cost;*sx=x;*sy=y;found=1;}
        }
    }
    return found;
}

/* 只检查完整落在图内的局部圆环。三条以上独立白色出口意味着
 * 岔口歧义，本模块不抢选支路，交回原元素/控制处理。 */
static int path_junction(int x,int y)
{
    int i,first,prev,groups=0;
    if(x<13||x>=V_W-13||y<13||y>=V_H-13)return 0;
    first=boost_white(x+path_round(12.0f*s_path_dx[0]),y+path_round(12.0f*s_path_dy[0]));
    prev=first;
    for(i=1;i<=16;++i){
        int h=i&15;
        int v=boost_white(x+path_round(12.0f*s_path_dx[h]),y+path_round(12.0f*s_path_dy[h]));
        if(v&&!prev)++groups;
        prev=v;
    }
    return groups>=3;
}

static int path_step(float x,float y,int h,int prev_h,int width,
                     float *cx,float *cy,int *new_width,float *score)
{
    float px=x+CFG_CORNER_PATH_STEP*s_path_dx[h];
    float py=y+CFG_CORNER_PATH_STEP*s_path_dy[h];
    float dx,dy,alignment,shift;
    int k,ray=0;
    if(s_path_dy[h]>0.4f)return 0; /* 不追向车后 */
    if(!path_center(px,py,h,cx,cy,new_width))return 0;
    dx=*cx-x;dy=*cy-y;
    if(dx*dx+dy*dy<2.0f||dx*dx+dy*dy>49.0f)return 0;
    if(dx*s_path_dx[h]+dy*s_path_dy[h]<1.0f)return 0;
    if(!boost_segment_white(path_round(x),path_round(y),path_round(*cx),path_round(*cy)))return 0;
    for(k=1;k<=8;++k){
        if(!boost_white(path_round(*cx+k*s_path_dx[h]),path_round(*cy+k*s_path_dy[h])))break;
        ++ray;
    }
    alignment=s_path_dx[h]*s_path_dx[prev_h]+s_path_dy[h]*s_path_dy[prev_h];
    shift=(*cx-px)*(*cx-px)+(*cy-py)*(*cy-py);
    *score=4.0f*alignment+0.8f*(float)ray-0.15f*(float)iabs(*new_width-width)-0.15f*shift;
    return 1;
}

/* 有序(x,y)路径：每一步可转动扫描方向，同时沿白线法向重新取中心。
 * 横线变斜不再是退出条件。所有相邻点之间仍检查真实白色连通。 */
static int path_trace(void)
{
    int sx,sy,h,best_h=-1,w=8,best_w=0,i,n;
    float x=0.0f,y=0.0f,best_x=0.0f,best_y=0.0f,best_score=-1.0e6f;
    s_boost_count=0;s_path_ambiguous=0;s_path_trace_reason=5;
    if(!path_seed(&sx,&sy))return 0;
    s_path_trace_reason=6;
    for(h=0;h<16;++h){
        float cx,cy,nx,ny,score;int cw,nw;
        if(s_path_dy[h]>0.4f||!path_center((float)sx,(float)sy,h,&cx,&cy,&cw))continue;
        if(!path_step(cx,cy,h,s_path_heading,cw,&nx,&ny,&nw,&score))continue;
        score+=0.2f*(float)s_path_side*s_path_dx[h];
        if(score>best_score){best_score=score;best_h=h;best_x=cx;best_y=cy;best_w=cw;}
    }
    if(best_h<0)return 0;
    x=best_x;y=best_y;w=best_w;h=best_h;
    s_path_heading=h;
    boost_append(path_round(x),path_round(y));
    for(n=1;n<CFG_CORNER_PATH_MAX_POINTS;++n){
        static const int offsets[9]={0,-1,1,-2,2,-3,3,-4,4};
        int t,bh=-1,bw=0;
        float bx=0.0f,by=0.0f,bs=-1.0e6f;
        if((n%4)==0&&path_junction(path_round(x),path_round(y))){
            s_path_ambiguous=1;s_path_trace_reason=8;return 0;
        }
        for(t=0;t<9;++t){
            int nh=(h+offsets[t]+16)&15,nw,visited=0;
            float nx,ny,score;
            if(t>=5&&bh>=0)break; /* 常规先试±45度，无路时再试急转 */
            if(!path_step(x,y,nh,h,w,&nx,&ny,&nw,&score))continue;
            if(ny>(float)sy+4.0f)continue;
            for(i=0;i<s_boost_count-1;++i){
                float dx=nx-s_boost_x[i],dy=ny-s_boost_y[i];
                if(dx*dx+dy*dy<3.0f){visited=1;break;}
            }
            if(visited)continue;
            if(score>bs){bs=score;bh=nh;bx=nx;by=ny;bw=nw;}
        }
        if(bh<0)break;
        x=bx;y=by;h=bh;w=bw;
        boost_append(path_round(x),path_round(y));
    }
    s_path_trace_reason=7;
    if(s_boost_count<CFG_CORNER_PATH_MIN_POINTS||
       boost_path_length(s_boost_count)<CFG_CORNER_PATH_MIN_LENGTH)return 0;
    s_path_seed_x=s_boost_x[0];s_path_trace_reason=0;
    return 1;
}

/* 普通急弯分阶段控制，所有目标仍来自本帧真实白线路径。 */
#define CFG_CORNER_TURN_START_DIST    (28.0f)
#define CFG_CORNER_TURN_FULL_DIST     (12.0f)
#define CFG_CORNER_PHASE_HEADING_W    (18.0f)
#define CFG_CORNER_OBSERVE_SPEED      (85)
#define CFG_CORNER_TURN_SPEED         (75)
#define CFG_CORNER_RECOVER_SPEED      (65)
#define CFG_CORNER_RECOVER_FRAMES     (6)
#define CFG_CORNER_SUSPEND_FRAMES     (4)
#define CFG_CORNER_RETURN_STEP        (0.25f)
#define CORNER_DIAG_FRAMES            (32)

int g_corner_speed_pct=100;
int g_corner_bend_distance=-1;
int g_corner_reject_reason=0;
int g_corner_last_reject=0;
/* reason: 1明确其他元素/冷却，2疑似元素暂停，3十字锁定，
 * 4未找到入口，5无近端种子，6无可走方向，7路径支持不足，
 * 8局部分支歧义，9重定位超时。 */
typedef struct {
    unsigned short seq;
    uint8 phase,reason,raw_rows,points,speed,flags;
    short err10,distance;
} corner_diag_t;
corner_diag_t g_corner_diag[CORNER_DIAG_FRAMES];
int g_corner_diag_head=0,g_corner_diag_count=0,g_corner_diag_frozen=0;
static unsigned short s_corner_diag_seq=0;
static float s_path_progress=0.0f,s_path_return=0.0f;
static int s_path_committed=0,s_path_suspended=0,s_path_speed_recover=0;
/* 上一弯已出现明显转向姿态；仅供短直线后的下一弯重新分段。 */
static int s_path_turn_seen=0;

static void phase_reason(int reason)
{
    g_corner_reject_reason=reason;
    if(reason&&((reason!=4)||g_path_rows<3))g_corner_last_reject=reason;
}
static void phase_log(void)
{
    if(g_corner_diag_frozen)return;
    corner_diag_t *d=&g_corner_diag[g_corner_diag_head];
    d->seq=++s_corner_diag_seq;d->phase=(uint8)g_corner_path_state;
    d->reason=(uint8)g_corner_reject_reason;d->raw_rows=(uint8)g_path_rows;
    d->points=(uint8)g_corner_control_points;d->speed=(uint8)g_corner_speed_pct;
    d->flags=(uint8)((g_cross_rows?1:0)|(g_isle_rows?2:0)|(g_fork_rows?4:0)|(s_path_committed?8:0));
    d->err10=(short)(g_steer_err*10.0f);d->distance=(short)g_corner_bend_distance;
    g_corner_diag_head=(g_corner_diag_head+1)%CORNER_DIAG_FRAMES;
    if(g_corner_diag_count<CORNER_DIAG_FRAMES)++g_corner_diag_count;
    if(g_corner_reject_reason==9||g_corner_reject_reason==10||
       (g_corner_reject_reason==4&&g_lost_cnt>=10))g_corner_diag_frozen=1;
}
static void phase_reset_extra(void)
{
    s_path_progress=0.0f;s_path_return=0.0f;s_path_committed=0;
    s_path_suspended=0;s_path_speed_recover=0;s_path_turn_seen=0;
    g_corner_speed_pct=100;g_corner_bend_distance=-1;
}
static void phase_finish(void)
{
    int pct=g_corner_speed_pct;
    path_release();
    g_corner_speed_pct=pct;s_path_speed_recover=pct<100;
}
static float phase_abs(float x){return x<0.0f?-x:x;}
static int phase_cross_live(void)
{
#if CFG_CROSS_LOCK
    /* track_build() 找不到起点会提前返回，旧计数不会清零。
     * 真正本帧直行锁定会生成到顶的合成路径，且边界均为-1。 */
    return s_cross_lock_cnt>0&&g_path_rows>=CFG_MIN_ROWS_STEER&&
           g_path_top==0&&g_edge_l[0]<0&&g_edge_r[0]<0;
#else
    return 0;
#endif
}

/* 只在十字已解除锁定、原判定为普通、入口极近但旧路径已不足3行时
 * 使用。必须是靠近原近端参考的一侧横臂，双侧横线一律拒绝。 */
static int phase_cross_near_entry(void)
{
    int y,i,ref=s_prev_bottom>=0?s_prev_bottom:V_W/2;
    if(s_cross_after<=0)return 0;
    for(y=V_H-1;y>=V_H-24;--y){
        for(i=0;i<g_run_num[y];++i){
            int l=g_runs[y][i].l,r=g_runs[y][i].r,w=r-l+1,dl=ref-l,dr=r-ref,side=0;
            if(w<CFG_RUN_W_MAX_NARROW||w>CFG_RUN_W_MAX_WIDE||dl<0||dr<0)continue;
            if(boost_forward_connected(ref,y))continue;
            if(dl<=CFG_CORNER_NEAR_END+4&&dr>=CFG_BOOST_CORNER_MIN_SIDE+8)side=1;
            if(dr<=CFG_CORNER_NEAR_END+4&&dl>=CFG_BOOST_CORNER_MIN_SIDE+8)side=-1;
            if(!side)continue;
            s_path_seed_x=ref;s_path_heading=0;s_path_side=side;
            if(!path_trace())return 0;
            s_path_active=1;s_path_progress=1.0f;s_path_committed=1;
            s_path_handoff=0;s_path_return=0.0f;s_path_misses=0;
            return 1;
        }
    }
    return 0;
}

static int phase_command(int ordinary_fresh,float ordinary_err,int ordinary_x,int ordinary_y,float previous_err)
{
    int i,index=1,a,b,bend=0,bend_side=0,next_bend=0,handoff=0;
    float dist=0.0f,total=0.0f,target,dx,dy,length,heading,err,u;
    float ix=(float)s_boost_x[3]-s_boost_x[0],iy=(float)s_boost_y[3]-s_boost_y[0];
    float il=sqrtf(ix*ix+iy*iy);
    for(i=1;i<s_boost_count-2&&il>1.0f;++i){
        int lo=i>1?i-2:0;
        float tx=(float)s_boost_x[i+2]-s_boost_x[lo];
        float ty=(float)s_boost_y[i+2]-s_boost_y[lo];
        float tl=sqrtf(tx*tx+ty*ty);
        dx=(float)s_boost_x[i]-s_boost_x[i-1];dy=(float)s_boost_y[i]-s_boost_y[i-1];
        dist+=sqrtf(dx*dx+dy*dy);
        if(tl>1.0f&&(tx*ix+ty*iy)/(tl*il)<0.75f){
            float turn=ix*ty-iy*tx;
            bend=1;bend_side=turn>0.0f?1:(turn<0.0f?-1:0);break;
        }
    }
    g_corner_bend_distance=bend?(int)dist:-1;
    /* 不等普通循迹交接完才允许下一弯：
     * 先实测到上一弯的明显倾转，再测到近端重新朝前、前方另有弯角，
     * 才重新按距离推进。不能只因距离变大就清零，否则会削弱同一个弯。
     * 全路径仍照常爬到远端；这里只复位控制进度，不截断下一弯的测量。 */
    if(s_path_committed&&il>1.0f&&phase_abs(ix/il)>0.55f)s_path_turn_seen=1;
    next_bend=s_path_committed&&s_path_turn_seen&&bend&&bend_side!=0&&
        dist>CFG_CORNER_TURN_FULL_DIST+4.0f&&il>1.0f&&phase_abs(ix/il)<0.35f;
    /* 原交接阶段的重分段条件保留；新增短直线下尚未交接的通路。 */
    if((s_path_return>0.0f&&bend&&dist>CFG_CORNER_TURN_FULL_DIST+4.0f&&
        il>1.0f&&phase_abs(ix/il)<0.65f)||next_bend){
        s_path_progress=0.0f;s_path_committed=0;s_path_return=0.0f;s_path_handoff=0;
        s_path_turn_seen=0;
        if(next_bend)s_path_side=bend_side; /* 连续左右反向弯不继承旧方向偏好。 */
    }
    u=bend?(CFG_CORNER_TURN_START_DIST-dist)/
        (CFG_CORNER_TURN_START_DIST-CFG_CORNER_TURN_FULL_DIST):s_path_progress;
    if(u<0.0f)u=0.0f;
    if(u>1.0f)u=1.0f;
    if(!bend&&il>1.0f&&(ix/il)*(float)s_path_side>0.65f)u=1.0f;
    if(u>s_path_progress)s_path_progress=u;
    u=s_path_progress;if(u>=0.95f)s_path_committed=1;
    target=tune_get(TUNE_LOOKAHEAD);
    if(target<CFG_CORNER_PATH_MIN_LENGTH)target=CFG_CORNER_PATH_MIN_LENGTH;
    if(bend){
        float before=dist-4.0f,after=dist+CFG_BOOST_CORNER_SIDE_LOOK;
        if(before<6.0f)before=6.0f;
        target=before+u*(after-before);
    }
    for(i=1;i<s_boost_count;++i){
        dx=(float)s_boost_x[i]-s_boost_x[i-1];dy=(float)s_boost_y[i]-s_boost_y[i-1];
        total+=sqrtf(dx*dx+dy*dy);index=i;if(total>=target)break;
    }
    a=index>2?index-2:0;b=index+2<s_boost_count?index+2:s_boost_count-1;
    dx=(float)s_boost_x[b]-s_boost_x[a];dy=(float)s_boost_y[b]-s_boost_y[a];
    length=sqrtf(dx*dx+dy*dy);if(length<1.0f)return 0;
    heading=dx/length;
    {
        float unw=phase_abs(heading)/0.55f;
        if(unw>1.0f)unw=1.0f;
        err=(float)((int)s_boost_x[index]-V_W/2)*CFG_ERR_OFF_W*
            (1.0f+(CFG_BOOST_CORNER_GAIN-1.0f)*u)+heading*CFG_CORNER_PHASE_HEADING_W*u*unw;
    }
    if(err>90.0f)err=90.0f;
    if(err< -90.0f)err= -90.0f;
    /* 只限制增大/突然反向；同方向真实收回转向不再被旧下限拖住。 */
    {
        float step=10.0f+26.0f*u;
        if(err*previous_err<0.0f){
            if(phase_abs(err)>step)err=err>0.0f?step:-step;
        }else if(phase_abs(err)>phase_abs(previous_err)+step){
            err=err>0.0f?phase_abs(previous_err)+step:-phase_abs(previous_err)-step;
        }
    }
    if(ordinary_fresh&&(!bend||(s_path_committed&&
       il>1.0f&&phase_abs(ix/il)>0.65f))&&g_path_rows>=24&&ordinary_x>=0&&ordinary_y>=0&&
       phase_abs(heading)<0.35f&&phase_abs(err-ordinary_err)<8.0f){
        int closest=0,dd=V_H;
        for(i=0;i<s_boost_count;++i){int d=iabs((int)s_boost_y[i]-ordinary_y);if(d<dd){dd=d;closest=i;}}
        if(dd<=4&&iabs((int)s_boost_x[closest]-ordinary_x)<=6)handoff=1;
    }
    s_path_handoff=handoff?s_path_handoff+1:0;
    if(s_path_handoff>=CFG_CORNER_PATH_HANDOFF)s_path_return+=CFG_CORNER_RETURN_STEP;
    else if(!handoff)s_path_return=0.0f;
    if(s_path_return>=1.0f){phase_finish();return 0;}
    if(s_path_return>0.0f)err=(1.0f-s_path_return)*err+s_path_return*ordinary_err;
    g_corner_path_state=s_path_return>0.0f||handoff?3:(u>0.01f?2:1);
    g_corner_speed_pct=u>0.01f?CFG_CORNER_TURN_SPEED:CFG_CORNER_OBSERVE_SPEED;
    g_steer_err=err;g_look_x=s_boost_x[index];g_look_y=s_boost_y[index];
    g_corner_boost_dir=err>0.0f?1:(err<0.0f?-1:0);g_corner_boost_points=s_boost_count;
    g_corner_control_points=s_boost_count;g_corner_control_valid=1;
    return 1;
}

static int phase_update(int previously_allowed,float previous_err)
{
    int fresh=g_path_rows>=CFG_MIN_ROWS_STEER&&g_look_x>=0&&g_look_y>=0;
    int ox=g_look_x,oy=g_look_y,block=elem_corner_block_reason();
    float ordinary=g_steer_err;
    (void)previously_allowed;
    g_corner_reject_reason=0;g_corner_control_valid=0;g_corner_control_points=0;
    if(!CFG_CORNER_PATH_ENABLE||!CFG_CORNER_BOOST_ENABLE){path_release();return boost_try_entry(0);}
    if(block==1){path_release();phase_reason(1);return 0;}
    if(phase_cross_live()){path_release();phase_reason(3);return 0;}
    if(block==2){
        ++s_path_suspended;g_corner_speed_pct=100;g_corner_boost_dir=0;g_corner_boost_points=0;s_boost_count=0;
        g_corner_path_state=s_path_active?5:0;phase_reason(2);
        if(s_path_suspended>CFG_CORNER_SUSPEND_FRAMES){path_release();phase_reason(10);}
        return 0;
    }
    s_path_suspended=0;
    if(s_path_active){
        if(path_trace()){
            s_path_misses=0;
            return phase_command(fresh,ordinary,ox,oy,previous_err);
        }
        ++s_path_misses;g_corner_boost_dir=0;g_corner_boost_points=0;s_boost_count=0;
        g_corner_path_state=4;g_corner_speed_pct=CFG_CORNER_RECOVER_SPEED;
        if(!fresh){g_look_x=-1;g_look_y=-1;}
        phase_reason(s_path_trace_reason?s_path_trace_reason:7);
        if(s_path_ambiguous){phase_finish();phase_reason(8);}
        else if(s_path_misses>CFG_CORNER_RECOVER_FRAMES){phase_finish();phase_reason(9);}
        return 0;
    }
    if(s_path_speed_recover&&fresh){
        g_corner_speed_pct+=2;
        if(g_corner_speed_pct>=100){g_corner_speed_pct=100;s_path_speed_recover=0;}
    }
    if(boost_try_entry(1)){
        s_path_active=1;s_path_handoff=0;s_path_misses=0;s_path_progress=0.0f;s_path_return=0.0f;
        s_path_committed=0;s_path_speed_recover=0;
        s_path_seed_x=s_boost_x[0];s_path_heading=0;s_path_side=g_corner_boost_dir;
        g_steer_err=ordinary;g_look_x=ox;g_look_y=oy;
        return phase_command(fresh,ordinary,ox,oy,previous_err);
    }
    g_steer_err=ordinary;g_look_x=ox;g_look_y=oy;
    if(phase_cross_near_entry())return phase_command(fresh,ordinary,ox,oy,previous_err);
    phase_reason(4);return 0;
}

static int path_command_v3(int ordinary_fresh,float ordinary_err,float reference_err,int ordinary_x,int ordinary_y)
{
    int i,index=1,a,b,handoff=0;
    float total=0.0f,target=tune_get(TUNE_LOOKAHEAD),dx,dy,length,heading,err;
    if(target<CFG_CORNER_PATH_MIN_LENGTH)target=CFG_CORNER_PATH_MIN_LENGTH;
    /* 仍在拐角之前时，把前瞻推进到弯后的实测段，避免弧长刚够
     * LOOK就停在横臂起点，再次把有效的大转向削弱。 */
    if(s_boost_count>=9){
        float ix=(float)s_boost_x[3]-s_boost_x[0];
        float iy=(float)s_boost_y[3]-s_boost_y[0];
        float il=sqrtf(ix*ix+iy*iy),walk=0.0f;
        for(i=1;i<s_boost_count-2&&il>1.0f;++i){
            int lo=i>1?i-2:0;
            float tx=(float)s_boost_x[i+2]-s_boost_x[lo];
            float ty=(float)s_boost_y[i+2]-s_boost_y[lo];
            float tl=sqrtf(tx*tx+ty*ty);
            dx=(float)s_boost_x[i]-s_boost_x[i-1];dy=(float)s_boost_y[i]-s_boost_y[i-1];
            walk+=sqrtf(dx*dx+dy*dy);
            if(tl>1.0f&&(tx*ix+ty*iy)/(tl*il)<0.75f){
                float after=walk+CFG_BOOST_CORNER_SIDE_LOOK;
                if(target<after)target=after;
                break;
            }
        }
    }
    for(i=1;i<s_boost_count;++i){
        dx=(float)s_boost_x[i]-s_boost_x[i-1];dy=(float)s_boost_y[i]-s_boost_y[i-1];
        total+=sqrtf(dx*dx+dy*dy);index=i;
        if(total>=target)break;
    }
    a=index>2?index-2:0;b=index+2<s_boost_count?index+2:s_boost_count-1;
    dx=(float)s_boost_x[b]-s_boost_x[a];dy=(float)s_boost_y[b]-s_boost_y[a];
    length=sqrtf(dx*dx+dy*dy);if(length<1.0f)return 0;
    heading=dx/length;
    err=(float)((int)s_boost_x[index]-V_W/2)*CFG_ERR_OFF_W*CFG_BOOST_CORNER_GAIN+
        heading*CFG_CORNER_PATH_HEADING_W;
    /* 只用本帧真实普通循迹输出做下限；旧路径失效时绝不反复放大
     * 上帧的辅助误差，否则会在连续帧中递增到满转向。 */
    if(ordinary_fresh&&err*ordinary_err>0.0f){
        float floor=ordinary_err*CFG_BOOST_CORNER_GAIN;
        if((err>0.0f&&floor>err)||(err<0.0f&&floor<err))err=floor;
    }
    if(ordinary_fresh&&err*reference_err>0.0f&&
       ((err>0.0f&&reference_err>err)||(err<0.0f&&reference_err<err)))err=reference_err;
    if(err>90.0f)err=90.0f;
    if(err< -90.0f)err= -90.0f;
    if(ordinary_fresh&&err*ordinary_err>0.0f&&
       ((ordinary_err>0.0f&&ordinary_err>err)||(ordinary_err<0.0f&&ordinary_err<err)))
        err=ordinary_err;
    /* 普通路径稳定接上出弯线后再交还；不因横臂变斜或竖段不足10行退出。 */
    if(ordinary_fresh&&g_path_rows>=24&&ordinary_x>=0&&ordinary_y>=0&&
       heading<0.35f&&heading> -0.35f&&err-ordinary_err<8.0f&&err-ordinary_err> -8.0f){
        int closest=0,dist=V_H;
        for(i=0;i<s_boost_count;++i){int d=iabs((int)s_boost_y[i]-ordinary_y);if(d<dist){dist=d;closest=i;}}
        if(dist<=4&&iabs((int)s_boost_x[closest]-ordinary_x)<=6)handoff=1;
    }
    s_path_handoff=handoff?s_path_handoff+1:0;
    if(s_path_handoff>=CFG_CORNER_PATH_HANDOFF){path_release();return 0;}
    g_corner_path_state=handoff?3:2;
    g_steer_err=err;g_look_x=s_boost_x[index];g_look_y=s_boost_y[index];
    g_corner_boost_dir=err>0.0f?1:(err<0.0f?-1:0);
    g_corner_boost_points=s_boost_count;
    g_corner_control_points=s_boost_count;g_corner_control_valid=1;
    return 1;
}

static int path_v3_legacy(int boost_before)
{
    int fresh=g_path_rows>=CFG_MIN_ROWS_STEER&&g_look_x>=0&&g_look_y>=0;
    int original_x=g_look_x,original_y=g_look_y;
    float original=g_steer_err,reference=g_steer_err;
    g_corner_control_valid=0;g_corner_control_points=0;
    if(!CFG_CORNER_PATH_ENABLE){path_release();return boost_try_entry(boost_before);}
    if(!CFG_CORNER_BOOST_ENABLE||!boost_before||!elem_corner_boost_allowed()){
        path_release();return 0;
    }
#if CFG_CROSS_LOCK
    if(s_cross_lock_cnt>0){path_release();return 0;}
#endif
    if(s_path_active){
        /* 先保存原版同帧能给出的有效急弯请求作为下限。只读旧输入，
         * 再恢复原输出供测线使用；不重复放大上一帧的辅助请求。 */
        if(fresh&&boost_try_entry(boost_before))reference=g_steer_err;
        g_steer_err=original;g_look_x=original_x;g_look_y=original_y;
        if(path_trace()){
            s_path_misses=0;
            return path_command_v3(fresh,original,reference,original_x,original_y);
        }
        ++s_path_misses;g_corner_boost_dir=0;g_corner_boost_points=0;s_boost_count=0;
        g_corner_path_state=4;
        if(!fresh){g_look_x=-1;g_look_y=-1;} /* 失效时不再显示上一帧的绿色目标。 */
        if(s_path_ambiguous||s_path_misses>CFG_CORNER_PATH_MAX_MISSES)path_release();
        return 0; /* 不把历史点冒充新路径，原有丢线保护仍有效。 */
    }
    if(boost_try_entry(boost_before)){
        s_path_active=1;s_path_handoff=0;s_path_misses=0;
        s_path_seed_x=s_boost_x[0];s_path_heading=0;s_path_side=g_corner_boost_dir;
        g_corner_control_valid=1;g_corner_control_points=s_boost_count;g_corner_path_state=1;
        return 1;
    }
    return 0;
}


int track_corner_boost(int previously_allowed,float previous_err)
{
    int valid;
    if(CFG_CORNER_PHASE_ENABLE)valid=phase_update(previously_allowed,previous_err);
    else {g_corner_speed_pct=100;valid=path_v3_legacy(previously_allowed);}
    phase_log();
    return valid;
}
int track_corner_path_count(void){return g_corner_control_valid?s_boost_count:0;}
int track_corner_path_point(int index,int *x,int *y)
{
    if(!g_corner_control_valid||index<0||index>=s_boost_count)return 0;
    *x=s_boost_x[index];*y=s_boost_y[index];return 1;
}
