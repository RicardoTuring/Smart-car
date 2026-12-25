#include "car.h"
#include "car_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static unsigned char img[120][160];
static VisionConfig cfg={1,70,5,42,56,75.17f};
static int checks;
static void rect(int x1,int x2,int y1,int y2) {
    int x,y;
    for(y=y1;y<=y2;y++) for(x=x1;x<=x2;x++) img[y][x]=200;
}
static VisionResult frame(int dir,int cx,int y,int thick,int tilt) {
    int x,h;
    VisionResult r;
    VisionContext v;
    Vision_Init(&v);
    memset(img,0,sizeof img);
    rect(cx-5,cx+5,dir==2||!dir?0:y,119);
    if(dir) for(x=dir==1?cx:0;x<=(dir==-1?cx:159);x++){
        h=y+(x-cx)*tilt/10;
        if(h>=thick/2 && h+thick/2<120) rect(x,x,h-thick/2,h+thick/2);
    }
    Vision_Process(&v,&cfg,*img,1,0,&r);
    {
        int l=0, right=0;
        for(x=0;x<160;x++) if(v.bar_y[x]){
            assert(v.bar_y[x]<119 && img[v.bar_y[x]][x]>=cfg.threshold);
            if(x<cx)l++; else right++;
        }
        assert((l>=7)==(dir==-1||dir==2));
        assert((right>=7)==(dir==1||dir==2));
    }
    return r;
}
static void check_drive(int dir, int cross, unsigned age){
    Car c;
    VisionResult r=frame(dir,75,58,9,0);
    float expected, left_bias=CAR_START_BIAS;
    Car_Init(&c);
    Car_SetVision(&c,&r);
    assert(Car_Start(&c,0));
    c.launch_ms=600;
    c.base_speed=CAR_SPEED_CORNER;
    c.moved_l=c.moved_r=4;
    if(cross)c.track=TRACK_CROSS;
    Car_Tick5ms(&c,0,0,age);
    if(dir==1 && !cross && age<=CAR_FRAME_WARN_MS)
        left_bias=CAR_START_BIAS*CAR_LEFT_OUTER_FF+CAR_RIGHT_LEFT_EXTRA_MAX;
    if(dir==-1)left_bias*=CAR_LEFT_INNER_FF;
    expected=left_bias+(CAR_LEFT_PI_KP+CAR_LEFT_PI_KI*CAR_DT)*c.target_l;
    assert(fabsf(c.duty_l-expected)<0.00001f);
    if(dir==1 && !cross && age<=CAR_FRAME_WARN_MS){
        assert(fabsf(c.target_l-0.41f)<0.00001f);
        assert(c.target_r==-CAR_RIGHT_INNER_MPS && c.duty_r<0.0f);
    }else assert(c.target_r>=0.0f);
    expected=(c.target_r<0.0f ? -CAR_REVERSE_BIAS*CAR_RIGHT_INNER_FF :
              CAR_START_BIAS*(dir==-1?CAR_RIGHT_OUTER_FF:1.0f))+
             (CAR_RIGHT_PI_KP+CAR_RIGHT_PI_KI*CAR_DT)*c.target_r;
    assert(fabsf(c.duty_r-expected)<0.00001f);
    if(dir==1 && !cross && age==5){
        printf("Right turn: targets %.3f/%.3f duty %.4f/%.4f\n",
               c.target_l,c.target_r,c.duty_l,c.duty_r);
        c.left_pi.integral=CAR_DUTY_MAX;
        Car_Tick5ms(&c,0,0,10);
        assert(c.duty_l==CAR_DUTY_MAX);
    }
}
static void check_reverse_transition(void){
    Car c;
    VisionResult r=frame(1,75,58,9,0);
    Car_Init(&c);
    Car_SetVision(&c,&r);
    assert(Car_Start(&c,0));
    c.base_speed=CAR_SPEED_STRAIGHT;
    c.launch_ms=600;
    c.target_r=CAR_SPEED_STRAIGHT;
    c.right_pi.integral=0.45f;
    c.speed_r=0.35f;
    Car_Tick5ms(&c,0,2,5);
    assert(c.target_r<0 && c.duty_r<0 && c.duty_r>=-0.24f);
    c.speed_r=0;
    Car_Tick5ms(&c,0,0,10);
    assert(c.right_pi.integral<0);
    c.right_pi.integral=-0.24f;
    Car_Tick5ms(&c,0,0,15);
    assert(c.duty_r==-0.24f);
    r=frame(0,75,58,9,0);
    r.sequence=2; r.capture_ms=20;
    Car_SetVision(&c,&r);
    Car_Tick5ms(&c,0,0,25);
    assert(c.target_r>0 && c.duty_r>0 && c.right_pi.integral>0);
}
static void check_left_assist(void){
    const float speeds[]={0.0f,0.31f,0.41f,0.45f};
    const float extra[]={0.10f,0.05f,0.0f,0.0f};
    int i;
    for(i=0;i<4;i++){
        Car c;
        float baseline;
        VisionResult r=frame(1,75,58,9,0);
        Car_Init(&c); Car_SetVision(&c,&r); assert(Car_Start(&c,0));
        c.base_speed=CAR_SPEED_CORNER;
        c.launch_ms=600;
        c.moved_l=c.moved_r=4;
        c.speed_l=speeds[i]/(1-CAR_SPEED_ALPHA);
        Car_Tick5ms(&c,0,0,5);
        baseline=CAR_START_BIAS*CAR_LEFT_OUTER_FF+
                 (CAR_LEFT_PI_KP+CAR_LEFT_PI_KI*CAR_DT)*(c.target_l-c.speed_l);
        assert(fabsf(c.duty_l-baseline-extra[i])<0.00001f);
        assert(c.duty_r<0);
        printf("left speed %.2f duty %.4f -> %.4f\n",c.speed_l,baseline,c.duty_l);
    }
}
static void check_normal_turns(void){
    int i;
    for(i=-1;i<=1;i++){
        Car c;
        VisionResult r=frame(0,75,58,9,0);
        float l,rgt;
        r.heading=0; r.error_x=i*0.6f;
        Car_Init(&c); Car_SetVision(&c,&r); assert(Car_Start(&c,0));
        c.launch_ms=600; c.base_speed=CAR_SPEED_CORNER;
        c.moved_l=c.moved_r=4;
        Car_Tick5ms(&c,0,0,5);
        l=c.duty_l-(c.left_pi.kp+c.left_pi.ki*CAR_DT)*c.target_l;
        rgt=c.duty_r-(c.right_pi.kp+c.right_pi.ki*CAR_DT)*c.target_r;
        assert(fabsf(l-(i==1?CAR_START_BIAS*(1.0f+CAR_LEFT_OUTER_FF)*0.5f+0.5f*CAR_RIGHT_LEFT_EXTRA_MAX:CAR_START_BIAS))<0.00001f);
        assert(fabsf(rgt-0.10f)<0.00001f && c.target_r>0);
        printf("omega %.2f left/right bias %.3f/%.3f\n",c.omega,l,rgt);
    }
    {
        Car c;
        Car_Init(&c); Car_Tick5ms(&c,2,1,5);
        assert(fabsf(c.speed_l-c.speed_r)<0.000001f);
    }
}
/* Slopes in tenths. Perpendicular when dx/dy of stem + dy/dx of arm = 0. */
static int check_angles(void){
    int dir, stem, arm, x, y, mid, bad=0, n=0, accepted, expect, rads;
    VisionContext v;
    VisionResult r;
    for(dir=-1;dir<=1;dir+=2)for(stem=-2;stem<=2;stem+=2)
    for(arm=-5;arm<=5;arm++){
        float deviation=fabsf(atanf(stem/10.0f)+atanf(arm/10.0f))*57.29578f;
        if(deviation>12 && deviation<18)continue;
        memset(img,0,sizeof img);
        for(y=58;y<120;y++){
            mid=75+(y-58)*stem/10;
            rect(mid-5,mid+5,y,y);
        }
        for(x=75;x>=0&&x<160;x+=dir){
            mid=58+(x-75)*arm/10;
            rect(x,x,mid-4,mid+4);
        }
        Vision_Init(&v);
        Vision_Process(&v,&cfg,*img,1,0,&r);
        expect=deviation<=12;
        accepted=r.sharp_turn==dir;
        ++n;
        if(!r.valid || r.cross_candidate || (expect?!accepted:r.sharp_turn!=0)){
            if(bad<8)printf("geometry dir %d stem %d arm %d err %.1f got %d\n",dir,stem,arm,deviation,r.sharp_turn);
            ++bad;
        }
        if(!expect && !r.sharp_turn)
            for(x=0;x<160;x++)assert(!v.bar_y[x]);
    }
    /* Tangent-continuous circular bends, both directions. */
    for(dir=-1;dir<=1;dir+=2)for(rads=30;rads<=75;rads+=5){
        int a;
        memset(img,0,sizeof img);
        rect(70,80,94,119);
        for(a=0;a<=90;a++){
            float t=a*0.017453293f;
            x=75+dir*(int)(rads*(1.0f-cosf(t)));
            y=94-(int)(rads*sinf(t));
            rect(x-4,x+4,y-4,y+4);
        }
        Vision_Init(&v);
        Vision_Process(&v,&cfg,*img,1,0,&r);
        ++n;
        if(!r.valid || r.cross_candidate || r.sharp_turn){
            printf("curve dir %d radius %d got %d\n",dir,rads,r.sharp_turn);
            ++bad;
        }
    }
    /* A second arm with the wrong angle must not turn a cross into an L. */
    Vision_Init(&v);
    memset(img,0,sizeof img);
    rect(70,80,0,119);
    rect(75,159,54,62);
    for(x=0;x<75;x++){
        mid=58+(x-75)*4/10;
        rect(x,x,mid-4,mid+4);
    }
    Vision_Process(&v,&cfg,*img,2,20,&r);
    assert(!r.sharp_turn && !r.cross_candidate);
    for(x=0;x<160;x++)assert(!v.bar_y[x]);
    /* Only two rows of approach: do not infer a right angle. */
    memset(img,0,sizeof img);
    rect(70,80,90,99);
    rect(75,159,86,94);
    Vision_Process(&v,&cfg,*img,3,40,&r);
    assert(!r.sharp_turn && !r.cross_candidate);
    printf("angle and curve: %d failures out of %d\n",bad,n);
    return bad;
}
int main(void){
    int d,x,y,t,i,fail=0;
    VisionResult r;
    VisionContext v;
    Car car;
    int geometry_fail=check_angles();
    check_normal_turns();
    check_left_assist();
    check_reverse_transition();
    for(d=-1;d<=2;d++)check_drive(d,0,5);
    check_drive(1,1,5);
    check_drive(1,0,CAR_FRAME_WARN_MS+5);
    for(d=-1;d<=2;d++)for(x=46;x<=106;x+=30)for(y=18;y<=90;y+=2)
    for(t=5;t<=17;t+=6)for(i=-2;i<=2;i+=2){
        r=frame(d,x,y,t,i);checks++;
        if(!r.valid||r.sharp_turn!=(d==2?0:d)||r.cross_candidate!=(d==2)){
            if(fail++<10)printf("bad d=%d x=%d y=%d t=%d tilt=%d got %d %d\n",d,x,y,t,i,r.sharp_turn,r.cross_candidate);
        }
    }
    printf("%d failed out of %d\n",fail,checks);
    for(d=-1;d<=2;d++){
        r=frame(d,75,58,9,0);
        Car_Init(&car); Car_SetVision(&car,&r);assert(Car_Start(&car,0));
        Car_Tick5ms(&car,0,0,5);
        assert(car.track==TRACK_NORMAL);
        if(d==-1)assert(car.omega>3.7f && car.target_r>car.target_l);
        if(d==1)assert(car.omega< -3.7f && car.target_r<car.target_l);
        if(d==2){
            assert(fabsf(car.omega)<=0.12f);
            r.sequence=2;r.capture_ms=25;Car_SetVision(&car,&r);Car_Tick5ms(&car,0,0,30);
            assert(car.track==TRACK_CROSS && car.target_r==car.target_l);
            r=frame(0,75,58,9,0);
            for(i=3;i<=4;i++){r.sequence=i;r.capture_ms=i*20;Car_SetVision(&car,&r);Car_Tick5ms(&car,40,20,i*20+5);}
            assert(car.track==TRACK_NORMAL);
        }
    }
    Vision_Init(&v);
    for(i=0;i<5;i++){
        memset(img,0,sizeof img);
        if(i==1)rect(0,159,50,60);
        if(i==2){rect(70,80,0,119);rect(98,155,50,59);}
        if(i==3)rect(105,159,36,80);
        if(i==4)for(y=0;y<120;y++)rect(40+y/2,50+y/2,y,y);
        Vision_Process(&v,&cfg,*img,i,0,&r);
        assert(!r.sharp_turn&&!r.cross_candidate);
        for(x=0;x<160;x++)assert(!v.bar_y[x]);
        if(!i)assert(!r.valid);
    }
    /* Both edges seed at row 66, but 5 px separation exceeds cross tolerance.
       Swap the thick and thin bands to exercise right priority both ways. */
    for(i=0;i<2;i++){
        Vision_Init(&v);
        memset(img,0,sizeof img);
        rect(70,80,0,119);
        rect(40,69,i?61:52,i?63:62);
        rect(81,110,i?52:61,i?62:63);
        Vision_Process(&v,&cfg,*img,1,0,&r);
        if(!r.valid || r.sharp_turn!=1 || r.cross_candidate ||
           v.bar_y[67] || v.bar_y[83]!=(i?57:62)){
            printf("right priority failed: mirror=%d turn=%d cross=%d\n",
                   i,r.sharp_turn,r.cross_candidate);
            ++fail;
        }
    }
    if(!fail)puts("control, negative and right priority cases passed");
    return fail!=0 || geometry_fail!=0;
}

