#include "car.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
static unsigned char img[120][160];
static VisionConfig cfg={1,72,5,42,56,75.17f};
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
int main(void){
    int d,x,y,t,i,fail=0;
    VisionResult r;
    VisionContext v;
    Car car;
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
    return fail!=0;
}

