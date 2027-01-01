#include "chassis_task.h"
#include "calibrate_task.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"Wheel test failed at %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static chassis_move_t c;
static feedback_t f;

static void tick(void)
{
    unsigned i;
    f.rc_tick=f.now+=2;
    for(i=0;i<4;i++) f.motor[i].tick=f.now;
    chassis_step(&c,&f);
    for(i=0;i<4;i++){
        CHECK(abs(c.cmd[i])<=600);
        CHECK(fabsf(c.wheel_target[i])<=300.01f);
    }
    for(i=4;i<8;i++) CHECK(!c.cmd[i]);
}
static void zero(void)
{
    unsigned i;
    for(i=0;i<4;i++) CHECK(!c.cmd[i]);
}
static void arm(int sel)
{
    int i;
    chassis_init(&c); memset(&f,0,sizeof(f));
    f.rc_valid=1; f.rc.rc.s[1]=sel;f.rc.rc.s[0]=RC_SW_MID;
    for(i=0;i<4;i++)f.motor[i].seen=1;
    tick();CHECK(!c.armed);zero();
    f.rc.rc.s[0]=RC_SW_DOWN;
    for(i=0;i<125;i++)tick();
    CHECK(c.armed);zero();
    f.rc.rc.s[0]=RC_SW_MID;tick();
    CHECK(c.mode==NORMAL);zero();
}
int main(void)
{
    int i,j,k;
    const int channel[]={1,0,3,2};
    const int vector_channel[]={1,0,2};
    /* 右杆前、右杆右、左杆右，检查各槽原始符号 */
    const int expected[][4]={{1,-1,-1,1},{1,1,-1,-1},{1,1,1,1}};
    CHECK(robot_config_valid() && WHEEL_BENCH && ROBOT_OUTPUT_ENABLE);
    for(i=0;i<4;i++){
        arm(RC_SW_DOWN);f.rc.rc.ch[channel[i]]=660;
        for(j=0;j<300;j++){
            tick();
            CHECK(c.cmd[i]>0);
            for(k=0;k<4;k++)if(k!=i) CHECK(!c.cmd[k]);
            f.motor[i].speed_rpm=(int16_t)(c.wheel_target[i]*0.8f);
        }
        CHECK(c.wheel_target[i]==300);
        f.rc.rc.ch[channel[i]]=0;tick();zero();
        f.rc.rc.ch[channel[i]]=-660;tick();CHECK(c.cmd[i]<0);
        f.rc.rc.s[0]=RC_SW_DOWN;tick();zero();
    }
    for(i=0;i<3;i++){
        arm(RC_SW_MID);f.rc.rc.ch[vector_channel[i]]=660;tick();
        for(j=0;j<4;j++)CHECK(c.cmd[j]*expected[i][j]>0);
        f.rc.rc.s[1]=RC_SW_DOWN;tick();zero();CHECK(!c.armed);
    }
    arm(RC_SW_MID); f.rc.rc.ch[1]=f.rc.rc.ch[0]=f.rc.rc.ch[2]=660;
    for(i=0;i<=1000;i++){
        tick();
        for(j=0;j<4;j++) f.motor[j].speed_rpm=(int16_t)c.wheel_target[j];
    }
    CHECK(!c.armed && c.fault==0);zero();
    arm(RC_SW_DOWN); f.rc.rc.ch[1]=660;
    for(i=0;i<240;i++)tick();
    CHECK(c.fault==F_BLOCK);zero();
    arm(RC_SW_DOWN); f.motor[2].speed_rpm=-460;tick();CHECK(c.fault==F_OVERSPEED);zero();
    arm(RC_SW_MID);f.rc.rc.ch[1]=660; tick();f.rc_valid=0;tick();zero();CHECK(!c.armed);
    f.rc_valid=1;tick();zero();
    arm(RC_SW_MID);f.rc.rc.ch[1]=660;tick();f.motor[0].seen=0;tick();CHECK(c.fault==F_MOTOR);zero();
    arm(RC_SW_MID);f.rc.rc.ch[1]=660;tick();f.rc.rc.s[0]=RC_SW_UP;tick();zero();
    puts("Wheel bench: ID1-4, forward, strafe, turn, saturation, interlocks and fault tests passed");
}
