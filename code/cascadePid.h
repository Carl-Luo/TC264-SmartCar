
#ifndef CODE_CASCADEPID_H_
#define CODE_CASCADEPID_H_

//首先定义PID结构体用于存放一个PID的数据
typedef struct
{
    float kp,ki,kd;//三个系数
    float error,lastError;//误差、上次误差
    float integral,maxIntegral;//积分、积分限幅
    float output,maxOutput;//输出、输出限幅
}PID;

typedef struct
{
    PID inner;//内环
    PID outer;//外环
    float output;//串级输出，等于inner.output
}CascadePID;

extern CascadePID mypid;

void PID_Init(PID *pid,float p,float i,float d,float maxI,float maxOut);
void PID_Calc(PID *pid,float reference,float feedback);
void PID_CascadeCalc(CascadePID *pid,float outerRef,float outerFdb,float innerFdb);

#endif /* CODE_CASCADEPID_H_ */
