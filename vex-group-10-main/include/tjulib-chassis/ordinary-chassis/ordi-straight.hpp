// 此文件实现了一个直线运动的底盘类，继承自Ordi_BaseChassis类，并实现了直线移动和转向功能。
// 你应当修改以下部分:
// 1.根据自学知识补全moveInches方法,学习控制器的编写方法
// 2.模仿moveInches方法,编写turnToAngle方法,
//   你的turnToAngle应当是转向指定角度,在编写控制器时,你的反馈量可以从imu中获取

#pragma once
#include "tjulib-chassis/ordinary-chassis/ordi-base.hpp"
#include "tjulib-position/Position.hpp"

extern double zero_drift_error;


namespace tjulib
{
    using namespace vex;

    class Ordi_StraChassis : virtual public Ordi_BaseChassis
    {
    protected:
        Position *position = NULL;
        pidControl *fwdControl = NULL;  // 直线移动pid控制器
        pidControl *turnControl = NULL; // 转向pid控制器
    private:
        const double PI = 3.14159265358979323846;

    protected:
    public:
        Ordi_StraChassis(std::vector<std::vector<vex::motor *> *> &_chassisMotors,pidControl *_fwdpid, pidControl *_turnpid,Position *_position)
            : Ordi_BaseChassis(_chassisMotors, _fwdpid, _turnpid),
              fwdControl(_fwdpid), turnControl(_turnpid), position(_position) {}

        // 把角度转换到360度以内
        double getWrap360(double currentAngle)
        {
            while(currentAngle >= 360)
                currentAngle -= 360;
            while(currentAngle < 0)
                currentAngle += 360;
            return currentAngle;
        }
        // 底盘刹车
        void setStop(vex::brakeType brakeType)
        {
            for (vex::motor *motor : (_leftMotors))
            {
                motor->setBrake(brakeType);
            }
            for (vex::motor *motor : (_rightMotors))
            {
                motor->setBrake(brakeType);
            }
        }
        
        void turnToAngle(double angle, T maxSpeed, double maxtime_ms = 5000, int fwd = 1)
        {
            // 仿照moveInches函数的写法，自行实现该函数
            // 目标：输入指定的航向，让机器人能够转到指定的航向
            // 重置转向PID控制器
            turnControl->resetpid();
    
            // 创建计时器
            timer mytime;
            mytime.clear();
    
            // 获取目标角度
            double targetAngle = getWrap360(angle);
    
            while (true) 
            {
                // 获取当前IMU角度
                double currentAngle = getWrap360(imu.heading());
        
                // 计算最小角度误差
                double error = targetAngle - currentAngle;
                if (error > 180) 
                    error -= 360;
                if (error < -180) 
                    error += 360;
        
                // 检查是否在容差范围内
                if (fabs(error) < turnControl->params->errorThreshold) 
                {
                    turnControl->cnt++;
                }
                else 
                {
                    turnControl->cnt = 0;
                }
        
                // 检查退出条件：达到停留时间或超时
                if (turnControl->overflag() || mytime.time(msec) >= maxtime_ms) 
                {
                    break;
                }
        
                // 使用PID控制器计算转向速度
                double turnSpeed = turnControl->pidCalcu(0, maxSpeed, error);
        
                // 如果是向后转，则速度取反
                if (!fwd) 
                {
                    turnSpeed = -turnSpeed;
                }
        
                // 控制最小转向速度
                if (fabs(turnSpeed) < turnControl->params->minSpeed) 
                {
                    turnSpeed = (turnSpeed > 0) ? turnControl->params->minSpeed : -turnControl->params->minSpeed;
                }
        
                 // 应用转向速度（左右轮反向旋转）
                VRUN(turnSpeed, -turnSpeed);
        
                // 控制循环频率
                task::sleep(25);
            }
    
            // 停止转向
            VRUN(0, 0);
            setStop(vex::brakeType::brake);
            turnControl->resetpid();
        }

        // 直线移动函数,通过pid控制器让机器人向前走指定的距离
        void moveInches(T inches, T maxSpeed, double maxtime_ms = 5000, int fwd = 1)
        {
            // 定义计时器
            timer mytime;
            mytime.clear();
            // 定义变量和初始化参数
            T finalFwdSpeed = 0;
            T targetDistant = inches;
            T startError = (position->LeftBaseDistance + position->RightBaseDistance) / 2;
            fwdControl->resetpid();
            
            // 循环判断条件：是否到达指定容差内指定时间以上（这里用循环次数代表时间）
            // 自行填写（用pidControl类里面的函数）
            while (1) 
            {
                // 计算当前移动距离
                T currentDistance = (position->LeftBaseDistance + position->RightBaseDistance) / 2;
                T distanceTravelled = currentDistance - startError;
        
                // 计算当前误差（还需要往前走多少）
                T error = inches - distanceTravelled;
        
                // 自行填写
                //targetDistant = 0; 
                //finalFwdSpeed = fwdControl->pidCalcu(inches, maxSpeed, distanceTravelled);
                
                // 如果当前误差已在容差范围内，则增加cnt计数
                // 自行填写（用pidPara里面的参数进行判断）
                if (fabs(error) <= fwdControl->params->errorThreshold) 
                {
                    fwdControl->cnt++;
                }
                else 
                {
                    fwdControl->cnt = 0;
                }
                // if (1)
                // {
                //     fwdControl->cnt++;
                // }
                // 如果超过了给定的maxtime，则退出循环
                // if (mytime.time(msec) >= maxtime_ms)
                // {
                //     break;
                // }
                
                if (fwdControl->overflag() || mytime.time(msec) >= maxtime_ms)
                {
                    break;
                }
                // 用pid控制器计算速度
                // 自行填写
                finalFwdSpeed = fwdControl->pidCalcu(inches, maxSpeed, distanceTravelled);

                // 控制最小速度，让车辆底盘的电压至少能够克服阻力
                if (fabs(finalFwdSpeed)<fwdControl->params->minSpeed) 
                    {
                        if(finalFwdSpeed >= 0)
                        {
                            finalFwdSpeed = fwdControl->params->minSpeed;
                        }
                        else
                        {
                            finalFwdSpeed = - fwdControl->params->minSpeed;
                        }
                    }
                
                // 如果是向后走，则速度取反
                if (!fwd)
                    finalFwdSpeed = -finalFwdSpeed;
                
                // 把计算得到的速度输出
                VRUN(finalFwdSpeed, finalFwdSpeed);
                task::sleep(25);
            }
            // 完成循环以后把车停下
            VRUN(0, 0);
            setStop(vex::brakeType::brake);
            fwdControl->resetpid();
        }

    };
}