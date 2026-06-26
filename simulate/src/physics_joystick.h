#pragma once

#include <iostream>
#include <memory>
#include "joystick/joystick.h"

class CasBotJoystick
{
public:
    CasBotJoystick() { reset(); }

    virtual void update() = 0;

    double lx() const { return _lx; }
    double ly() const { return _ly; }
    double rx() const { return _rx; }
    double ry() const { return _ry; }

    bool A() const { return _A; }
    bool B() const { return _B; }
    bool X() const { return _X; }
    bool Y() const { return _Y; }
    bool LB() const { return _LB; }
    bool RB() const { return _RB; }
    bool LT() const { return _LT; }
    bool RT() const { return _RT; }
    bool up() const { return _up; }
    bool down() const { return _down; }
    bool left() const { return _left; }
    bool right() const { return _right; }
    bool back() const { return _back; }
    bool start() const { return _start; }

    void reset()
    {
        _lx = 0; _ly = 0; _rx = 0; _ry = 0;
        _A = false; _B = false; _X = false; _Y = false;
        _LB = false; _RB = false; _LT = false; _RT = false;
        _up = false; _down = false; _left = false; _right = false;
        _back = false; _start = false;
    }

protected:
    double _lx, _ly, _rx, _ry;
    bool _A, _B, _X, _Y;
    bool _LB, _RB, _LT, _RT;
    bool _up, _down, _left, _right;
    bool _back, _start;
};


class XBoxJoystick : public CasBotJoystick
{
public:
    XBoxJoystick(std::string device, int bits = 16)
    {
        js_ = std::make_unique<Joystick>(device);
        if (!js_->isFound()) {
            std::cerr << "Error: Joystick open failed." << std::endl;
            exit(1);
        }
        max_value_ = 1 << (bits - 1);
    }

    void update() override
    {
        js_->getState();
        _back  = js_->button_[6];
        _start = js_->button_[7];
        _LB    = js_->button_[4];
        _RB    = js_->button_[5];
        _A     = js_->button_[0];
        _B     = js_->button_[1];
        _X     = js_->button_[2];
        _Y     = js_->button_[3];
        _up    = (js_->axis_[7] < 0);
        _down  = (js_->axis_[7] > 0);
        _left  = (js_->axis_[6] < 0);
        _right = (js_->axis_[6] > 0);
        _LT    = (js_->axis_[2] > 0);
        _RT    = (js_->axis_[5] > 0);
        _lx    =  double(js_->axis_[0]) / max_value_;
        _ly    = -double(js_->axis_[1]) / max_value_;
        _rx    =  double(js_->axis_[3]) / max_value_;
        _ry    = -double(js_->axis_[4]) / max_value_;
    }

private:
    std::unique_ptr<Joystick> js_;
    int max_value_;
};


class SwitchJoystick : public CasBotJoystick
{
public:
    SwitchJoystick(std::string device, int bits = 16)
    {
        js_ = std::make_unique<Joystick>(device);
        if (!js_->isFound()) {
            std::cerr << "Error: Joystick open failed." << std::endl;
            exit(1);
        }
        max_value_ = 1 << (bits - 1);
    }

    void update() override
    {
        js_->getState();
        _back  = js_->button_[10];
        _start = js_->button_[11];
        _LB    = js_->button_[6];
        _RB    = js_->button_[7];
        _A     = js_->button_[0];
        _B     = js_->button_[1];
        _X     = js_->button_[3];
        _Y     = js_->button_[4];
        _up    = (js_->axis_[7] < 0);
        _down  = (js_->axis_[7] > 0);
        _left  = (js_->axis_[6] < 0);
        _right = (js_->axis_[6] > 0);
        _LT    = (js_->axis_[5] > 0);
        _RT    = (js_->axis_[4] > 0);
        _lx    =  double(js_->axis_[0]) / max_value_;
        _ly    = -double(js_->axis_[1]) / max_value_;
        _rx    =  double(js_->axis_[2]) / max_value_;
        _ry    = -double(js_->axis_[3]) / max_value_;
    }

private:
    std::unique_ptr<Joystick> js_;
    int max_value_;
};
