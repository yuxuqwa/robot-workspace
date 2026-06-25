#pragma once

#include <iostream>
#include <unitree/dds_wrapper/common/unitree_joystick.hpp>
#include "joystick/joystick.h"
#include <memory>


class XBoxJoystick : public unitree::common::UnitreeJoystick
{
public:
    XBoxJoystick(std::string device, int bits = 15)
	: unitree::common::UnitreeJoystick()
    , count(0)
	{
		js_ = std::make_unique<Joystick>(device);
		if(!js_->isFound()) {
			std::cout << "Error: Joystick open failed." << std::endl;
			exit(1);
		}
        max_value_ = 1 << (bits - 1);
	}

    void update() override
    {
        js_->getState();
        back(js_->button_[6]);
        start(js_->button_[7]);
        LB(js_->button_[4]);
        RB(js_->button_[5]);
        A(js_->button_[0]);
        B(js_->button_[1]);
        X(js_->button_[2]);
        Y(js_->button_[3]);
        up(js_->axis_[7] < 0);
        down(js_->axis_[7] > 0);
        left(js_->axis_[6] < 0);
        right(js_->axis_[6] > 0);
        LT(js_->axis_[2] > 0);
        RT(js_->axis_[5] > 0);
        lx(double(js_->axis_[0]) / max_value_);
        ly(-double(js_->axis_[1]) / max_value_);
        rx(double(js_->axis_[3]) / max_value_);
        ry(-double(js_->axis_[4]) / max_value_);

        if (count > max_value_) {
            count = 0;
        }
        count ++;

        if (count % 40 != 0) {
            return;
        }
        bool need_end = false;
        if (js_->button_[6]) {
            std::cout << "button back\t";
            need_end = true;
        }
        if (js_->button_[7]) {
            std::cout << "button start\t";
            need_end = true;
        }
        if (js_->button_[4]) {
            std::cout << "button LB\t";
            need_end = true;
        }
        if (js_->button_[5]) {
            std::cout << "button RB\t";
            need_end = true;
        }
        if (js_->button_[0]) {
            std::cout << "button A\t";
            need_end = true;
        }
        if (js_->button_[1]) {
            std::cout << "button B\t";
            need_end = true;
        }
        if (js_->button_[2]) {
            std::cout << "button X\t";
            need_end = true;
        }
        if (js_->button_[3]) {
            std::cout << "button Y\t";
            need_end = true;
        }
        //
        if (js_->axis_[7] < 0) {
            std::cout << "axis  up\t";
            need_end = true;
        }
        if (js_->axis_[7] > 0) {
            std::cout << "axis  down\t";
            need_end = true;
        }
        if (js_->axis_[6] < 0) {
            std::cout << "axis  left\t";
            need_end = true;
        }
        if (js_->axis_[6] > 0) {
            std::cout << "axis  right\t";
            need_end = true;
        }
        if (js_->axis_[2] > 0) {
            std::cout << "axis  LT\t";
            need_end = true;
        }
        if (js_->axis_[5] > 0) {
            std::cout << "axis  RT\t";
            need_end = true;
        }
        /*
        double lx = (double(js_->axis_[0]) / max_value_);
        double ly = (-double(js_->axis_[1]) / max_value_);
        double rx = (double(js_->axis_[3]) / max_value_);
        double ry = (-double(js_->axis_[4]) / max_value_);

        if (lx != 0 || ly != 0 || rx != 0 || ry != 0 ) {
            std::cout << "lx: " << (double(js_->axis_[0]) / max_value_) <<
                     "   ly: " << (-double(js_->axis_[1]) / max_value_) <<
                     "   rx: " << (double(js_->axis_[3]) / max_value_) <<
                     "   ry: " << (-double(js_->axis_[4]) / max_value_);
            need_end = true;
        }*/
        if (need_end) {
            std::cout << std::endl;
        }

    }
private:
    int count;
	std::unique_ptr<Joystick> js_;
	int max_value_;
};


class SwitchJoystick : public unitree::common::UnitreeJoystick
{
public:
    SwitchJoystick(std::string device, int bits = 15)
	: unitree::common::UnitreeJoystick()
	{
		js_ = std::make_unique<Joystick>(device);
		if(!js_->isFound()) {
			std::cout << "Error: Joystick open failed." << std::endl;
			exit(1);
		}
        max_value_ = 1 << (bits - 1);
	}

    void update() override
    {
        js_->getState();
        back(js_->button_[10]);
        start(js_->button_[11]);
        LB(js_->button_[6]);
        RB(js_->button_[7]);
        A(js_->button_[0]);
        B(js_->button_[1]);
        X(js_->button_[3]);
        Y(js_->button_[4]);
        up(js_->axis_[7] < 0);
        down(js_->axis_[7] > 0);
        left(js_->axis_[6] < 0);
        right(js_->axis_[6] > 0);
        LT(js_->axis_[5] > 0);
        RT(js_->axis_[4] > 0);
        lx(double(js_->axis_[0]) / max_value_);
        ly(-double(js_->axis_[1]) / max_value_);
        rx(double(js_->axis_[2]) / max_value_);
        ry(-double(js_->axis_[3]) / max_value_);
    }
private:
	std::unique_ptr<Joystick> js_;
	int max_value_;
};