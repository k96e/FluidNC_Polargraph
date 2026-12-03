// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

/*
    Polargraph.h

    Calibrated hanging two-cord plotter (polargraph).  Unlike WallPlotter, the
    cord model has per-cord scale and offset (and optionally a quadratic term),
    the canvas may be rotated relative to the cord exit points (so the exit
    points need not be level), and all of it is fitted from an N x M grid by
    the $Cal/... commands (see PolargraphCommands.cpp).

    G-code machine coordinates are canvas coordinates: origin at the
    bottom-left calibration grid point, X right, Y up.

    The machine has no homing.  After power-up it is "unreferenced": jogging is
    allowed but drawing (G0/G1/G2/G3 that move X/Y) is refused until the pen is
    jogged to the reference point and $Cal/Ref is issued, or a calibration is
    applied.  The power-up position is taken to be the reference point, so if
    the pen was left there, $Cal/Ref can be issued straight away.
*/

#include "Kinematics.h"
#include "PolargraphCalib.h"
#include "PolargraphModel.h"

#include <cmath>

namespace Kinematics {
    class Polargraph : public KinematicSystem {
    public:
        Polargraph(const char* name) : KinematicSystem(name) {}

        Polargraph(const Polargraph&)            = delete;
        Polargraph(Polargraph&&)                 = delete;
        Polargraph& operator=(const Polargraph&) = delete;
        Polargraph& operator=(Polargraph&&)      = delete;

        // Kinematic interface
        void init() override;
        void init_position() override;
        bool canHome(AxisMask axisMask) override;
        bool kinematics_homing(AxisMask& axisMask) override { return false; }
        bool cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) override;
        void motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) override;
        bool transform_cartesian_to_motors(float* motors, float* cartesian) override;
        void constrain_jog(float* target, plan_line_data_t* pl_data, float* position) override;
        bool invalid_line(float* target, plan_line_data_t* pl_data) override;
        bool invalid_arc(float*            target,
                         plan_line_data_t* pl_data,
                         float*            position,
                         float             center[3],
                         float             radius,
                         axis_t            caxes[3],
                         bool              is_clockwise_arc,
                         uint32_t          rotations) override;

        // Configuration handlers
        void group(Configuration::HandlerBase& handler) override;
        void afterParse() override;
        void validate() override;

        ~Polargraph() {}

        // ---- Interface for the calibration commands ----

        // The configured Polargraph, or nullptr if another kinematics is in use.
        static Polargraph* instance() { return _instance; }

        Polar::Params<double> params() const;
        // Replaces the model parameters (as after a calibration).  The motor
        // positions are kept, so the reported position changes; the G-code
        // parser and planner positions are re-synchronised.  Must be called
        // with the machine idle.
        void set_params(const Polar::Params<double>& p);

        Polar::Grid grid() const;
        float       work_margin() const { return _work_margin; }
        // Runtime setup ($Cal/Setup).  Machine must be idle.
        void set_grid(const Polar::Grid& g, float work_margin);
        void set_ref_point(float x, float y) {
            _ref_x = x;
            _ref_y = y;
        }
        void set_cal_feed(float feed) { _cal_feed = feed; }

        void        work_area(float& x0, float& y0, float& x1, float& y1) const;
        bool        in_work_area(float x, float y) const;
        void        ref_point(float& x, float& y) const {
            x = _ref_x;
            y = _ref_y;
        }

        // Declares that the pen is at canvas point (x, y): sets the motor
        // positions from the model and re-synchronises.  Machine must be idle.
        bool reference_at(float x, float y);

        bool referenced() const { return _referenced; }
        void set_referenced(bool on) { _referenced = on; }
        bool calibrating() const { return _calibrating; }
        void set_calibrating(bool on) { _calibrating = on; }

        // Current motor positions of the left and right cords.
        void motor_positions(double m[2]) const;

        axis_t left_axis() const { return axis_t(_left_axis); }
        axis_t right_axis() const { return axis_t(_right_axis); }
        float  cal_feed() const { return _cal_feed; }
        float  cal_rms_limit() const { return _cal_rms_limit; }

    private:
        void update_model();
        void update_motor_limits();
        bool moves_xy(const float* target) const;

        static Polargraph* _instance;

        Polar::Model<float> _model;
        bool                _referenced  = false;
        bool                _calibrating = false;

        // Parameters
        int32_t _left_axis      = 0;
        int32_t _right_axis     = 1;
        float   _segment_length = 1.0f;

        // Cord model (fitted by calibration)
        float _anchor_distance = 1000.0f;
        float _origin_x        = 100.0f;
        float _origin_y        = -1000.0f;
        float _rotation_deg    = 0.0f;
        float _left_c          = 0.0f;
        float _left_a          = 1.0f;
        float _left_b          = 0.0f;
        float _right_c         = 0.0f;
        float _right_a         = 1.0f;
        float _right_b         = 0.0f;

        // Calibration grid, work area, reference point
        int32_t _grid_cols     = 3;
        int32_t _grid_rows     = 3;
        float   _grid_pitch_x  = 300.0f;
        float   _grid_pitch_y  = 300.0f;
        float   _work_margin   = 0.0f;
        float   _ref_x         = NAN;  // NAN: top-left grid point (set in afterParse)
        float   _ref_y         = NAN;
        bool    _boot_ref      = false;
        float   _cal_feed      = 1000.0f;
        float   _cal_rms_limit = 1.0f;
    };
}  //  namespace Kinematics
