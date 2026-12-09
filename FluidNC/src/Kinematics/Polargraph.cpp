// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Polargraph.h"

#include "Machine/MachineConfig.h"
#include "Limit.h"
#include "GCode.h"    // gc_state, gc_sync_position()
#include "Planner.h"  // plan_sync_position()
#include "System.h"   // get_wco()

#include <algorithm>
#include <cmath>

void polargraph_register_commands();  // PolargraphCommands.cpp

namespace Kinematics {
    Polargraph* Polargraph::_instance = nullptr;

    static constexpr float DEG = float(M_PI / 180.0);

    void Polargraph::group(Configuration::HandlerBase& handler) {
        // A pen hanging from two cords whose lengths are set by two motors, with a
        // cord model fitted from a calibration grid ($Cal/... commands).
        // G-code coordinates are canvas coordinates: origin at the bottom-left grid
        // point, X right, Y up.

        // @config left_axis
        // @default 0
        // @tuning typical
        // Machine axis index (0 = X, 1 = Y) whose motor drives the left cord.
        // Positive motor motion must pay the cord out.
        handler.item("left_axis", _left_axis, 0, 1);

        // @config right_axis
        // @default 1
        // @tuning typical
        // Machine axis index (0 = X, 1 = Y) whose motor drives the right cord.
        // Positive motor motion must pay the cord out.
        handler.item("right_axis", _right_axis, 0, 1);

        // @config segment_length_mm
        // @default 1.0
        // @tuning typical
        // @unit mm
        // Maximum length of the straight canvas segments a move is split into
        // before conversion to motor positions (the conversion is nonlinear).
        handler.item("segment_length_mm", _segment_length, 0.05f, 100.0f);

        // @config anchor_distance_mm
        // @default 1000.0
        // @tuning per-machine
        // @unit mm
        // Model distance between the two cord exit points.  Enter a tape-measure
        // value before the first calibration; calibration replaces it with a
        // fitted value that is not a physical measurement.
        handler.item("anchor_distance_mm", _anchor_distance, 1.0f, 100000.0f);

        // @config origin_x_mm
        // @default 100.0
        // @tuning per-machine
        // @unit mm
        // X position of the canvas origin (bottom-left grid point) relative to
        // the left cord exit point, X to the right.  Rough value before
        // calibration, fitted afterwards.
        handler.item("origin_x_mm", _origin_x);

        // @config origin_y_mm
        // @default -1000.0
        // @tuning per-machine
        // @unit mm
        // Y position of the canvas origin (bottom-left grid point) relative to
        // the left cord exit point, Y up -- so it is negative.  Rough value before
        // calibration, fitted afterwards.
        handler.item("origin_y_mm", _origin_y);

        // @config rotation_deg
        // @default 0.0
        // @tuning per-machine
        // @unit degrees
        // Counter-clockwise rotation of the canvas relative to the line through
        // the two exit points.  Covers exit points of unequal height.  Fitted.
        handler.item("rotation_deg", _rotation_deg, -45.0f, 45.0f);

        // @config left_c_mm
        // @default 0.0
        // @tuning per-machine
        // @unit mm
        // Left cord model offset c in L = c + a*m + b*1e-6*m^2.  Fitted.
        handler.item("left_c_mm", _left_c);

        // @config left_a
        // @default 1.0
        // @tuning per-machine
        // Left cord model scale a (mm of cord per motor mm).  Fitted.
        handler.item("left_a", _left_a, 0.01f, 100.0f);

        // @config left_b
        // @default 0.0
        // @tuning per-machine
        // Left cord model quadratic term b, in mm of cord per (metre of motor
        // travel)^2.  Only fitted by the 10-parameter model (multi-layer winding).
        handler.item("left_b", _left_b);

        // @config right_c_mm
        // @default 0.0
        // @tuning per-machine
        // @unit mm
        // Right cord model offset c.  Fitted.
        handler.item("right_c_mm", _right_c);

        // @config right_a
        // @default 1.0
        // @tuning per-machine
        // Right cord model scale a.  Fitted.
        handler.item("right_a", _right_a, 0.01f, 100.0f);

        // @config right_b
        // @default 0.0
        // @tuning per-machine
        // Right cord model quadratic term b (see left_b).  Fitted.
        handler.item("right_b", _right_b);

        // @config grid_cols
        // @default 3
        // @tuning per-machine
        // Number of calibration grid columns.
        handler.item("grid_cols", _grid_cols, 2, 20);

        // @config grid_rows
        // @default 3
        // @tuning per-machine
        // Number of calibration grid rows.
        handler.item("grid_rows", _grid_rows, 2, 20);

        // @config grid_pitch_x_mm
        // @default 300.0
        // @tuning per-machine
        // @unit mm
        // Horizontal spacing of the calibration grid points.  The grid is the
        // only length reference, so it must be accurate.
        handler.item("grid_pitch_x_mm", _grid_pitch_x, 1.0f, 10000.0f);

        // @config grid_pitch_y_mm
        // @default 300.0
        // @tuning per-machine
        // @unit mm
        // Vertical spacing of the calibration grid points.
        handler.item("grid_pitch_y_mm", _grid_pitch_y, 1.0f, 10000.0f);

        // @config work_margin_mm
        // @default 0.0
        // @tuning typical
        // @unit mm
        // How far drawing may extend beyond the calibration grid.  The model is
        // only verified inside the grid, so keep this small.
        handler.item("work_margin_mm", _work_margin, 0.0f, 1000.0f);

        // @config ref_x_mm
        // @default (none)
        // @default_note top-left grid point when omitted
        // @tuning per-machine
        // @unit mm
        // Canvas X of the reference point used by $Cal/Ref and assumed at power-up.
        handler.item("ref_x_mm", _ref_x);

        // @config ref_y_mm
        // @default (none)
        // @default_note top-left grid point when omitted
        // @tuning per-machine
        // @unit mm
        // Canvas Y of the reference point used by $Cal/Ref and assumed at power-up.
        handler.item("ref_y_mm", _ref_y);

        // @config referenced_at_boot
        // @default false
        // @tuning typical
        // If true, the pen is trusted to be at the reference point at power-up and
        // drawing is allowed without $Cal/Ref.  If false (safer), drawing is
        // refused until $Cal/Ref or a calibration is applied.
        handler.item("referenced_at_boot", _boot_ref);

        // @config cal_feed_mm_per_min
        // @default 1000.0
        // @tuning typical
        // @unit mm/min
        // Feed rate used by $Cal/Goto.
        handler.item("cal_feed_mm_per_min", _cal_feed, 1.0f, 100000.0f);

        // @config cal_rms_limit_mm
        // @default 1.0
        // @tuning typical
        // @unit mm
        // Calibration acceptance limit for the RMS grid point error.  In auto mode
        // the quadratic (10-parameter) model is tried when the 8-parameter fit
        // exceeds it.
        handler.item("cal_rms_limit_mm", _cal_rms_limit, 0.01f, 100.0f);
    }

    void Polargraph::afterParse() {
        // Default reference point: the top-left grid point.
        if (std::isnan(_ref_x)) {
            _ref_x = 0.0f;
        }
        if (std::isnan(_ref_y)) {
            _ref_y = (_grid_rows - 1) * _grid_pitch_y;
        }
    }

    void Polargraph::validate() {
        Assert(_left_axis != _right_axis, "Polargraph left_axis and right_axis must differ");
        Assert(_left_axis >= 0 && _left_axis <= 1 && _right_axis >= 0 && _right_axis <= 1,
               "Polargraph left_axis and right_axis must be 0 (X) or 1 (Y)");
        Assert(_left_a > 0 && _right_a > 0, "Polargraph left_a and right_a must be positive");
    }

    Polar::Params<double> Polargraph::params() const {
        Polar::Params<double> p;
        p.D     = _anchor_distance;
        p.ox    = _origin_x;
        p.oy    = _origin_y;
        p.theta = double(_rotation_deg) * M_PI / 180.0;
        p.c[0]  = _left_c;
        p.a[0]  = _left_a;
        p.b[0]  = _left_b;
        p.c[1]  = _right_c;
        p.a[1]  = _right_a;
        p.b[1]  = _right_b;
        return p;
    }

    void Polargraph::update_model() {
        _model.set(params().as<float>());
    }

    void Polargraph::set_params(const Polar::Params<double>& p) {
        _anchor_distance = float(p.D);
        _origin_x        = float(p.ox);
        _origin_y        = float(p.oy);
        _rotation_deg    = float(p.theta * 180.0 / M_PI);
        _left_c          = float(p.c[0]);
        _left_a          = float(p.a[0]);
        _left_b          = float(p.b[0]);
        _right_c         = float(p.c[1]);
        _right_a         = float(p.a[1]);
        _right_b         = float(p.b[1]);
        update_model();
        update_motor_limits();
        // Same motor positions, new model: the cartesian position has moved.
        gc_sync_position();
        plan_sync_position();
    }

    Polar::Grid Polargraph::grid() const {
        Polar::Grid g;
        g.cols    = _grid_cols;
        g.rows    = _grid_rows;
        g.pitch_x = _grid_pitch_x;
        g.pitch_y = _grid_pitch_y;
        return g;
    }

    void Polargraph::set_grid(const Polar::Grid& g, float work_margin) {
        _grid_cols    = g.cols;
        _grid_rows    = g.rows;
        _grid_pitch_x = float(g.pitch_x);
        _grid_pitch_y = float(g.pitch_y);
        _work_margin  = work_margin;
        update_motor_limits();
    }

    void Polargraph::work_area(float& x0, float& y0, float& x1, float& y1) const {
        x0 = 0.0f - _work_margin;  // 0 - 0 is +0, so the area prints as 0, not -0
        y0 = 0.0f - _work_margin;
        x1 = (_grid_cols - 1) * _grid_pitch_x + _work_margin;
        y1 = (_grid_rows - 1) * _grid_pitch_y + _work_margin;
    }

    bool Polargraph::in_work_area(float x, float y) const {
        float x0, y0, x1, y1;
        work_area(x0, y0, x1, y1);
        const float eps = 1e-3f;
        return x >= x0 - eps && x <= x1 + eps && y >= y0 - eps && y <= y1 + eps;
    }

    void Polargraph::init() {
        log_info("Kinematic system: " << name());
        _instance = this;
        update_model();

        float x0, y0, x1, y1;
        work_area(x0, y0, x1, y1);
        std::string why;
        if (!Polar::check_area(params(), x0, y0, x1, y1, why)) {
            log_warn("Polargraph: model is not valid over the work area (" << why << "); check origin_x_mm/origin_y_mm");
        }

        static bool commands_registered = false;
        if (!commands_registered) {
            polargraph_register_commands();
            commands_registered = true;
        }

        init_position();
    }

    // Power-up: the pen is assumed to hang at the reference point.
    void Polargraph::init_position() {
        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            set_steps(axis, 0);
        }
        float m0, m1;
        if (_model.inverse(_ref_x, _ref_y, m0, m1)) {
            set_motor_pos(size_t(_left_axis), m0);
            set_motor_pos(size_t(_right_axis), m1);
        } else {
            log_error("Polargraph: reference point (" << _ref_x << "," << _ref_y << ") is not reachable with the current model");
        }
        update_motor_limits();

        _referenced = _boot_ref;
        if (!_referenced) {
            log_info("Polargraph: position not referenced. Jog the pen to the reference point X" << _ref_x << " Y" << _ref_y
                                                                                                 << " and send $Cal/Ref");
        }
    }

    // Motor ranges, used by motor types that need them (e.g. RC servos on Z).
    void Polargraph::update_motor_limits() {
        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            _min_motor_pos[axis] = limitsMinPosition(axis);
            _max_motor_pos[axis] = limitsMaxPosition(axis);
        }
        float x0, y0, x1, y1;
        work_area(x0, y0, x1, y1);
        float     lo[2] = { INFINITY, INFINITY };
        float     hi[2] = { -INFINITY, -INFINITY };
        const int n     = 8;
        for (int i = 0; i <= n; ++i) {
            for (int j = 0; j <= n; ++j) {
                float m[2];
                if (_model.inverse(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * j / n, m[0], m[1])) {
                    for (int k = 0; k < 2; ++k) {
                        lo[k] = std::min(lo[k], m[k]);
                        hi[k] = std::max(hi[k], m[k]);
                    }
                }
            }
        }
        int axes[2] = { _left_axis, _right_axis };
        for (int k = 0; k < 2; ++k) {
            _min_motor_pos[axes[k]] = std::isfinite(lo[k]) ? lo[k] : 0.0f;
            _max_motor_pos[axes[k]] = std::isfinite(hi[k]) ? hi[k] : 0.0f;
        }
    }

    bool Polargraph::canHome(AxisMask axisMask) {
        log_error("Polargraph cannot home; jog to the reference point and use $Cal/Ref");
        return false;
    }

    bool Polargraph::reference_at(float x, float y) {
        float m0, m1;
        if (!_model.inverse(x, y, m0, m1)) {
            return false;
        }
        set_motor_pos(size_t(_left_axis), m0);
        set_motor_pos(size_t(_right_axis), m1);
        gc_sync_position();
        plan_sync_position();
        _referenced = true;
        return true;
    }

    void Polargraph::motor_positions(double m[2]) const {
        float* mp       = get_motor_pos();
        m[Polar::LEFT]  = mp[_left_axis];
        m[Polar::RIGHT] = mp[_right_axis];
    }

    bool Polargraph::transform_cartesian_to_motors(float* motors, float* cartesian) {
        float m0 = 0, m1 = 0;
        bool  ok = _model.inverse(cartesian[X_AXIS], cartesian[Y_AXIS], m0, m1);

        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            motors[axis] = cartesian[axis];
        }
        motors[_left_axis]  = m0;
        motors[_right_axis] = m1;
        return ok;
    }

    void Polargraph::motors_to_cartesian(float* cartesian, float* motors, axis_t n_axis) {
        float x, y;
        _model.forward(motors[_left_axis], motors[_right_axis], x, y);
        cartesian[X_AXIS] = x;
        cartesian[Y_AXIS] = y;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            cartesian[axis] = motors[axis];
        }
    }

    /*
      Straight canvas moves are split into segments of at most segment_length_mm
      and each segment end is converted to motor positions.  The feed rate of each
      segment is scaled so the pen moves at the programmed canvas speed.
    */
    bool Polargraph::cartesian_to_motors(float* target, plan_line_data_t* pl_data, float* position) {
        auto n_axis = Axes::_numberAxis;

        float total = vector_distance(position, target, n_axis);
        if (total == 0) {
            float motors[MAX_N_AXIS];
            transform_cartesian_to_motors(motors, target);
            return mc_move_motors(motors, pl_data);
        }

        float last_motors[MAX_N_AXIS];
        if (!transform_cartesian_to_motors(last_motors, position)) {
            // The start is outside the model range (only possible before the model
            // was fixed up).  Fall back to the actual motor positions.
            copyAxes(last_motors, get_motor_pos());
        }

        float    xy_dist  = hypot_f(target[X_AXIS] - position[X_AXIS], target[Y_AXIS] - position[Y_AXIS]);
        uint32_t segments = uint32_t(std::ceil(xy_dist / _segment_length));
        if (segments < 1) {
            segments = 1;
        }
        float cart_seg_len = total / segments;

        float feed_rate    = pl_data->feed_rate;
        bool  inverse_time = pl_data->motion.inverseTime;

        float seg_target[MAX_N_AXIS];
        float seg_motors[MAX_N_AXIS];
        for (uint32_t seg = 1; seg <= segments; seg++) {
            if (sys.abort()) {
                return true;
            }
            for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
                seg_target[axis] = (seg == segments) ? target[axis] : position[axis] + (target[axis] - position[axis]) * seg / segments;
            }
            if (!transform_cartesian_to_motors(seg_motors, seg_target)) {
                log_error("Polargraph: position X" << seg_target[X_AXIS] << " Y" << seg_target[Y_AXIS] << " is not reachable");
                pl_data->feed_rate = feed_rate;
                return false;
            }
            if (!pl_data->motion.rapidMotion) {
                if (inverse_time) {
                    // Inverse time feed is for the whole move; each segment gets its share.
                    pl_data->feed_rate = feed_rate * segments;
                } else {
                    float motor_len    = vector_distance(last_motors, seg_motors, n_axis);
                    pl_data->feed_rate = feed_rate * motor_len / cart_seg_len;
                }
            }
            if (!mc_move_motors(seg_motors, pl_data)) {
                pl_data->feed_rate = feed_rate;
                return false;  // jog cancelled
            }
            copyAxes(last_motors, seg_motors);
        }
        pl_data->feed_rate = feed_rate;
        return true;
    }

    // After an out-of-area error: G-code X/Y are shifted by the work offset, so
    // if one is active, say so, or the reported position does not match the file.
    static void log_work_offset() {
        const float* wco = get_wco();
        if (std::fabs(wco[X_AXIS]) > 1e-4f || std::fabs(wco[Y_AXIS]) > 1e-4f) {
            log_info("Polargraph: a work offset X" << wco[X_AXIS] << " Y" << wco[Y_AXIS]
                                                   << " is active (G54..G59/G92); clear it with G10 L2 P0 X0 Y0 and G92.1");
        }
    }

    // True if target moves the pen in X/Y relative to the G-code position.
    bool Polargraph::moves_xy(const float* target) const {
        return std::fabs(target[X_AXIS] - gc_state.position[X_AXIS]) > 1e-4f || std::fabs(target[Y_AXIS] - gc_state.position[Y_AXIS]) > 1e-4f;
    }

    bool Polargraph::invalid_line(float* target, plan_line_data_t* pl_data) {
        auto axes   = config->_axes;
        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            float v = target[axis];
            if (axes->_axis[axis]->_softLimits && (v < limitsMinPosition(axis) || v > limitsMaxPosition(axis))) {
                limit_error(axis, v, target, pl_data);
                return true;
            }
        }
        if (!moves_xy(target)) {
            return false;  // e.g. pen up/down only
        }
        if (!_referenced) {
            log_error("Polargraph: position not referenced; jog to the reference point and send $Cal/Ref");
            limit_error(target, pl_data);
            return true;
        }
        if (!in_work_area(target[X_AXIS], target[Y_AXIS])) {
            float x0, y0, x1, y1;
            work_area(x0, y0, x1, y1);
            log_info("Polargraph: X" << target[X_AXIS] << " Y" << target[Y_AXIS] << " is outside the work area X" << x0 << ".." << x1
                                     << " Y" << y0 << ".." << y1);
            log_work_offset();
            limit_error(target, pl_data);
            return true;
        }
        float motors[MAX_N_AXIS];
        if (!transform_cartesian_to_motors(motors, target)) {
            limit_error(target, pl_data);
            return true;
        }
        return false;
    }

    // Checks the X/Y extent of the arc against the work area.
    bool Polargraph::invalid_arc(float*            target,
                                 plan_line_data_t* pl_data,
                                 float*            position,
                                 float             center[3],
                                 float             radius,
                                 axis_t            caxes[3],
                                 bool              is_clockwise_arc,
                                 uint32_t          rotations) {
        pl_data->limits_checked = true;

        // A full circle ends where it starts, so check the referenced state here.
        if (!_referenced) {
            log_error("Polargraph: position not referenced; jog to the reference point and send $Cal/Ref");
            limit_error(target, pl_data);
            return true;
        }
        // Endpoint checks, including Z soft limits.
        if (invalid_line(target, pl_data)) {
            return true;
        }

        // Extent of the arc along the two plane axes.
        float s0 = position[caxes[0]] - center[0], s1 = position[caxes[1]] - center[1];
        float e0 = target[caxes[0]] - center[0], e1 = target[caxes[1]] - center[1];

        float travel = atan2f(s0 * e1 - s1 * e0, s0 * e0 + s1 * e1);
        if (is_clockwise_arc) {
            if (travel >= -ARC_ANGULAR_TRAVEL_EPSILON) {
                travel -= 2 * float(M_PI);
            }
        } else {
            if (travel <= ARC_ANGULAR_TRAVEL_EPSILON) {
                travel += 2 * float(M_PI);
            }
        }
        bool  full  = rotations > 1 || std::fabs(travel) >= 2 * float(M_PI) - 1e-6f;
        float start = atan2f(s1, s0);

        auto in_sweep = [&](float phi) {
            if (full) {
                return true;
            }
            float d = is_clockwise_arc ? start - phi : phi - start;
            d       = fmodf(d, 2 * float(M_PI));
            if (d < 0) {
                d += 2 * float(M_PI);
            }
            return d <= std::fabs(travel);
        };

        float lo[2] = { std::min(position[caxes[0]], target[caxes[0]]), std::min(position[caxes[1]], target[caxes[1]]) };
        float hi[2] = { std::max(position[caxes[0]], target[caxes[0]]), std::max(position[caxes[1]], target[caxes[1]]) };
        if (in_sweep(0)) {
            hi[0] = center[0] + radius;
        }
        if (in_sweep(float(M_PI))) {
            lo[0] = center[0] - radius;
        }
        if (in_sweep(float(M_PI / 2))) {
            hi[1] = center[1] + radius;
        }
        if (in_sweep(float(-M_PI / 2))) {
            lo[1] = center[1] - radius;
        }

        float x0, y0, x1, y1;
        work_area(x0, y0, x1, y1);
        for (int k = 0; k < 2; ++k) {
            axis_t axis = caxes[k];
            if (axis == X_AXIS || axis == Y_AXIS) {
                float amin = axis == X_AXIS ? x0 : y0;
                float amax = axis == X_AXIS ? x1 : y1;
                if (lo[k] < amin - 1e-3f || hi[k] > amax + 1e-3f) {
                    log_info("Polargraph: arc spans " << Machine::Axes::axisName(axis) << lo[k] << ".." << hi[k]
                                                      << ", outside the work area " << amin << ".." << amax);
                    log_work_offset();
                    limit_error(target, pl_data);
                    return true;
                }
            }
        }
        return false;
    }

    void Polargraph::constrain_jog(float* target, plan_line_data_t* pl_data, float* position) {
        pl_data->limits_checked = true;

        auto axes   = config->_axes;
        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = Z_AXIS; axis < n_axis; axis++) {
            if (axes->_axis[axis]->_softLimits) {
                target[axis] = std::clamp(target[axis], limitsMinPosition(axis), limitsMaxPosition(axis));
            }
        }

        if (_referenced && !_calibrating) {
            float x0, y0, x1, y1;
            work_area(x0, y0, x1, y1);
            float x = std::clamp(target[X_AXIS], x0, x1);
            float y = std::clamp(target[Y_AXIS], y0, y1);
            if (x != target[X_AXIS] || y != target[Y_AXIS]) {
                log_debug("Polargraph: jog constrained to the work area");
                target[X_AXIS] = x;
                target[Y_AXIS] = y;
            }
        }

        float motors[MAX_N_AXIS];
        if (!transform_cartesian_to_motors(motors, target)) {
            log_warn("Polargraph: jog target is not reachable");
            target[X_AXIS] = position[X_AXIS];
            target[Y_AXIS] = position[Y_AXIS];
        }
    }

    // Configuration registration
    namespace {
        KinematicsFactory::InstanceBuilder<Polargraph> registration("Polargraph");
    }
}
