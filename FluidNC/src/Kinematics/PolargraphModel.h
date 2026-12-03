// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

/*
    PolargraphModel.h

    Pure math for the calibrated polargraph (hanging two-cord plotter) model.
    Header-only and free of FluidNC dependencies so that the same code runs in
    the firmware (float, real-time path), in the calibration solver (double)
    and in the host unit tests.

    Frames
    ------
    Anchor frame: the left cord exit point is (0, 0), the right one is (D, 0),
    X to the right, Y up.  The pen hangs below the exit line, so Y < 0.

    Canvas frame: the G-code machine coordinate frame.  Its origin is the
    bottom-left calibration grid point, X to the right, Y up.  A canvas point
    p maps to the anchor frame as  P = O + R(theta) * p.  Because theta is
    free, exit points of unequal height and a tilted canvas are both covered.

    Cord model
    ----------
    For each cord i (0 = left, 1 = right) the cord length is modelled from the
    motor position m_i (FluidNC motor units, i.e. nominal mm):

        L_i = c_i + a_i * m_i + b_i * 1e-6 * m_i^2

    b_i is stored as "mm of cord per (metre of motor travel)^2" so that typical
    values are of order 1 and survive the 6-decimal config file round trip.
    Both motors must run so that positive motion pays cord out (a_i > 0).

    The fitted parameters are a self-consistent set; individual values (e.g. D)
    are not physical measurements.
*/

#include <cmath>

namespace Polar {
    constexpr int    LEFT       = 0;
    constexpr int    RIGHT      = 1;
    constexpr double QUAD_SCALE = 1e-6;  // b is in mm per m^2 of motor travel

    template <typename T>
    struct Params {
        T D     = T(1000);   // distance between the two exit points
        T ox    = T(100);    // canvas origin, anchor frame
        T oy    = T(-1000);  // canvas origin, anchor frame (negative: below the exit points)
        T theta = T(0);      // canvas rotation, radians, counter-clockwise
        T c[2]  = { T(0), T(0) };
        T a[2]  = { T(1), T(1) };
        T b[2]  = { T(0), T(0) };

        template <typename U>
        Params<U> as() const {
            Params<U> r;
            r.D     = U(D);
            r.ox    = U(ox);
            r.oy    = U(oy);
            r.theta = U(theta);
            for (int i = 0; i < 2; ++i) {
                r.c[i] = U(c[i]);
                r.a[i] = U(a[i]);
                r.b[i] = U(b[i]);
            }
            return r;
        }
    };

    template <typename T>
    class Model {
    public:
        Model() { set(Params<T>()); }
        explicit Model(const Params<T>& p) { set(p); }

        void set(const Params<T>& p) {
            _p  = p;
            _cs = std::cos(p.theta);
            _sn = std::sin(p.theta);
        }
        const Params<T>& params() const { return _p; }

        void canvas_to_anchor(T x, T y, T& X, T& Y) const {
            X = _p.ox + _cs * x - _sn * y;
            Y = _p.oy + _sn * x + _cs * y;
        }

        void anchor_to_canvas(T X, T Y, T& x, T& y) const {
            T dx = X - _p.ox;
            T dy = Y - _p.oy;
            x    = _cs * dx + _sn * dy;
            y    = -_sn * dx + _cs * dy;
        }

        // Geometric cord lengths from the exit points to an anchor-frame point.
        void anchor_lengths(T X, T Y, T& L0, T& L1) const {
            L0   = std::sqrt(X * X + Y * Y);
            T dx = X - _p.D;
            L1   = std::sqrt(dx * dx + Y * Y);
        }

        T motor_to_length(int i, T m) const { return _p.c[i] + _p.a[i] * m + _p.b[i] * T(QUAD_SCALE) * m * m; }

        // dL/dm for cord i at motor position m.
        T slope(int i, T m) const { return _p.a[i] + T(2) * _p.b[i] * T(QUAD_SCALE) * m; }

        // Inverts motor_to_length() on the branch that is continuous with the
        // linear model (dL/dm > 0).  Uses m = 2d / (a + sqrt(a^2 + 4bd)), which
        // stays exact as b -> 0.  Fails when the length is not reachable.
        bool length_to_motor(int i, T L, T& m) const {
            T a = _p.a[i];
            if (!(a > T(0))) {
                return false;
            }
            T d    = L - _p.c[i];
            T disc = a * a + T(4) * _p.b[i] * T(QUAD_SCALE) * d;
            if (!(disc >= T(0))) {
                return false;
            }
            m = T(2) * d / (a + std::sqrt(disc));
            return true;
        }

        // Canvas position -> motor positions.  Fails for points that are not
        // below the exit line or whose cord lengths are outside the model range.
        bool inverse(T x, T y, T& m0, T& m1) const {
            T X, Y;
            canvas_to_anchor(x, y, X, Y);
            if (!(Y < T(0))) {
                return false;
            }
            T L0, L1;
            anchor_lengths(X, Y, L0, L1);
            return length_to_motor(LEFT, L0, m0) && length_to_motor(RIGHT, L1, m1);
        }

        // Motor positions -> canvas position.  Always writes a finite result;
        // returns false when the two cord circles do not intersect (the result
        // is then the closest point on the exit line's perpendicular).
        bool forward(T m0, T m1, T& x, T& y) const {
            T    L0 = motor_to_length(LEFT, m0);
            T    L1 = motor_to_length(RIGHT, m1);
            T    D  = _p.D;
            T    X  = (L0 * L0 - L1 * L1 + D * D) / (T(2) * D);
            T    h2 = L0 * L0 - X * X;
            bool ok = L0 > T(0) && L1 > T(0) && h2 >= T(0);
            if (!(h2 > T(0))) {
                h2 = T(0);
            }
            T Y = -std::sqrt(h2);
            anchor_to_canvas(X, Y, x, y);
            return ok;
        }

    private:
        Params<T> _p;
        T         _cs = T(1);
        T         _sn = T(0);
    };
}
