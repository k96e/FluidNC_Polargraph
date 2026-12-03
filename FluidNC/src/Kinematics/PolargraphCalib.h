// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

/*
    PolargraphCalib.h

    Grid calibration solver for the Polargraph kinematics.  Free of FluidNC
    dependencies (host unit tests build it directly).

    The operator aligns the pen with each point of an N x M grid of known
    canvas coordinates and records both motor positions.  solve() then fits
    the PolargraphModel parameters with Levenberg-Marquardt, minimising the
    canvas-space distance between where the model puts the recorded motor
    positions and where the grid point really is.

      - 8-parameter model: D, ox, oy, theta, c0, a0, c1, a1
      - 10-parameter model: additionally b0, b1 (multi-layer winding)

    Auto mode follows the acceptance procedure: fit 8 parameters, and if the
    RMS exceeds the limit, enable b and fit again.  If that still fails, the
    result carries advice on whether a single point or the whole data set is
    suspect.
*/

#include "PolargraphModel.h"

#include <string>
#include <vector>

namespace Polar {
    // Calibration grid.  Points are numbered in serpentine order starting at
    // the top-left: the top row left to right, the next row right to left, ...
    // The bottom-left point is the canvas (G-code) origin.
    struct Grid {
        int    cols    = 3;
        int    rows    = 3;
        double pitch_x = 300;
        double pitch_y = 300;

        int    count() const { return cols * rows; }
        double width() const { return (cols - 1) * pitch_x; }
        double height() const { return (rows - 1) * pitch_y; }
        // n is 0-based.  Returns false when n is out of range.
        bool point(int n, double& x, double& y) const;
    };

    struct Sample {
        int    index = 0;  // 0-based grid index (informational)
        double x     = 0;  // true canvas position of the grid point
        double y     = 0;
        double m[2]  = { 0, 0 };  // recorded motor positions (left, right)
    };

    enum class SolveMode { Auto, Linear, Quadratic };

    struct PointError {
        int    index = 0;
        double dx    = 0;  // model position minus true position
        double dy    = 0;
        double err   = 0;  // |(dx, dy)|
    };

    struct SolveOptions {
        SolveMode mode           = SolveMode::Auto;
        double    rms_limit      = 1.0;  // acceptance limit, mm
        int       max_iterations = 300;
        // Canvas region in which the model will be used.  The fitted model must
        // be invertible (monotonic cord length) everywhere in it.
        double area_x0 = 0;
        double area_y0 = 0;
        double area_x1 = 0;
        double area_y1 = 0;
        // Called once per optimiser iteration (e.g. to feed a watchdog).
        void (*progress)() = nullptr;
    };

    struct SolveResult {
        bool                     solved     = false;  // optimiser produced a parameter set
        bool                     accepted   = false;  // passes the acceptance checks
        bool                     quadratic  = false;  // b was fitted
        int                      n_params   = 0;
        int                      iterations = 0;
        Params<double>           params;
        double                   rms         = 0;  // sqrt(mean(err^2)), mm
        double                   max_err     = 0;
        int                      worst_index = -1;  // grid index of max_err
        double                   rms_linear  = -1;  // auto mode: RMS of the 8-parameter fit, if escalated
        double                   condition   = 0;   // condition number of the normalised normal matrix
        std::vector<PointError>  errors;
        std::vector<std::string> warnings;
        std::string              message;  // failure reason or advice
    };

    // Minimum number of recorded points for a fit.
    inline int min_samples(bool quadratic) {
        return quadratic ? 6 : 5;
    }

    // Model errors of a parameter set on the samples.
    void evaluate(const Params<double>&      p,
                  const std::vector<Sample>& samples,
                  std::vector<PointError>&   errors,
                  double&                    rms,
                  double&                    max_err,
                  int&                       worst_index);

    // Checks that every point of the canvas rectangle maps to valid motor
    // positions under p.  On failure, why says where.
    bool check_area(const Params<double>& p, double x0, double y0, double x1, double y1, std::string& why);

    // Fits the model.  initial supplies the starting geometry (D, ox, oy,
    // theta) and a, b; c is re-estimated from the data so the motor zero of the
    // recording session does not matter.
    SolveResult solve(const std::vector<Sample>& samples, const Params<double>& initial, const SolveOptions& options);
}
