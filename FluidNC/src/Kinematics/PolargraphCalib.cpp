// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "PolargraphCalib.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace Polar {
    bool Grid::point(int n, double& x, double& y) const {
        if (cols < 1 || rows < 1 || n < 0 || n >= count()) {
            return false;
        }
        int r   = n / cols;  // row, counted from the top
        int k   = n % cols;
        int col = (r % 2 == 0) ? k : cols - 1 - k;
        x       = col * pitch_x;
        y       = (rows - 1 - r) * pitch_y;
        return true;
    }

    namespace {
        constexpr int  MAXP = 10;
        typedef double Mat[MAXP][MAXP];

        void pack(const Params<double>& p, int n, double* v) {
            v[0] = p.D;
            v[1] = p.ox;
            v[2] = p.oy;
            v[3] = p.theta;
            v[4] = p.c[0];
            v[5] = p.a[0];
            v[6] = p.c[1];
            v[7] = p.a[1];
            if (n == 10) {
                v[8] = p.b[0];
                v[9] = p.b[1];
            }
        }

        void unpack(const double* v, int n, const Params<double>& base, Params<double>& p) {
            p       = base;
            p.D     = v[0];
            p.ox    = v[1];
            p.oy    = v[2];
            p.theta = v[3];
            p.c[0]  = v[4];
            p.a[0]  = v[5];
            p.c[1]  = v[6];
            p.a[1]  = v[7];
            if (n == 10) {
                p.b[0] = v[8];
                p.b[1] = v[9];
            }
        }

        void residuals(const Params<double>& p, const std::vector<Sample>& s, std::vector<double>& r) {
            Model<double> m(p);
            r.resize(2 * s.size());
            for (size_t i = 0; i < s.size(); ++i) {
                double x, y;
                m.forward(s[i].m[LEFT], s[i].m[RIGHT], x, y);
                r[2 * i]     = x - s[i].x;
                r[2 * i + 1] = y - s[i].y;
            }
        }

        double sumsq(const std::vector<double>& r) {
            double s = 0;
            for (double v : r) {
                s += v * v;
            }
            return s;
        }

        bool finite(double v) {
            return std::isfinite(v);
        }

        // Central-difference Jacobian of the residual vector, M x n, row-major.
        void jacobian(const double* v, int n, const Params<double>& base, const std::vector<Sample>& s, std::vector<double>& J) {
            size_t              M = 2 * s.size();
            std::vector<double> rp, rm;
            J.assign(M * n, 0.0);
            for (int j = 0; j < n; ++j) {
                double h = 1e-6 * std::max(1.0, std::fabs(v[j]));
                double vp[MAXP], vm[MAXP];
                std::copy(v, v + n, vp);
                std::copy(v, v + n, vm);
                vp[j] += h;
                vm[j] -= h;
                Params<double> pp, pm;
                unpack(vp, n, base, pp);
                unpack(vm, n, base, pm);
                residuals(pp, s, rp);
                residuals(pm, s, rm);
                for (size_t k = 0; k < M; ++k) {
                    J[k * n + j] = (rp[k] - rm[k]) / (2 * h);
                }
            }
        }

        void normal_equations(const std::vector<double>& J, const std::vector<double>& r, int n, Mat& JtJ, double* g) {
            size_t M = r.size();
            for (int i = 0; i < n; ++i) {
                g[i] = 0;
                for (int j = 0; j < n; ++j) {
                    JtJ[i][j] = 0;
                }
            }
            for (size_t k = 0; k < M; ++k) {
                const double* row = &J[k * n];
                for (int i = 0; i < n; ++i) {
                    g[i] += row[i] * r[k];
                    for (int j = 0; j < n; ++j) {
                        JtJ[i][j] += row[i] * row[j];
                    }
                }
            }
        }

        // Gaussian elimination with partial pivoting.  A and b are destroyed.
        bool linsolve(Mat& A, double* b, double* x, int n) {
            for (int col = 0; col < n; ++col) {
                int    piv  = col;
                double best = std::fabs(A[col][col]);
                for (int r = col + 1; r < n; ++r) {
                    if (std::fabs(A[r][col]) > best) {
                        best = std::fabs(A[r][col]);
                        piv  = r;
                    }
                }
                if (!(best > 1e-300)) {
                    return false;
                }
                if (piv != col) {
                    for (int c = 0; c < n; ++c) {
                        std::swap(A[col][c], A[piv][c]);
                    }
                    std::swap(b[col], b[piv]);
                }
                for (int r = col + 1; r < n; ++r) {
                    double f = A[r][col] / A[col][col];
                    for (int c = col; c < n; ++c) {
                        A[r][c] -= f * A[col][c];
                    }
                    b[r] -= f * b[col];
                }
            }
            for (int r = n - 1; r >= 0; --r) {
                double s = b[r];
                for (int c = r + 1; c < n; ++c) {
                    s -= A[r][c] * x[c];
                }
                x[r] = s / A[r][r];
                if (!finite(x[r])) {
                    return false;
                }
            }
            return true;
        }

        // Eigenvalues of a symmetric matrix by cyclic Jacobi rotations.
        void sym_eigenvalues(Mat A, int n, double* ev) {
            for (int sweep = 0; sweep < 100; ++sweep) {
                double off = 0;
                for (int i = 0; i < n; ++i) {
                    for (int j = i + 1; j < n; ++j) {
                        off += A[i][j] * A[i][j];
                    }
                }
                if (off < 1e-30) {
                    break;
                }
                for (int p = 0; p < n; ++p) {
                    for (int q = p + 1; q < n; ++q) {
                        if (std::fabs(A[p][q]) < 1e-300) {
                            continue;
                        }
                        double theta = (A[q][q] - A[p][p]) / (2 * A[p][q]);
                        double t     = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1));
                        double c     = 1 / std::sqrt(t * t + 1);
                        double s     = t * c;
                        for (int k = 0; k < n; ++k) {
                            double akp = A[k][p], akq = A[k][q];
                            A[k][p] = c * akp - s * akq;
                            A[k][q] = s * akp + c * akq;
                        }
                        for (int k = 0; k < n; ++k) {
                            double apk = A[p][k], aqk = A[q][k];
                            A[p][k] = c * apk - s * aqk;
                            A[q][k] = s * apk + c * aqk;
                        }
                    }
                }
            }
            for (int i = 0; i < n; ++i) {
                ev[i] = A[i][i];
            }
        }

        double condition_number(const Mat& JtJ, int n) {
            Mat N;
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    double d = std::sqrt(JtJ[i][i] * JtJ[j][j]);
                    N[i][j]  = d > 0 ? JtJ[i][j] / d : (i == j ? 1.0 : 0.0);
                }
            }
            double ev[MAXP];
            sym_eigenvalues(N, n, ev);
            double lo = ev[0], hi = ev[0];
            for (int i = 1; i < n; ++i) {
                lo = std::min(lo, ev[i]);
                hi = std::max(hi, ev[i]);
            }
            if (!(lo > 0)) {
                return INFINITY;
            }
            return hi / lo;
        }

        struct Fit {
            Params<double> p;
            int            iterations = 0;
            double         condition  = 0;
            bool           ok         = false;
        };

        Fit lm_fit(const std::vector<Sample>& s, const Params<double>& start, int n, int max_iterations, void (*progress)()) {
            Fit    out;
            double v[MAXP];
            pack(start, n, v);
            Params<double> p;
            unpack(v, n, start, p);

            std::vector<double> r, rt, J;
            residuals(p, s, r);
            double cost = sumsq(r);
            if (!finite(cost)) {
                out.p = p;
                return out;
            }

            double lambda    = 1e-3;
            bool   converged = false;
            int    it        = 0;
            for (; it < max_iterations && !converged; ++it) {
                if (progress) {
                    progress();
                }
                jacobian(v, n, start, s, J);
                Mat    JtJ;
                double g[MAXP];
                normal_equations(J, r, n, JtJ, g);

                bool improved = false;
                while (lambda < 1e16) {
                    Mat    A;
                    double rhs[MAXP], delta[MAXP];
                    for (int i = 0; i < n; ++i) {
                        for (int j = 0; j < n; ++j) {
                            A[i][j] = JtJ[i][j];
                        }
                        A[i][i] += lambda * std::max(JtJ[i][i], 1e-12);
                        rhs[i] = -g[i];
                    }
                    if (!linsolve(A, rhs, delta, n)) {
                        lambda *= 10;
                        continue;
                    }
                    double vt[MAXP];
                    bool   small = true;
                    for (int i = 0; i < n; ++i) {
                        vt[i] = v[i] + delta[i];
                        if (std::fabs(delta[i]) > 1e-12 * (std::fabs(v[i]) + 1e-6)) {
                            small = false;
                        }
                    }
                    Params<double> pt;
                    unpack(vt, n, start, pt);
                    residuals(pt, s, rt);
                    double ct = sumsq(rt);
                    if (finite(ct) && ct < cost) {
                        double rel = (cost - ct) / std::max(cost, 1e-300);
                        std::copy(vt, vt + n, v);
                        r.swap(rt);
                        cost     = ct;
                        lambda   = std::max(lambda / 10, 1e-12);
                        improved = true;
                        if (rel < 1e-15 || small) {
                            converged = true;
                        }
                        break;
                    }
                    if (small) {
                        break;  // no further progress possible
                    }
                    lambda *= 10;
                }
                if (!improved) {
                    converged = true;  // at a minimum to working precision
                }
            }

            unpack(v, n, start, out.p);
            out.iterations = it;
            out.ok         = finite(cost);

            jacobian(v, n, start, s, J);
            Mat    JtJ;
            double g[MAXP];
            normal_equations(J, r, n, JtJ, g);
            out.condition = condition_number(JtJ, n);
            return out;
        }

        // Re-estimates c from the data with the starting geometry, so that the
        // fit does not depend on where the motor zero happened to be.
        void estimate_c(Params<double>& p, const std::vector<Sample>& s) {
            Model<double> m(p);
            double        sum[2] = { 0, 0 };
            for (const auto& smp : s) {
                double X, Y, L[2];
                m.canvas_to_anchor(smp.x, smp.y, X, Y);
                m.anchor_lengths(X, Y, L[0], L[1]);
                for (int i = 0; i < 2; ++i) {
                    double mi = smp.m[i];
                    sum[i] += L[i] - (p.a[i] * mi + p.b[i] * QUAD_SCALE * mi * mi);
                }
            }
            for (int i = 0; i < 2; ++i) {
                p.c[i] = sum[i] / double(s.size());
            }
        }

        std::string num(int v) {
            return std::to_string(v);
        }

        SolveResult finish(const Fit& fit, int n, const std::vector<Sample>& s, const Params<double>& initial, const SolveOptions& opt) {
            SolveResult res;
            res.solved     = fit.ok;
            res.quadratic  = (n == 10);
            res.n_params   = n;
            res.iterations = fit.iterations;
            res.params     = fit.p;
            res.condition  = fit.condition;
            if (!fit.ok) {
                res.message = "The optimiser diverged; check the starting geometry and the motor directions";
                return res;
            }
            evaluate(fit.p, s, res.errors, res.rms, res.max_err, res.worst_index);

            const Params<double>& p = fit.p;
            if (!(p.a[0] > 0 && p.a[1] > 0)) {
                res.message = "Fitted mm-per-motor-unit is not positive; check that both motors pay cord out in the positive direction";
                return res;
            }
            if (std::fabs(p.a[0] / p.a[1] - 1) > 0.1) {
                res.warnings.push_back("The two cords' fitted a differ by more than 10%; check spool diameters and steps_per_mm");
            }
            if (initial.D > 0 && std::fabs(p.D / initial.D - 1) > 0.2) {
                res.warnings.push_back("Fitted exit point distance differs from the starting value by more than 20% (fitted values are not "
                                       "physical, but a large "
                                       "change can mean a bad starting value or bad data)");
            }
            if (!(fit.condition < 1e12)) {
                res.warnings.push_back("The fit is poorly conditioned; spread the grid over the whole drawing area");
            }
            if (res.quadratic) {
                Model<double> m(p);
                for (const auto& smp : s) {
                    if (!(m.slope(LEFT, smp.m[LEFT]) > 0 && m.slope(RIGHT, smp.m[RIGHT]) > 0)) {
                        res.message = "The fitted quadratic cord model is not monotonic over the recorded points";
                        return res;
                    }
                }
            }
            std::string why;
            if (opt.area_x1 > opt.area_x0 || opt.area_y1 > opt.area_y0) {
                if (!check_area(p, opt.area_x0, opt.area_y0, opt.area_x1, opt.area_y1, why)) {
                    res.message = "The fitted model is not valid over the whole work area: " + why;
                    return res;
                }
            }

            if (res.rms <= opt.rms_limit) {
                res.accepted = true;
                return res;
            }

            res.message = "RMS exceeds the acceptance limit";
            return res;
        }

        // The fit was not accepted.  Refit with each point left out in turn: if
        // dropping one point brings the RMS within the limit, that point was
        // mis-aligned; otherwise the problem is systematic.
        void diagnose(SolveResult& res, const std::vector<Sample>& s, const SolveOptions& opt) {
            int N = int(s.size());
            if (N - 1 >= min_samples(res.quadratic)) {
                double best_rms   = INFINITY;
                int    best_index = -1;
                for (int k = 0; k < N; ++k) {
                    std::vector<Sample> sub;
                    for (int i = 0; i < N; ++i) {
                        if (i != k) {
                            sub.push_back(s[i]);
                        }
                    }
                    Fit f = lm_fit(sub, res.params, res.n_params, opt.max_iterations, opt.progress);
                    if (!f.ok) {
                        continue;
                    }
                    std::vector<PointError> e;
                    double                  rms, mx;
                    int                     w;
                    evaluate(f.p, sub, e, rms, mx, w);
                    if (rms < best_rms) {
                        best_rms   = rms;
                        best_index = s[k].index;
                    }
                }
                if (best_index >= 0 && best_rms <= opt.rms_limit) {
                    res.worst_index = best_index;
                    res.message =
                        "Point #" + num(best_index + 1) + " does not fit the others: re-align the pen on it, record it again and re-solve";
                    return;
                }
            }
            res.message = "Errors are large at most points: check for lost steps, cord slipping on the spool, or exit points that move";
        }
    }

    void evaluate(const Params<double>&      p,
                  const std::vector<Sample>& samples,
                  std::vector<PointError>&   errors,
                  double&                    rms,
                  double&                    max_err,
                  int&                       worst_index) {
        Model<double> m(p);
        errors.clear();
        double ss   = 0;
        max_err     = 0;
        worst_index = -1;
        for (const auto& s : samples) {
            double x, y;
            m.forward(s.m[LEFT], s.m[RIGHT], x, y);
            PointError pe;
            pe.index = s.index;
            pe.dx    = x - s.x;
            pe.dy    = y - s.y;
            pe.err   = std::sqrt(pe.dx * pe.dx + pe.dy * pe.dy);
            ss += pe.err * pe.err;
            if (pe.err > max_err || worst_index < 0) {
                max_err     = pe.err;
                worst_index = s.index;
            }
            errors.push_back(pe);
        }
        rms = samples.empty() ? 0 : std::sqrt(ss / double(samples.size()));
    }

    bool check_area(const Params<double>& p, double x0, double y0, double x1, double y1, std::string& why) {
        Model<double> m(p);
        const int     n = 20;
        for (int i = 0; i <= n; ++i) {
            for (int j = 0; j <= n; ++j) {
                double x = x0 + (x1 - x0) * i / n;
                double y = y0 + (y1 - y0) * j / n;
                double m0, m1;
                if (!m.inverse(x, y, m0, m1)) {
                    why = "a point of the area is above the cord exit line or outside the cord model's range";
                    return false;
                }
                // Outside the span between the exit points one cord goes
                // slack and the pen no longer hangs where the model puts it.
                double X, Y;
                m.canvas_to_anchor(x, y, X, Y);
                if (!(X > 0 && X < p.D)) {
                    why = "a point of the area is not between the two cord exit points";
                    return false;
                }
            }
        }
        return true;
    }

    SolveResult solve(const std::vector<Sample>& samples, const Params<double>& initial, const SolveOptions& opt) {
        SolveResult res;
        bool        want_quad = opt.mode == SolveMode::Quadratic;
        int         N         = int(samples.size());
        if (N < min_samples(want_quad)) {
            res.message = "At least " + num(min_samples(want_quad)) + " recorded points are needed, have " + num(N);
            return res;
        }
        if (!(initial.D > 0) || !(initial.a[0] > 0) || !(initial.a[1] > 0)) {
            res.message = "The starting parameters are invalid (exit point distance and a must be positive)";
            return res;
        }

        Params<double> start = initial;
        start.b[0] = start.b[1] = 0;
        estimate_c(start, samples);

        Fit         lin      = lm_fit(samples, start, 8, opt.max_iterations, opt.progress);
        SolveResult r_lin    = finish(lin, 8, samples, initial, opt);
        bool        escalate = false;
        if (opt.mode == SolveMode::Quadratic) {
            escalate = lin.ok;
            if (!lin.ok) {
                return r_lin;
            }
        } else if (opt.mode == SolveMode::Auto) {
            escalate = r_lin.solved && r_lin.rms > opt.rms_limit;
            if (escalate && N < min_samples(true)) {
                r_lin.warnings.push_back("Not enough points to try the 10-parameter model");
                escalate = false;
            }
        }
        if (!escalate) {
            if (r_lin.solved && !r_lin.accepted && r_lin.rms > opt.rms_limit) {
                diagnose(r_lin, samples, opt);
            }
            return r_lin;
        }

        Fit         quad   = lm_fit(samples, lin.p, 10, opt.max_iterations, opt.progress);
        SolveResult r_quad = finish(quad, 10, samples, initial, opt);
        if (opt.mode == SolveMode::Auto) {
            r_quad.rms_linear = r_lin.rms;
        }
        if (r_quad.solved && !r_quad.accepted && r_quad.rms > opt.rms_limit) {
            diagnose(r_quad, samples, opt);
        }
        return r_quad;
    }
}
