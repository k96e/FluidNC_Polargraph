// Tests for the Polargraph kinematics model and the grid calibration solver.
#include <gtest/gtest.h>

#include "Kinematics/PolargraphCalib.h"
#include "Kinematics/PolargraphModel.h"

#include <cmath>
#include <random>
#include <vector>

using namespace Polar;

namespace {

    Params<double> truth_params() {
        Params<double> p;
        p.D     = 1203.7;
        p.ox    = 148.2;
        p.oy    = -1012.5;
        p.theta = 0.012;  // tilted canvas / exit points of unequal height
        p.c[0]  = 812.3;
        p.a[0]  = 1.0123;
        p.c[1]  = 905.1;
        p.a[1]  = 0.9917;
        return p;
    }

    // Rough starting values, as measured with a tape (a few percent off).
    Params<double> rough_params(const Params<double>& t) {
        Params<double> p;
        p.D     = t.D * 1.04;
        p.ox    = t.ox * 0.95 + 10;
        p.oy    = t.oy * 1.03;
        p.theta = 0;
        return p;
    }

    // Simulates recording a grid: the operator aligns the pen to each point
    // with Gaussian error sigma, and the motor positions are what the true
    // machine needs for that (slightly wrong) pen position.
    std::vector<Sample> record(const Grid& g, const Params<double>& truth, double sigma, unsigned seed) {
        Model<double>                    m(truth);
        std::mt19937                     rng(seed);
        std::normal_distribution<double> noise(0.0, sigma);
        std::vector<Sample>              out;
        for (int n = 0; n < g.count(); ++n) {
            Sample s;
            s.index = n;
            g.point(n, s.x, s.y);
            double px = s.x + (sigma > 0 ? noise(rng) : 0);
            double py = s.y + (sigma > 0 ? noise(rng) : 0);
            EXPECT_TRUE(m.inverse(px, py, s.m[0], s.m[1]));
            out.push_back(s);
        }
        return out;
    }

    // Worst pen position error over the grid area when the fitted model drives
    // the true machine.
    double drawing_error(const Params<double>& fitted, const Params<double>& truth, const Grid& g) {
        Model<double> f(fitted), t(truth);
        double        worst = 0;
        for (int i = 0; i <= 10; ++i) {
            for (int j = 0; j <= 10; ++j) {
                double x = g.width() * i / 10, y = g.height() * j / 10;
                double m0, m1, xt, yt;
                EXPECT_TRUE(f.inverse(x, y, m0, m1));
                t.forward(m0, m1, xt, yt);
                worst = std::max(worst, std::hypot(xt - x, yt - y));
            }
        }
        return worst;
    }

    SolveOptions options_for(const Grid& g, SolveMode mode) {
        SolveOptions o;
        o.mode    = mode;
        o.area_x1 = g.width();
        o.area_y1 = g.height();
        return o;
    }

}  // namespace

TEST(PolargraphModel, RoundTripDouble) {
    Params<double> p = truth_params();
    p.b[0]           = 35;
    p.b[1]           = -20;
    Model<double> m(p);
    for (double x = -50; x <= 700; x += 75) {
        for (double y = -50; y <= 600; y += 65) {
            double m0, m1, xr, yr;
            ASSERT_TRUE(m.inverse(x, y, m0, m1));
            EXPECT_TRUE(m.forward(m0, m1, xr, yr));
            EXPECT_NEAR(xr, x, 1e-8);
            EXPECT_NEAR(yr, y, 1e-8);
        }
    }
}

TEST(PolargraphModel, RoundTripFloat) {
    Params<double> pd = truth_params();
    pd.b[0]           = 12;
    Model<float> m(pd.as<float>());
    for (float x = 0; x <= 600; x += 50) {
        for (float y = 0; y <= 500; y += 50) {
            float m0, m1, xr, yr;
            ASSERT_TRUE(m.inverse(x, y, m0, m1));
            m.forward(m0, m1, xr, yr);
            EXPECT_NEAR(xr, x, 2e-3);
            EXPECT_NEAR(yr, y, 2e-3);
        }
    }
}

TEST(PolargraphModel, LinearInverseMatchesClosedForm) {
    Params<double> p = truth_params();
    Model<double>  m(p);
    double         mm;
    ASSERT_TRUE(m.length_to_motor(LEFT, 1500.0, mm));
    EXPECT_NEAR(mm, (1500.0 - p.c[0]) / p.a[0], 1e-9);
    EXPECT_NEAR(m.motor_to_length(LEFT, mm), 1500.0, 1e-9);
}

TEST(PolargraphModel, QuadraticInverse) {
    Params<double> p = truth_params();
    p.b[1]           = -60;
    Model<double> m(p);
    for (double L = 400; L < 2200; L += 100) {
        double mm;
        ASSERT_TRUE(m.length_to_motor(RIGHT, L, mm));
        EXPECT_NEAR(m.motor_to_length(RIGHT, mm), L, 1e-8);
        EXPECT_GT(m.slope(RIGHT, mm), 0);
    }
}

TEST(PolargraphModel, RejectsPointsAboveExitLine) {
    Model<double> m(truth_params());
    double        m0, m1;
    // Canvas origin is ~1012 mm below the exit line, so y = 1100 is above it.
    EXPECT_FALSE(m.inverse(300, 1100, m0, m1));
}

TEST(PolargraphModel, ForwardIsFiniteWhenCirclesMiss) {
    Model<double> m(truth_params());
    double        x, y;
    EXPECT_FALSE(m.forward(-5000, -5000, x, y));
    EXPECT_TRUE(std::isfinite(x));
    EXPECT_TRUE(std::isfinite(y));
}

TEST(PolargraphGrid, SerpentineFromTopLeft) {
    Grid g;
    g.cols = g.rows = 3;
    g.pitch_x = g.pitch_y = 10;
    double x, y;
    ASSERT_TRUE(g.point(0, x, y));
    EXPECT_EQ(x, 0);
    EXPECT_EQ(y, 20);
    g.point(2, x, y);
    EXPECT_EQ(x, 20);
    EXPECT_EQ(y, 20);
    g.point(3, x, y);
    EXPECT_EQ(x, 20);
    EXPECT_EQ(y, 10);
    g.point(5, x, y);
    EXPECT_EQ(x, 0);
    EXPECT_EQ(y, 10);
    g.point(6, x, y);
    EXPECT_EQ(x, 0);
    EXPECT_EQ(y, 0);
    g.point(8, x, y);
    EXPECT_EQ(x, 20);
    EXPECT_EQ(y, 0);
    EXPECT_FALSE(g.point(9, x, y));
    EXPECT_FALSE(g.point(-1, x, y));
}

TEST(PolargraphCalib, RecoversLinearModel3x3) {
    Grid g;
    g.pitch_x              = 300;
    g.pitch_y              = 250;
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.2, 1);
    SolveResult    r       = solve(samples, rough_params(truth), options_for(g, SolveMode::Auto));
    ASSERT_TRUE(r.solved) << r.message;
    EXPECT_TRUE(r.accepted) << r.message;
    EXPECT_FALSE(r.quadratic);
    EXPECT_EQ(r.n_params, 8);
    EXPECT_LT(r.rms, 0.4);
    EXPECT_EQ(r.errors.size(), 9u);
    EXPECT_LT(drawing_error(r.params, truth, g), 0.8);
}

TEST(PolargraphCalib, NoiseFreeFitIsExact) {
    Grid           g;
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.0, 1);
    SolveResult    r       = solve(samples, rough_params(truth), options_for(g, SolveMode::Linear));
    ASSERT_TRUE(r.accepted) << r.message;
    EXPECT_LT(r.rms, 1e-4);
    EXPECT_LT(drawing_error(r.params, truth, g), 1e-3);
}

TEST(PolargraphCalib, AutoEscalatesToQuadratic) {
    Grid g;
    g.pitch_x            = 350;
    g.pitch_y            = 300;
    Params<double> truth = truth_params();
    // Multi-layer winding: effective spool radius changes with cord taken up.
    truth.b[0]   = 60;
    truth.b[1]   = -50;
    auto samples = record(g, truth, 0.15, 2);

    SolveResult r = solve(samples, rough_params(truth), options_for(g, SolveMode::Auto));
    ASSERT_TRUE(r.solved) << r.message;
    EXPECT_TRUE(r.quadratic);
    EXPECT_EQ(r.n_params, 10);
    EXPECT_GT(r.rms_linear, 1.0);
    EXPECT_TRUE(r.accepted) << r.message;
    EXPECT_LT(r.rms, 0.4);
    EXPECT_LT(drawing_error(r.params, truth, g), 1.0);
}

TEST(PolargraphCalib, FlagsOutlierPoint) {
    Grid           g;
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.05, 3);
    // Point #5 (index 4, grid centre) was aligned 8 mm off.
    Model<double> m(truth);
    ASSERT_TRUE(m.inverse(samples[4].x + 6, samples[4].y - 5.3, samples[4].m[0], samples[4].m[1]));
    SolveResult r = solve(samples, rough_params(truth), options_for(g, SolveMode::Linear));
    ASSERT_TRUE(r.solved);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.worst_index, 4);
    EXPECT_NE(r.message.find("#5"), std::string::npos) << r.message;
}

TEST(PolargraphCalib, VariableGrid5x4) {
    Grid g;
    g.cols    = 5;
    g.rows    = 4;
    g.pitch_x = 150;
    g.pitch_y = 160;
    EXPECT_EQ(g.count(), 20);
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.25, 4);
    SolveResult    r       = solve(samples, rough_params(truth), options_for(g, SolveMode::Auto));
    ASSERT_TRUE(r.accepted) << r.message;
    EXPECT_EQ(r.errors.size(), 20u);
    EXPECT_LT(drawing_error(r.params, truth, g), 0.6);
}

TEST(PolargraphCalib, MotorZeroDoesNotMatter) {
    // Same machine, but the motors were powered up somewhere else: every motor
    // position is offset by a constant.  The fit only shifts c.
    Grid           g;
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.0, 5);
    for (auto& s : samples) {
        s.m[0] += 123.4;
        s.m[1] -= 77.7;
    }
    SolveResult r = solve(samples, rough_params(truth), options_for(g, SolveMode::Linear));
    ASSERT_TRUE(r.accepted) << r.message;
    EXPECT_LT(r.rms, 1e-4);
    EXPECT_NEAR(r.params.c[0], truth.c[0] - truth.a[0] * 123.4, 1e-2);
    EXPECT_NEAR(r.params.c[1], truth.c[1] + truth.a[1] * 77.7, 1e-2);
}

TEST(PolargraphCalib, TooFewPoints) {
    Grid           g;
    Params<double> truth   = truth_params();
    auto           samples = record(g, truth, 0.0, 6);
    samples.resize(4);
    SolveResult r = solve(samples, rough_params(truth), options_for(g, SolveMode::Auto));
    EXPECT_FALSE(r.solved);
    EXPECT_FALSE(r.message.empty());

    samples = record(g, truth, 0.0, 6);
    samples.resize(5);
    r = solve(samples, rough_params(truth), options_for(g, SolveMode::Quadratic));
    EXPECT_FALSE(r.solved);
}

TEST(PolargraphCalib, CheckArea) {
    Params<double> truth = truth_params();
    std::string    why;
    EXPECT_TRUE(check_area(truth, 0, 0, 600, 500, why));
    EXPECT_FALSE(check_area(truth, 0, 0, 600, 1200, why));
    EXPECT_FALSE(why.empty());
    // The exit points are about 148 mm left of X0 and 1055 mm right of it:
    // reaching past either one is refused, although the cords could reach.
    why.clear();
    EXPECT_FALSE(check_area(truth, 0, 0, 1100, 500, why));
    EXPECT_NE(why.find("between"), std::string::npos);
    why.clear();
    EXPECT_FALSE(check_area(truth, -200, 0, 600, 500, why));
    EXPECT_NE(why.find("between"), std::string::npos);
    EXPECT_TRUE(check_area(truth, -140, 0, 1040, 500, why));
}
