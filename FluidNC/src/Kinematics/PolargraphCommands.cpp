// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

/*
    $Cal/... commands for the Polargraph kinematics: grid calibration and the
    power-up reference.  Registered by Polargraph::init(), so they exist only
    when the Polargraph kinematics is configured.

      $Cal/Start            begin a calibration, clear recorded points
      $Cal/Goto[=n]         jog to grid point n (default: next unrecorded) using the current model
      $Cal/Record[=n[,l,r]] record the current motor positions for point n (default: next
                            unrecorded); with l,r record those motor positions instead
      $Cal/Delete=n         forget point n
      $Cal/Points           list grid points and recorded data
      $Cal/Solve[=auto|8|10]  fit the model (auto: 8 parameters, 10 if the RMS is too large)
      $Cal/Apply[=force]    use the solved parameters (force: even if not accepted)
      $Cal/Abort            leave calibration mode without applying
      $Cal/Save             write the configuration file (previous one kept as .bak)
      $Cal/Export[=file]    print the recorded points and write them as CSV (default polargraph_cal.csv)
      $Cal/Import[=file]    load recorded points from a CSV file
      $Cal/Ref[=x,y]        the pen is at the reference point (or x,y): set the position
      $Cal/Show             show the state and the model parameters
      $Cal/Setup=k=v[,k=v...]  change the grid, the rough geometry, the reference point,
                            the work margin or the calibration feed at runtime
                            (keys: cols rows pitch_x pitch_y margin D ox oy rotation
                            ref_x ref_y feed reset); $Cal/Save keeps them
      $Cal/Json             the whole state as one line of JSON (for the web page)

    Points are numbered from 1 in serpentine order starting at the top-left
    grid point.
*/

#include "Polargraph.h"

#include "Machine/MachineConfig.h"
#include "Configuration/Generator.h"
#include "Settings.h"
#include "SettingsDefinitions.h"  // config_filename
#include "GCode.h"                // gc_execute_line()
#include "FileStream.h"
#include "FluidPath.h"
#include "HashFS.h"
#include "NutsBolts.h"  // formatFloat()
#include "string_util.h"
#include "Driver/watchdog.h"
#include "Protocol.h"  // drain_messages()

#include <algorithm>
#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

using Kinematics::Polargraph;

namespace {
    const char* DEFAULT_CSV = "polargraph_cal.csv";

    struct Session {
        std::vector<Polar::Sample> samples;  // at most one per grid index, sorted by index
        bool                       imported   = false;
        bool                       has_result = false;
        Polar::SolveResult         result;
    } session;

    std::string f(double v, int decimals = 3) {
        return formatFloat(v, decimals);
    }

    Polargraph* pg(Channel& out) {
        Polargraph* p = Polargraph::instance();
        if (!p) {
            log_error_to(out, "Polargraph kinematics is not configured");
        }
        return p;
    }

    Polar::Sample* find_sample(int index) {
        for (auto& s : session.samples) {
            if (s.index == index) {
                return &s;
            }
        }
        return nullptr;
    }

    void put_sample(const Polar::Sample& smp) {
        Polar::Sample* s = find_sample(smp.index);
        if (s) {
            *s = smp;
        } else {
            session.samples.push_back(smp);
            std::sort(session.samples.begin(), session.samples.end(), [](const Polar::Sample& a, const Polar::Sample& b) {
                return a.index < b.index;
            });
        }
        session.has_result = false;
    }

    int next_unrecorded(const Polar::Grid& g) {
        for (int n = 0; n < g.count(); ++n) {
            if (!find_sample(n)) {
                return n;
            }
        }
        return -1;
    }

    // Splits "a,b,c" into floats.  Returns false on a malformed number.
    bool parse_floats(const char* value, std::vector<float>& out) {
        out.clear();
        std::string_view rest(value ? value : "");
        std::string_view item;
        while (string_util::split_prefix(rest, item, ',')) {
            float v;
            if (!string_util::from_float(string_util::trim(item), v)) {
                return false;
            }
            out.push_back(v);
        }
        return true;
    }

    // Parses a 1-based point number into a 0-based grid index.
    bool parse_point(float v, const Polar::Grid& g, int& index, Channel& out) {
        int n = int(v);
        if (float(n) != v || n < 1 || n > g.count()) {
            log_error_to(out, "Point number must be 1.." << g.count());
            return false;
        }
        index = n - 1;
        return true;
    }

    bool require_idle(Channel& out) {
        if (!state_is(State::Idle)) {
            log_error_to(out, "Machine must be idle");
            return false;
        }
        return true;
    }

    void show_params(const Polar::Params<double>& p, Channel& out) {
        log_stream(out,
                   "  anchor_distance_mm: " << f(p.D, 4) << "  origin_x_mm: " << f(p.ox, 4) << "  origin_y_mm: " << f(p.oy, 4)
                                            << "  rotation_deg: " << f(p.theta * 180.0 / M_PI, 5));
        log_stream(out, "  left_c_mm: " << f(p.c[0], 4) << "  left_a: " << f(p.a[0], 6) << "  left_b: " << f(p.b[0], 4));
        log_stream(out, "  right_c_mm: " << f(p.c[1], 4) << "  right_a: " << f(p.a[1], 6) << "  right_b: " << f(p.b[1], 4));
    }

    // Matches the gc_state units: the jog is written in G21 machine coordinates.
    Error jog_to(float x, float y, float feed, Channel& out) {
        std::string line = "$J=G53G90G21X" + f(x, 3) + "Y" + f(y, 3) + "F" + f(feed, 1);
        return gc_execute_line(line.c_str(), out);
    }

    // ------------------------------------------------------------------
    Error cal_start(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!require_idle(out)) {
            return Error::IdleError;
        }
        session = Session();
        p->set_calibrating(true);
        Polar::Grid g = p->grid();
        log_info_to(out,
                    "Calibration started: " << g.count() << " points (" << g.cols << "x" << g.rows << ", pitch " << f(g.pitch_x, 1) << " x "
                                            << f(g.pitch_y, 1) << " mm)");
        log_info_to(out, "For each point: $Cal/Goto, jog the pen exactly onto the grid point, then $Cal/Record");
        log_info_to(out, "When done: $Cal/Solve, then $Cal/Apply and $Cal/Save");
        return Error::Ok;
    }

    Error cal_goto(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!require_idle(out)) {
            return Error::IdleError;
        }
        Polar::Grid        g = p->grid();
        int                index;
        std::vector<float> args;
        if (!parse_floats(value, args) || args.size() > 1) {
            return Error::InvalidValue;
        }
        if (args.empty()) {
            index = next_unrecorded(g);
            if (index < 0) {
                log_info_to(out, "All points are recorded; give a point number");
                return Error::InvalidValue;
            }
        } else if (!parse_point(args[0], g, index, out)) {
            return Error::InvalidValue;
        }
        double x, y;
        g.point(index, x, y);
        log_info_to(out, "Going to point #" << (index + 1) << " X" << f(x, 1) << " Y" << f(y, 1));
        return jog_to(float(x), float(y), p->cal_feed(), out);
    }

    Error cal_record(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!p->calibrating()) {
            log_error_to(out, "Send $Cal/Start first");
            return Error::InvalidStatement;
        }
        Polar::Grid        g = p->grid();
        std::vector<float> args;
        if (!parse_floats(value, args) || (args.size() != 0 && args.size() != 1 && args.size() != 3)) {
            return Error::InvalidValue;
        }
        Polar::Sample smp;
        if (args.empty()) {
            smp.index = next_unrecorded(g);
            if (smp.index < 0) {
                log_info_to(out, "All points are recorded; give a point number to re-record one");
                return Error::InvalidValue;
            }
        } else if (!parse_point(args[0], g, smp.index, out)) {
            return Error::InvalidValue;
        }
        g.point(smp.index, smp.x, smp.y);
        if (args.size() == 3) {
            smp.m[Polar::LEFT]  = args[1];
            smp.m[Polar::RIGHT] = args[2];
        } else {
            if (!require_idle(out)) {
                return Error::IdleError;
            }
            p->motor_positions(smp.m);
            session.imported = false;
        }
        put_sample(smp);
        int next = next_unrecorded(g);
        log_info_to(out,
                    "Recorded point #" << (smp.index + 1) << " X" << f(smp.x, 1) << " Y" << f(smp.y, 1) << ": left " << f(smp.m[0], 4)
                                       << " right " << f(smp.m[1], 4) << " (" << session.samples.size() << "/" << g.count() << ")");
        if (next >= 0) {
            log_info_to(out, "Next: point #" << (next + 1) << " ($Cal/Goto)");
        } else {
            log_info_to(out, "All points recorded: $Cal/Solve");
        }
        return Error::Ok;
    }

    Error cal_delete(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        std::vector<float> args;
        int                index;
        if (!parse_floats(value, args) || args.size() != 1 || !parse_point(args[0], p->grid(), index, out)) {
            return Error::InvalidValue;
        }
        auto& v = session.samples;
        v.erase(std::remove_if(v.begin(), v.end(), [index](const Polar::Sample& s) { return s.index == index; }), v.end());
        session.has_result = false;
        log_info_to(out, "Point #" << (index + 1) << " deleted");
        return Error::Ok;
    }

    Error cal_points(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        Polar::Grid g = p->grid();
        log_stream(out, "Point      X        Y     left motor  right motor   error");
        for (int n = 0; n < g.count(); ++n) {
            double x, y;
            g.point(n, x, y);
            std::string    line = "#" + std::to_string(n + 1) + "  " + f(x, 1) + "  " + f(y, 1);
            Polar::Sample* s    = find_sample(n);
            if (s) {
                line += "  " + f(s->m[0], 4) + "  " + f(s->m[1], 4);
                if (session.has_result) {
                    for (const auto& e : session.result.errors) {
                        if (e.index == n) {
                            line += "  " + f(e.err, 3) + " mm";
                        }
                    }
                }
            } else {
                line += "  (not recorded)";
            }
            log_stream(out, line);
        }
        return Error::Ok;
    }

    void solve_progress() {
        feed_watchdog();
    }

    Error cal_solve(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        Polar::SolveOptions opt;
        std::string_view    mode(value ? value : "");
        mode = string_util::trim(mode);
        if (mode.empty() || string_util::equal_ignore_case(mode, "auto")) {
            opt.mode = Polar::SolveMode::Auto;
        } else if (mode == "8") {
            opt.mode = Polar::SolveMode::Linear;
        } else if (mode == "10") {
            opt.mode = Polar::SolveMode::Quadratic;
        } else {
            log_error_to(out, "Mode must be auto, 8 or 10");
            return Error::InvalidValue;
        }
        opt.rms_limit = p->cal_rms_limit();
        opt.progress  = solve_progress;
        float x0, y0, x1, y1;
        p->work_area(x0, y0, x1, y1);
        opt.area_x0 = x0;
        opt.area_y0 = y0;
        opt.area_x1 = x1;
        opt.area_y1 = y1;

        session.result     = Polar::solve(session.samples, p->params(), opt);
        session.has_result = session.result.solved;
        const auto& r      = session.result;
        if (!r.solved) {
            log_error_to(out, "Solve failed: " << r.message);
            return Error::Ok;
        }
        if (r.rms_linear >= 0) {
            log_info_to(out,
                        "8-parameter RMS " << f(r.rms_linear) << " mm exceeds " << f(opt.rms_limit, 2)
                                           << " mm; enabled the quadratic term (10 parameters)");
        }
        log_stream(out, "Point     dx       dy      error (mm)");
        for (const auto& e : r.errors) {
            log_stream(out, "#" << (e.index + 1) << "  " << f(e.dx) << "  " << f(e.dy) << "  " << f(e.err));
        }
        log_stream(out, "Fitted parameters:");
        show_params(r.params, out);
        log_info_to(out,
                    r.n_params << "-parameter fit, " << r.iterations << " iterations: RMS " << f(r.rms) << " mm, max " << f(r.max_err)
                               << " mm at point #" << (r.worst_index + 1));
        for (const auto& w : r.warnings) {
            log_warn_to(out, w);
        }
        if (r.accepted) {
            log_info_to(out, "ACCEPTED. Send $Cal/Apply to use it, then $Cal/Save to store it");
        } else {
            log_warn_to(out, "NOT ACCEPTED: " << r.message);
            log_info_to(out, "Fix the data and $Cal/Solve again, or $Cal/Apply=force to use it anyway");
        }
        return Error::Ok;
    }

    Error cal_apply(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!require_idle(out)) {
            return Error::IdleError;
        }
        if (!session.has_result) {
            log_error_to(out, "Nothing to apply; send $Cal/Solve first");
            return Error::InvalidStatement;
        }
        bool force = value && string_util::equal_ignore_case(string_util::trim(value), "force");
        if (!session.result.accepted && !force) {
            log_error_to(out, "The solution was not accepted; use $Cal/Apply=force to apply it anyway");
            return Error::InvalidStatement;
        }
        p->set_params(session.result.params);
        p->set_calibrating(false);
        session.has_result = false;
        if (session.imported) {
            // The motor positions came from another session; the current motor
            // zero does not match them.
            p->set_referenced(false);
            log_info_to(out, "Parameters applied. The data was imported: jog to the reference point and send $Cal/Ref");
        } else {
            p->set_referenced(true);
            log_info_to(out, "Parameters applied; position is referenced. Send $Cal/Save to store them");
        }
        return Error::Ok;
    }

    Error cal_abort(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        p->set_calibrating(false);
        session.has_result = false;
        log_info_to(out, "Calibration mode ended; the model is unchanged (recorded points are kept for $Cal/Export)");
        return Error::Ok;
    }

    Error cal_save(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (!pg(out)) {
            return Error::SettingDisabled;
        }
        std::string name = config_filename->get();
        std::string bak  = name + ".bak";
        try {
            std::error_code ec;
            FluidPath       path { name, LocalFS };
            FluidPath       bpath { bak, LocalFS };
            if (stdfs::exists(path, ec)) {
                stdfs::remove(bpath, ec);
                stdfs::rename(path, bpath, ec);
                if (ec) {
                    log_error_to(out, "Cannot back up " << name << ": " << ec.message());
                    return Error::FsFailedRenameFile;
                }
                HashFS::rename_file(path, bpath, false);
            }
            FileStream* fs = new FileStream(name, "w", LocalFS);
            {
                Configuration::Generator generator(*fs);
                config->group(generator);
            }
            // The generator's lines go through the message queue; let them
            // reach the file before the stream is destroyed.
            drain_messages();
            delete fs;
        } catch (const ErrorException& e) {
            log_error_to(out, "Cannot write " << name);
            return e.error();
        } catch (std::exception& ex) {
            log_error_to(out, "Cannot write " << name << ": " << ex.what());
            return Error::FsFailedCreateFile;
        }
        log_info_to(out, "Configuration written to " << name << " (previous version in " << bak << ")");
        return Error::Ok;
    }

    Error cal_export(const char* value, AuthenticationLevel auth_level, Channel& out) {
        if (!pg(out)) {
            return Error::SettingDisabled;
        }
        std::string              name = (value && *value) ? std::string(string_util::trim(value)) : DEFAULT_CSV;
        std::vector<std::string> lines;
        lines.push_back("point,x_mm,y_mm,left_motor,right_motor");
        for (const auto& s : session.samples) {
            lines.push_back(std::to_string(s.index + 1) + "," + f(s.x, 4) + "," + f(s.y, 4) + "," + f(s.m[0], 5) + "," + f(s.m[1], 5));
        }
        for (const auto& l : lines) {
            log_stream(out, l);
        }
        try {
            FileStream fs(name, "w", LocalFS);
            for (const auto& l : lines) {
                fs.write((const uint8_t*)l.c_str(), l.length());
                fs.write((const uint8_t*)"\n", 1);
            }
        } catch (const ErrorException& e) {
            log_error_to(out, "Cannot write " << name);
            return e.error();
        }
        log_info_to(out, session.samples.size() << " points written to " << name);
        return Error::Ok;
    }

    Error cal_import(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        std::string name = (value && *value) ? std::string(string_util::trim(value)) : DEFAULT_CSV;
        std::string text;
        try {
            FileStream fs(name, "r", LocalFS);
            int        c;
            while ((c = fs.read()) >= 0) {
                text += char(c);
            }
        } catch (const ErrorException& e) {
            log_error_to(out, "Cannot read " << name);
            return e.error();
        }
        Polar::Grid                g = p->grid();
        std::vector<Polar::Sample> samples;
        std::string_view           rest(text);
        std::string_view           line;
        int                        lineno = 0;
        while (string_util::split_prefix(rest, line, '\n')) {
            ++lineno;
            line = string_util::trim(line);
            if (line.empty() || !(line[0] >= '0' && line[0] <= '9')) {
                continue;  // header or blank
            }
            std::vector<float> v;
            std::string        l(line);
            int                index;
            if (!parse_floats(l.c_str(), v) || v.size() != 5 || !parse_point(v[0], g, index, out)) {
                log_error_to(out, name << " line " << lineno << " is malformed");
                return Error::InvalidValue;
            }
            Polar::Sample s;
            s.index = index;
            g.point(index, s.x, s.y);
            if (std::fabs(s.x - v[1]) > 0.01 || std::fabs(s.y - v[2]) > 0.01) {
                log_error_to(out, name << " line " << lineno << ": point #" << (index + 1) << " does not match the configured grid");
                return Error::InvalidValue;
            }
            s.m[0] = v[3];
            s.m[1] = v[4];
            samples.push_back(s);
        }
        session = Session();
        for (const auto& s : samples) {
            put_sample(s);
        }
        session.imported = true;
        p->set_calibrating(true);
        log_info_to(out, session.samples.size() << " points loaded from " << name << "; $Cal/Solve to fit them");
        return Error::Ok;
    }

    Error cal_ref(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!require_idle(out)) {
            return Error::IdleError;
        }
        float              x, y;
        std::vector<float> args;
        if (!parse_floats(value, args) || (args.size() != 0 && args.size() != 2)) {
            return Error::InvalidValue;
        }
        if (args.empty()) {
            p->ref_point(x, y);
        } else {
            x = args[0];
            y = args[1];
        }
        if (!p->reference_at(x, y)) {
            log_error_to(out, "X" << f(x, 2) << " Y" << f(y, 2) << " is not reachable with the current model");
            return Error::InvalidValue;
        }
        log_info_to(out, "Position set to X" << f(x, 2) << " Y" << f(y, 2) << "; drawing enabled");
        return Error::Ok;
    }

    Error cal_show(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        float rx, ry, x0, y0, x1, y1;
        p->ref_point(rx, ry);
        p->work_area(x0, y0, x1, y1);
        Polar::Grid g = p->grid();
        double      m[2];
        p->motor_positions(m);
        log_stream(out,
                   "Polargraph: " << (p->referenced() ? "referenced" : "NOT referenced") << (p->calibrating() ? ", calibrating" : "")
                                  << "; reference point X" << f(rx, 2) << " Y" << f(ry, 2));
        log_stream(out,
                   "  grid " << g.cols << "x" << g.rows << " pitch " << f(g.pitch_x, 2) << " x " << f(g.pitch_y, 2) << " mm; work area X"
                             << f(x0, 1) << ".." << f(x1, 1) << " Y" << f(y0, 1) << ".." << f(y1, 1));
        log_stream(out,
                   "  motors: left " << f(m[0], 4) << " right " << f(m[1], 4) << "; recorded points " << session.samples.size() << "/"
                                     << g.count());
        show_params(p->params(), out);
        return Error::Ok;
    }

    // ------------------------------------------------------------------
    // $Cal/Setup: the settings a first-time setup needs, without editing the
    // config file.  All keys are optional; the change is all or nothing.
    struct SetupKey {
        const char* name;
        float       lo, hi;
    };
    const SetupKey setup_keys[] = {
        { "cols", 2, 20 },
        { "rows", 2, 20 },
        { "pitch_x", 1, 10000 },
        { "pitch_y", 1, 10000 },
        { "margin", 0, 1000 },
        { "D", 1, 100000 },
        { "ox", -100000, 100000 },
        { "oy", -100000, 100000 },
        { "rotation", -45, 45 },
        { "ref_x", -100000, 100000 },
        { "ref_y", -100000, 100000 },
        { "feed", 1, 100000 },
        { "reset", 0, 1 },
    };
    constexpr int N_SETUP_KEYS = sizeof(setup_keys) / sizeof(setup_keys[0]);

    Error cal_setup(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = pg(out);
        if (!p) {
            return Error::SettingDisabled;
        }
        if (!state_is(State::Idle) && !state_is(State::Alarm)) {
            log_error_to(out, "Machine must be idle");
            return Error::IdleError;
        }
        float v[N_SETUP_KEYS];
        bool  given[N_SETUP_KEYS] = {};
        bool  any                 = false;

        std::string_view rest(value ? value : "");
        std::string_view item;
        while (string_util::split_prefix(rest, item, ',')) {
            item = string_util::trim(item);
            if (item.empty()) {
                continue;
            }
            std::string_view key;
            if (!string_util::split_prefix(item, key, '=') || item.empty()) {
                log_error_to(out, "Expected key=value, got " << key);
                return Error::InvalidValue;
            }
            key   = string_util::trim(key);
            int k = 0;
            while (k < N_SETUP_KEYS && !string_util::equal_ignore_case(key, setup_keys[k].name)) {
                ++k;
            }
            if (k == N_SETUP_KEYS) {
                log_error_to(out,
                             "Unknown key " << key << "; keys: cols rows pitch_x pitch_y margin D ox oy rotation ref_x ref_y feed reset");
                return Error::InvalidValue;
            }
            float x;
            if (!string_util::from_float(string_util::trim(item), x) || !(x >= setup_keys[k].lo && x <= setup_keys[k].hi)) {
                log_error_to(out, setup_keys[k].name << " must be a number in " << setup_keys[k].lo << ".." << setup_keys[k].hi);
                return Error::InvalidValue;
            }
            if ((k <= 1 || k == 12) && x != float(int(x))) {
                log_error_to(out, setup_keys[k].name << " must be a whole number");
                return Error::InvalidValue;
            }
            v[k]     = x;
            given[k] = true;
            any      = true;
        }
        if (!any) {
            log_error_to(out, "Nothing to change; give key=value pairs");
            return Error::InvalidValue;
        }

        // Start from the current settings.
        Polar::Grid           g      = p->grid();
        Polar::Params<double> prm    = p->params();
        float                 margin = p->work_margin();
        float                 rx, ry;
        p->ref_point(rx, ry);
        const bool ref_at_top_left = rx == 0.0f && ry == float(g.height());

        Polar::Grid old_grid = g;
        // Overwrites dst with the value of key k when the command gave one.
        auto take = [&](int k, auto& dst, double scale = 1.0) {
            if (given[k]) {
                dst = std::remove_reference_t<decltype(dst)>(v[k] * scale);
            }
        };
        take(0, g.cols);
        take(1, g.rows);
        take(2, g.pitch_x);
        take(3, g.pitch_y);
        take(4, margin);
        take(5, prm.D);
        take(6, prm.ox);
        take(7, prm.oy);
        take(8, prm.theta, M_PI / 180.0);
        if (given[12] && v[12] != 0) {
            // Forget a previous calibration: nominal cord model.
            for (int i = 0; i < 2; ++i) {
                prm.c[i] = 0;
                prm.a[i] = 1;
                prm.b[i] = 0;
            }
        }
        const bool grid_changed = g.cols != old_grid.cols || g.rows != old_grid.rows || g.pitch_x != old_grid.pitch_x ||
                                  g.pitch_y != old_grid.pitch_y;
        const Polar::Params<double> cur           = p->params();
        bool                        model_changed = prm.D != cur.D || prm.ox != cur.ox || prm.oy != cur.oy || prm.theta != cur.theta;
        for (int i = 0; i < 2; ++i) {
            model_changed = model_changed || prm.c[i] != cur.c[i] || prm.a[i] != cur.a[i] || prm.b[i] != cur.b[i];
        }
        if (given[9] || given[10]) {
            take(9, rx);
            take(10, ry);
        } else if (ref_at_top_left) {
            rx = 0.0f;
            ry = float(g.height());  // keep following the top-left grid point
        }

        // The model has to be usable over the whole new work area.
        std::string why;
        if (!Polar::check_area(prm, -margin, -margin, g.width() + margin, g.height() + margin, why)) {
            log_error_to(out, "Rejected: the model is not valid over the work area (" << why << ")");
            return Error::InvalidValue;
        }
        Polar::Model<double> model(prm);
        double               m0, m1;
        if (!model.inverse(rx, ry, m0, m1)) {
            log_error_to(out, "Rejected: the reference point X" << f(rx, 2) << " Y" << f(ry, 2) << " is not reachable");
            return Error::InvalidValue;
        }

        if (grid_changed && !session.samples.empty()) {
            session = Session();
            log_info_to(out, "Grid changed: recorded calibration points cleared");
        }
        p->set_grid(g, margin);
        p->set_ref_point(rx, ry);
        if (given[11]) {
            p->set_cal_feed(v[11]);
        }
        if (model_changed) {
            p->set_params(prm);
            p->set_referenced(false);
            session.has_result = false;
        }
        float x0, y0, x1, y1;
        p->work_area(x0, y0, x1, y1);
        log_info_to(out,
                    "Setup: grid " << g.cols << "x" << g.rows << " pitch " << f(g.pitch_x, 1) << " x " << f(g.pitch_y, 1)
                                   << " mm, work area X" << f(x0, 1) << ".." << f(x1, 1) << " Y" << f(y0, 1) << ".." << f(y1, 1)
                                   << ", reference point X" << f(rx, 2) << " Y" << f(ry, 2));
        if (model_changed) {
            log_info_to(out, "Geometry changed: position NOT referenced. Put the pen on the reference point and send $Cal/Ref");
        }
        log_info_to(out, "Send $Cal/Save to keep these settings");
        return Error::Ok;
    }

    // ------------------------------------------------------------------
    // $Cal/Json: everything the web page shows, as one line.
    std::string jnum(double v, int decimals) {
        return std::isfinite(v) ? formatFloat(v, decimals) : std::string("null");
    }

    std::string jstr(const std::string& s) {
        std::string o = "\"";
        for (char c : s) {
            if (c == '"' || c == '\\') {
                o += '\\';
                o += c;
            } else if ((unsigned char)c < 0x20) {
                o += ' ';
            } else {
                o += c;
            }
        }
        return o + "\"";
    }

    std::string jparams(const Polar::Params<double>& p) {
        return "{\"D\":" + jnum(p.D, 4) + ",\"ox\":" + jnum(p.ox, 4) + ",\"oy\":" + jnum(p.oy, 4) +
               ",\"rot\":" + jnum(p.theta * 180.0 / M_PI, 5) + ",\"c\":[" + jnum(p.c[0], 4) + "," + jnum(p.c[1], 4) + "],\"a\":[" +
               jnum(p.a[0], 6) + "," + jnum(p.a[1], 6) + "],\"b\":[" + jnum(p.b[0], 4) + "," + jnum(p.b[1], 4) + "]}";
    }

    Error cal_json(const char* value, AuthenticationLevel auth_level, Channel& out) {
        Polargraph* p = Polargraph::instance();
        if (!p) {
            log_stream(out, "{\"v\":1,\"polargraph\":false}");
            return Error::Ok;
        }
        Polar::Grid g = p->grid();
        float       rx, ry, x0, y0, x1, y1;
        p->ref_point(rx, ry);
        p->work_area(x0, y0, x1, y1);
        double m[2];
        p->motor_positions(m);

        std::string j = "{\"v\":1,\"polargraph\":true";
        j += ",\"referenced\":" + std::string(p->referenced() ? "true" : "false");
        j += ",\"calibrating\":" + std::string(p->calibrating() ? "true" : "false");
        j += ",\"imported\":" + std::string(session.imported ? "true" : "false");
        j += ",\"grid\":{\"cols\":" + std::to_string(g.cols) + ",\"rows\":" + std::to_string(g.rows) + ",\"px\":" + jnum(g.pitch_x, 3) +
             ",\"py\":" + jnum(g.pitch_y, 3) + "}";
        j += ",\"margin\":" + jnum(p->work_margin(), 3);
        j += ",\"area\":[" + jnum(x0, 3) + "," + jnum(y0, 3) + "," + jnum(x1, 3) + "," + jnum(y1, 3) + "]";
        j += ",\"ref\":[" + jnum(rx, 3) + "," + jnum(ry, 3) + "]";
        j += ",\"feed\":" + jnum(p->cal_feed(), 1) + ",\"rms_limit\":" + jnum(p->cal_rms_limit(), 3);
        j += ",\"params\":" + jparams(p->params());
        j += ",\"motors\":[" + jnum(m[0], 4) + "," + jnum(m[1], 4) + "]";
        j += ",\"points\":[";
        for (size_t i = 0; i < session.samples.size(); ++i) {
            const auto& s = session.samples[i];
            j += std::string(i ? "," : "") + "[" + std::to_string(s.index + 1) + "," + jnum(s.m[0], 4) + "," + jnum(s.m[1], 4) + "]";
        }
        j += "]";
        if (session.has_result) {
            const auto& r = session.result;
            j += ",\"result\":{\"accepted\":" + std::string(r.accepted ? "true" : "false");
            j += ",\"quadratic\":" + std::string(r.quadratic ? "true" : "false");
            j += ",\"n_params\":" + std::to_string(r.n_params) + ",\"iterations\":" + std::to_string(r.iterations);
            j += ",\"rms\":" + jnum(r.rms, 4) + ",\"max\":" + jnum(r.max_err, 4) + ",\"worst\":" + std::to_string(r.worst_index + 1);
            j += ",\"rms_linear\":" + (r.rms_linear >= 0 ? jnum(r.rms_linear, 4) : std::string("null"));
            j += ",\"condition\":" + jnum(r.condition, 1);
            j += ",\"params\":" + jparams(r.params);
            j += ",\"errors\":[";
            for (size_t i = 0; i < r.errors.size(); ++i) {
                const auto& e = r.errors[i];
                j += std::string(i ? "," : "") + "[" + std::to_string(e.index + 1) + "," + jnum(e.dx, 4) + "," + jnum(e.dy, 4) + "]";
            }
            j += "],\"warnings\":[";
            for (size_t i = 0; i < r.warnings.size(); ++i) {
                j += std::string(i ? "," : "") + jstr(r.warnings[i]);
            }
            j += "],\"message\":" + jstr(r.message) + "}";
        } else {
            j += ",\"result\":null";
        }
        j += "}";
        log_stream(out, j);
        return Error::Ok;
    }

    bool notIdleOrJogging() {
        return !state_is(State::Idle) && !state_is(State::Jog);
    }
    bool notIdleAlarmOrJogging() {
        return notIdleOrJogging() && !state_is(State::Alarm);
    }
}

void polargraph_register_commands() {
    // Commands that need the machine at rest drain the planner first; their
    // checkers also allow Jog so that a command sent right after a jog waits
    // for it to finish instead of failing.
    new UserCommand(nullptr, "Cal/Start", cal_start, notIdleOrJogging);
    new UserCommand(nullptr, "Cal/Goto", cal_goto, notIdleOrJogging);
    new UserCommand(nullptr, "Cal/Record", cal_record, notIdleOrJogging);
    new UserCommand(nullptr, "Cal/Delete", cal_delete, notIdleAlarmOrJogging);
    new ReportCommand(nullptr, "Cal/Points", cal_points, anyState);
    new UserCommand(nullptr, "Cal/Solve", cal_solve, notIdleAlarmOrJogging);
    new UserCommand(nullptr, "Cal/Apply", cal_apply, notIdleOrJogging);
    new UserCommand(nullptr, "Cal/Abort", cal_abort, notIdleAlarmOrJogging);
    new UserCommand(nullptr, "Cal/Save", cal_save, notIdleAlarmOrJogging);
    new UserCommand(nullptr, "Cal/Export", cal_export, notIdleAlarmOrJogging);
    new UserCommand(nullptr, "Cal/Import", cal_import, notIdleAlarmOrJogging);
    new UserCommand(nullptr, "Cal/Ref", cal_ref, notIdleOrJogging);
    new ReportCommand(nullptr, "Cal/Show", cal_show, anyState);
    new UserCommand(nullptr, "Cal/Setup", cal_setup, notIdleAlarmOrJogging);
    new ReportCommand(nullptr, "Cal/Json", cal_json, anyState);
}
