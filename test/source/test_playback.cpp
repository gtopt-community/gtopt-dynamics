// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Playback ("play-in") boundary source (playback.hpp): the waveform
 * (interpolation, the frequency integral, holds, offsets), the series
 * files (CSV, and Parquet with Arrow), the validation rules, the
 * equivalence with the fixed infinite bus, and the self-consistency
 * tier: a recording of the point of interconnection taken from a full
 * simulation (plant + grid + fault) played back into the plant alone
 * reproduces the plant's P and Q.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <filesystem>
#include <format>
#include <memory>
#include <numbers>
#include <print>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/file_io.hpp>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/playback.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <gtopt_stability/validate_case.hpp>
#include <unistd.h>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;

namespace
{

std::filesystem::path pb_test_dir(std::string_view tag)
{
  static int counter = 0;
  const auto d = std::filesystem::temp_directory_path()
      / std::format("stab-playback-{}-{}-{}", tag, ::getpid(), ++counter);
  std::filesystem::remove_all(d);
  std::filesystem::create_directories(d);
  return d;
}

/// The plant behind the point of interconnection B2: a GENROU with SEXS
/// and TGOV1 at B3 through a step-up L23.
const char* const k_plant_dyn = R"(
  "genrou_array": [
    {"uid": 3, "name": "r3", "generator": 3, "mbase": 200, "td0p": 8.0,
     "td0pp": 0.03, "tq0p": 0.4, "tq0pp": 0.05, "h": 4.0, "d": 0.0,
     "xd": 1.8, "xq": 1.7, "xdp": 0.3, "xqp": 0.55, "xdpp": 0.25,
     "xl": 0.2, "ra": 0.003, "s10": 0.05, "s12": 0.3}],
  "sexs_array": [
    {"uid": 3, "name": "x3", "generator": 3, "ta_tb": 0.1, "tb": 10.0,
     "k": 100.0, "te": 0.1, "emin": 0.0, "emax": 4.0}],
  "tgov1_array": [
    {"uid": 3, "name": "t3", "generator": 3, "r": 0.05, "t1": 0.5,
     "vmax": 1.2, "vmin": 0.0, "t2": 1.0, "t3": 3.0}])";

/// The full system: infinite bus B0 -- B1 (fault) -- B2 (POI) -- B3.
const char* const k_full_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 10, "name": "B0", "type": "slack"},
    {"uid": 11, "name": "B1", "type": "pq"},
    {"uid": 12, "name": "B2", "type": "pq"},
    {"uid": 13, "name": "B3", "type": "pv"}],
  "line_array": [
    {"uid": 1, "name": "L01", "bus_a": 10, "bus_b": 11, "r": 0.005, "x": 0.05},
    {"uid": 2, "name": "L12", "bus_a": 11, "bus_b": 12, "r": 0.01, "x": 0.1},
    {"uid": 3, "name": "L23", "bus_a": 12, "bus_b": 13, "r": 0.0, "x": 0.08}],
  "generator_array": [
    {"uid": 1, "name": "G0", "bus": 10, "pgen": 0, "v_set": 1.0},
    {"uid": 3, "name": "G3", "bus": 13, "pgen": 120, "v_set": 1.03}],
  "demand_array": [
    {"uid": 1, "name": "D1", "bus": 11, "p": 40, "q": 10}]
})";

std::string full_dyn()
{
  return std::string {R"({"gencls_array": [{"uid": 1, "name": "inf",
      "generator": 1, "h": 0.0, "xdp": 0.0001}],)"}
  + k_plant_dyn + R"(,
  "event_array": [
    {"uid": 1, "name": "f1", "time": 1.0, "type": "bus_fault", "bus": 11,
     "g": 0.0, "b": -8.0},
    {"uid": 2, "name": "c1", "time": 1.12, "type": "clear_fault",
     "bus": 11}]})";
}

/// The plant alone: B2 is a playback source held at @p v2 by the load
/// flow (slack), the plant at B3.
std::string plant_net(double v2)
{
  return std::format(R"({{
  "options": {{"s_base": 100, "f_base": 50}},
  "bus_array": [
    {{"uid": 12, "name": "B2", "type": "slack"}},
    {{"uid": 13, "name": "B3", "type": "pv"}}],
  "line_array": [
    {{"uid": 3, "name": "L23", "bus_a": 12, "bus_b": 13, "r": 0.0,
     "x": 0.08}}],
  "generator_array": [
    {{"uid": 2, "name": "POI", "bus": 12, "pgen": 0, "v_set": {:.17g}}},
    {{"uid": 3, "name": "G3", "bus": 13, "pgen": 120, "v_set": 1.03}}]
}})",
                     v2);
}

std::string plant_dyn(const std::string& playback)
{
  return R"({"playback_array": [)" + playback + "]," + k_plant_dyn + "}";
}

std::unique_ptr<Simulation> build_text(const std::string& net_text,
                                       const std::string& dyn_text)
{
  auto net = parse_network_case(net_text);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  return std::move(*sim);
}

const NetworkDae& network_of(const Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (const auto* n = dynamic_cast<const NetworkDae*>(d.get())) {
      return *n;
    }
  }
  FAIL("no network device");
  throw std::logic_error("unreachable");
}

SimulationOptions tight(double t_end, double dt)
{
  SimulationOptions o;
  o.t_end = t_end;
  o.output_dt = dt;
  o.dae.rtol = 1e-8;
  o.dae.atol = 1e-10;
  o.dae.h_max = 0.01;
  return o;
}

Playback inline_record(std::vector<double> t,
                       std::vector<double> vm,
                       std::vector<double> va,
                       std::vector<double> f = {})
{
  Playback p;
  p.uid = 1;
  p.name = "pb";
  p.generator = 2;
  p.time = std::move(t);
  p.vm = std::move(vm);
  p.va = std::move(va);
  p.f = std::move(f);
  return p;
}

/// A JSON number list (daw_json_link reads it back).
std::string json_list(std::span<const double> v)
{
  std::string s = "[";
  for (std::size_t i = 0; i < v.size(); ++i) {
    s += std::format("{}{:.17g}", i == 0 ? "" : ", ", v[i]);
  }
  return s + "]";
}

}  // namespace

TEST_CASE("Playback waveform: interpolation, holds and the frequency integral")
// NOLINT
{
  SUBCASE("linear magnitude and angle, relative to t_offset")
  {
    auto rec =
        inline_record({0.0, 1.0, 2.0}, {1.0, 0.8, 0.9}, {10.0, 20.0, 15.0});
    rec.t_offset = 0.5;  // simulation t = 0 is recording 0.5
    const auto w = PlaybackWaveform::make(rec, 50.0);
    REQUIRE_MESSAGE(w.has_value(), error_of(w));
    // vm(0.5) = 0.9, va(0.5) = 15 deg
    CHECK(w->magnitude_at_start() == doctest::Approx(0.9));
    CHECK(w->magnitude(0.0) == doctest::Approx(1.0));
    CHECK(w->magnitude(0.5) == doctest::Approx(0.8 / 0.9));
    CHECK(w->angle(0.0) == doctest::Approx(0.0));
    CHECK(w->angle(0.5) == doctest::Approx(5.0 * std::numbers::pi / 180.0));
    CHECK(w->angle(1.0) == doctest::Approx(2.5 * std::numbers::pi / 180.0));
    // holds outside the recording
    CHECK(w->magnitude(-3.0) == doctest::Approx(1.0 / 0.9));
    CHECK(w->magnitude(10.0) == doctest::Approx(0.9 / 0.9));
    CHECK(w->angle(10.0) == doctest::Approx(0.0));
    // E(t) on a load-flow voltage
    const std::complex<double> e0 = std::polar(1.02, 0.3);
    const auto e = w->voltage(0.5, e0);
    CHECK(std::abs(e) == doctest::Approx(1.02 * 0.8 / 0.9));
    CHECK(std::arg(e)
          == doctest::Approx(0.3 + (5.0 * std::numbers::pi / 180.0)));
    // the angle's slope: (20 - 10) deg/s = 10/360 Hz
    CHECK(w->frequency_deviation(-0.2) * 50.0 == doctest::Approx(10.0 / 360.0));
    CHECK(w->max_step() == std::numeric_limits<double>::infinity());
  }

  SUBCASE("offset magnitude and radians")
  {
    auto rec = inline_record({0.0, 1.0}, {1.05, 0.95}, {0.0, 0.1});
    rec.magnitude = "offset";
    rec.angle_unit = "rad";
    rec.max_step = 0.002;
    const auto w = PlaybackWaveform::make(rec, 50.0);
    REQUIRE_MESSAGE(w.has_value(), error_of(w));
    CHECK(w->mode() == PlaybackMagnitude::offset);
    CHECK(w->magnitude(0.5) == doctest::Approx(-0.05));
    const auto e = w->voltage(0.5, std::complex<double> {1.0, 0.0});
    CHECK(std::abs(e) == doctest::Approx(0.95));
    CHECK(std::arg(e) == doctest::Approx(0.05));
    CHECK(w->max_step() == doctest::Approx(0.002));
  }

  SUBCASE("frequency: the exact integral of a linear ramp")
  {
    // f = 50 - 0.5·t on [0, 2] s, then 49 Hz held
    auto rec = inline_record({0.0, 2.0}, {}, {}, {50.0, 49.0});
    const auto w = PlaybackWaveform::make(rec, 50.0);
    REQUIRE_MESSAGE(w.has_value(), error_of(w));
    const double two_pi = 2.0 * std::numbers::pi;
    for (const double t : {0.3, 1.0, 1.7, 2.0}) {
      // ∫0^t −0.5 s ds = −t²/4 Hz·s
      CHECK(w->angle(t) == doctest::Approx(two_pi * (-t * t / 4.0)));
    }
    // after the end: −1 Hz held
    CHECK(w->angle(3.0) == doctest::Approx(two_pi * (-1.0 - 1.0)));
    CHECK(w->frequency_deviation(1.0) == doctest::Approx(-0.5 / 50.0));
    CHECK(w->magnitude(1.0) == doctest::Approx(1.0));
  }

  SUBCASE("angle overrides the frequency; one sample is a constant")
  {
    auto rec = inline_record({0.0, 1.0}, {1.0, 1.0}, {0.0, 0.0}, {50.0, 51.0});
    const auto w = PlaybackWaveform::make(rec, 50.0);
    REQUIRE(w.has_value());
    CHECK(w->angle(1.0) == doctest::Approx(0.0));
    const auto one =
        PlaybackWaveform::make(inline_record({0.2}, {1.1}, {5.0}), 50.0);
    REQUIRE(one.has_value());
    CHECK(one->magnitude(3.0) == doctest::Approx(1.0));
    CHECK(one->angle(-1.0) == doctest::Approx(0.0));
  }
}

TEST_CASE("Playback series problems")  // NOLINT
{
  const auto problem = [](const Playback& p)
  { return playback_problem(p).value_or(""); };
  CHECK(problem(inline_record({0.0, 1.0}, {1.0, 1.0}, {})).empty());
  CHECK(problem(inline_record({}, {}, {})).contains("no samples"));
  CHECK(problem(inline_record({0.0, 0.0}, {1.0, 1.0}, {}))
            .contains("strictly increasing"));
  CHECK(problem(inline_record({0.0, 1.0}, {1.0}, {})).contains("vm has 1"));
  CHECK(problem(inline_record({0.0, 1.0}, {}, {})).contains("no vm, va or f"));
  CHECK(problem(inline_record({0.0, 1.0}, {1.0, -1.0}, {})).contains("> 0"));
  CHECK(problem(inline_record({0.0, 1.0}, {1.0, NAN}, {}))
            .contains("non-finite"));
  auto bad_unit = inline_record({0.0}, {1.0}, {});
  bad_unit.angle_unit = "grad";
  CHECK(problem(bad_unit).contains("angle_unit"));
  auto bad_mag = inline_record({0.0}, {1.0}, {});
  bad_mag.magnitude = "absolute";
  CHECK(problem(bad_mag).contains("relative | offset"));
  auto bad_base = inline_record({0.0}, {1.0}, {});
  bad_base.v_base = 0.0;
  CHECK(problem(bad_base).contains("v_base"));
  auto unread = inline_record({}, {}, {});
  unread.file = "x.csv";
  CHECK(problem(unread).contains("not read"));
  CHECK_FALSE(PlaybackWaveform::make(bad_mag, 50.0).has_value());
}

TEST_CASE("Playback series files (CSV and Parquet)")  // NOLINT
{
  const auto dir = pb_test_dir("files");
  Trajectory tr;
  tr.names = {"vm_kv", "va", "f"};
  tr.t = {0.0, 0.5, 1.0};
  tr.z = {{220.0, 1.0, 50.0}, {200.0, 2.0, 49.9}, {210.0, 3.0, 49.8}};
  for (const auto fmt : {TrajectoryFormat::csv, TrajectoryFormat::parquet}) {
    if (trajectory_format_problem(fmt)) {
      continue;  // Parquet without Arrow
    }
    const auto file =
        dir / (fmt == TrajectoryFormat::csv ? "rec.csv" : "rec.parquet");
    REQUIRE(write_trajectory(tr, file, fmt).has_value());
    Playback p;
    p.name = "pb";
    p.file = file.filename().string();
    p.vm_column = "vm_kv";
    auto r = load_playback_file(p, dir);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK_FALSE(p.file.has_value());
    REQUIRE(p.time.size() == 3);
    CHECK(p.vm[1] == doctest::Approx(200.0));
    CHECK(p.va[2] == doctest::Approx(3.0));
    CHECK(p.f[1] == doctest::Approx(49.9));
    p.v_base = 220.0;
    const auto w = PlaybackWaveform::make(p, 50.0);
    REQUIRE(w.has_value());
    CHECK(w->magnitude(0.5) == doctest::Approx(200.0 / 220.0));
  }
  SUBCASE("a named column that is missing, a missing time column")
  {
    Playback p;
    p.file = "rec.csv";
    p.va_column = "angle";
    CHECK(error_of(load_playback_file(p, dir)).contains("no column 'angle'"));
    Playback q;
    q.file = "rec.csv";
    q.time_column = "time_s";
    CHECK(error_of(load_playback_file(q, dir)).contains("time_s"));
    Playback both = inline_record({0.0}, {1.0}, {});
    both.file = "rec.csv";
    CHECK(error_of(load_playback_file(both, dir)).contains("inline"));
  }
  SUBCASE("empty and text cells")
  {
    REQUIRE(gtopt::fio::write_atomic(dir / "gap.csv",
                                     "t,vm,va\n0,1,a\n0.5,,b\n1,1.5,c\n")
                .has_value());
    Playback p;
    p.file = "gap.csv";
    CHECK(error_of(load_playback_file(p, dir))
              .contains("column 'vm' has empty cells"));
    Playback q;
    q.file = "gap.csv";
    q.vm_column = "va";
    CHECK(error_of(load_playback_file(q, dir))
              .contains("column 'va' is not numeric ("));
  }
  SUBCASE("a Parquet file without Arrow")
  {
    if (!parquet_available) {
      REQUIRE(gtopt::fio::write_atomic(dir / "p.parquet", "PAR1").has_value());
      Playback p;
      p.file = "p.parquet";
      CHECK(error_of(load_playback_file(p, dir)).contains("requires Arrow"));
    }
  }
  SUBCASE("several playbacks of one file, and one that is missing")
  {
    DynamicSystem d;
    for (const auto* const column : {"vm_kv", "va", "f"}) {
      Playback p;
      p.name = column;
      p.file = parquet_available ? "rec.parquet" : "rec.csv";
      p.vm_column = column;
      d.playback_array.push_back(p);
    }
    // the side-car's path: its files are relative to its directory
    const auto sidecar = dir / "case.dyn.json";
    const auto r = load_playback_files(d, sidecar);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(d.playback_array[0].vm[1] == doctest::Approx(200.0));
    CHECK(d.playback_array[1].vm[1] == doctest::Approx(2.0));
    CHECK(d.playback_array[2].vm[1] == doctest::Approx(49.9));
    for (int k = 0; k < 2; ++k) {
      Playback p;
      p.name = "gone";
      p.file = "gone.csv";
      d.playback_array.push_back(p);
    }
    CHECK(error_of(load_playback_files(d, sidecar)).contains("gone"));
  }
  SUBCASE("the side-car's file is read at load, relative to it")
  {
    const auto net = dir / "plant.json";
    const auto dyn = dir / "plant.dyn.json";
    REQUIRE(gtopt::fio::write_atomic(net, plant_net(1.0)).has_value());
    REQUIRE(gtopt::fio::write_atomic(
                dyn, plant_dyn(R"({"uid": 1, "name": "pb", "generator": 2,
                  "file": "rec.csv", "vm_column": "vm_kv",
                  "v_base": 220})"))
                .has_value());
    auto d = load_dynamic_system(dyn);
    REQUIRE_MESSAGE(d.has_value(), error_of(d));
    REQUIRE(d->playback_array.size() == 1);
    CHECK(d->playback_array[0].time.size() == 3);
    const std::vector<std::filesystem::path> files {dyn};
    auto m = load_dynamic_files(files);
    REQUIRE_MESSAGE(m.has_value(), error_of(m));
    CHECK(m->playback_array[0].vm.size() == 3);
  }
  std::filesystem::remove_all(dir);
}

TEST_CASE("Playback validation rules")  // NOLINT
{
  auto net = parse_network_case(plant_net(1.0));
  REQUIRE(net.has_value());
  const auto rules = [&](const std::string& pb, const std::string& opts = "")
  {
    auto dyn =
        parse_dynamic_system(R"({"playback_array": [)" + pb + "]" + opts + "}");
    REQUIRE_MESSAGE(dyn.has_value(), error_of(dyn));
    std::string out;
    for (const auto& d : validate_case(*net, *dyn).diagnostics()) {
      out += d.meta.rule + " ";
    }
    return out;
  };
  const std::string ok =
      R"({"uid": 1, "name": "pb", "generator": 2, "time": [0, 1],
          "vm": [1, 1]})";
  CHECK_FALSE(rules(ok).contains("playback."));
  CHECK(rules(R"({"uid": 1, "name": "pb", "generator": 9, "time": [0],
                  "vm": [1]})")
            .contains("ref.generator"));
  CHECK(rules(R"({"uid": 1, "name": "pb", "generator": 2, "time": [1, 0],
                  "vm": [1, 1]})")
            .contains("playback.series"));
  CHECK(rules(ok + R"(, {"uid": 2, "name": "pb2", "generator": 2,
                  "time": [0], "vm": [1]})")
            .contains("playback.bus"));
  CHECK(rules(ok, R"(, "options": {"frequency_reference": "coi"})")
            .contains("playback.frame"));
}

TEST_CASE("Playback of a constant recording is the fixed infinite bus")
// NOLINT
{
  // the plant on an infinite bus at B2 vs a playback of a flat recording
  const std::string inf = R"({"gencls_array": [{"uid": 2, "name": "inf",
      "generator": 2, "h": 0.0, "xdp": 0.0001}],)"
      + std::string {k_plant_dyn} + R"(,
      "event_array": [{"uid": 1, "name": "v", "time": 0.5,
      "type": "reference_change", "generator": 3, "ref": "vref",
      "value": 0.02, "mode": "delta"}]})";
  const std::string flat = R"({"playback_array": [{"uid": 1, "name": "pb",
      "generator": 2, "time": [0, 5], "vm": [1.01, 1.01],
      "va": [3, 3]}],)"
      + std::string {k_plant_dyn} + R"(,
      "event_array": [{"uid": 1, "name": "v", "time": 0.5,
      "type": "reference_change", "generator": 3, "ref": "vref",
      "value": 0.02, "mode": "delta"}]})";
  auto a = build_text(plant_net(1.01), inf);
  auto b = build_text(plant_net(1.01), flat);
  CHECK(b->init_residual() < 1e-10);
  REQUIRE(b->playbacks().size() == 1);
  CHECK(b->playbacks()[0].name == "pb");
  const auto opts = tight(2.0, 0.01);
  Trajectory ta;
  Trajectory tb;
  REQUIRE(a->run(opts, ta).has_value());
  REQUIRE(b->run(opts, tb).has_value());
  REQUIRE(ta.z.size() == tb.z.size());
  double dmax = 0.0;
  for (std::size_t k = 0; k < ta.z.size(); ++k) {
    for (std::size_t i = 0; i < ta.z[k].size(); ++i) {
      dmax = std::max(dmax, std::abs(ta.z[k][i] - tb.z[k][i]));
    }
  }
  CHECK(dmax < 1e-12);  // the same equations (E rebuilt from polar form)
  // the playback's P, Q: the plant's output through the lossless L23
  const std::vector<std::string> sig {"pb.p", "pb.q", "pb.i", "G3.pe"};
  auto sel = select_signals(*b, tb, sig);
  REQUIRE_MESSAGE(sel.has_value(), error_of(sel));
  // t = 0: the source absorbs the plant's 120 MW (generator convention)
  CHECK(sel->z.front()[0] == doctest::Approx(-1.2).epsilon(1e-9));
  for (const auto& row : sel->z) {
    // lossless step-up: P at the source = −Pe (system base; mbase 200),
    // up to the stator loss ra·I²
    CHECK(row[0] == doctest::Approx(-row[3] * 2.0).epsilon(1e-2));
    CHECK(row[2] > 0.0);
  }
  const auto std_sig = standard_signals(*b);
  CHECK(std::ranges::contains(std_sig, std::string {"pb.q"}));
}

TEST_CASE("Playback reproduces the plant's P and Q (self-consistency)")
// NOLINT
{
  const auto replay = [](double dt)
  {
    // 1. the full system through a fault at B1: record the POI B2
    auto full = build_text(k_full_net, full_dyn());
    const double t_end = 4.0;
    Trajectory tf;
    auto rf = full->run(tight(t_end, dt), tf);
    REQUIRE_MESSAGE(rf.has_value(), error_of(rf));
    const int b2 = 2;  // bus index of B2
    const auto [vr2, vi2] = full->bus_vars(b2);
    const auto& net = network_of(*full);
    std::vector<double> vm;
    std::vector<double> va;
    std::vector<double> p_ref;
    std::vector<double> q_ref;
    for (const auto& z : tf.z) {
      const std::complex<double> v {at(z, vr2), at(z, vi2)};
      vm.push_back(std::abs(v));
      va.push_back(std::arg(v) * 180.0 / std::numbers::pi);
      // the plant's injection at B2 seen by a source there: minus the flow
      // from B2 into L23 (from end)
      const auto end = net.branch_end(2, /*from=*/true, z);
      const auto s = end.v * std::conj(end.i);
      p_ref.push_back(s.real());
      q_ref.push_back(s.imag());
    }
    // unwrap is not needed (|Δva| small), the recording starts at t = 0
    const double v2_lf = std::abs(full->load_flow().v[b2]);

    // 2. the plant alone, B2 played back
    const auto rec = std::format(
        R"({{"uid": 1, "name": "poi", "generator": 2, "time": {},
             "vm": {}, "va": {}, "max_step": {}}})",
        json_list(tf.t),
        json_list(vm),
        json_list(va),
        dt);
    auto plant = build_text(plant_net(v2_lf), plant_dyn(rec));
    CHECK(plant->init_residual() < 1e-9);
    Trajectory tp;
    auto rp = plant->run(tight(t_end, dt), tp);
    REQUIRE_MESSAGE(rp.has_value(), error_of(rp));
    CHECK(rp->stats.h_max_used <= dt * (1.0 + 1e-9));
    const std::vector<std::string> sig {"poi.p", "poi.q", "B2.vm"};
    auto sel = select_signals(*plant, tp, sig);
    REQUIRE_MESSAGE(sel.has_value(), error_of(sel));
    REQUIRE(sel->z.size() == tf.z.size());

    // 3. compare; the fault instants are discontinuities of the recording:
    // its linear interpolation smears each over one sample
    const auto near_event = [&](double t)
    { return std::abs(t - 1.0) < 3 * dt || std::abs(t - 1.12) < 3 * dt; };
    double ev = 0.0;
    double ep = 0.0;
    double eq = 0.0;
    double ep_all = 0.0;
    for (std::size_t k = 0; k < sel->z.size(); ++k) {
      ev = std::max(ev, std::abs(sel->z[k][2] - vm[k]));
      // the source's injection is the flow from B2 into L23 = p_ref
      const double dp = std::abs(sel->z[k][0] - p_ref[k]);
      const double dq = std::abs(sel->z[k][1] - q_ref[k]);
      ep_all = std::max(ep_all, dp);
      if (!near_event(tf.t[k])) {
        ep = std::max(ep, dp);
        eq = std::max(eq, dq);
      }
    }
    std::println(
        "playback self-consistency: max |dV| {:.2e} p.u., max |dP| {:.2e}, "
        "|dQ| {:.2e} p.u. (outside ±3 ms of the fault instants), max |dP| "
        "{:.2e} p.u. overall; P range {:.3f}..{:.3f}",
        ev,
        ep,
        eq,
        ep_all,
        *std::ranges::min_element(p_ref),
        *std::ranges::max_element(p_ref));
    CHECK(ev < 1e-9);  // the bus follows the recording at the samples
    // the disturbance is large: P swings by more than 0.5 p.u.
    CHECK(*std::ranges::max_element(p_ref) - *std::ranges::min_element(p_ref)
          > 0.5);
    return std::array {ep, eq};
  };
  // the only approximation is the linear interpolation of the recording
  // between its samples: the P, Q error falls with the sample step
  const auto e4 = replay(4e-3);
  const auto e2 = replay(2e-3);
  const auto e1 = replay(1e-3);
  std::println(
      "playback P error vs sample step: 4 ms {:.2e}, 2 ms {:.2e}, "
      "1 ms {:.2e} p.u.; Q: {:.2e}, {:.2e}, {:.2e}",
      e4[0],
      e2[0],
      e1[0],
      e4[1],
      e2[1],
      e1[1]);
  // the error is first order in the step: the switching instants of the
  // recording are smeared over one sample and the plant's dynamics carry
  // that forward; it vanishes with the step, and at 1 ms it is 0.4 % of
  // the 0.58 p.u. swing
  for (std::size_t c = 0; c < 2; ++c) {
    CHECK(e2[c] < 0.6 * e4[c]);
    CHECK(e1[c] < 0.6 * e2[c]);
  }
  CHECK(e1[0] < 3e-3);
  CHECK(e1[1] < 4e-3);
}
