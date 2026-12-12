// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_trajectory_output.cpp
 * @brief     `--out-format` / `--out-signals`: the standard signal set,
 *            derived signals, and CSV vs Parquet round trips
 */

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <format>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <arrow/api.h>
#include <doctest/doctest.h>
#include <gtopt/array_index_traits.hpp>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <unistd.h>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

std::filesystem::path to_test_dir(std::string_view tag)
{
  static int counter = 0;
  const auto d = std::filesystem::temp_directory_path()
      / std::format("stab-traj-{}-{}-{}", tag, ::getpid(), ++counter);
  std::filesystem::remove_all(d);
  std::filesystem::create_directories(d);
  return d;
}

struct ToRun
{
  std::unique_ptr<Simulation> sim {};
  Trajectory tr {};
};

/// The OpenIPSL ESST4B SMIB through its fault (2.00–2.15 s), 2.5 s.
ToRun to_smib()
{
  auto c = load_case("openipsl_esst4b/openipsl_esst4b.json",
                     "openipsl_esst4b/openipsl_esst4b.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 2.5;
  opts.output_dt = 0.01;
  ToRun out {.sim = std::move(*sim)};
  auto rep = out.sim->run(opts, out.tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return out;
}

double to_number(const std::string& s)
{
  double v = 0.0;
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  REQUIRE(r.ec == std::errc {});
  return v;
}

}  // namespace

TEST_CASE("Trajectory output: option parsing")  // NOLINT
{
  CHECK(parse_trajectory_format("csv") == TrajectoryFormat::csv);
  CHECK(parse_trajectory_format("parquet") == TrajectoryFormat::parquet);
  CHECK_FALSE(parse_trajectory_format("xlsx").has_value());
  const auto all = parse_signal_selection("all");
  REQUIRE(all.has_value());
  CHECK(all->kind == SignalSelection::Kind::all);
  const auto st = parse_signal_selection("standard");
  REQUIRE(st.has_value());
  CHECK(st->kind == SignalSelection::Kind::standard);
  const auto li = parse_signal_selection("GEN1.vm,G1.pe");
  REQUIRE(li.has_value());
  CHECK(li->kind == SignalSelection::Kind::list);
  CHECK(li->names == std::vector<std::string> {"GEN1.vm", "G1.pe"});
  CHECK_FALSE(parse_signal_selection("a,,b").has_value());
  CHECK_FALSE(parse_signal_selection("a,").has_value());
}

TEST_CASE("Trajectory output: standard signals and derived values")  // NOLINT
{
  auto r = to_smib();
  const auto names = standard_signals(*r.sim);
  for (const std::string_view n : {"GEN1.vm",
                                   "GEN1.va",
                                   "G1.delta",
                                   "G1.dw",
                                   "G1.pe",
                                   "G1.qe",
                                   "eSST4B.efd"})
  {
    CAPTURE(n);
    CHECK(std::ranges::find(names, n) != names.end());
  }
  // no state of a controller beyond its output, no bus Vr / Vi
  CHECK(std::ranges::find(names, std::string {"eSST4B.vmi"}) == names.end());
  CHECK(std::ranges::find(names, std::string {"GEN1.vr"}) == names.end());

  const auto sel = select_signals(*r.sim, r.tr, names);
  REQUIRE_MESSAGE(sel.has_value(), gtopt::stab::test::error_of(sel));
  CHECK(sel->names == names);
  CHECK(sel->t == r.tr.t);
  const auto vr = r.tr.series("GEN1.vr");
  const auto vi = r.tr.series("GEN1.vi");
  const auto vm = sel->series("GEN1.vm");
  const auto va = sel->series("GEN1.va");
  const auto delta = sel->series("G1.delta");
  const auto delta0 = r.tr.series("G1.delta");
  REQUIRE(vm.size() == vr.size());
  for (std::size_t s = 0; s < vr.size(); ++s) {
    CHECK(vm[s] == std::hypot(vr[s], vi[s]));
    CHECK(va[s] == std::atan2(vi[s], vr[s]) * 180.0 / std::numbers::pi);
    CHECK(delta[s] == delta0[s]);  // unknowns copied bit for bit
  }
  // the fault (2.00-2.15 s) collapses |V| and the electrical power
  const auto pe = sel->series("G1.pe");
  CHECK(pe.front() > 0.1);
  CHECK(std::isfinite(sel->series("G1.qe").front()));
  const double t_f = 2.07;
  CHECK(sel->at(sel->column("GEN1.vm"), t_f) < 0.7 * vm.front());
  CHECK(std::abs(sel->at(sel->column("G1.pe"), t_f)) < 0.5 * pe.front());

  const auto bad =
      select_signals(*r.sim, r.tr, std::vector<std::string> {"nope.vm"});
  CHECK_FALSE(bad.has_value());
}

TEST_CASE("Trajectory output: CSV and Parquet hold identical values")  // NOLINT
{
  auto r = to_smib();
  const auto dir = to_test_dir("rt");
  for (const bool standard : {false, true}) {
    CAPTURE(standard);
    std::expected<Trajectory, std::string> sel = r.tr;
    if (standard) {
      sel = select_signals(*r.sim, r.tr, standard_signals(*r.sim));
      REQUIRE(sel.has_value());
    }
    const auto stem = dir / (standard ? "std" : "all");
    auto csv = stem;
    csv += ".csv";
    auto pq = stem;
    pq += ".parquet";
    REQUIRE(write_trajectory(*sel, csv, TrajectoryFormat::csv).has_value());
    const auto w = write_trajectory(*sel, pq, TrajectoryFormat::parquet);
    REQUIRE_MESSAGE(w.has_value(), gtopt::stab::test::error_of(w));

    const auto table = gtopt::parquet_read_table(stem);
    REQUIRE_MESSAGE(table.has_value(), gtopt::stab::test::error_of(table));
    const auto text = gtopt::read_csv_strings_file(csv);
    REQUIRE_MESSAGE(text.has_value(), gtopt::stab::test::error_of(text));
    REQUIRE((*table)->num_columns() == static_cast<int>(sel->names.size() + 1));
    REQUIRE((*table)->num_rows() == static_cast<std::int64_t>(sel->t.size()));
    REQUIRE(text->rows.size() == sel->t.size());
    REQUIRE(text->header.size() == sel->names.size() + 1);
    int mismatches = 0;
    for (int k = 0; k < (*table)->num_columns(); ++k) {
      const auto& name = (*table)->schema()->field(k)->name();
      CHECK(name == text->header[static_cast<std::size_t>(k)]);
      CHECK(name
            == (k == 0 ? std::string {"t"}
                       : sel->names[static_cast<std::size_t>(k - 1)]));
      const auto col = (*table)->column(k);
      std::size_t s = 0;
      for (const auto& chunk : col->chunks()) {
        const auto da = std::dynamic_pointer_cast<arrow::DoubleArray>(chunk);
        REQUIRE(da != nullptr);
        const auto& a = *da;
        for (std::int64_t i = 0; i < a.length(); ++i, ++s) {
          const double want =
              k == 0 ? sel->t[s] : sel->z[s][static_cast<std::size_t>(k - 1)];
          const double from_csv =
              to_number(text->rows[s][static_cast<std::size_t>(k)]);
          // Parquet round trip and CSV round trip: the same doubles
          mismatches += a.Value(i) != want ? 1 : 0;
          mismatches += from_csv != a.Value(i) ? 1 : 0;
        }
      }
      CHECK(s == sel->t.size());
    }
    CHECK(mismatches == 0);
  }
  std::filesystem::remove_all(dir);
}
