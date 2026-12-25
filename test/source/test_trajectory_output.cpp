// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_trajectory_output.cpp
 * @brief     `--out-format` / `--out-signals`: the standard signal set,
 *            derived signals, and CSV vs Parquet round trips
 */

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt/platform/process.hpp>
#include <gtopt/table_access.hpp>
#include <gtopt_stability/trajectory_output.hpp>

#if GTOPT_USE_ARROW
#  include <arrow/io/file.h>
#  include <arrow/memory_pool.h>
#  include <arrow/result.h>
#  include <arrow/status.h>
#  include <arrow/table.h>
#  include <parquet/arrow/reader.h>
#endif

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

std::filesystem::path to_test_dir(std::string_view tag)
{
  static int counter = 0;
  const auto d =
      std::filesystem::temp_directory_path()
      / std::format(
          "stab-traj-{}-{}-{}", tag, gtopt::platform::current_pid(), ++counter);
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

/// The table of a Parquet file as written.  Not `gtopt::parquet_read_table`:
/// it reads case inputs and refuses a NaN, which a trajectory may hold.
std::expected<gtopt::ArrowTable, std::string> read_parquet(
    const std::filesystem::path& path)
{
#if GTOPT_USE_ARROW
  const auto failed = [](const arrow::Status& st)
  { return std::unexpected(st.ToString()); };
  auto input = arrow::io::ReadableFile::Open(path.string());
  if (!input.ok()) {
    return failed(input.status());
  }
  auto reader = parquet::arrow::OpenFile(*input, arrow::default_memory_pool());
  if (!reader.ok()) {
    return failed(reader.status());
  }
  gtopt::ArrowTable table;
  if (const auto st = (*reader)->ReadTable(&table); !st.ok()) {
    return failed(st);
  }
  return table;
#else
  return std::unexpected(
      std::format("{}: this build has no Arrow", path.string()));
#endif
}

/// The file @p stem `.parquet` holds @p tr bit for bit.
void check_parquet(const std::filesystem::path& stem, const Trajectory& tr)
{
  auto path = stem;
  path += ".parquet";
  const auto table = read_parquet(path);
  REQUIRE_MESSAGE(table.has_value(), gtopt::stab::test::error_of(table));
  const gtopt::TableView view {*table};
  std::vector<std::string> names {"t"};
  names.append_range(tr.names);
  REQUIRE(view.column_names() == names);
  REQUIRE(view.num_rows() == static_cast<std::int64_t>(tr.t.size()));
  std::size_t bad = 0;
  for (std::size_t k = 0; k < names.size(); ++k) {
    const auto column = view.numbers(names[k]);  // no nulls
    REQUIRE((column.has_value() && column->has_value()));
    const auto& got = **column;
    REQUIRE(got.size() == tr.t.size());
    for (std::size_t s = 0; s < got.size(); ++s) {
      const double want = k == 0 ? tr.t[s] : tr.z[s][k - 1];
      bad += std::bit_cast<std::uint64_t>(got[s])
              != std::bit_cast<std::uint64_t>(want)
          ? 1U
          : 0U;
    }
  }
  CHECK(bad == 0);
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

TEST_CASE("Trajectory output: the format of a file")  // NOLINT
{
  using enum TrajectoryFormat;
  // the default of the build, for a name that does not tell
  CHECK(default_trajectory_format == (parquet_available ? parquet : csv));
  for (const auto* const name : {"", "traj", "traj.dat", "dir.csv/traj"}) {
    CAPTURE(name);
    CHECK(resolve_trajectory_format(name, {}).value()
          == default_trajectory_format);
    CHECK(resolve_trajectory_format(name, csv).value() == csv);
  }
  // CSV by name, for stdout and on request, in every build
  for (const auto* const name : {"traj.csv", "d/traj.csv", "-"}) {
    CAPTURE(name);
    CHECK(resolve_trajectory_format(name, {}).value() == csv);
    CHECK(resolve_trajectory_format(name, csv).value() == csv);
  }
  CHECK(resolve_trajectory_format("traj.parquet", csv).value() == csv);

  // Parquet by name or on request
  const auto check_parquet_of =
      [](const char* name, std::optional<TrajectoryFormat> named)
  {
    CAPTURE(name);
    const auto got = resolve_trajectory_format(name, named);
    if (parquet_available) {
      CHECK((got.has_value() && *got == parquet));
    } else {
      REQUIRE_FALSE(got.has_value());
      CHECK(got.error().contains("requires Arrow"));
      CHECK(got.error().contains("GTOPT_USE_ARROW=OFF"));
    }
  };
  check_parquet_of("traj.parquet", {});
  check_parquet_of("traj.parquet", parquet);
  check_parquet_of("traj", parquet);
  check_parquet_of("traj.csv", parquet);
  // never on stdout
  const auto out = resolve_trajectory_format("-", parquet);
  REQUIRE_FALSE(out.has_value());
  CHECK(out.error().contains("writes CSV only"));

  CHECK_FALSE(trajectory_format_problem(csv).has_value());
  CHECK(trajectory_format_problem(parquet).has_value() != parquet_available);
  CHECK(trajectory_format_name(csv) == "csv");
  CHECK(trajectory_format_name(parquet) == "parquet");
}

TEST_CASE("Trajectory output: Parquet without Arrow leaves no file")  // NOLINT
{
  const auto dir = to_test_dir("noarrow");
  Trajectory tr;
  tr.names = {"x"};
  tr.t = {0.0};
  tr.z = {{1.0}};
  const auto file = dir / "a.parquet";
  const auto w = write_trajectory(tr, file, TrajectoryFormat::parquet);
  CHECK(w.has_value() == parquet_available);
  CHECK(std::filesystem::exists(file) == parquet_available);
  gtopt::CsvRows rows {{{"x", gtopt::CsvRows::Kind::real}}};
  rows.real(1.5);
  const auto table = dir / "t.parquet";
  const auto wt = write_table(rows, table, TrajectoryFormat::parquet);
  CHECK(wt.has_value() == parquet_available);
  CHECK(std::filesystem::exists(table) == parquet_available);
  if (!parquet_available) {
    CHECK(gtopt::stab::test::error_of(w).contains("requires Arrow"));
    CHECK(gtopt::stab::test::error_of(wt).contains("requires Arrow"));
  }
  std::filesystem::remove_all(dir);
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
    const auto text = gtopt::read_csv_strings_file(csv);
    REQUIRE_MESSAGE(text.has_value(), gtopt::stab::test::error_of(text));
    REQUIRE(text->rows.size() == sel->t.size());
    REQUIRE(text->header.size() == sel->names.size() + 1);
    CHECK(text->header.front() == "t");
    // the CSV round trip gives the same doubles
    int mismatches = 0;
    for (std::size_t k = 0; k < text->header.size(); ++k) {
      CHECK(text->header[k] == (k == 0 ? "t" : sel->names[k - 1]));
      for (std::size_t s = 0; s < text->rows.size(); ++s) {
        const double want = k == 0 ? sel->t[s] : sel->z[s][k - 1];
        mismatches += to_number(text->rows[s][k]) != want ? 1 : 0;
      }
    }
    CHECK(mismatches == 0);
    if (parquet_available) {
      REQUIRE(
          write_trajectory(*sel, pq, TrajectoryFormat::parquet).has_value());
      check_parquet(stem, *sel);
    }
  }
  std::filesystem::remove_all(dir);
}

namespace
{

/// @p tr as the former writer rendered it: every cell through CsvRows.
std::string to_rows_csv(const Trajectory& tr)
{
  std::vector<gtopt::CsvRows::Column> header {
      {"t", gtopt::CsvRows::Kind::real},
  };
  for (const auto& n : tr.names) {
    header.emplace_back(n, gtopt::CsvRows::Kind::real);
  }
  gtopt::CsvRows rows(std::move(header));
  for (std::size_t s = 0; s < tr.t.size(); ++s) {
    rows.real(tr.t[s]);
    for (const double v : tr.z[s]) {
      rows.real(v);
    }
  }
  auto text = rows.csv();
  REQUIRE_MESSAGE(text.has_value(), gtopt::stab::test::error_of(text));
  return std::move(*text);
}

std::string to_bytes(const std::filesystem::path& p)
{
  std::ifstream in(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

/// @p rows samples of @p columns signals; NaN, infinities, -0 and values
/// of every magnitude among them.
Trajectory to_synthetic(std::size_t rows, std::size_t columns)
{
  using D = std::numeric_limits<double>;
  Trajectory tr;
  for (std::size_t k = 0; k < columns; ++k) {
    tr.names.push_back(std::format("s{}", k));
  }
  std::vector<double> row(columns);
  for (std::size_t s = 0; s < rows; ++s) {
    for (std::size_t k = 0; k < columns; ++k) {
      switch ((s + (7 * k)) % 31) {
        case 0:
          row[k] = D::quiet_NaN();
          break;
        case 1:
          row[k] = D::infinity();
          break;
        case 2:
          row[k] = -D::infinity();
          break;
        case 3:
          row[k] = -0.0;
          break;
        default:
          row[k] = std::ldexp(std::sin(static_cast<double>((s * columns) + k)),
                              static_cast<int>((s + k) % 80) - 40);
      }
    }
    tr.t.push_back(0.01 * static_cast<double>(s));
    tr.z.push_back(row);
  }
  return tr;
}

}  // namespace

TEST_CASE("SampleMatrix: rows in blocks")  // NOLINT
{
  SampleMatrix m;
  CHECK(m.empty());
  CHECK(m.begin() == m.end());
  const std::size_t n = (2 * SampleMatrix::block_rows) + 3;
  for (std::size_t s = 0; s < n; ++s) {
    const auto x = static_cast<double>(s);
    m.push_back(std::vector<double> {x, -x, 0.5 * x});
  }
  CHECK(m.size() == n);
  CHECK(m.columns() == 3);
  CHECK(m.front()[1] == 0.0);
  CHECK(m.back()[1] == -static_cast<double>(n - 1));
  std::size_t s = 0;
  for (const auto& row : m) {
    REQUIRE(row.size() == 3);
    CHECK(row[2] == 0.5 * static_cast<double>(s));
    ++s;
  }
  CHECK(s == n);
  auto copy = m;
  CHECK(copy == m);
  copy.push_back(std::vector<double> {1.0, 2.0, 3.0});
  CHECK_FALSE(copy == m);
  CHECK_THROWS_AS(m.push_back(std::vector<double> {1.0}),
                  std::invalid_argument);
  const SampleMatrix braces {{1.0, 2.0}, {3.0, 4.0}};
  CHECK(braces.size() == 2);
  CHECK(braces[1] == SampleRow {std::array {3.0, 4.0}});
  // rows without columns still count
  SampleMatrix none;
  none.push_back(std::vector<double> {});
  none.push_back(std::vector<double> {});
  CHECK(none.size() == 2);
  CHECK(none.back().empty());
}

TEST_CASE("Trajectory output: the file of the former writer")  // NOLINT
{
  const auto dir = to_test_dir("same");
  // one tile, several tiles, several CSV batches; one and many columns
  for (const auto& [rows, columns] : {std::pair {0UZ, 4UZ},
                                      std::pair {1UZ, 1UZ},
                                      std::pair {63UZ, 40UZ},
                                      std::pair {64UZ, 16UZ},
                                      std::pair {65UZ, 17UZ},
                                      std::pair {700UZ, 33UZ},
                                      std::pair {5UZ, 5000UZ}})
  {
    CAPTURE(rows);
    CAPTURE(columns);
    const auto tr = to_synthetic(rows, columns);
    const auto csv = dir / "a.csv";
    REQUIRE(write_trajectory(tr, csv, TrajectoryFormat::csv).has_value());
    const auto want = to_rows_csv(tr);
    CHECK(to_bytes(csv) == want);
    CHECK(tr.csv_text().value_or("") == want);
    if (parquet_available) {
      const auto pq = dir / "a.parquet";
      REQUIRE(write_trajectory(tr, pq, TrajectoryFormat::parquet).has_value());
      check_parquet(dir / "a", tr);
    }
  }
  std::filesystem::remove_all(dir);
}

TEST_CASE("Trajectory output: Parquet row groups of a long run")  // NOLINT
{
  static_assert(trajectory_row_group_rows(0) == 65536);
  static_assert(trajectory_row_group_rows(127) == 65536);
  static_assert(trajectory_row_group_rows(2047) == 4096);
  static_assert(trajectory_row_group_rows(12000) == 1024);
  static_assert(trajectory_row_group_rows(1'000'000) == 1024);
  if (!parquet_available) {
    return;
  }
  const auto dir = to_test_dir("groups");
  const std::size_t rows = 65536 + 10;
  const auto tr = to_synthetic(rows, 2);
  REQUIRE(write_trajectory(tr, dir / "l.parquet", TrajectoryFormat::parquet)
              .has_value());
  check_parquet(dir / "l", tr);
  std::filesystem::remove_all(dir);
}

TEST_CASE("Trajectory output: written during the run")  // NOLINT
{
  auto r = to_smib();
  const auto dir = to_test_dir("stream");
  const auto standard = standard_signals(*r.sim);
  const std::vector<std::string> list {"G1.pe", "GEN1.vr", "GEN1.vm"};
  const std::vector<std::string> all {};
  for (const auto* names : {&all, &standard, &list}) {
    CAPTURE(names->size());
    const auto sel =
        names->empty() ? r.tr : select_signals(*r.sim, r.tr, *names).value();
    // a second run of the same case, its samples only written
    auto c = load_case("openipsl_esst4b/openipsl_esst4b.json",
                       "openipsl_esst4b/openipsl_esst4b.dyn.json");
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE(sim.has_value());
    auto rec = SignalRecorder::make(**sim, *names);
    REQUIRE_MESSAGE(rec.has_value(), gtopt::stab::test::error_of(rec));
    CHECK(rec->names() == sel.names);
    auto csv = TrajectoryWriter::open(
        dir / "s.csv", rec->names(), TrajectoryFormat::csv);
    auto pq = TrajectoryWriter::open(
        dir / "s.parquet", rec->names(), TrajectoryFormat::parquet);
    REQUIRE(csv.has_value());
    REQUIRE(pq.has_value() == parquet_available);
    SimulationOptions opts;
    opts.t_end = 2.5;
    opts.output_dt = 0.01;
    opts.keep_trajectory = false;
    opts.on_sample = [&](double t, std::span<const double> z)
    {
      const auto row = rec->row(t, z);
      csv->append(t, row);
      if (pq) {
        pq->append(t, row);
      }
    };
    Trajectory kept;
    REQUIRE((*sim)->run(opts, kept).has_value());
    CHECK(kept.t.empty());
    CHECK(kept.names.empty());
    CHECK_FALSE(std::filesystem::exists(dir / "s.csv"));
    REQUIRE(csv->commit().has_value());
    CHECK(to_bytes(dir / "s.csv") == to_rows_csv(sel));
    if (pq) {
      REQUIRE(pq->commit().has_value());
      check_parquet(dir / "s", sel);
    }
    std::filesystem::remove(dir / "s.csv");
  }
  CHECK_FALSE(SignalRecorder::make(*r.sim, std::vector<std::string> {"nope.vm"})
                  .has_value());
  std::filesystem::remove_all(dir);
}

TEST_CASE("Trajectory output: a run that fails")  // NOLINT
{
  // the voltage collapses after the first shedding stage, about 4.03 s
  auto c = load_case("kundur_edac/collapse/k2a_l05_g2out.json",
                     "kundur_edac/collapse/"
                     "g1trip_g2out_zip_pq_qz_edac.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE(sim.has_value());
  const auto dir = to_test_dir("fail");
  auto rec = SignalRecorder::make(**sim, {});
  REQUIRE(rec.has_value());
  Trajectory seen;
  Trajectory kept;
  {
    auto w = TrajectoryWriter::open(
        dir / "f.csv", rec->names(), TrajectoryFormat::csv);
    REQUIRE(w.has_value());
    SimulationOptions opts;
    opts.t_end = 6.0;
    opts.output_dt = 0.01;
    opts.on_sample = [&](double t, std::span<const double> z)
    {
      seen.t.push_back(t);
      seen.z.push_back(z);
      w->append(t, rec->row(t, z));
    };
    REQUIRE_FALSE((*sim)->run(opts, kept).has_value());
  }
  // the samples up to the failure are in the caller's trajectory and went
  // to the sink; the file that was not finished is gone
  CHECK(kept.t.size() > 300);
  CHECK(kept.t.back() < 4.5);
  CHECK(kept.z.size() == kept.t.size());
  CHECK(kept.names == rec->names());
  CHECK(seen.t == kept.t);
  CHECK(seen.z == kept.z);
  CHECK(std::filesystem::is_empty(dir));
  // and the partial trajectory can be written
  REQUIRE(
      write_trajectory(kept, dir / "f.csv", TrajectoryFormat::csv).has_value());
  CHECK(to_bytes(dir / "f.csv") == to_rows_csv(kept));
  std::filesystem::remove_all(dir);
}

TEST_CASE("Trajectory output: errors of the writer")  // NOLINT
{
  const auto dir = to_test_dir("err");
  const std::vector<std::string> names {"a", "b"};
  auto w = TrajectoryWriter::open(dir / "e.csv", names, TrajectoryFormat::csv);
  REQUIRE(w.has_value());
  w->append(0.0, std::array {1.0, 2.0});
  w->append(1.0, std::array {1.0});  // kept for commit
  w->append(2.0, std::array {1.0, 2.0});
  const auto done = w->commit();
  REQUIRE_FALSE(done.has_value());
  CHECK(done.error().contains("1 values for 2 signals"));
  CHECK_FALSE(std::filesystem::exists(dir / "e.csv"));
  std::filesystem::create_directories(dir / "d.csv");
  auto d = TrajectoryWriter::open(dir / "d.csv", names, TrajectoryFormat::csv);
  if (d) {
    CHECK_FALSE(d->commit().has_value());
  }
  CHECK(std::filesystem::is_directory(dir / "d.csv"));
  std::filesystem::remove_all(dir);
}
