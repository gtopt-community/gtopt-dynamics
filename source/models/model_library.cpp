// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_library.cpp
 * @brief     The bundled model library holder (model_library.hpp)
 */

#include <gtopt_stability/models/model_library.hpp>

#include <gtopt/compressed_text_file.hpp>

#include <algorithm>
#include <cstdlib>
#include <exception>
#include <format>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <utility>
#include <vector>

namespace gtopt::stab
{

namespace
{

/// One parse of one library file, kept for the raw defs.
struct LibraryFile
{
  std::filesystem::path path {};
  JsonModelFile doc {};
};

/// The process-wide holder: the files (raw defs) and the loader over
/// the same tree.  Heap-allocated and never freed — the lifetime of
/// the constexpr tables it replaces; the CompiledGraph views of the
/// registry-built devices point into `loader`.
struct BundledLibrary
{
  std::vector<std::unique_ptr<LibraryFile>> files {};
  /// model name -> raw def (the docs live in `files`)
  std::map<std::string, const JsonModelDef*, std::less<>> by_name {};
  std::unique_ptr<ModelLoader> loader {};
  std::string error {};

  [[nodiscard]] bool failed() const noexcept { return !error.empty(); }
};

[[nodiscard]] BundledLibrary& holder()
{
  static BundledLibrary h = []
  {
    BundledLibrary out;
    const auto dir = default_library_dir();
    if (!dir) {
      out.error = dir.error();
      return out;
    }
    auto files = library_files(*dir);
    if (!files) {
      out.error = files.error();
      return out;
    }
    try {
      for (const auto& f : *files) {
        auto lf = std::make_unique<LibraryFile>();
        lf->path = f;
        const auto text = gtopt::read_text_file(f);
        if (!text) {
          out.error = text.error();
          return out;
        }
        auto doc = parse_model_file(f.string(), *text);
        if (!doc) {
          // the plain parser's message when it refuses the text as well
          std::ignore = daw::json::from_json<JsonModelFile>(*text);
          out.error = std::format("{}: {}", f.string(), doc.error());
          return out;
        }
        lf->doc = std::move(*doc);
        for (const auto& def : lf->doc.model_array) {
          const auto [it, inserted] =
              out.by_name.emplace(def.model, &def);
          (void) it;
          if (!inserted) {
            out.error = std::format(
                "{}: duplicate model '{}' (also in another file)",
                f.string(),
                def.model);
            return out;
          }
        }
        out.files.push_back(std::move(lf));
      }
    } catch (const std::exception& e) {
      out.error = e.what();
      return out;
    }
    out.loader = std::make_unique<ModelLoader>();
    for (const auto& lf : out.files) {
      const auto source = lf->path.string();
      if (auto r = out.loader->load_models(source, lf->doc); !r) {
        out.error = std::format("{}: {}", source, r.error());
        break;
      }
    }
    return out;
  }();
  return h;
}

}  // namespace

std::expected<std::filesystem::path, std::string> default_library_dir()
{
  if (const auto* env = std::getenv("GTOPT_STAB_LIBRARY");
      env != nullptr && *env != '\0')
  {
    return std::filesystem::path {env};
  }
#ifdef GTOPT_DYN_LIBRARY_DIR
  return std::filesystem::path {GTOPT_DYN_LIBRARY_DIR};
#else
  return std::unexpected(
      "the model library was not found: set GTOPT_STAB_LIBRARY to the "
      "library directory (library/models)");
#endif
}

std::expected<std::vector<std::filesystem::path>, std::string> library_files(
    const std::filesystem::path& dir)
{
  std::error_code ec;
  if (!std::filesystem::is_directory(dir, ec)) {
    return std::unexpected(
        std::format("{}: not a directory", dir.string()));
  }
  std::vector<std::filesystem::path> files;
  for (const auto& entry :
       std::filesystem::recursive_directory_iterator(dir, ec))
  {
    if (entry.is_regular_file() && entry.path().extension() == ".json") {
      files.push_back(entry.path());
    }
  }
  if (ec) {
    return std::unexpected(
        std::format("{}: scan failed: {}", dir.string(), ec.message()));
  }
  std::ranges::sort(files);
  return files;
}

std::expected<ModelLoader*, std::string> bundled_library()
{
  auto& h = holder();
  if (h.failed()) {
    return std::unexpected(h.error);
  }
  return h.loader.get();
}

const JsonModelDef* library_model_def(std::string_view name)
{
  auto& h = holder();
  if (h.failed()) {
    return nullptr;
  }
  const auto it = h.by_name.find(name);
  return it == h.by_name.end() ? nullptr : it->second;
}

std::vector<std::string_view> bundled_model_names()
{
  auto& h = holder();
  std::vector<std::string_view> out;
  if (h.failed()) {
    return out;
  }
  out.reserve(h.by_name.size());
  for (const auto& [name, _] : h.by_name) {
    out.push_back(name);
  }
  return out;
}

}  // namespace gtopt::stab
