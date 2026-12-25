// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      oracle_entry.cpp
 * @brief     The entry point of libgtopt_oracle_stability.so
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * gtopt loads the plugin with `load_oracle_plugin("stability")`
 * (gtopt/oracle_plugin.hpp: PluginLoader<StabilityOracleKind>); the
 * table is the library's (`gtopt::stab::oracle_ops_table`).  Built with
 * hidden visibility and the static libraries' symbols excluded: this
 * and `gtopt_plugin_build_tag` are the only exports.
 */

#include <gtopt/oracle_plugin.h>
#include <gtopt_stability/oracle_plugin.hpp>

extern "C"
{
__attribute__((visibility("default"))) const gtopt_oracle_ops*
gtopt_oracle_stability_v1()  // NOLINT
{
  return gtopt::stab::oracle_ops_table();
}
}
