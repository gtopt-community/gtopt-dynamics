/* SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial */
/*
 * oracle_c_client.c: a minimal C client of the stability oracle
 * (docs/stability-env.md §8): compiled as C99 against gtopt's
 * oracle_plugin.h alone, it dlopen()s the plugin, refuses options of
 * another ABI, creates an env from the case's file set, solves one
 * contingency (a generator trip) and destroys it.  Exit 0 on success.
 *
 *   oracle_c_client <plugin.so> <network.json> <dynamic.json>
 */
#include <dlfcn.h>
#include <gtopt/oracle_plugin.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char** argv)
{
  if (argc != 4) {
    fprintf(
        stderr, "usage: %s <plugin.so> <network.json> <dyn.json>\n", argv[0]);
    return 2;
  }
  void* h = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
  if (h == NULL) {
    fprintf(stderr, "dlopen: %s\n", dlerror());
    return 1;
  }
  gtopt_oracle_entry entry = NULL;
  void* sym = dlsym(h, "gtopt_oracle_stability_v1");
  memcpy(&entry, &sym, sizeof(entry));
  if (entry == NULL) {
    fprintf(stderr, "no gtopt_oracle_stability_v1\n");
    return 1;
  }
  const gtopt_oracle_ops* ops = entry();
  if (ops == NULL || ops->abi != GTOPT_ORACLE_ABI) {
    fprintf(stderr, "ABI mismatch\n");
    return 1;
  }
  const char* files[2] = {argv[2], argv[3]};
  gtopt_oracle_options o;
  gtopt_oracle_options_init(&o);
  char err[512] = {0};
  void* env = NULL;
  /* options of another ABI: refused */
  o.abi = GTOPT_ORACLE_ABI + 1;
  if (ops->create(files, 2, &o, &env, err, sizeof err) != GTOPT_ORACLE_E_ABI
      || env != NULL)
  {
    fprintf(stderr, "ABI mismatch not refused\n");
    return 1;
  }
  o.abi = GTOPT_ORACLE_ABI;
  gtopt_oracle_status s = ops->create(files, 2, &o, &env, err, sizeof err);
  if (s != GTOPT_ORACLE_OK) {
    fprintf(stderr, "create: %d %s\n", (int)s, err);
    return 1;
  }
  int32_t g = -1;
  if (ops->lookup(env, GTOPT_ORACLE_GENERATOR, 1, &g) != GTOPT_ORACLE_OK) {
    fprintf(stderr, "lookup failed\n");
    return 1;
  }
  gtopt_oracle_event trip;
  memset(&trip, 0, sizeof trip);
  trip.type = GTOPT_ORACLE_EV_GENERATOR_TRIP;
  trip.t = 1.0;
  trip.uid = 1;
  gtopt_oracle_contingency c;
  c.events = &trip;
  c.n_events = 1;
  gtopt_oracle_solve_options so;
  gtopt_oracle_solve_options_init(&so);
  so.t_end = 5.0;
  gtopt_oracle_result r;
  memset(&r, 0, sizeof r);
  s = ops->solve(env, &c, 1, &so, &r, err, sizeof err);
  if (s != GTOPT_ORACLE_OK) {
    fprintf(stderr, "solve: %d %s\n", (int)s, err);
    return 1;
  }
  printf(
      "ORACLE_C_CLIENT %s: stable %d nadir %.6f Hz (contingency %d, "
      "t %.3f s) angle %.6f rad tripped %.1f MW steps %lld "
      "workspace %zu B\n",
      ops->version(),
      (int)r.stable,
      r.nadir.value,
      (int)r.nadir.contingency,
      r.nadir.t,
      r.angle.value,
      r.tripped_mw,
      (long long)r.steps,
      ops->workspace_bytes(env));
  ops->destroy(env);
  /* handles are never dlclose()d (gtopt's rule) */
  return r.tripped_mw > 0.0 && isfinite(r.nadir.value) && g >= 0 ? 0 : 1;
}
