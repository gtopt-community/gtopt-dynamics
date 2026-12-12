// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The mark of a run NOT COHERENT with its case: started from an operating
 * point whose network fingerprint differs (or could not be verified), on
 * the user's "run anyway" (docs/gtopt-integration.md §4.3).  Every verdict,
 * plot and export of such a run carries it.
 */

export function NotCoherentBadge({ reason, compact = false }: { reason: string | null | undefined; compact?: boolean }) {
  if (!reason) return null;
  return (
    <span className={`nc-badge${compact ? " compact" : ""}`} role="status" title={reason} aria-label={`NOT COHERENT with case: ${reason}`}>
      NOT COHERENT with case
    </span>
  );
}
