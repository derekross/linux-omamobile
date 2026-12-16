#!/data/data/com.termux/files/usr/bin/bash
set -Eeuo pipefail
umask 077
export LC_ALL=C TZ=UTC

die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

[[ $# -eq 1 ]] || die "Usage: rollback.sh COMMIT"
TARGET="$1"
ROOT="$(git rev-parse --show-toplevel 2>/dev/null)" ||
  die "Not inside a Git checkout"
cd "$ROOT"

BRANCH="$(git branch --show-current)"
[[ -n "$BRANCH" ]] || die "Detached HEAD; refusing rollback"
git cat-file -e "$TARGET^{commit}" 2>/dev/null ||
  die "Unknown commit: $TARGET"

# Preserve unrelated work. A rollback is never allowed over a dirty tree.
[[ -z "$(git status --porcelain)" ]] ||
  die "Working tree is not clean; archive or commit changes first"

CURRENT="$(git rev-parse HEAD)"
[[ "$CURRENT" != "$TARGET" ]] ||
  die "Target is current HEAD; nothing to revert"

git merge-base --is-ancestor "$TARGET" "$CURRENT" ||
  die "Target is not an ancestor of current HEAD"

printf 'ROLLBACK MODE: GIT REVERT (NON-DESTRUCTIVE)\n'
printf 'BRANCH: %s\nCURRENT: %s\nTARGET: %s\n' \
  "$BRANCH" "$CURRENT" "$TARGET"
printf 'A new inverse commit will be created; no reset or force-push.\n'

git revert --no-edit "$TARGET"

printf 'ROLLBACK COMMIT: %s\n' "$(git rev-parse HEAD)"
printf 'NEXT: inspect the change, then synchronize this branch normally.\n'
