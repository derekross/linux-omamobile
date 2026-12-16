#!/data/data/com.termux/files/usr/bin/bash
set -Eeuo pipefail
umask 077

REPOS=(
  "$HOME/husky-gsc-integration|main"
  "$HOME/mikethi-linux-omamobile|omamobile"
  "$HOME/omamobile-gsc-github-work/repo|work/husky-gsc-integration-20261215"
  "$HOME/husky-ufs-online-20261210T081133Z/sources/omamobile|test/omarchy-reboot-coordinator-policy-20261214T052108Z"
)

echo "MODE: FOUR-REPOSITORY RECOVERY EXCLUSION IMPLEMENTATION AUDIT"
date -u
echo "TARGET EXCLUSION: .recovery/**"
echo "REPOSITORY MODIFICATIONS: NONE"
echo "NETWORK OPERATIONS: NONE"
echo

for entry in "${REPOS[@]}"; do
  IFS='|' read -r repo branch <<< "$entry"

  echo
  echo "################################################################"
  echo "REPOSITORY: $repo"
  echo "EXPECTED BRANCH: $branch"
  echo "################################################################"

  if [[ ! -d "$repo/.git" ]]; then
    echo "STATUS: MISSING CHECKOUT"
    continue
  fi

  actual_branch="$(git -C "$repo" branch --show-current)"
  head="$(git -C "$repo" rev-parse HEAD)"

  echo "ACTUAL_BRANCH: $actual_branch"
  echo "HEAD: $head"

  if [[ "$actual_branch" != "$branch" ]]; then
    echo "WARNING: BRANCH MISMATCH"
  fi

  echo
  echo "===== TRACKED CANDIDATE FILES ====="

  git -C "$repo" ls-files |
    grep -Ei '(^|/)(test|tests|scripts|tools|build|ci|\.github)(/|$)|(^|/)(Makefile|CMakeLists\.txt)$|source.family|source_family|mismatch|discover|verify|check|scan|manifest|package' \
    || true

  echo
  echo "===== FILE ENUMERATION AND DISCOVERY IMPLEMENTATIONS ====="

  git -C "$repo" grep -n -I -E \
    'git[[:space:]]+ls-files|find[[:space:]]|grep[[:space:]].*(-R|-r)|rglob|glob\(|os\.walk|Path\(.*rglob|walkdir|fd[[:space:]]|rg[[:space:]]|ripgrep|test/all|test discovery' \
    -- ':!*.md' ':!.recovery/**' \
    || true

  echo
  echo "===== SOURCE FAMILY AND MISMATCH CHECKS ====="

  git -C "$repo" grep -n -I -E \
    'source.family|source_family|mismatch|compare.*source|source.*compare|expected.*file|unexpected.*file|missing.*file|inventory|file.list|manifest' \
    -- ':!*.md' ':!.recovery/**' \
    || true

  echo
  echo "===== TEST DISCOVERY AND TEST RUNNERS ====="

  git -C "$repo" grep -n -I -E \
    'test/all|test\.sh|run.*test|find.*test|discover.*test|test.*discover|pytest|unittest|bats|shellcheck' \
    -- ':!*.md' ':!.recovery/**' \
    || true

  echo
  echo "===== BUILD AND PACKAGE INPUT ENUMERATION ====="

  git -C "$repo" grep -n -I -E \
    'package|build|install|copy|cp[[:space:]]|tar[[:space:]]|zip[[:space:]]|rsync|source_files|filegroups|srcs:|glob\(|filegroup|PRODUCT_PACKAGES' \
    -- ':!*.md' ':!.recovery/**' \
    || true

  echo
  echo "===== EXISTING RECOVERY EXCLUSION ENFORCEMENT ====="

  git -C "$repo" grep -n -I -E \
    '\.recovery|recovery/\*\*|recovery.*exclude|exclude.*recovery|prune.*recovery' \
    -- ':!*.md' ':!.recovery/**' \
    || true

  echo
  echo "===== TRACKED EXECUTABLE AND SCRIPT INVENTORY ====="

  git -C "$repo" ls-files -s |
    awk '$1 == "100755" {print $4}' |
    grep -Ev '^\.recovery/' || true

  echo
  echo "===== RELEVANT TRACKED FILE CHECKSUMS ====="

  git -C "$repo" ls-files -z |
  while IFS= read -r -d '' file; do
    case "$file" in
      .recovery/*|*.md|*.png|*.jpg|*.jpeg|*.webp|*.pdf|*.zip|*.jar|*.apk|*.img|*.bin)
        continue
        ;;
    esac

    case "$file" in
      *.sh|*.bash|*.py|*.mk|Makefile|*.bp|*.bzl|*.cmake|\
      CMakeLists.txt|*.yaml|*.yml|*.toml|*.json)
        if [[ -f "$repo/$file" ]]; then
          sha256sum "$repo/$file"
        fi
        ;;
    esac
  done

  echo
  echo "===== WORKTREE STATUS ====="
  git -C "$repo" status --short

  echo
  echo "===== END REPOSITORY ====="
done

echo
echo "################################################################"
echo "AUDIT COMPLETE"
echo "NO SOURCE FILES MODIFIED"
echo "NO COMMITS CREATED BY AUDIT"
echo "NO PUSHES PERFORMED BY AUDIT"
echo "################################################################"
