#!/usr/bin/env bash
set -euo pipefail

# Require a news fragment when src/ changes. Fragments live in changelog.d/
# and are folded into CHANGELOG.md by towncrier at release time.

BASE_REF=$(jq -r .pull_request.base.ref < "$GITHUB_EVENT_PATH")

if [[ -z "$BASE_REF" || "$BASE_REF" == "null" ]]; then
  echo "Could not determine base ref from GITHUB_EVENT_PATH. Skipping check."
  exit 0
fi

DIFF_RANGE="origin/$BASE_REF...HEAD"

if ! diff_names=$(git diff --name-only "$DIFF_RANGE" 2>/dev/null); then
  echo "⚠️ Could not diff $DIFF_RANGE"
  exit 1
fi

if ! grep -q "^src/" <<<"$diff_names"; then
  echo "ℹ️  No files changed in src/. Skipping changelog fragment check."
  exit 0
fi

valid_name() {
  python3 -c '
import re, sys
name = sys.argv[1]
pattern = re.compile(
    r"^(?:\+[A-Za-z0-9][A-Za-z0-9_-]*|\d+(?:\.\d+)*)"
    r"\.(?:enhancement|changed|fixed|removed)(?:\.\d+)?(?:\.md)?$"
)
sys.exit(0 if pattern.match(name) else 1)
' "$1"
}

fragments=()
invalid=()
if ! fragment_names=$(git diff --name-only --diff-filter=AM "$DIFF_RANGE" -- changelog.d 2>/dev/null); then
  echo "⚠️ Could not diff changelog.d for $DIFF_RANGE"
  exit 1
fi
while IFS= read -r path; do
  [[ -z "$path" ]] && continue
  base=$(basename "$path")
  if [[ "$base" == ".gitkeep" || "$base" == "template.md" ]]; then
    continue
  fi
  if valid_name "$base"; then
    fragments+=("$path")
  else
    invalid+=("$path")
  fi
done <<<"$fragment_names"

if [[ ${#invalid[@]} -gt 0 ]]; then
  echo "⚠️ Invalid changelog fragment name"
  echo
  echo "These files in changelog.d/ will not be picked up by towncrier:"
  printf '  %s\n' "${invalid[@]}"
  echo
  echo "Name a fragment <issue>.<type>.md or +<slug>.<type>.md."
  echo "The type is enhancement, changed, fixed, or removed."
  echo
  echo "(Checked diff range: $DIFF_RANGE)"
  exit 1
fi

if [[ ${#fragments[@]} -eq 0 ]]; then
  echo "⚠️ Missing changelog fragment"
  echo
  echo "Since you've modified files in src/, add a news fragment under changelog.d/."
  echo "Do not edit CHANGELOG.md in a feature change. Towncrier folds fragments in at release."
  echo
  echo "Example:"
  echo "  python3 -m towncrier create 912.fixed --content \"Probe crash detection no longer stalls the machine\""
  echo
  echo "(Checked diff range: $DIFF_RANGE)"
  exit 1
fi

bad_content=()
for path in "${fragments[@]}"; do
  if [[ ! -f "$path" ]] || ! grep -q '[^[:space:]]' "$path"; then
    bad_content+=("$path (empty)")
    continue
  fi
  if grep -qE '^[[:space:]]*(-[[:space:]]*)?(Enhancement|Changed|Change|Fixed|Removed)[[:space:]]*:' "$path"; then
    bad_content+=("$path (write the description only; towncrier adds the type prefix)")
  fi
done

if [[ ${#bad_content[@]} -gt 0 ]]; then
  echo "⚠️ Changelog fragment content needs a change"
  echo
  printf '  %s\n' "${bad_content[@]}"
  echo
  echo "A fixed fragment containing:"
  echo "  Probe crash detection no longer stalls the machine"
  echo "is rendered as:"
  echo "  - Fixed: Probe crash detection no longer stalls the machine"
  echo
  echo "(Checked diff range: $DIFF_RANGE)"
  exit 1
fi

echo "✅ Changelog fragment found."
echo "Files changed in src/. Checked diff range: $DIFF_RANGE"
printf '  %s\n' "${fragments[@]}"
