#!/usr/bin/env bash
# Build the documentation once per page, each page alone: the page under test runs its
# code, every other page is built in draft mode (a `Draft = true` `@meta` block put at its
# top — below the frontmatter when the page carries one, so its VitePress layout holds).
# A failing page is then easy to find, and its time is its own.
#
# The build runs in a copy of the repository, a git worktree in docs/build-pages/tree/: the
# commit checked out here, with the uncommitted changes and the untracked files of this
# checkout, and its git-ignored Manifest.toml files. The pages of this checkout are never
# touched, and another build here (docs/preview.sh, make.jl) can run at the same time. The
# copy is kept between runs, so its package is compiled and its npm packages installed once;
# only one build-pages.sh runs at a time.
#
# Usage, from anywhere:
#
#   docs/build-pages.sh [PAGE ...]      build each given page alone — a path relative to
#                                       docs/src/ (guide/get.md), a file name (get.md) or
#                                       the same without extension; default: every tracked
#                                       page of docs/src/ that has @example/@repl/@eval/@setup
#                                       blocks
#   docs/build-pages.sh --check         build once with every page in draft,
#                                       DOCS_DRAFT=true DOCS_CHECK=true: no code runs, a
#                                       broken reference fails the build, the exit code is
#                                       the build's.
#
# The output of each build goes to docs/build-pages/<page>.log, the page as built to
# docs/build-pages/<page>.md, and a summary line per page to docs/build-pages/summary.txt:
# exit code, time, the number of lines of the log that report a problem (an error, a
# warning, a block that failed to run), and the number of errors the page shows (an error in
# a @repl block is printed in the page and does not fail the build). The site of the last
# build is in docs/build-pages/tree/docs/build/1.
#
# The generated pages (docs/src/problems/, the gallery, the status page) are not sources:
# the script only puts in draft pages tracked by git, by adding a `Draft = true` `@meta`
# block to them in the copy. `docs/build-pages/` is git-ignored.

set -euo pipefail

DOCS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(dirname "$DOCS_DIR")"
OUT="$DOCS_DIR/build-pages"
TREE="$OUT/tree"          # the copy the build runs in
SRC="$TREE/docs/src"
LOCK="$OUT/tree.lock"

DRAFT_HEADER='```@meta
Draft = true
```'

pages() { # every hand-written page, as a path relative to docs/src/ (generated pages are not tracked)
    git -C "$TREE" ls-files 'docs/src/*.md' | sed 's|^docs/src/||'
}

has_frontmatter() { # a page that opens with a VitePress frontmatter @raw block
    [ "$(head -n 1 "$1")" = '```@raw html' ] && [ "$(sed -n '2p' "$1")" = "---" ]
}

raw_block_end() { # the line number of the opening @raw block's closing fence
    awk 'NR>1 && $0=="```" {print NR; exit}' "$1"
}

to_draft() {
    if has_frontmatter "$1"; then
        local end
        end=$(raw_block_end "$1")
        { head -n "$end" "$1"; printf '%s\n\n' "$DRAFT_HEADER"; tail -n "+$((end+1))" "$1"; } \
            > "$1.tmp" && mv "$1.tmp" "$1"
    else
        { printf '%s\n\n' "$DRAFT_HEADER"; cat "$1"; } > "$1.tmp" && mv "$1.tmp" "$1"
    fi
}

from_draft() { # remove the block added by to_draft, and nothing else
    local f end
    while IFS= read -r f; do
        f="$SRC/$f"
        if [ "$(head -n 3 "$f")" = "$DRAFT_HEADER" ]; then
            tail -n +5 "$f" > "$f.tmp" && mv "$f.tmp" "$f"
        elif has_frontmatter "$f"; then
            end=$(raw_block_end "$f")
            if [ "$(sed -n "$((end+1)),$((end+3))p" "$f")" = "$DRAFT_HEADER" ]; then
                sed "$((end+1)),$((end+4))d" "$f" > "$f.tmp" && mv "$f.tmp" "$f"
            fi
        fi
    done < <(pages)
}
mkdir -p "$OUT"
if ! mkdir "$LOCK" 2>/dev/null; then
    echo "another build-pages.sh is running (or was killed: then remove $LOCK)" >&2
    exit 1
fi
trap 'rmdir "$LOCK"' EXIT

sync_tree() { # the copy: this checkout as it is now, uncommitted changes included
    [ -e "$TREE/.git" ] || git -C "$REPO_DIR" worktree add --quiet --detach "$TREE" HEAD
    git -C "$TREE" checkout --quiet --force --detach "$(git -C "$REPO_DIR" rev-parse HEAD)"
    git -C "$TREE" clean -fdq # untracked files of a previous run; ignored ones (caches) stay
    local patch="$OUT/tree.patch"
    git -C "$REPO_DIR" diff HEAD --binary > "$patch"
    [ -s "$patch" ] && git -C "$TREE" apply "$patch"
    git -C "$REPO_DIR" ls-files --others --exclude-standard -z \
        | rsync -a --from0 --files-from=- "$REPO_DIR/" "$TREE/"
    local f
    for f in Manifest.toml docs/Manifest.toml; do
        [ -f "$REPO_DIR/$f" ] && cp "$REPO_DIR/$f" "$TREE/$f"
    done
    return 0
}
sync_tree

if [ "${1:-}" = "--check" ]; then
    cd "$TREE"
    DOCS_DRAFT=true DOCS_CHECK=true julia --project=docs docs/make.jl
    exit $?
fi

resolve_page() { # guide/get.md, guide/get, get.md or get -> guide/get.md
    local rel="${1#$SRC/}"
    rel="${rel#docs/src/}"
    rel="${rel%.md}.md"
    if [ -f "$SRC/$rel" ]; then
        printf '%s' "$rel"
    else
        pages \
            | { grep -E "(^|/)${rel}\$" || true; } | head -1
    fi
}

if [ $# -gt 0 ]; then
    PAGES=()
    for arg in "$@"; do
        page="$(resolve_page "$arg")"
        if [ -z "$page" ]; then
            echo "no page matching '$arg' under docs/src/" >&2
            exit 1
        fi
        PAGES+=("$page")
    done
else
    PAGES=()
    while IFS= read -r f; do
        PAGES+=("${f#docs/src/}")
    done < <(git -C "$TREE" grep -l -E '^```@(example|repl|eval|setup)' -- 'docs/src/*.md')
fi

if [ ${#PAGES[@]} -eq 0 ]; then
    echo "no pages to build" >&2
    exit 1
fi

: > "$OUT/summary.txt"
cd "$TREE"
for page in "${PAGES[@]}"; do
    from_draft
    while IFS= read -r f; do
        [ "$f" = "$page" ] && continue
        to_draft "$SRC/$f"
    done < <(pages)
    log="$OUT/$(echo "${page%.md}" | tr '/' '-').log"
    start=$(date +%s)
    rc=0
    julia --project=docs docs/make.jl > "$log" 2>&1 || rc=$?
    problems=$(grep -cE 'failed to run|Error|ERROR|Warning' "$log" || true)
    # An error in a @repl block is printed in the page, it does not fail the build: keep
    # the page as built and count the errors it shows.
    built="$OUT/$(echo "${page%.md}" | tr '/' '-').md"
    cp "$TREE/docs/build/.documenter/$page" "$built" 2>/dev/null || : > "$built"
    shown=$(grep -cE '^(julia> )?ERROR:' "$built" || true)
    line="$page  exit=$rc  time=$(( $(date +%s) - start ))s  problem-lines=$problems  shown-errors=$shown"
    echo "$line" | tee -a "$OUT/summary.txt"
done
echo "site of the last build: $TREE/docs/build/1"
