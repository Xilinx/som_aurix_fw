#!/usr/bin/env python3
"""
release_guard.py - fail a *release* build unless it is reproducible and tagged.

A production image must be built from a clean, identifiable, tagged tree so the
fingerprint it reports can be trusted.  This guard is invoked by the `release`
build target (NOT by ordinary dev builds) and refuses to proceed when:

  1. the working tree is dirty   (uncommitted / untracked changes -> "-dirty"),
  2. the commit SHA is unknown   (not a git checkout),
  3. HEAD is not tagged          (no release tag to pin the image to),
  4. the git tag does not match  FW_VERSION_SEMVER in Version.h.

Exit status: 0 = OK to release, non-zero = build must stop.

Usage:
  release_guard.py [--repo .] [--version-header Src/AppSw/Main/Version.h]
                   [--allow-dirty] [--no-require-tag]
"""

import argparse
import re
import subprocess
import sys


def _git(repo, args, default=""):
    try:
        out = subprocess.check_output(["git", "-C", repo] + args,
                                      stderr=subprocess.DEVNULL)
        return out.decode("utf-8", "replace").strip()
    except Exception:
        return default


def _semver_from_header(path):
    """Reconstruct 'vX.Y<suffix>' from the FW_VERSION_* macros in Version.h."""
    txt = open(path, "r", encoding="utf-8").read()

    def macro(name):
        m = re.search(r'#define[ \t]+%s[ \t]+(.+)' % name, txt)
        return m.group(1).strip() if m else None

    major = macro("FW_VERSION_MAJOR")
    minor = macro("FW_VERSION_MINOR")
    suffix = macro("FW_VERSION_SUFFIX")
    if major is None or minor is None:
        raise SystemExit("release_guard: FW_VERSION_MAJOR/MINOR not found in %s" % path)
    major = re.sub(r'[uU]$', '', major)                 # 0u -> 0
    minor = re.sub(r'[uU]$', '', minor)
    suffix = (suffix or '""').strip().strip('"')        # "-rc" -> -rc
    return "v%s.%s%s" % (major, minor, suffix)


def _norm_tag(t):
    return t.strip().lstrip("vV")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default=".")
    ap.add_argument("--version-header", default="Src/AppSw/Main/Version.h")
    ap.add_argument("--allow-dirty", action="store_true",
                    help="downgrade the dirty-tree check to a warning")
    ap.add_argument("--no-require-tag", action="store_true",
                    help="skip the HEAD-must-be-tagged / tag==version checks")
    a = ap.parse_args()

    errors = []
    semver = _semver_from_header(a.version_header)

    # 1. clean working tree
    dirty = _git(a.repo, ["status", "--porcelain"])
    if dirty:
        msg = "working tree is dirty (uncommitted/untracked changes) -> image would be '-dirty'"
        (print("  WARN: " + msg) if a.allow_dirty else errors.append(msg))

    # 2. known SHA
    sha = _git(a.repo, ["rev-parse", "--short=7", "HEAD"], "")
    if not sha:
        errors.append("commit SHA is unknown (not a git checkout)")

    # 3 + 4. tagged, and tag matches the header version
    if not a.no_require_tag:
        tag = _git(a.repo, ["describe", "--tags", "--exact-match", "HEAD"], "")
        if not tag:
            errors.append("HEAD is not tagged; expected a release tag '%s'" % semver)
        elif _norm_tag(tag) != _norm_tag(semver):
            errors.append("git tag '%s' != Version.h version '%s'" % (tag, semver))

    print("release_guard: version=%s sha=%s%s" %
          (semver, sha or "unknown", "-dirty" if dirty else ""))
    if errors:
        print("RELEASE BLOCKED:")
        for e in errors:
            print("  - " + e)
        return 1
    print("RELEASE OK: clean, tagged, version matches.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
