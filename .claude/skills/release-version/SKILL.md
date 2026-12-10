---
name: release-version
description: Prepare the files for a PJ4 plugin release in plotjuggler-drone: bump manifest.json, move CHANGELOG [Unreleased] to the new version, update the root README version table, then build and validate. Use when the user wants to release or bump a PJ4 plugin. Does not commit, push, tag or publish.
disable-model-invocation: true
argument-hint: <plugin_dir> <version>   e.g. data_load_ardupilot 1.4.0
---

# release-version

Prepares the working tree for a release PR of one PJ4 plugin. Arguments: `<plugin_dir> <version>`, for example
`data_load_ardupilot 1.4.0`. If either is missing, ask for it.

**Scope.** This skill edits files and runs the build and validation. It does **not** commit, push, open the PR, create
a tag or write release notes. PJ3 releases (`pj3-vX.Y.Z`, versions in `vcpkg.json`) are out of scope.

## How a release works in this repo

1. A PR titled `doc(<scope>): release pj4 <plugin_dir> v<version>` changes three things: the plugin's
   `manifest.json` version, its `CHANGELOG.md`, and the version cell of the root `README.md` table
   (see `git show 1c56cda` and `git show d968dc2` for real examples).
2. After the PR is merged, the user tags the merge commit `<plugin_dir>/v<version>`. Pushing the tag runs
   `.github/workflows/release-pj4.yaml`, which builds, verifies the tag against the manifest and the binary, and
   publishes the ZIPs. Release notes are written by hand by the user.

## Steps

All paths are relative to the repo root; `<p>` is `<plugin_dir>`.

### 1. Check before touching anything

- `pj4/plugins/<p>/manifest.json` exists. Stop with a clear message otherwise.
- `<version>` is SemVer `X.Y.Z` (no `v` prefix, no leading zeros) and is greater than the current
  `manifest.json` version. A first release of a new plugin may equal the current version; say so explicitly.
- `git tag -l "<p>/v<version>"` is empty; the tag must not exist yet.
- `git status --short` shows no unrelated changes. If the tree is dirty, tell the user which files and ask before
  continuing.
- `pj4/plugins/<p>/CHANGELOG.md` has content under `## [Unreleased]`. If it is empty, stop: there is nothing to
  release, and writing the changelog is the user's call, not yours to invent.

### 2. Edit the files

1. `pj4/plugins/<p>/manifest.json`: set `"version"` to `<version>`. Change nothing else.
2. `pj4/plugins/<p>/CHANGELOG.md`: keep an empty `## [Unreleased]` heading and insert
   `## [<version>] - <today>` directly under it, moving the existing unreleased entries below the new heading
   unchanged. Get the date with `date +%F`; do not guess it.
3. Root `README.md`: in the plugin table row for this plugin, set the PJ4 cell to
   `[v<version>](https://github.com/RickyWu18/plotjuggler-drone/releases/tag/<p>/v<version>)`. Do not touch the PJ3
   cell. If the plugin has no row yet (first release), add one in the same format as its neighbours and tell the
   user.
4. Search for the old version string in `pj4/plugins/<p>/` and `README.md`
   (`grep -rn "<old version>"`). Report other hits (for example a plugin README) but do not edit them without
   asking; many are unrelated numbers.

Use the editing tools for these changes; do not rewrite whole files with a script.

### 3. Build and validate

From `pj4/`:

```bash
./build.sh --package <p>
```

This rebuilds the plugin (the manifest is compiled into the binary), then runs `validate-manifest`,
`verify-version-consistency` and `validate-distribution-package` from `scripts/release_tools.py`. It must end with
`PASSED: All validations successful`. Report any failure verbatim and stop; do not work around it. Also run
`./test.sh` if the plugin has tests.

Do not leave `dist/` or `build/` changes in the report; both are ignored by git.

### 4. Hand over

Print:

- a summary of the three edited files (a `git diff --stat`),
- the suggested commit and PR title: `doc(<scope>): release pj4 <p> v<version>`, where `<scope>` is the short name
  used by earlier release commits (`git log --grep "release pj4" --oneline`),
- the remaining manual steps, in this order: commit and open the PR (the `generate-pr` skill can draft it), merge
  it, tag the merge commit `<p>/v<version>` and push the tag, then write the release notes on the GitHub Release.

State plainly that nothing was committed or tagged.
