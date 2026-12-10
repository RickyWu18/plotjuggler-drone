---
name: generate-pr
description: Draft the title and body of a pull request for the current branch of plotjuggler-drone, following .github/PULL_REQUEST_TEMPLATE.md and the repo's commit-title style. Use when the user asks to write, generate or draft a PR description or title. Only prints text; never pushes or creates the PR.
---

# generate-pr

Produce a PR title and body for the current branch. **Output text only.** Do not push, do not run
`gh pr create`, do not edit files. The user pastes the result or creates the PR themselves.

## 1. Gather the change

Base branch is `master`.

```bash
git branch --show-current
git log master..HEAD --format='%h %s%n%b'
git diff master...HEAD --stat
```

Read the diff itself (`git diff master...HEAD -- <path>`) for the files that matter; the stat alone does not say
*why* something changed. If the branch has no commits ahead of `master`, say so and stop.

## 2. Title

Format: `type(scope): description`, English, imperative, lower-case start, no trailing period, at most ~72 characters.
Do not add a PR number; GitHub appends `(#N)` on squash merge.

- `type`: `feat`, `fix`, `refactor`, `docs`, `build`, `ci`, `chore`. History also uses `doc` for release PRs
  (`doc(ardupilot): release pj4 ...`); keep that only for release PRs.
- `scope`: the short plugin name used in history (`ardupilot`, `mavlink`, `trajectory`), or `pj4` / `pj3` / `core` /
  `ci` for work that is not one plugin. Check `git log --oneline -30` when unsure.
- One PR, one type. If the diff mixes unrelated things, say so and suggest splitting instead of inventing a vague
  title.

## 3. Body

Read `.github/PULL_REQUEST_TEMPLATE.md` at run time and keep its sections, order and headings exactly; do not rely
on a remembered copy, the template changes (a plugin was added to it in the past). Fill it like this:

- **Summary**: one or two sentences, why first, then what. Not a file list.
- **Target PlotJuggler version**: tick from the touched paths: `pj3/` -> PJ3, `pj4/` -> PJ4, `core/`, `3rdparty/`,
  `docs/`, root files -> Both / shared. Tick every box that applies.
- **Plugin(s) affected**: map paths to boxes: `data_stream_mavlink` / `DataStreamMavlink` -> DataStreamMavlink,
  `data_load_ardupilot` / `DataLoadArdupilot` -> DataLoadArdupilot, `toolbox_trajectory_creator` ->
  ToolboxTrajectoryCreator, build scripts / CI / `core/` -> Shared / build / CI, a new directory under
  `pj4/plugins/` or `pj3/` -> New plugin. If the template has a box for a plugin not listed here, map it by name.
- **Type of change**: tick exactly the type used in the title (`feat`, `fix`, `refactor`, `docs`, `build`; `ci` and
  `chore` go under `build`).
- **Breaking changes**: only if API, series naming or file format changes for existing users. Otherwise delete the
  whole section, as the template comment says.
- **Testing**: list only what was actually run and observed, taken from the conversation or the commit messages
  (for example `./build.sh --package` passed, `./test.sh` 3/3). If nothing is known, leave a clear placeholder
  line asking the user to fill it in. Never invent test results.

Leave unticked boxes in the template as `- [ ]`.

## 4. Output

Print two blocks the user can copy: the title in a one-line code block, then the body in a markdown code block.
Add at most two lines after them for anything you could not determine (for example missing test info or a diff that
looks like it should be split).
