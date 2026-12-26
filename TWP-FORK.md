# TWP Fork of Klotho

This is TWP's fork of [`xpTURN/Klotho`](https://github.com/xpTURN/Klotho), consumed as the
`lib/Klotho` submodule of the TWP repo. See TWP decision **D31** and
`.kiro/specs/archive/klotho-fork-transition/`, `.kiro/specs/archive/klotho-v0.14.0-upgrade/` and `.agents/tasks/klotho-v0.19.5-upgrade/` in the TWP repo for the
full rationale.

## Baseline

- Tracks upstream **v0.19.5** (commit `0cb3d61`). Upgraded from v0.14.0 (`2242a1c`) in a single jump;
  v0.14.0 was itself upgraded from the original v0.11.0 transition baseline once all TWP-origin fixes
  had merged upstream (see below).
- `origin` = `https://github.com/StephenLujan/Klotho` (this fork, push/pull our work).
- `upstream` = `https://github.com/xpTURN/Klotho` (fetch upstream, merge).

## Branches

| Branch | Base | Purpose |
|---|---|---|
| `main` | tracks upstream | Not committed to — merge source + PR target base. (The fork's `origin/main` is still at v0.14.0; the PR branch is based on `upstream/main` instead.) |
| `twp/v0.19.5-base` | upstream v0.19.5 | v0.19.5 + this doc (the zero-source-divergence base). |
| `twp/v0.19.5-config-instance-fix` | `twp/v0.19.5-base` | **Integration branch the TWP submodule points at (local, not pushed).** `twp/v0.19.5-base` + the config-instance fix + the repacked `dist/` + `dist/.pack-stamp` + this doc. |
| `fix/config-instance-sharing` | upstream v0.19.5 (`upstream/main`) | **PR-ready branch** (local, not pushed): the one source commit only, no TWP-only noise. Not yet opened as a PR. |
| `twp/v0.14.0-base` | upstream v0.14.0 | *Retained* prior integration branch (v0.14.0 + this doc). No longer consumed. |
| `twp/v0.11.0-base` | upstream v0.11.0 | *Retained* prior integration branch (v0.11.0 + the transition-era fixes/repacks). History of the fork transition; no longer consumed. |

## Divergence from `upstream/main`

**The v0.19.5 baseline itself carries no source divergence** — every earlier TWP-origin below-adapter
fix has been merged upstream and is present natively in v0.19.5. On top of it the integration branch
`twp/v0.19.5-config-instance-fix` carries one source fix (below), which is **TWP-only until it is accepted
upstream**.

### Pending TWP-origin fix (not yet upstream)
| Branch / commit | Title | State |
|---|---|---|
| `fix/config-instance-sharing` (`df358bd`; same change as `3d4d290` on the integration branch) | give retained PlayerConfig messages their own instance | local, not pushed, no PR yet |

`MessageSerializer.Deserialize` returns one cached instance per message type. The four PlayerConfig receivers
(`ServerNetworkService`, `ServerDrivenClientService`, P2P `KlothoNetworkService`, and `KlothoSession`'s late-join
seeding) stored that instance in the engine's per-player config map, so with two or more players every entry was
the last config received. The fix adds `MessageSerializer.DeserializeDetached` (fresh instance, cache untouched)
and calls it at those four sites. Wire format unchanged; no behavior change for a single player. Tests:
`MessageSerializerMalformedTests` (3 added).

### TWP-origin fixes (all merged upstream, now native upstream)

| PR | Title | State |
|---|---|---|
| [#10](https://github.com/xpTURN/Klotho/pull/10) | guard Stop against concurrent Disconnect | MERGED |
| [#11](https://github.com/xpTURN/Klotho/pull/11) | ServerLoop: don't Environment.Exit / hook process signals when embedded | MERGED |
| [#12](https://github.com/xpTURN/Klotho/pull/12) | stop the previous manager in Listen() | MERGED |
| [#13](https://github.com/xpTURN/Klotho/pull/13) | close the remaining manager-lifetime windows | MERGED |
| [#14](https://github.com/xpTURN/Klotho/pull/14) | release the shutdown watchdog on every exit path | MERGED |

Verified present in v0.14.0's shipped `dist/` core DLL (`_stopLock` + `_ownsProcess` both in
`dist/addons/klotho/lib/xpTURN.Klotho.Runtime.dll`).

## Build model (hybrid repack — Option A, D31) — LIVE on the integration branch

TWP consumes the committed `dist/addons/klotho/lib/xpTURN.Klotho.Runtime.dll` via
`<Import Project="addons/klotho/Klotho.props" />`. On `twp/v0.19.5-base` that `dist/` is the upstream-shipped
artifact; on `twp/v0.19.5-config-instance-fix` it is a **TWP repack** of the patched source (only
`xpTURN.Klotho.Runtime.dll` and `KlothoServer.dll` changed; the generator DLLs were left as shipped because the
generator source is untouched), with `dist/.pack-stamp` recording the inputs:
```
scripts/klotho-repack.sh          # gen.sh + pack-godot-addon.sh, then writes dist/.pack-stamp
scripts/klotho-drift-check.sh     # verifies dist/ matches source (must run on Linux/LF + dotnet-on-PATH)
```
Any further edit under `Runtime/**` or the generator makes the drift check fail until `klotho-repack.sh` is
rerun and the result committed. Before merging to a base with no patch, drop `dist/.pack-stamp` along with the
repacked DLLs (restore the upstream-shipped ones).
> Caveat (unchanged from the transition): `klotho-repack.sh`/`klotho-drift-check.sh` call bare `dotnet`
> and hash source content, so they must run in an LF, `dotnet`-on-PATH environment (Linux/CI, or WSL
> with a Linux .NET SDK). A Windows checkout is CRLF and would bake false hashes.

## Merging upstream (future)

1. `git fetch upstream`
2. `git checkout main && git merge --ff-only upstream/main` (fork main tracks upstream).
3. `git checkout twp/v0.19.5-base && git merge main` (or rebase this doc onto the new tag). While the
   fork delta is just this file, the merge is trivial.
4. If TWP has since added a custom core patch: `scripts/klotho-repack.sh` (Linux/LF), then
   `scripts/klotho-drift-check.sh`.
5. `dotnet test` from the TWP repo root — determinism/lockstep tests must pass.
6. Bump the TWP submodule pointer.

## History

- **Fork transition (v0.11.0)** — `.kiro/specs/klotho-fork-transition/` (D31). Established the fork,
  the source-built hybrid-repack model, and landed the Disconnect + ownsProcess fixes that are now
  upstream. Integration branch `twp/v0.11.0-base` (retained).
- **v0.14.0 upgrade** — `.kiro/specs/archive/klotho-v0.14.0-upgrade/`. Moved the baseline to v0.14.0 once the
  fixes merged upstream; fork delta collapsed to this doc. Branch `twp/v0.14.0-base` (retained).
- **v0.19.5 upgrade** — `.agents/tasks/klotho-v0.19.5-upgrade/`. Single jump from v0.14.0; upstream
  `dist/` consumed directly, no repack, no `dist/.pack-stamp`.
- **Config-instance fix** — `.agents/tasks/klotho-config-instance-fix/`. First source patch on v0.19.5:
  `MessageSerializer.DeserializeDetached` for retained PlayerConfig messages; `dist/` repacked and stamped.
