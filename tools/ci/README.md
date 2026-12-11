# CI, package publication, and viewer releases

A `v0.*` tag starts `.github/workflows/release.yml`. The workflow publishes
Python and headless Rust packages without waiting for the viewer build. It
uploads the viewer archives to a draft GitHub release. The viewer crate job
publishes that release as the latest release. It then publishes the viewer
crate.

## Continuous integration

`.github/workflows/ci.yml` runs on branch pushes and pull requests. You can
also run it from the GitHub Actions page. The release workflow calls the same
checks before it builds viewer archives.

The checks include:

- Rust formatting and Clippy with warnings treated as errors.
- Workspace compilation on Rust 1.95, the minimum supported Rust version.
- A core-library build without default features.
- Tests on Linux, Windows, and Apple Silicon macOS.
- Documentation tests and a headless viewer `--help` check.
- Release metadata, archive-tool, and mesh-fixture tests.
- Core and RLBot adapter source-package verification.

Linux tests run serially. The optional C++ comparison backend uses
process-global state and can fail when its tests run concurrently.

The viewer `--help` check uses `--profile test` to reuse compatible dependency
artifacts from the test build. It does not need the optimized `dev` build.

Workspace CI does not enable `rocketsim_test/v2`. This feature builds
`rocketsim-rs` 0.37.0, which fails with GCC 11 on its `constexpr` pointer
accessors. Use GCC 13 to test the optional C++ backend.

The jobs use the root `Cargo.lock` with `--locked`. Keep this file in Git.
GitHub Actions dependencies are pinned to commit IDs. Update the IDs when you
update the corresponding actions.

---

## Package publication

The Python and headless Rust jobs share tag validation. Neither job waits for
the other or for the viewer. The viewer crate job waits for the headless crates
and the verified viewer archives. The registries do not share a transaction.

| Lane | Registry | Environment | Packages | Version source |
| --- | --- | --- | --- | --- |
| Python | PyPI | `pypi` | `rocketsim` distribution | `rocketsim_py/pyproject.toml` |
| Headless Rust | crates.io | `crates-io` | `rocketsim`, `rocketsim_vis`, `rlbot-rocketsim` | workspace `Cargo.toml` |
| Viewer crate | crates.io | `crates-io-viewer` | `rocketsim_viewer` | workspace `Cargo.toml` |

### Python lane

The Python job uses the reusable wheel and sdist checks in
`.github/workflows/python.yml`. It publishes the `rocketsim` distribution with
Trusted Publishing. It does not download or run a viewer binary.

The Python version is `3.0.0a4`. The Rust workspace version is `0.4.3`. The
two numbers are independent. Do not change one to match the other. The tag
always uses the Rust form, such as `v0.4.0`.

The Python version does not change with every Rust tag. PyPI rejects a second
upload of the same version. Change `project.version` before a release that
publishes new Python files.

`release.py check` rejects a distribution name other than `rocketsim`, a
missing version, and a `dynamic` version. Maturin validates PEP 440 when it
builds the distribution. The checker adds no Python dependency.

### Rust lane

A preflight job runs `cargo publish --dry-run` without OIDC. The dry run checks
the packages without a registry token. The crates.io job then exchanges the
OIDC token. Cargo publishes `rocketsim` before its dependents, `rocketsim_vis`
and `rlbot-rocketsim`.

The publish step uses `--no-verify` because the preflight already built the
packages. Build scripts cannot read the short-lived token.

The binding crate `rocketsim_py` is not published. It has `publish = false`
and builds a native extension library. `release.py check` requires its version
to inherit the workspace version.

The viewer has a separate job. The Linux viewer build verifies the packaged
crate without a registry token. The publisher publishes the verified draft
GitHub release as the latest release. It then checks that the release is
public. It requests a token after the check.

### Trusted publisher registration

Register each package against the repository that creates the tag. The
canonical repository is `ZealanL/RocketSim`. A fork must register the fork
owner and repository name. The canonical registration does not authorize a
fork. The fork owner must also control the registry packages. Registry
ownership does not follow a GitHub fork.

PyPI:

1. Sign in as an owner of the `rocketsim` project.
2. Open the project, then select `Publishing`.
3. Add a GitHub publisher with owner `ZealanL`, repository `RocketSim` (or the
   fork), workflow `release.yml`, and environment `pypi`.

crates.io:

1. Sign in as an owner of the crate.
2. Open the crate `Settings`, then select `Trusted Publishing`.
3. Add a GitHub publisher with owner `ZealanL`, repository `RocketSim` (or the
   fork), and workflow `release.yml`.
4. Use environment `crates-io` for `rocketsim`, `rocketsim_vis`, and
   `rlbot-rocketsim`. Use environment `crates-io-viewer` for `rocketsim_viewer`.

Use the workflow filename only, `release.yml`. Do not enter the
`.github/workflows/` path.

PyPI creates a new project from a pending publisher. The `rocketsim` project
already exists with 2.x releases, so add a publisher to that project instead.
`3.0.0a1` is a new, higher version.

crates.io requires an existing crate. Publish a new crate one time with an
owner API token from a local machine before you add its trusted publisher.
All four crates in the workflow already have crates.io releases.

Do not store a registry token in the repository or its secrets. PyPI trusts the
OIDC identity from the `pypi` environment. The
`rust-lang/crates-io-auth-action` step exchanges the OIDC token for a 30-minute
crates.io token.

### Environment protection

Create the GitHub environments `pypi`, `crates-io`, and `crates-io-viewer`
before the first release. Under **Selected branches and tags**, add a **tag**
rule for `v0.*`. A branch rule for `v3-rust` does not match a tag push. Protect
creation and updates of release tags so only release maintainers can push them.

Require reviewers for `crates-io-viewer` to review the draft release. This
keeps the viewer job on hold while you review the draft. The job publishes
the draft as the latest release after you approve the deployment. You do not
publish the draft in the GitHub web interface. Without reviewers, the job
publishes the draft without a pause. You can also require reviewers for the
other environments independently.

Only the publishing jobs have `id-token: write`. Only the viewer draft job
and the viewer crate job have `contents: write`. The viewer crate job uses
`contents: write` to publish the draft release. Do not add a personal access
token.

### Recover a partial publication

A partial publication is a normal failure mode. PyPI and crates.io do not share
a transaction.

1. Do not move the tag. Do not delete the tag. Do not force-push it.
2. Check the version that already exists:

   ```sh
   curl -fsS https://pypi.org/pypi/rocketsim/3.0.0a4/json
   curl -fsS -A 'RocketSim release check' https://crates.io/api/v1/crates/rocketsim/0.4.0
   ```

   A `404` response means the version is absent. The crates.io API rejects a
   request without a `User-Agent` header.
3. Compare the PyPI file list with the tested workflow artifacts. Upload
   only missing files. PyPI does not let you overwrite an uploaded file.
4. On crates.io, publish only missing crate versions. If `rocketsim` already
   exists, leave it in place and publish the missing dependent crates.
5. Use a local token for a manual repair if needed. Do not store the token in
   the repository.

Re-run a failed publish job only if it did not upload any files or crates.
Use a new tag for a new version.

---

## RLBot adapter package

The `rlbot-rocketsim` adapter inherits the workspace version. Its `rocketsim`
dependency must use that same version.

CI checks both source packages together:

```sh
cargo package --locked -p rocketsim -p rlbot-rocketsim
```

The release metadata check rejects an adapter package or dependency version
that differs from the workspace version.

The crates.io lane publishes the adapter after `rocketsim` and `rocketsim_vis`.
For a manual publish, use the same order.

## Collision mesh fixtures

The repository does not track the arena collision meshes. Test jobs prepare
collision mesh fixtures with `tools/ci/prepare_meshes.py`.

The helper requires 16 Soccar, 12 Hoops, and 2 Dropshot files. The engine also
validates the component hashes during initialization. The helper does not
replace an existing directory with different contents. It does not follow
source or destination symlinks.

These fixtures are test inputs. The release archives do not contain them.
The simulation still needs its own collision meshes. The detached viewer
receives scene geometry from the simulation.

## Prebuilt viewer targets

| Target | Runner | Archive |
| --- | --- | --- |
| `x86_64-unknown-linux-gnu` | Ubuntu 22.04 | `.tgz` |
| `x86_64-pc-windows-msvc` | Windows Server 2022 | `.zip` |
| `x86_64-apple-darwin` | Intel macOS 15 | `.tgz` |
| `aarch64-apple-darwin` | Apple Silicon macOS 14 | `.tgz` |

Linux binaries require glibc 2.35 or later. They also need `libudev`,
`libxkbcommon`, OpenGL/EGL, and an X11 or Wayland desktop. Windows binaries
use the static MSVC C runtime. macOS binaries target macOS 11 or later.
This workflow does not sign or notarize the binaries.

Each archive contains:

- `rocketsim-viewer`, with an `.exe` suffix on Windows.
- The viewer `README.md`.
- The code `LICENSE`, asset record `LICENSES.md`, and `MODEL_LICENSE_README.md`.

`mesh_stats` is a development example. Run it with
`cargo run -p rocketsim_viewer --example mesh_stats`. Normal installation and
release archives do not include it. The feature-gated `debug-render-bench`
binary is also excluded from release archives. The release checker permits
binaries that require non-default features.

The `dist` Cargo profile removes debug data and strips symbols. Each archive
has a SHA-256 checksum file. The draft release also has a `SHA256SUMS` file.

## Create a release

1. Update `workspace.package.version` in `Cargo.toml`.
2. Update the internal dependency versions in `rocketsim_vis/Cargo.toml`,
   `rocketsim_viewer/Cargo.toml`, and `rlbot-rocketsim/Cargo.toml`.
3. Update the root `Cargo.lock`. Commit the version and lockfile changes.
4. Wait for CI to pass.
5. Push a version tag that exactly matches the workspace version. For example:

   ```sh
   git tag -a v0.4.0 -m "RocketSim 0.4.0"
   git push origin v0.4.0
   ```

Tag a commit from `v3-rust` that contains `release.yml` and the reusable
`ci.yml` and `python.yml` workflows under `.github/workflows/`. GitHub reads
those files from the tagged commit. They do not need to be on the default
branch. The workflow uses a tag push, not `workflow_dispatch`.

The workflow checks the version, runs CI, starts the Python and headless Rust
jobs, and builds all four viewer targets with Rust 1.95. It tests `--version`
and `--help` without opening a window. It checks the archive contents and
checksums before it creates or updates a draft GitHub release.

The tag must equal `v` plus the workspace version. It does not contain the
Python version. One tag can publish Python `3.0.0a4` and Rust `0.4.3`.

A failure in the Python lane does not stop the Rust lane. A failure in the Rust
lane does not stop the Python lane.

The workflow can update an existing draft. It refuses to replace assets on
a published release. Do not move a published version tag to another commit.

The publication jobs use `id-token: write`. Only the draft-release job and
the viewer crate job have `contents: write`. They use the repository's
automatic `GITHUB_TOKEN`. Repository or organization policies must permit
the workflow to create and publish releases.

## Publish the viewer release

1. Review the draft assets and all license notices. Resolve the unconfirmed
   texture terms and shader attribution recorded in
   [`LICENSES.md`](../../rocketsim_viewer/LICENSES.md) before redistribution.
2. In the tag's Actions run, approve the `crates-io-viewer` deployment. The
   job first publishes the draft as the latest GitHub release. It then
   publishes `rocketsim_viewer` to crates.io after the headless crates.

The job verifies that the release is public before it publishes the crate.
Do not publish the draft in the GitHub web interface. Do not move or push
the tag again.

If the environment does not require reviewers, the job publishes the draft
and the crate without a pause.

The public GitHub assets must be available before users install the viewer
with `cargo binstall`. Its metadata uses this URL pattern:

```text
https://github.com/ZealanL/RocketSim/releases/download/vVERSION/rocketsim_viewer-VERSION-TARGET.tgz
```

Windows uses the same pattern with `.zip`. Binstall reads the exact version
from the published crate metadata. Unsupported targets can compile from source.
Third-party QuickInstall downloads are disabled for this package.

Verify the published installation with:

```sh
cargo binstall rocketsim_viewer --version 0.4.0
rocketsim-viewer --version
```

Verify the Python distribution and the headless crates:

```sh
uv pip install rocketsim==3.0.0a4
cargo info rocketsim@0.4.0
cargo info rocketsim_vis@0.4.0
cargo info rlbot-rocketsim@0.4.0
```

## Local checks

Use Python 3.12 or later for the helper scripts. `uv` selects the interpreter.

```sh
cargo +nightly fmt --all -- --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --workspace --all-targets -- --test-threads=1
cargo test --locked --workspace --doc
uv run --no-project python -m unittest discover -s tools/ci -v
uv run --no-project python tools/ci/release.py check
```

The Rust tests need the collision meshes at `collision_meshes/`.

To build and package a native Linux archive:

```sh
cargo +1.95 build --locked --profile dist -p rocketsim_viewer --bin rocketsim-viewer --target x86_64-unknown-linux-gnu
uv run --no-project python tools/ci/release.py package --target x86_64-unknown-linux-gnu
```

The helper writes the archive and checksum into `dist/`. It does not upload
files or create a GitHub Release. The `verify --tag vVERSION` command requires
all four target archives and their checksum files in `dist/`.
