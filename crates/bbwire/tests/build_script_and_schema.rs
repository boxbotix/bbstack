// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

#[path = "../build_support.rs"]
mod build_support;

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new(prefix: &str) -> Self {
        static COUNTER: AtomicU64 = AtomicU64::new(1);
        let id = COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = env::temp_dir().join(format!("{prefix}-{}-{id}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run_git(cwd: &Path, args: &[&str]) {
    let out = Command::new("git")
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("spawn git");
    assert!(
        out.status.success(),
        "git {args:?} failed in {}: stdout={} stderr={}",
        cwd.display(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
}

fn git_head_sha(cwd: &Path) -> String {
    let out = Command::new("git")
        .args(["rev-parse", "HEAD"])
        .current_dir(cwd)
        .output()
        .expect("spawn git rev-parse HEAD");
    assert!(
        out.status.success(),
        "git rev-parse HEAD failed in {}",
        cwd.display()
    );
    String::from_utf8_lossy(&out.stdout).trim().to_string()
}

fn run_probe_cargo(
    manifest_dir: &Path,
    target_dir: &Path,
    build_id_override: Option<&str>,
) -> (u32, u64) {
    let cargo = env::var("CARGO").unwrap_or_else(|_| "cargo".to_string());
    let mut cmd = Command::new(cargo);
    cmd.args(["run", "--quiet", "--offline"])
        .current_dir(manifest_dir)
        .env("CARGO_TARGET_DIR", target_dir);
    match build_id_override {
        Some(val) => {
            cmd.env("BBWIRE_BUILD_ID_SOURCE", val);
        }
        None => {
            cmd.env_remove("BBWIRE_BUILD_ID_SOURCE");
        }
    }
    let out = cmd.output().expect("spawn cargo run");
    assert!(
        out.status.success(),
        "cargo run failed in {}: stdout={} stderr={}",
        manifest_dir.display(),
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    let mut parts = stdout.split_whitespace();
    let schema_hash: u32 = parts
        .next()
        .expect("schema hash output")
        .parse()
        .expect("parse u32 schema hash");
    let build_id: u64 = parts
        .next()
        .expect("build id output")
        .parse()
        .expect("parse u64 build id");
    (schema_hash, build_id)
}

// spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
#[test]
fn wire_schema_hash_changes_on_serde_or_repr_attributes_and_ignores_all_comment_forms() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let real_lib_rs =
        fs::read_to_string(manifest_dir.join("src").join("lib.rs")).expect("read src/lib.rs");

    let baseline_hash = build_support::compute_wire_schema_hash(&real_lib_rs);
    assert_eq!(baseline_hash, bbwire::WIRE_SCHEMA_HASH);

    // 1. Line comments, doc comments, nested block comments, #[doc = ...], #[allow(...)], and
    //    whitespace edits inside WIRE_SCHEMA must leave WIRE_SCHEMA_HASH completely unchanged.
    let comment_and_doc_edited = real_lib_rs.replace(
        "pub struct CompanionCommand {\n    pub seq: u32,",
        concat!(
            "/// Extra rustdoc line comment with // and /* tokens\n",
            "/* Outer block comment /* nested inner block comment */ still comment */\n",
            "#[doc = \"attribute doc string with #[serde(skip)] text inside\"]\n",
            "#[allow(clippy::too_many_arguments)]\n",
            "pub struct CompanionCommand {\n",
            "    /* field block comment */ pub   seq :  u32 , // trailing comment",
        ),
    );
    assert_ne!(comment_and_doc_edited, real_lib_rs);
    assert_eq!(
        build_support::compute_wire_schema_hash(&comment_and_doc_edited),
        baseline_hash,
        "comment, doc, lint-allow, and whitespace edits must not alter WIRE_SCHEMA_HASH"
    );

    // 2. Wire-affecting attributes (#[serde(skip)], #[serde(rename_all = ...)], #[repr(C)],
    //    #[non_exhaustive]) inside WIRE_SCHEMA MUST deterministically alter WIRE_SCHEMA_HASH.
    let with_serde_skip =
        real_lib_rs.replace("    pub seq: u32,", "    #[serde(skip)]\n    pub seq: u32,");
    let hash_serde_skip = build_support::compute_wire_schema_hash(&with_serde_skip);
    assert_ne!(
        hash_serde_skip, baseline_hash,
        "#[serde(skip)] changes postcard wire layout and must change WIRE_SCHEMA_HASH"
    );

    let with_serde_rename = real_lib_rs.replace(
        "pub enum CompanionMode {",
        "#[serde(rename_all = \"snake_case\")]\npub enum CompanionMode {",
    );
    let hash_serde_rename = build_support::compute_wire_schema_hash(&with_serde_rename);
    assert_ne!(hash_serde_rename, baseline_hash);
    assert_ne!(hash_serde_rename, hash_serde_skip);

    let with_repr_u16 = real_lib_rs.replace(
        "pub enum VehicleDomain {",
        "#[repr(u16)]\npub enum VehicleDomain {",
    );
    let hash_repr_u16 = build_support::compute_wire_schema_hash(&with_repr_u16);
    assert_ne!(hash_repr_u16, baseline_hash);
    assert_ne!(hash_repr_u16, hash_serde_skip);
    assert_ne!(hash_repr_u16, hash_serde_rename);

    let with_non_exhaustive = real_lib_rs.replace(
        "pub enum McuFrame {",
        "#[non_exhaustive]\npub enum McuFrame {",
    );
    let hash_non_exhaustive = build_support::compute_wire_schema_hash(&with_non_exhaustive);
    assert_ne!(hash_non_exhaustive, baseline_hash);
    assert_ne!(hash_non_exhaustive, hash_repr_u16);
}

// spec: openspec/specs/wire-link/spec.md#Requirement: Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
#[test]
fn incremental_cargo_build_in_worktree_updates_wire_build_id_on_external_git_commit() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let build_rs_src = fs::read_to_string(manifest_dir.join("build.rs")).expect("read build.rs");
    let build_support_src =
        fs::read_to_string(manifest_dir.join("build_support.rs")).expect("read build_support.rs");
    let real_lib_rs =
        fs::read_to_string(manifest_dir.join("src").join("lib.rs")).expect("read src/lib.rs");

    let begin_idx = real_lib_rs.find("// BEGIN_WIRE_SCHEMA").expect("begin");
    let end_idx = real_lib_rs.find("// END_WIRE_SCHEMA").expect("end") + "// END_WIRE_SCHEMA".len();
    let schema_slice = &real_lib_rs[begin_idx..end_idx];

    let tmp = TempDirGuard::new("bbwire-git-rev");
    let main_repo = tmp.path().join("repo");
    let worktree_repo = tmp.path().join("wt");
    let target_incremental = tmp.path().join("target-inc");
    let target_clean_a = tmp.path().join("target-clean-a");
    let target_clean_b = tmp.path().join("target-clean-b");

    fs::create_dir_all(main_repo.join("crates/bbwire/src")).expect("create probe dirs");
    fs::write(
        main_repo.join("crates/bbwire/Cargo.toml"),
        concat!(
            "[package]\n",
            "name = \"bbwire\"\n",
            "version = \"0.1.0\"\n",
            "edition = \"2024\"\n",
        ),
    )
    .expect("write Cargo.toml");
    fs::write(main_repo.join("crates/bbwire/build.rs"), &build_rs_src).expect("write build.rs");
    fs::write(
        main_repo.join("crates/bbwire/build_support.rs"),
        &build_support_src,
    )
    .expect("write build_support.rs");
    fs::write(
        main_repo.join("crates/bbwire/src/lib.rs"),
        format!("#[cfg(any())]\nmod schema_holder {{\n{schema_slice}\n}}\n"),
    )
    .expect("write probe src/lib.rs");
    fs::write(
        main_repo.join("crates/bbwire/src/main.rs"),
        "fn main() { println!(\"{} {}\", env!(\"BBWIRE_SCHEMA_HASH_DEC\"), env!(\"BBWIRE_BUILD_ID_DEC\")); }\n",
    )
    .expect("write src/main.rs");
    fs::write(main_repo.join("OUTSIDE.txt"), "rev-1\n").expect("write OUTSIDE.txt");

    run_git(&main_repo, &["init"]);
    run_git(&main_repo, &["config", "user.email", "test@boxbotix.local"]);
    run_git(&main_repo, &["config", "user.name", "bbwire-test"]);
    run_git(&main_repo, &["add", "."]);
    run_git(&main_repo, &["commit", "-m", "initial commit"]);
    run_git(
        &main_repo,
        &[
            "worktree",
            "add",
            "-b",
            "feature/worktree-test",
            worktree_repo.to_str().expect("utf8 path"),
        ],
    );

    let wt_crate = worktree_repo.join("crates/bbwire");
    let rerun_paths_1 = build_support::git_rerun_paths(&wt_crate);
    assert!(
        rerun_paths_1.iter().all(|p| p.exists()),
        "every cargo:rerun-if-changed git path must exist on disk: {rerun_paths_1:?}"
    );
    assert!(rerun_paths_1.iter().any(|p| p.ends_with("HEAD")));

    let head_sha_1 = git_head_sha(&wt_crate);
    assert_eq!(
        build_support::resolve_git_revision_with_override(&wt_crate, None),
        head_sha_1
    );
    assert_eq!(
        build_support::resolve_git_revision_with_override(&wt_crate, Some("   ")),
        head_sha_1
    );
    assert_eq!(
        build_support::resolve_git_revision_with_override(&wt_crate, Some("custom-override-1")),
        "custom-override-1"
    );
    let _ = build_support::resolve_git_revision(&wt_crate);

    let schema_le = bbwire::WIRE_SCHEMA_HASH.to_le_bytes();
    let expected_build_id = |rev: &str| {
        build_support::fnv1a_64(&[
            b"bbwire",
            b":",
            b"0.1.0",
            b":",
            rev.as_bytes(),
            b":",
            &schema_le,
        ])
    };

    let (schema_1, build_1) = run_probe_cargo(&wt_crate, &target_incremental, None);
    assert_eq!(schema_1, bbwire::WIRE_SCHEMA_HASH);
    assert_eq!(build_1, expected_build_id(&head_sha_1));

    // Also verify `BBWIRE_BUILD_ID_SOURCE` override in incremental mode and clean restoration when unset:
    let (schema_ovr, build_ovr) = run_probe_cargo(
        &wt_crate,
        &target_incremental,
        Some("reproducible-ci-stamp"),
    );
    assert_eq!(schema_ovr, bbwire::WIRE_SCHEMA_HASH);
    assert_eq!(build_ovr, expected_build_id("reproducible-ci-stamp"));
    assert_ne!(build_ovr, build_1);

    let (_, build_1_restored) = run_probe_cargo(&wt_crate, &target_incremental, None);
    assert_eq!(build_1_restored, build_1);

    // 1. Advance HEAD in the linked worktree with a commit strictly OUTSIDE `crates/bbwire`:
    fs::write(worktree_repo.join("OUTSIDE.txt"), "rev-2\n").expect("update OUTSIDE.txt");
    run_git(&worktree_repo, &["add", "OUTSIDE.txt"]);
    run_git(&worktree_repo, &["commit", "-m", "commit outside bbwire"]);

    let head_sha_2 = git_head_sha(&wt_crate);
    assert_ne!(head_sha_2, head_sha_1);

    let (schema_2_inc, build_2_inc) = run_probe_cargo(&wt_crate, &target_incremental, None);
    let (schema_2_clean, build_2_clean) = run_probe_cargo(&wt_crate, &target_clean_a, None);
    assert_eq!(schema_2_inc, schema_1);
    assert_eq!(schema_2_clean, schema_1);
    assert_eq!(build_2_inc, expected_build_id(&head_sha_2));
    assert_ne!(
        build_2_inc, build_1,
        "incremental cargo build must update WIRE_BUILD_ID after external commit"
    );
    assert_eq!(
        build_2_inc, build_2_clean,
        "incremental WIRE_BUILD_ID must match clean build at same Git revision"
    );

    // 2. Pack all refs into `packed-refs` (pruning loose branch ref), prime incremental cache, and
    //    advance HEAD again outside `crates/bbwire` (exercising packed -> loose ref creation):
    run_git(&main_repo, &["pack-refs", "--all", "--prune"]);
    let rerun_paths_packed = build_support::git_rerun_paths(&wt_crate);
    assert!(
        rerun_paths_packed.iter().all(|p| p.exists()),
        "packed-ref rerun paths must all exist on disk: {rerun_paths_packed:?}"
    );
    assert!(
        rerun_paths_packed
            .iter()
            .any(|p| p.ends_with("packed-refs")),
        "packed-refs must be watched when present: {rerun_paths_packed:?}"
    );
    let (_, primed_build_2) = run_probe_cargo(&wt_crate, &target_incremental, None);
    assert_eq!(primed_build_2, build_2_clean);

    fs::write(worktree_repo.join("OUTSIDE.txt"), "rev-3\n").expect("update OUTSIDE.txt rev-3");
    run_git(&worktree_repo, &["add", "OUTSIDE.txt"]);
    run_git(&worktree_repo, &["commit", "-m", "commit after pack-refs"]);

    let head_sha_3 = git_head_sha(&wt_crate);
    let (schema_3_inc, build_3_inc) = run_probe_cargo(&wt_crate, &target_incremental, None);
    let (_, build_3_clean) = run_probe_cargo(&wt_crate, &target_clean_b, None);
    assert_eq!(schema_3_inc, schema_1);
    assert_eq!(build_3_inc, expected_build_id(&head_sha_3));
    assert_ne!(build_3_inc, build_2_inc);
    assert_eq!(
        build_3_inc, build_3_clean,
        "incremental WIRE_BUILD_ID after packed-refs -> loose-ref commit must match clean build"
    );
}
