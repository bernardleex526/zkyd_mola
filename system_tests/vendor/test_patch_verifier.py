import importlib.util
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("vendor_verifier", ROOT / "scripts/verify_vendor_patches.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def fixture(tmp_path):
    repo = tmp_path / "repo"
    repo.mkdir()
    def git(*args):
        return subprocess.check_output(["git", "-C", str(repo), *args])
    git("init", "-q")
    git("config", "user.email", "fixture@example.invalid")
    git("config", "user.name", "Fixture")
    (repo / "source").write_text("before\n")
    git("add", "source")
    git("commit", "-qm", "fixture")
    revision = git("rev-parse", "HEAD").decode().strip()
    (repo / "source").write_text("after\n")
    patch = tmp_path / "change.patch"
    patch.write_bytes(git("diff"))
    (repo / "source").write_text("before\n")
    return repo, revision, patch


def fixture_with_helper(tmp_path):
    repo = tmp_path / "repo"
    repo.mkdir(parents=True)

    def git(*args):
        return subprocess.check_output(["git", "-C", str(repo), *args])

    git("init", "-q")
    git("config", "user.email", "fixture@example.invalid")
    git("config", "user.name", "Fixture")
    (repo / "source").write_text("before\n")
    (repo / "untouched").write_text("stable\n")
    git("add", ".")
    git("commit", "-qm", "fixture")
    revision = git("rev-parse", "HEAD").decode().strip()

    (repo / "source").write_text("after\n")
    patch_one = tmp_path / "change.patch"
    patch_one.write_bytes(git("diff", "--binary"))
    git("restore", "source")

    (repo / "include").mkdir()
    (repo / "include" / "helper.hpp").write_text("#pragma once\n")
    git("add", "include/helper.hpp")
    patch_two = tmp_path / "helper.patch"
    patch_two.write_bytes(git("diff", "--cached", "--binary"))
    git("reset", "-q", "HEAD", "--", "include/helper.hpp")
    (repo / "include" / "helper.hpp").unlink()
    (repo / "include").rmdir()
    return repo, revision, [patch_one, patch_two]


def test_applies_and_verifies_idempotently(tmp_path):
    repo, revision, patch = fixture(tmp_path)
    assert module.verify_and_apply(repo, revision, [patch]) == 1
    assert (repo / "source").read_text() == "after\n"
    assert module.verify_and_apply(repo, revision, [patch]) == 1


def test_rejects_unrelated_tracked_change(tmp_path):
    repo, revision, patch = fixture(tmp_path)
    (repo / "source").write_text("unexpected\n")
    with pytest.raises(ValueError, match="exact allowed"):
        module.verify_and_apply(repo, revision, [patch])
    assert (repo / "source").read_text() == "unexpected\n"


def test_rejects_unexpected_untracked_file(tmp_path):
    repo, revision, patch = fixture(tmp_path)
    (repo / "rogue").write_text("unexpected\n")
    with pytest.raises(ValueError, match="exact allowed"):
        module.verify_and_apply(repo, revision, [patch])


def test_accepts_clean_and_partially_patched_prefixes(tmp_path):
    repo, revision, patches = fixture_with_helper(tmp_path)
    assert module.verify_and_apply(repo, revision, patches) == 2
    assert (repo / "include" / "helper.hpp").read_text() == "#pragma once\n"

    repo, revision, patches = fixture_with_helper(tmp_path / "partial")
    subprocess.check_call(["git", "-C", str(repo), "apply", str(patches[0])])
    assert module.verify_and_apply(repo, revision, patches) == 2
    assert (repo / "include" / "helper.hpp").read_text() == "#pragma once\n"


def test_rejects_unrelated_tracked_change_after_expected_patch(tmp_path):
    repo, revision, patches = fixture_with_helper(tmp_path)
    assert module.verify_and_apply(repo, revision, patches) == 2
    (repo / "untouched").write_text("tampered\n")
    with pytest.raises(ValueError, match="exact allowed"):
        module.verify_and_apply(repo, revision, patches)


def test_rejects_tampered_new_helper(tmp_path):
    repo, revision, patches = fixture_with_helper(tmp_path)
    assert module.verify_and_apply(repo, revision, patches) == 2
    (repo / "include" / "helper.hpp").write_text("// tampered\n")
    with pytest.raises(ValueError, match="exact allowed"):
        module.verify_and_apply(repo, revision, patches)


def test_rejects_tracked_mode_change(tmp_path):
    repo, revision, patches = fixture_with_helper(tmp_path)
    assert module.verify_and_apply(repo, revision, patches) == 2
    (repo / "source").chmod(0o755)
    with pytest.raises(ValueError, match="exact allowed"):
        module.verify_and_apply(repo, revision, patches)


def test_setup_has_no_machine_specific_source_paths(tmp_path):
    setup = (ROOT / "scripts/setup_wsl_workspace.sh").read_text()
    assert "/home/bernardx526" not in setup
    assert "/mnt/d/slam/zkyd_mola" not in setup
    assert "verify_vendor_patches.py" in setup
