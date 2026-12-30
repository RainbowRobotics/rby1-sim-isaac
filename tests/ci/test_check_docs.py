# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/check_docs.py: relative Markdown links and the CHANGELOG against the package version."""
from __future__ import annotations

from pathlib import Path

import check_docs as cd
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
PYPROJECT = '[project]\nname = "x"\nversion = "{version}"\n'
CHANGELOG = "# Changelog\n\n## [Unreleased]\n\n### Added\n\n- x\n"


def complete(version: str = "1.0.0.dev0", **overrides: str | None) -> dict[str, str]:
    files = {"pyproject.toml": PYPROJECT.format(version=version), "CHANGELOG.md": CHANGELOG,
             "README.md": "# Title\n\nSee [docs](docs/guide.md#first-step) and [the source](src/a.py).\n",
             "docs/guide.md": "# Guide\n\n## First step\n\nBack to the [readme](../README.md) or [up](#guide).\n",
             "src/a.py": "x = 1\n"}
    files.update(overrides)
    return {name: content for name, content in files.items() if content is not None}


def details(root: Path) -> list[str]:
    return [str(problem) for problem in cd.check(root)]


def test_complete_tree_passes(git_repo) -> None:
    assert details(git_repo(complete())) == []


def test_this_repository_passes() -> None:
    assert details(REPO_ROOT) == []


@pytest.mark.parametrize("link", ["docs/missing.md", "src/b.py", "../outside.md", "/README.md"])
def test_unresolved_link_is_reported(git_repo, link: str) -> None:
    problems = details(git_repo(complete(**{"README.md": f"# T\n\n[x]({link})\n"})))
    assert len(problems) == 1 and problems[0].startswith("README.md:3: link")


VENDORED = {"vendor/spec/SPEC.md": "# Spec\n\n[core](../../core/README.md)\n  [C18]: bit 0 FET\n",
            "vendor/spec/SNAPSHOT.toml": "[files]\n", "README.md": "# T\n\n[spec](vendor/spec/SPEC.md#spec)\n"}


def test_a_vendored_snapshot_is_a_target_but_its_links_are_not_checked(git_repo) -> None:
    assert details(git_repo(complete(**VENDORED))) == []


def test_without_its_manifest_a_copy_is_checked_like_any_other_file(git_repo) -> None:
    problems = details(git_repo(complete(**dict(VENDORED, **{"vendor/spec/SNAPSHOT.toml": None}))))
    assert [problem.split(":")[0] for problem in problems] == ["vendor/spec/SPEC.md", "vendor/spec/SPEC.md"]


def test_untracked_target_is_reported(git_repo, tmp_path) -> None:
    root = git_repo(complete(**{"README.md": "# T\n\n[x](notes.md)\n"}))
    (root / "notes.md").write_text("present but not tracked\n", encoding="utf-8")
    assert details(root) == ["README.md:3: link 'notes.md' names 'notes.md', which is not a tracked file or directory"]


def test_every_link_form_is_checked(git_repo) -> None:
    readme = ("# T\n\n![image](docs/a.png?v=3)\n<img src=\"docs/b.svg\" />\n[ref]: docs/c.md\n"
              "[![badge](docs/d.svg)](docs/e.md)\n")
    problems = details(git_repo(complete(**{"README.md": readme})))
    assert [problem.split("'")[1] for problem in problems] == ["docs/a.png?v=3", "docs/b.svg", "docs/c.md",
                                                             "docs/d.svg", "docs/e.md"]


def test_code_is_not_a_link(git_repo) -> None:
    readme = "# T\n\n`[x](missing.md)`\n\n```text\n[y](missing.md)\n```\n\n~~~\n<img src=\"missing.png\">\n~~~\n"
    assert details(git_repo(complete(**{"README.md": readme}))) == []


def test_absolute_urls_and_directories_resolve(git_repo) -> None:
    readme = "# T\n\n[a](https://example.com/x.md) [b](mailto:a@example.com) [c](docs/) [d](docs)\n"
    assert details(git_repo(complete(**{"README.md": readme}))) == []


def test_missing_anchor_is_reported(git_repo) -> None:
    root = git_repo(complete(**{"README.md": "# T\n\n[x](docs/guide.md#second-step) [y](#nowhere)\n"}))
    assert details(root) == ["README.md:3: link 'docs/guide.md#second-step': 'docs/guide.md' has no heading or "
                             "anchor '#second-step'",
                             "README.md:3: link '#nowhere': 'README.md' has no heading or anchor '#nowhere'"]


def test_github_anchor_rules() -> None:
    assert cd.github_anchor("Re-pin `release.toml`") == "re-pin-releasetoml"
    assert cd.github_anchor("1. Package layout") == "1-package-layout"
    assert cd.github_anchor("`--print-config`") == "--print-config"
    assert cd.github_anchor("Simulator reset: only its own Core") == "simulator-reset-only-its-own-core"
    assert cd.github_anchor("See [the guide](x.md)") == "see-the-guide"
    text = "# Notes\n\n## Notes\n\n<a id=\"custom\"></a>\n\n```\n# not a heading\n```\n"
    assert cd.anchors(text) == cd.Anchors(headings=frozenset({"notes", "notes-1"}), ids=frozenset({"custom"}))


@pytest.mark.parametrize(("heading", "anchor"), [
    ("__Bold__ heading", "bold-heading"),
    ("_Italic_ and *star*", "italic-and-star"),
    ("__a _b_ c__", "a-b-c"),
    ("snake_case_name", "snake_case_name"),
    ("`__init__` method", "__init__-method"),
    ("__init__", "init"),
    ("Cafe\u0301 menu", "cafe\u0301-menu"),  # a combining mark stays, as on GitHub
])
def test_github_anchor_uses_the_rendered_text(heading: str, anchor: str) -> None:
    assert cd.github_anchor(heading) == anchor


def test_heading_fragments_match_in_any_case_html_ids_exactly() -> None:
    found = cd.anchors("# Notes\n\n<a id=\"Upper\"></a>\n")
    assert "notes" in found and "Notes" in found
    assert "Upper" in found and "upper" not in found


def test_anchor_forms_resolve(git_repo) -> None:
    readme = ("# T\n\n<a id=\"Upper\"></a>\n\n## __Bold__ heading\n\n"
              "[a](#Upper) [b](#bold-heading) [c](#T) [d](#upper)\n")
    assert details(git_repo(complete(**{"README.md": readme}))) == [
        "README.md:7: link '#upper': 'README.md' has no heading or anchor '#upper'"]


def test_missing_changelog_is_reported(git_repo) -> None:
    assert details(git_repo(complete(**{"CHANGELOG.md": None}))) == [
        'CHANGELOG.md: missing (docs/RELEASING.md "CHANGELOG")']


def test_unreleased_must_come_first(git_repo) -> None:
    changelog = "# Changelog\n\n## [0.9.0] - 2026-01-02\n\n## [Unreleased]\n"
    assert details(git_repo(complete(**{"CHANGELOG.md": changelog}))) == [
        "CHANGELOG.md:3: the first '## ' heading must be '## [Unreleased]'",
        "CHANGELOG.md:5: a second '## [Unreleased]' heading"]


def test_release_headings_are_well_formed_and_descend(git_repo) -> None:
    changelog = ("# Changelog\n\n## [Unreleased]\n\n## [0.9.0] - 2026-01-02\n\n## [0.9.1] - 2026-01-03\n\n"
                 "## [0.8] - 2025-12-01\n\n## Releases before this changelog\n")
    assert details(git_repo(complete(**{"CHANGELOG.md": changelog}))) == [
        "CHANGELOG.md:7: release 0.9.1 is not older than the release above it",
        "CHANGELOG.md:9: '## [0.8] - 2025-12-01' is not '## [X.Y.Z] - YYYY-MM-DD'"]


def test_final_version_must_be_the_newest_release(git_repo) -> None:
    released = "# Changelog\n\n## [Unreleased]\n\n## [1.0.0] - 2026-12-31\n"
    assert details(git_repo(complete("1.0.0", **{"CHANGELOG.md": released}))) == []
    assert details(git_repo(complete("1.0.1", **{"CHANGELOG.md": released}))) == [
        "CHANGELOG.md: pyproject.toml version 1.0.1 is not the newest release heading '## [1.0.1] - YYYY-MM-DD'"]


def test_development_version_must_not_be_released(git_repo) -> None:
    released = "# Changelog\n\n## [Unreleased]\n\n## [1.0.0] - 2026-12-31\n"
    assert details(git_repo(complete("1.0.0rc1", **{"CHANGELOG.md": released}))) == [
        "CHANGELOG.md: pyproject.toml version 1.0.0rc1 is a development version of 1.0.0, which already has a "
        "release heading"]
    assert details(git_repo(complete("1.0.1.dev0", **{"CHANGELOG.md": released}))) == []


def test_invalid_package_version_is_reported(git_repo) -> None:
    assert details(git_repo(complete("1.0"))) == [
        "pyproject.toml: [project] version '1.0' is not X.Y.Z[aN|bN|rcN][.devN]"]


def test_main_exit_codes(git_repo, capsys) -> None:
    assert cd.main(["--root", str(git_repo(complete()))]) == 0
    assert cd.main(["--root", str(git_repo(complete(**{"README.md": "[x](gone.md)\n"})))]) == 1
    assert "[docs] README.md:1: link 'gone.md'" in capsys.readouterr().out
