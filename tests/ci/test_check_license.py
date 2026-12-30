# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""tools/ci/check_license.py: LICENSE, NOTICE, pyproject and SPDX headers."""
from __future__ import annotations

import check_license as cl

HEADER = "# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics\n# SPDX-License-Identifier: Apache-2.0\n"
APACHE = "\n".join(cl.APACHE_MARKERS) + "\n"
PYPROJECT = '[project]\nname = "x"\nlicense = "Apache-2.0"\n'


def complete(**overrides: str | None) -> dict[str, str]:
    files = {"LICENSE": APACHE, "NOTICE": "third-party files: none\n", "pyproject.toml": PYPROJECT,
             "src/a.py": HEADER + "x = 1\n", "run.sh": "#!/usr/bin/env bash\n" + HEADER + "true\n",
             "docs/readme.md": "no header needed\n"}
    files.update(overrides)
    return {name: content for name, content in files.items() if content is not None}


def details(root) -> list[str]:
    return [str(problem) for problem in cl.check(root)]


def test_complete_tree_passes(git_repo) -> None:
    assert details(git_repo(complete())) == []


def test_missing_license_names_the_gate(git_repo) -> None:
    problems = details(git_repo(complete(LICENSE=None, NOTICE=None)))
    assert problems == [f"LICENSE: missing; {cl.LICENSE_SOURCE}", f"NOTICE: missing; {cl.LICENSE_SOURCE}"]
    assert "S0.05" in cl.LICENSE_SOURCE


def test_other_license_text_is_rejected(git_repo) -> None:
    assert details(git_repo(complete(LICENSE="MIT License\n")))[0].startswith("LICENSE: not the Apache License 2.0")


def test_pyproject_license_must_match(git_repo) -> None:
    problems = details(git_repo(complete(**{"pyproject.toml": '[project]\nlicense = "MIT"\n'})))
    assert problems == ["pyproject.toml: [project] license is 'MIT', expected 'Apache-2.0'"]


def test_source_without_header_is_reported(git_repo) -> None:
    problems = details(git_repo(complete(**{"tools/b.py": '"""doc"""\n', "tools/c": "#!/bin/sh\necho\n"})))
    assert sorted(p.split(":")[0] for p in problems) == ["tools/b.py", "tools/b.py", "tools/c", "tools/c"]


def test_third_party_identifier_needs_a_notice_entry(git_repo) -> None:
    mit = "// SPDX-FileCopyrightText: Someone\n// SPDX-License-Identifier: MIT\n"
    assert details(git_repo(complete(**{"vendor/x.h": mit})))[0].startswith("vendor/x.h: SPDX-License-Identifier MIT")
    assert details(git_repo(complete(**{"vendor/x.h": mit, "NOTICE": "vendor/x.h: MIT, Someone\n"}))) == []


def test_notice_entries_match_whole_paths(git_repo) -> None:
    mit = "// SPDX-FileCopyrightText: Someone\n// SPDX-License-Identifier: MIT\n"
    notice = "Third-party files:\n- vendor/x.hpp: MIT, Someone\nsrc/a.py.orig\nsee docs/vendor/x.h\n: odd\n"
    problems = details(git_repo(complete(**{"vendor/x.h": mit, "src/a.py": mit, "NOTICE": notice})))
    assert sorted(p.split(":")[0] for p in problems) == ["src/a.py", "vendor/x.h"]
    assert cl.notice_paths(notice) == {"Third-party", "vendor/x.hpp", "src/a.py.orig", "see"}


SNAPSHOT = "src/rby1_sim/vendor/plant_protocol/SNAPSHOT.toml"
VENDORED = "src/rby1_sim/vendor/plant_protocol/plant_protocol.py"


def test_a_vendored_snapshot_declares_the_license_of_its_files(git_repo) -> None:
    manifest = 'license = "Apache-2.0"\ncopyright = "Copyright (c) 2026 Rainbow Robotics"\n[files]\n' \
               '"plant_protocol.py" = "sha256:00"\n'
    tree = {VENDORED: "#!/usr/bin/env python3\n", "src/rby1_sim/vendor/plant_protocol/other.py": '"""x"""\n'}
    problems = details(git_repo(complete(**tree, **{SNAPSHOT: manifest})))
    # The pinned file is covered; a file next to it that the manifest does not pin is not.
    assert sorted(p.split(":")[0] for p in problems) == ["src/rby1_sim/vendor/plant_protocol/other.py"] * 2


def test_a_snapshot_with_another_license_covers_nothing(git_repo) -> None:
    manifest = 'license = "MIT"\ncopyright = "x"\n[files]\n"plant_protocol.py" = "sha256:00"\n'
    problems = details(git_repo(complete(**{VENDORED: "#!/usr/bin/env python3\n", SNAPSHOT: manifest})))
    assert problems[0].startswith(f"{SNAPSHOT}: must declare license = 'Apache-2.0'")
    assert sorted(p.split(":")[0] for p in problems[1:]) == [VENDORED, VENDORED]


def test_main_exit_codes(git_repo) -> None:
    root = git_repo(complete())
    assert cl.main(["--root", str(root)]) == 0
    (root / "LICENSE").unlink()
    assert cl.main(["--root", str(root)]) == 1


def test_build_and_workflow_files_need_a_header(git_repo) -> None:
    bare = {"docker/Dockerfile": "FROM scratch\n", "docker/isaac.Dockerfile": "FROM scratch\n",
            ".github/workflows/ci.yml": "on: push\n", ".github/workflows/x.yaml": "on: push\n"}
    problems = details(git_repo(complete(**bare)))
    assert sorted({p.split(":")[0] for p in problems}) == sorted(bare)
    headed = {name: HEADER + body for name, body in bare.items()}
    assert details(git_repo(complete(**headed))) == []


def test_other_yaml_and_dockerfile_lookalikes_are_not_sources(git_repo) -> None:
    files = {"docs/example.yml": "a: 1\n", "tests/fixtures/.github/workflows/ci.yml": "on: push\n",
             "docker/Dockerfile.md": "notes\n"}
    assert details(git_repo(complete(**files))) == []
