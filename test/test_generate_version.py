from __future__ import annotations

import pathlib
import subprocess
import tempfile
import unittest

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / "scripts" / "generate_version.py"


def git_info(folder: pathlib.Path) -> tuple[str, str]:
    """Only the functions of the script, because it writes files when it is imported."""
    names: dict = {}
    exec(SCRIPT.read_text(encoding="utf-8-sig").split('if __name__ == "__main__":')[0], names)
    return names["_get_git_info"](folder)


class GitInfoTests(unittest.TestCase):
    def test_a_library_inside_of_another_repository_does_not_show_its_commit(self) -> None:
        with tempfile.TemporaryDirectory() as name:
            outer = pathlib.Path(name)
            library = outer / "lib" / "EE871"
            library.mkdir(parents=True)

            def git(*command: str) -> str:
                return subprocess.run(["git", "-c", "user.name=x", "-c", "user.email=x@example.com", "-c", "commit.gpgsign=false", *command],
                                      cwd=outer, check=True, capture_output=True, text=True).stdout.strip()

            self.assertEqual(("unknown", "unknown"), git_info(library))
            (library / "file.txt").write_text("one")
            git("init", "-q")
            git("add", "-A")
            git("commit", "-qm", "one")
            commit = git("rev-parse", "HEAD")

            self.assertEqual((commit, "clean"), git_info(outer))
            self.assertEqual(("unknown", "unknown"), git_info(library))
            (library / "file.txt").write_text("two and more")
            self.assertEqual((commit, "dirty"), git_info(outer))
            self.assertEqual(("unknown", "unknown"), git_info(library))


if __name__ == "__main__":
    unittest.main()
