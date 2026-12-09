"""Release directory integrity regressions; temporary files only, no devices."""

import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("release_verifier", ROOT / "scripts/verify-teleop-release.py")
verifier = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verifier)


class TestReleaseIntegrity(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / "module.py").write_text("VALUE = 1\n")
        self.manifest = {
            "version": "2.3.1",
            "sha256": {"module.py": hashlib.sha256((self.root / "module.py").read_bytes()).hexdigest()},
        }
        self.write_manifest()

    def write_manifest(self):
        (self.root / "RELEASE.json").write_text(json.dumps(self.manifest))

    def test_pristine_release_passes_but_added_python_file_fails(self):
        self.assertEqual(verifier.verify(self.root), dict(version="2.3.1", checked=1, errors=[]))
        (self.root / "extra.py").write_text("# Unlisted module\n")
        self.assertIn("extra.py: unexpected file", verifier.verify(self.root)["errors"])

    def test_nested_hidden_file_is_not_exempted(self):
        output = self.root / ".runtime"
        output.mkdir()
        (output / ".extra.py").write_text("# No blanket runtime exclusions\n")
        self.assertIn(".runtime/.extra.py: unexpected file", verifier.verify(self.root)["errors"])

    def test_changed_and_missing_registered_files_fail(self):
        module = self.root / "module.py"
        module.write_text("VALUE = 2\n")
        self.assertIn("module.py: checksum mismatch", verifier.verify(self.root)["errors"])
        module.unlink()
        self.assertIn("module.py: missing/unsafe", verifier.verify(self.root)["errors"])

    def test_symlinks_are_rejected_even_with_matching_content(self):
        module = self.root / "module.py"
        original = self.root / "original.txt"
        module.rename(original)
        self.manifest["sha256"]["original.txt"] = self.manifest["sha256"]["module.py"]
        self.write_manifest()
        module.symlink_to(original.name)
        (self.root / "directory-link").symlink_to(self.root, target_is_directory=True)
        errors = verifier.verify(self.root)["errors"]
        self.assertTrue(any("module.py" in e and "symbolic link" in e for e in errors))
        self.assertTrue(any("directory-link" in e and "symbolic link" in e for e in errors))

    def test_malformed_manifest_and_unsafe_entries_fail_closed(self):
        digest = self.manifest["sha256"]["module.py"]
        invalid = [None, [], {}, {"version": "2.3.1", "sha256": {}},
                   {"version": "2.3.1", "sha256": {"module.py": "invalid"}}]
        invalid.extend({"version": "2.3.1", "sha256": {name: digest}} for name in
                       ("../module.py", "/module.py", "./module.py", "folder//module.py",
                        "folder/../module.py", "folder\\module.py", "RELEASE.json"))
        for manifest in invalid:
            with self.subTest(manifest=manifest):
                (self.root / "RELEASE.json").write_text(json.dumps(manifest))
                self.assertTrue(verifier.verify(self.root)["errors"])
        (self.root / "RELEASE.json").write_text("{invalid json")
        self.assertTrue(verifier.verify(self.root)["errors"])

    def test_duplicate_keys_and_manifest_symlink_fail_closed(self):
        path = self.root / "RELEASE.json"
        path.write_text('{"version":"2.3.1","sha256":{},"sha256":{}}')
        self.assertTrue(verifier.verify(self.root)["errors"])
        original = self.root / "manifest-copy.json"
        path.rename(original)
        path.symlink_to(original.name)
        self.assertTrue(verifier.verify(self.root)["errors"])


if __name__ == "__main__":
    unittest.main()
