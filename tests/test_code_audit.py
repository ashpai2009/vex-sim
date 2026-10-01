#!/usr/bin/env python3
"""Offline source-import checks: no network, compiler or robot code execution."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

TOOL = Path(__file__).resolve().parents[1] / 'tools/audit-code-repo.py'
spec = importlib.util.spec_from_file_location('code_audit', TOOL)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class CodeAuditTests(unittest.TestCase):
    def test_github_url_is_constrained(self):
        self.assertEqual(audit.github_identity('https://github.com/Team/Robot.git'), ('Team', 'Robot'))
        for bad in ('http://github.com/A/B', 'https://github.com/A/B?token=x',
                    'https://github.com/A/B/tree/main', 'https://user:secret@github.com/A/B',
                    'https://github.com.evil.example/A/B'):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                audit.github_identity(bad)

    def test_local_import_proposes_controls_without_running_code(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            source = base / 'team'
            (source / 'src').mkdir(parents=True)
            (source / 'src/main.cpp').write_text(
                'pros::Motor left(1, pros::E_MOTOR_GEARSET_18);\n'
                'pros::Motor right(2, pros::E_MOTOR_GEARSET_18);\n'
                'void autonomous() { for (;;) { /* never execute this */ } }\n'
                'void opcontrol() { master.get_analog(ANALOG_LEFT_Y); }\n')
            destination = audit.import_code(source, base / 'result')
            proposal = json.loads((destination / 'controls-proposal.json').read_text())
            self.assertEqual(len(proposal['motors']), 2)
            report = (destination / 'CODE_AUDIT.md').read_text()
            self.assertIn('src/main.cpp', report)
            self.assertIn('native adapter path', report)
            self.assertTrue((destination / 'source/src/main.cpp').exists())
            with self.assertRaises(ValueError):
                audit.import_code(source, destination)

    def test_build_headers_and_metadata_survive_snapshot(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            archive = base / 'repo.zip'
            with zipfile.ZipFile(archive, 'w') as output:
                output.writestr('robot-rev/src/main.cpp', '#include "Eigen/Core"')
                output.writestr('robot-rev/include/Eigen/Core', 'portable header')
                output.writestr('robot-rev/project.pros', '{"target":"v5"}')
                output.writestr('robot-rev/src/vendor/firmware/libpros.a', 'ARM binary')
            source = base / 'source'
            files = audit.collect_zip(archive, source)
            self.assertEqual([path.name for path in files], ['main.cpp'])
            self.assertEqual((source / 'include/Eigen/Core').read_text(), 'portable header')
            self.assertTrue((source / 'project.pros').is_file())
            audit.analyse(files, base, 'archive fixture', '')
            self.assertIn('./sim pros-run --headless', (base / 'CODE_AUDIT.md').read_text())
            self.assertFalse((source / 'src/vendor/firmware/libpros.a').exists())


    def test_vexcode_snapshot_reports_the_separate_runner(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            source = base / 'team'
            (source / 'src').mkdir(parents=True)
            (source / 'src/main.cpp').write_text('void autonomous() {}')
            (source / 'team.v5code').write_text('{}')
            destination = audit.import_code(source, base / 'result')
            report = (destination / 'CODE_AUDIT.md').read_text()
            self.assertIn('./sim vex-run --headless', report)
            self.assertIn(str(destination / 'source'), report)
            self.assertNotIn('.code-audit-', report)
            self.assertNotIn('./sim pros-run --headless', report)

    def test_archive_does_not_extract_traversal_or_symlinks(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            archive = base / 'repo.zip'
            with zipfile.ZipFile(archive, 'w') as output:
                output.writestr('robot-rev/src/main.cpp', 'void autonomous() {}')
                output.writestr('robot-rev/src/../../escape.cpp', 'bad')
                output.writestr('robot-rev/src/huge.cpp', 'x' * (audit.MAX_SOURCE + 1))
            with self.assertRaises(ValueError):
                audit.collect_zip(archive, base / 'source')
            self.assertFalse((base / 'escape.cpp').exists())


if __name__ == '__main__':
    unittest.main()
