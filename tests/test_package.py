"""Source-only checks run everywhere. Inspect each binary when toeexpand is installed."""

import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from src.lasercontroller import scan
from tools import build_tox


EXPAND = shutil.which('toeexpand') or '/Applications/TouchDesigner.app/Contents/MacOS/toeexpand'


class PackageTests(unittest.TestCase):
    def test_sources_resolve_to_embedded_code(self):
        for name in build_tox.MODULES + build_tox.CALLBACKS:
            code = build_tox.embedded(name)
            compile(code, name, 'exec')
            self.assertNotIn('from . import', code)
            self.assertNotIn('/project1', code)
            self.assertNotIn('sys.path', code)

    def test_release_matches_sources(self):
        self.assertEqual(json.loads(build_tox.MANIFEST.read_text(encoding='utf-8')),
                         build_tox.manifest(), 'Rebuild all .tox files in TouchDesigner')

    @unittest.skipUnless(Path(EXPAND).is_file(), 'Install TouchDesigner to inspect .tox files')
    def test_embedded_files_match(self):
        for path in build_tox.ARTIFACTS:
            with self.subTest(path=path), tempfile.TemporaryDirectory() as tmp:
                file = shutil.copy2(path, tmp)
                # The macOS 2025 utility returns 1 even after successful expansion.
                result = subprocess.run([EXPAND, Path(file).name], cwd=tmp, capture_output=True)
                tree = Path(str(file) + '.dir')
                self.assertTrue(tree.is_dir() and tree.with_suffix('.toc').is_file(), result.stderr)
                if path == build_tox.COMPONENT:
                    self._check_dat_sources(tree, 'LaserController', build_tox.MODULES + build_tox.CALLBACKS)
                else:
                    self._check_dat_sources(tree, 'LaserPreview',
                                            build_tox.PREVIEW_MODULES + build_tox.PREVIEW_CALLBACKS)
                for entry in tree.rglob('*'):
                    if entry.is_file():
                        content = entry.read_bytes()
                        for forbidden in (b'/project1/', b'/lc_build_', b'/Users/', b'TDAsyncIO', b'mcp_webserver'):
                            self.assertNotIn(forbidden, content, str(entry))

    def _check_dat_sources(self, tree, comp_name, names):
        dirs = [entry for entry in tree.rglob(comp_name) if entry.is_dir()]
        self.assertEqual(len(dirs), 1)
        comp = dirs[0]
        parameters = comp.with_suffix('.cparm').read_text()
        self.assertIn('Quality "Quality (%)" 1 3 0 0 3 100 100 2 70', parameters)
        self.assertNotIn('Targetfps', parameters + comp.with_suffix('.parm').read_text())
        if comp_name in ('LaserController', 'LaserPreview'):
            self.assertEqual(parameters.count('not me.par.Autostep.eval()'), 2)
            self.assertIn('Live Spacing Load (%)', parameters)
            counts = (comp / 'counts.parm').read_text()
            for i, channel in enumerate(scan.metrics(None)):
                self.assertIn(f'const{i}name 0 {channel}\n', counts)
            self.assertIn(b'spacing_load_pct', (comp / 'report.table').read_bytes())
            self.assertEqual(parameters.count(' Redadvance '), 1)
            self.assertEqual(parameters.count(' Darkbefore '), 1)
            self.assertEqual(parameters.count(' Darkafter '), 1)
            self.assertEqual(parameters.count(' Retrace '), 1)
            self.assertIn('Redadvance "Red Delta (samples)" 1 3 0 0 3 16 16 2 2 "" "" Sampling', parameters)
        if comp_name == 'LaserController':
            self.assertIn('192.168.1.1 "" Output', parameters)
            self.assertRegex(comp.with_suffix('.parm').read_text(), r'Laserip \d+ 192\.168\.1\.1')
        if comp_name == 'LaserPreview':
            for excluded in ('transport', 'controller', 'controls', 'qualification'):
                self.assertFalse((comp / (excluded + '.text')).exists())
            for dat in comp.rglob('*.text'):
                self.assertNotIn(b'import socket', dat.read_bytes(), str(dat))
        for name in names:
            source = (comp / (name + '.text')).read_bytes()
            self.assertTrue(source.endswith(build_tox.embedded(name).encode()), name)
            params = (comp / (name + '.parm')).read_text()
            self.assertNotIn('syncfile 0 on', params)
            self.assertNotIn('loadonstart 0 on', params)
            self.assertNotIn('file 0 ', params)
