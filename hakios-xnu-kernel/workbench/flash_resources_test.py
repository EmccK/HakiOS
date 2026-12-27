"""Resource and cache-directory regressions for the flash image.

Run with python3 workbench/flash_resources_test.py.
"""
import importlib.util
import plistlib
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'darwin/tools' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


image = load('mkimage26')
selection = load('select-system')


class FlashResources(unittest.TestCase):
    def test_ringtones_are_kept(self):
        self.assertTrue(image.flash_resource(selection, 'Library/Ringtones/Reflection.m4r'))

    def test_alert_sounds_are_kept_in_all_shipped_formats(self):
        for extension in ('.caf', '.wav', '.m4r'):
            path = 'System/Library/PrivateFrameworks/ToneLibrary.framework/AlertTones/Chord' + extension
            with self.subTest(extension=extension):
                self.assertTrue(image.flash_resource(selection, path))
                self.assertFalse(image.pruned(path))

    def test_unrelated_framework_media_stays_excluded(self):
        for path in (
            'System/Library/PrivateFrameworks/Other.framework/example.caf',
            'System/Library/PrivateFrameworks/Other.framework/example.wav',
            'System/Library/PrivateFrameworks/Other.framework/example.mp4',
            'System/Library/PrivateFrameworks/ToneLibrary.framework/Other/example.wav',
            'System/Library/PrivateFrameworks/ToneLibrary.framework/AlertTonesOther/example.wav',
        ):
            with self.subTest(path=path):
                self.assertFalse(image.flash_resource(selection, path))

    def test_localization_filter_still_applies(self):
        self.assertFalse(image.flash_resource(selection,
            'System/Library/PrivateFrameworks/ToneLibrary.framework/AlertTones/fr.lproj/tone.caf'))
        self.assertTrue(image.flash_resource(selection,
            'System/Library/PrivateFrameworks/ToneLibrary.framework/AlertTones/en.lproj/tone.caf'))

    def test_framework_tables_still_included(self):
        self.assertTrue(image.flash_resource(selection,
            'System/Library/PrivateFrameworks/Other.framework/table.bin'))

    def test_audio_resources_do_not_get_pruned(self):
        for path in ('Library/Ringtones/Reflection.m4r',
                     'System/Library/PrivateFrameworks/ToneLibrary.framework/AlertTones/Chord.caf'):
            self.assertFalse(image.pruned(path))


class CacheDirectories(unittest.TestCase):
    def test_metal_persistent_cache_directories_are_created_by_init(self):
        # Execute only the literal printf lines that generate cache directories.
        # The full image builder needs an SDK and firmware and is not run by this test.
        script = (ROOT / 'darwin/userland/root26-darwin.sh').read_text()
        lines = [line.split(' >> ', 1)[0] for line in script.splitlines()
                 if line.startswith("printf 'd") and '/private/var/db/' in line
                 and '/etc/var.skel' in line]
        generated = subprocess.run(['bash', '-c', '\n'.join(lines)],
                                   check=True, capture_output=True, text=True).stdout
        entries = {fields[4]: fields[:4] for line in generated.splitlines()
                   if len(fields := line.split('\t')) == 5}
        cache_code = ROOT / 'components/metal-a840'
        paths = set()
        for name, constant in (('annibalemetal_stitch.inc', 'RW_AIR_CACHE_DIR'),
                               ('annibalemetal_prewarm.inc', 'RW_HARVEST_DIR')):
            definition = re.search(r'#define\s+' + constant + r'\s+"([^"]+)"',
                                   (cache_code / name).read_text())
            self.assertIsNotNone(definition)
            paths.add(definition.group(1))
        paths.add('/private/var/db/annibale-ir3cache')
        for path in sorted(paths):
            with self.subTest(path=path):
                self.assertEqual(entries.get(path), ['d', '1777', '0', '0'])


class PandoraPipelineCache(unittest.TestCase):
    def test_window_server_keeps_environment_and_explicit_cache_override(self):
        script = (ROOT / 'darwin/userland/root26-darwin.sh').read_text()
        block = script.split("<<'PANDORA_GPU_JOBS_PY'\n", 1)[1].split('\nPANDORA_GPU_JOBS_PY', 1)[0]
        for override in (None, '1024'):
            with self.subTest(override=override), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'com.apple.backboardd.plist'
                env = {'DYLD_INSERT_LIBRARIES': '/hakios/lib/libhakios.dylib'}
                if override is not None:
                    env['ANNIBALE_PIPE_IDLE_MAX'] = override
                job = {'Label': 'com.apple.backboardd', 'EnvironmentVariables': env}
                path.write_bytes(plistlib.dumps(job))
                subprocess.run([sys.executable, '-c', block, str(path)], check=True)
                result = plistlib.loads(path.read_bytes())
                self.assertEqual(result['Label'], job['Label'])
                self.assertEqual(result['EnvironmentVariables']['DYLD_INSERT_LIBRARIES'],
                                 env['DYLD_INSERT_LIBRARIES'])
                self.assertEqual(result['EnvironmentVariables']['ANNIBALE_PIPE_IDLE_MAX'],
                                 override or '768')

    def test_window_server_without_environment_gets_cache_limit(self):
        script = (ROOT / 'darwin/userland/root26-darwin.sh').read_text()
        block = script.split("<<'PANDORA_GPU_JOBS_PY'\n", 1)[1].split('\nPANDORA_GPU_JOBS_PY', 1)[0]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'com.apple.backboardd.plist'
            path.write_bytes(plistlib.dumps({'Label': 'com.apple.backboardd'}))
            subprocess.run([sys.executable, '-c', block, str(path)], check=True)
            result = plistlib.loads(path.read_bytes())
            self.assertEqual(result['EnvironmentVariables'], {'ANNIBALE_PIPE_IDLE_MAX': '768'})


if __name__ == '__main__':
    unittest.main()
