#!/usr/bin/env python3
"""Compile the production wireless selection/application functions with I/O mocks."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

source_dir = Path(__file__).resolve().parents[1]
source = (source_dir / 'driver.c').read_text(encoding='utf-8')
worker_selection = re.search(
    r'run_wireless_step\(c,\s*([^,]+),\s*&s\)', source)
assert worker_selection, 'Production worker must select wireless ownership'
assert 'fcact.BuckFastChgActive' in worker_selection.group(1), (
    'Pending/local CP ownership must suppress wireless in the production worker')

def function(name):
    match = re.search(r'^static [^\n]*\b' + name + r'\([^;]*?\) \{', source, re.M)
    if not match:
        raise RuntimeError('Production function missing: ' + name)
    begin = match.start()
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[begin:end]

with tempfile.TemporaryDirectory(prefix='dada-wireless-') as tmp:
    tmp = Path(tmp)
    (tmp / 'wireless_driver.inc').write_text('\n\n'.join(function(name) for name in [
        'apply_buck_target', 'run_wireless_step', 'select_charging_target']), encoding='utf-8')
    executable = tmp / ('wireless_test.exe' if os.name == 'nt' else 'wireless_test')
    subprocess.run([os.environ.get('CC', 'gcc'), '-std=c17', '-Wall', '-Wextra', '-Werror',
                    '-I' + str(source_dir), '-I' + str(tmp),
                    str(Path(__file__).with_suffix('.c')), str(source_dir / 'buck_policy.c'),
                    '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
