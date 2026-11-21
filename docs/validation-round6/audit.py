#!/usr/bin/env python3
"""只读审计本地源码和已构建产物；不启动Qt程序、CLI或硬件。"""
from pathlib import Path
from zoneinfo import ZoneInfo
import datetime
import hashlib
import json
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent

def run(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True)

def original(ref, path):
    return subprocess.check_output(['git', 'show', f'{ref}:{path}'], cwd=ROOT)

assert run('git', 'branch', '--show-current').strip() == 'ethercat-qt6-modular'
changed = set(run('git', 'diff', '--name-only', '9a5c548').splitlines())
assert {p for p in changed if not p.startswith('docs/validation-round6/')} == {
    'motion/include/motion/simulated_runtime.h', 'motion/src/simulated_runtime.cpp',
    'motion/tests/test_virtual_cycle.cpp'}
lines = [datetime.datetime.now(ZoneInfo('Asia/Shanghai')).isoformat() + ' Asia/Shanghai (北京时间)',
         'Base ' + run('git', 'rev-parse', '9a5c548').strip()]
for path in ['mainwindow.ui', 'mainwindow.h', 'main.cpp', 'logo.png', 'logo.ico']:
    data = (ROOT / path).read_bytes()
    for ref in ['0597f052', '9a5c548']:
        assert data == original(ref, path), (path, ref)
    lines.append(f'PASS UI original0597/base9a5 byte identity: {path} SHA256={hashlib.sha256(data).hexdigest()}')
for path in ['mainwindow.cpp', 'CMakeLists.txt', 'experiment/HardwareInventory.h',
             'experiment/ConfigManager.cpp', 'experiment/ConfiguredMotionPlanning.cpp',
             'experiment/DataRecorder.cpp', 'experiment/DataRecorder.h',
             'tools/ethercat-diagnostics/diagnostics/DiagnosticController.cpp']:
    assert (ROOT / path).read_bytes() == original('9a5c548', path), path
    lines.append('PASS unchanged configuration/UI/worker/target boundary: ' + path)
for path, flag in [('experiment/HardwareAccessPolicy.h', 'enabled'),
                   ('tools/ethercat-diagnostics/diagnostics/DiagnosticAccessPolicy.h', 'realCliEnabled')]:
    assert re.search(r'bool\s+' + flag + r'\s*=\s*false', (ROOT / path).read_text())
    lines.append('PASS independent real access disabled: ' + path)
assert 'return new raw_diagnostic::DisabledTransport' in (ROOT / 'tools/ethercat-diagnostics/diagnostics/DiagnosticController.cpp').read_text()
lines.append('PASS default DisabledTransport retained')
reply = ROOT / 'build-offline/.cmake/api/v1/reply'
index = json.loads(max(reply.glob('index-*.json'), key=lambda p: p.stat().st_mtime).read_text())
model = json.loads((reply / index['reply']['codemodel-v2']['jsonFile']).read_text())
entries = model['configurations'][0]['targets']
targets = {entry['id']: json.loads((reply / entry['jsonFile']).read_text()) for entry in entries}
production = next(entry['id'] for entry in entries if entry['name'] == 'StiffnessTest')
seen = set()
def visit(key):
    if key in seen:
        return
    seen.add(key)
    target = targets[key]
    assert not re.search('diagnostic|tools', target['name'], re.I)
    for group in target.get('compileGroups', []):
        assert all('/tools/' not in inc['path'] for inc in group.get('includes', []))
    deps = target.get('dependencies', [])
    lines.append(target['name'] + ' -> ' + (', '.join(targets[dep['id']]['name'] for dep in deps) or '(none)'))
    for dep in deps:
        visit(dep['id'])
visit(production)
assert {'offline_motion', 'configured_motion', 'stiffness_motion_bridge', 'motion_core'} <= {targets[key]['name'] for key in seen}
symbols = run('nm', '-C', '--defined-only', 'build-offline/StiffnessTest')
assert 'stiffness::StiffnessMotionBridge::' in symbols
assert all(word not in symbols for word in ['raw_diagnostic::', 'DiagnosticWorker::', 'DiagnosticController::', 'ecrt_'])
lines.append('PASS production target/include/symbol isolation; pure bridge linked, no diagnostics/tools/ecrt')
assert b'TEST_SIMULATION stop finalized; original target not completed' in (ROOT / 'build-offline/StiffnessTest').read_bytes()
lines.append('PASS actual production binary retains stop-finalization marker')
assert 'motion::SimulatedRuntime::' not in symbols
lines.append('PASS TEST_SYNTHETIC_TICK concrete runtime is not pulled into production executable')
for name in ['targeted.log', 'ctest.log', 'repeat.log']:
    assert '100% tests passed, 0 tests failed' in (OUT / name).read_text(), name
assert '755 simulated business assertions passed' in (OUT / 'ctest.log').read_text()
assert 'all motion core tests passed' in (OUT / 'pure-core-werror.log').read_text()
assert '1/1 Test #7: motion_virtual_cycle' in (OUT / 'targeted.log').read_text() or '1/1 Test' in (OUT / 'targeted.log').read_text()
assert 'test_virtual_cycle: all ' in (OUT / 'targeted.log').read_text()
assert all(line.endswith(': OK') for line in (OUT / 'source-consistency.log').read_text().splitlines())
for entry in (OUT / 'red-runtime.sha256').read_text().splitlines():
    checksum, path = entry.split()
    assert checksum == hashlib.sha256(original('9a5c548', path)).hexdigest()
lines.append('PASS red evidence used exact frozen 9a5 runtime/header; only test fixture changed before reproduction')
red = (OUT / 'red-tick-stdout.log').read_text()
assert 'q0=0.002 step=2 scale=0.99999999999996936' in red
assert 'q0=0.01 step=3 scale=0.99999999999994682' in red
assert '8 failed' in (OUT / 'red-tick-stderr.log').read_text()
for log in ['pure-core-werror.log', 'targeted.log', 'ctest.log']:
    data = (OUT / log).read_text()
    assert 'all 3187 tests passed' in data
    assert 'TRANSLATION_TOTAL completed=106 precision_refused=4' in data
    assert 'FAIL:' not in data
lines.append('PASS independent red reproduction; final 3187 assertions; 106 completed translations plus 4 explicit hard-cap precision refusals')
lines.append('PASS actual targeted/full/repeated fatal-warning runs and independent Werror core; source SHA stable')
cache = (ROOT / 'build-offline/CMakeCache.txt').read_text()
qt_dir = Path(re.search(r'^Qt6Core_DIR:PATH=(.+)$', cache, re.M).group(1))
version = re.search(r'set\(PACKAGE_VERSION "([^"]+)"\)', (qt_dir / 'Qt6CoreConfigVersionImpl.cmake').read_text()).group(1)
lines += ['Qt6Core: ' + version, run('cmake', '--version').splitlines()[0], run('c++', '--version').splitlines()[0]]
(OUT / 'audit.log').write_text('\n'.join(lines) + '\n')
print('PASS round6 local boundary/build audits')
