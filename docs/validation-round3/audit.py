#!/usr/bin/env python3
"""仅审计本地构建/源码，不运行Qt程序或任何硬件命令。"""
from pathlib import Path
import datetime
import hashlib
import json
import re
import subprocess
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent

def run(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True)

def baseline(ref, path):
    return subprocess.check_output(['git', 'show', f'{ref}:{path}'], cwd=ROOT)

assert run('git', 'branch', '--show-current').strip() == 'ethercat-qt6-modular'
refs = ['0597f052', 'b8efab95', '493180b']
ui = ['mainwindow.ui', 'mainwindow.h', 'main.cpp', 'logo.png', 'logo.ico']
lines = ['SHA256 byte-boundary audit; no GUI launched.']
for path in ui:
    current = (ROOT / path).read_bytes()
    for ref in refs:
        assert baseline(ref, path) == current, (ref, path)
    lines.append(f'PASS {path}: identical to all three baselines; SHA256={hashlib.sha256(current).hexdigest()}')
for path in ['mainwindow.cpp', 'experiment/DataRecorder.cpp', 'experiment/DataRecorder.h']:
    assert baseline('493180b', path) == (ROOT / path).read_bytes(), path
    lines.append(f'PASS unchanged this round: {path}')
(OUT / 'ui-and-recorder.txt').write_text('\n'.join(lines) + '\n')

reply = ROOT / 'build-offline/.cmake/api/v1/reply'
index = json.loads(max(reply.glob('index-*.json'), key=lambda p: p.stat().st_mtime).read_text())
model = json.loads((reply / index['reply']['codemodel-v2']['jsonFile']).read_text())
entries = model['configurations'][0]['targets']
targets = {entry['name']: json.loads((reply / entry['jsonFile']).read_text()) for entry in entries}
names = {entry['id']: entry['name'] for entry in entries}
lines = ['CMake file-api dependency closure and local symbol audit:']
for name in ['StiffnessTest', 'offline_motion', 'configured_motion', 'stiffness_motion_bridge', 'motion_core', 'EthercatDiagnostics', 'ethercat_diagnostic_core']:
    deps = sorted(names[dep['id']] for dep in targets[name].get('dependencies', []))
    lines.append(f'{name} -> {", ".join(deps) or "(none)"}')
seen = set()
def visit(name):
    if name in seen:
        return
    seen.add(name)
    for dep in targets[name].get('dependencies', []):
        visit(names[dep['id']])
visit('StiffnessTest')
assert {'offline_motion', 'configured_motion', 'stiffness_motion_bridge', 'motion_core'} <= seen
assert not any('diagnostic' in name.lower() or 'tools' in name.lower() for name in seen)
for name in seen:
    for group in targets[name].get('compileGroups', []):
        for inc in group.get('includes', []):
            assert '/tools/' not in inc['path'], (name, inc)
for path in (ROOT / 'experiment').glob('*'):
    if path.suffix in ('.h', '.cpp'):
        assert not re.search(r'^\s*#\s*include[^\n]*(?:tools/|diagnostics/)', path.read_text(), re.M), path
symbols = run('nm', '-C', '--defined-only', 'build-offline/StiffnessTest')
assert 'stiffness::StiffnessMotionBridge::' in symbols
for forbidden in ['raw_diagnostic::', 'DiagnosticWorker::', 'DiagnosticController::', 'ecrt_']:
    assert forbidden not in symbols, forbidden
for path, flag in [('experiment/HardwareAccessPolicy.h', 'enabled'), ('tools/ethercat-diagnostics/diagnostics/DiagnosticAccessPolicy.h', 'realCliEnabled')]:
    assert re.search(r'bool\s+' + flag + r'\s*=\s*false', (ROOT / path).read_text()), path
    lines.append(f'PASS independent real access disabled: {path}')
controller = (ROOT / 'tools/ethercat-diagnostics/diagnostics/DiagnosticController.cpp').read_text()
assert 'return new raw_diagnostic::DisabledTransport' in controller
lines += ['PASS production closure includes pure bridge/config/core, no diagnostic/tools targets or include directories.',
          'PASS experiment shared configuration/adapter sources do not include diagnostic/tools.',
          'PASS actual production symbols include pure bridge; no raw_diagnostic, DiagnosticWorker/Controller, ecrt symbols.',
          'PASS tool default factory is DisabledTransport. Legacy Modbus/MotorCoordinator compiled classes are not removed; hardware access remains gated.']
(OUT / 'dependency-audit.txt').write_text('\n'.join(lines) + '\n')

lines = ['Verified original code; static evidence, not observed hardware failures.']
for path, lo, hi in [('experiment/OfflineMotionBackend.cpp', 46, 55), ('experiment/OfflineMotionBackend.cpp', 82, 89), ('experiment/OfflineMotionBackend.cpp', 104, 114), ('motion/src/motion_service.cpp', 18, 51), ('motion/src/ipc.cpp', 115, 121), ('motion/src/ipc.cpp', 158, 165)]:
    lines.append(f'\n493180b:{path}:{lo}-{hi}')
    source = baseline('493180b', path).decode().splitlines()
    lines += [f'{number}: {source[number-1]}'.rstrip() for number in range(lo, hi+1)]
(OUT / 'verified-review.txt').write_text('\n'.join(lines) + '\n')

cache = (ROOT / 'build-offline/CMakeCache.txt').read_text()
qt_dir = Path(re.search(r'^Qt6Core_DIR:PATH=(.+)$', cache, re.M).group(1))
qt_metadata = qt_dir / 'Qt6CoreConfigVersionImpl.cmake'
qt_version = re.search(r'set\(PACKAGE_VERSION "([^"]+)"\)', qt_metadata.read_text()).group(1)
env = [datetime.datetime.now(ZoneInfo('Asia/Shanghai')).isoformat() + ' Asia/Shanghai (北京时间)',
       'Local base: ' + run('git', 'rev-parse', '493180b').strip(),
       run('cmake', '--version').strip(), run('c++', '--version').strip(),
       'Qt6Core: ' + qt_version + ' (actual CMake metadata: ' + str(qt_metadata) + ')',
       'Only offline compile, QCoreApplication/fake tests, nm and git reads; no GUI/real CLI/hardware/deploy/push.']
(OUT / 'environment.txt').write_text('\n\n'.join(env) + '\n')
print('PASS local UI/DataRecorder, dependency/symbol, disabled-policy and baseline review audits')
