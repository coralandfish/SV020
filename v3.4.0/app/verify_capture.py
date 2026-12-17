"""SV020 电机联动拍照纯 mock 定向测试。

不访问真实相机、STM32、串口或任何真实运动程序；外部命令由假 Popen 代替。
运行：python verify_capture.py
"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
import threading
import time
import traceback
from pathlib import Path
from unittest import mock

import numpy as np

import engine
import capture_core as core


def pump(app, rounds=3):
    for _ in range(rounds):
        app.processEvents()
        time.sleep(0.002)


def wait_for(predicate, timeout=5.0, app=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if app is not None:
            app.processEvents()
        if predicate():
            return True
        time.sleep(0.003)
    if app is not None:
        app.processEvents()
    return bool(predicate())


def expect_error(fn, kind=Exception):
    try:
        fn()
    except kind as exc:
        return exc
    except Exception as exc:
        raise AssertionError(f'异常类型不符：期望 {kind.__name__}，实际 {type(exc).__name__}: {exc}')
    raise AssertionError('预期的异常未发生：' + getattr(fn, '__name__', repr(fn)))


def make_cfg(kind, **updates):
    cfg = copy.deepcopy(core.default_settings(kind))
    for key, value in updates.items():
        if isinstance(value, dict) and isinstance(cfg.get(key), dict):
            cfg[key].update(value)
        else:
            cfg[key] = value
    return cfg


def count_events(events, kind):
    return sum(1 for event in events if event.get('type') == kind)


class FakeCamera:
    """假 OpenCV 相机：记录打开/取帧参数，并按 plan 返回成功、超时或延迟。"""
    instances = []
    plan = []
    open_error = None

    @classmethod
    def reset(cls, plan=None, open_error=None):
        cls.instances = []
        cls.plan = list(plan or [])
        cls.open_error = open_error

    def __init__(self, index, width, height):
        self.index = int(index)
        self.width = int(width)
        self.height = int(height)
        self.opened = False
        self.released = False
        self.reads = []
        self.serial = len(FakeCamera.instances)
        FakeCamera.instances.append(self)

    def open(self):
        if FakeCamera.open_error:
            raise core.CaptureError(FakeCamera.open_error)
        self.opened = True

    def read_fresh(self, flush_frames, timeout_s, stop_event):
        self.reads.append({'flush_frames': int(flush_frames), 'timeout_s': float(timeout_s)})
        step = FakeCamera.plan.pop(0) if FakeCamera.plan else 'ok'
        if step.startswith('delay:'):
            delay = float(step.split(':', 1)[1])
            if stop_event.wait(delay):
                raise core.CaptureCancelled('用户停止采集')
            step = 'ok'
        if step == 'timeout':
            raise core.CaptureTimeout('相机取帧超时（mock）')
        if step == 'error':
            raise core.CaptureError('相机读取失败（mock）')
        if step == 'badres':
            return np.zeros((10, 10, 3), np.uint8)
        fill = (self.serial * 37 + len(self.reads) * 11 + 17) % 255 + 1
        return np.full((self.height, self.width, 3), fill, np.uint8)

    def release(self):
        self.released = True


class FakePopen:
    """假外部进程：不创建任何真实进程，用于验证 shell=False、参数、超时与不重发。"""
    instances = []
    behaviors = []

    @classmethod
    def reset(cls, behaviors=None):
        cls.instances = []
        cls.behaviors = list(behaviors or [])

    def __init__(self, argv, **kwargs):
        self.argv = list(argv)
        self.kwargs = dict(kwargs)
        self.behavior = FakePopen.behaviors.pop(0) if FakePopen.behaviors else 'ok'
        self.exited = False
        self.code = None
        self.terminated = False
        self.killed = False
        FakePopen.instances.append(self)

    def poll(self):
        if self.exited:
            return self.code
        if self.behavior == 'ok':
            self.exited, self.code = True, 0
            return 0
        if self.behavior == 'exit1':
            self.exited, self.code = True, 1
            return 1
        if self.behavior in ('timeout', 'hang'):
            if self.terminated:
                self.exited, self.code = True, -15
                return -15
            return None
        return None

    def terminate(self):
        self.terminated = True

    def kill(self):
        self.killed = True
        self.terminated = True
        self.exited, self.code = True, -9

    def wait(self, timeout=None):
        if self.terminated:
            self.exited, self.code = True, -15
            return -15
        return self.code if self.exited else None


def fake_factory(cfg):
    return FakeCamera(cfg['camera_index'], cfg['width'], cfg['height'])


def run_in_thread(fn):
    box = {}

    def worker():
        try:
            box['result'] = fn()
        except BaseException as exc:
            box['error'] = exc
            box['trace'] = traceback.format_exc()

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    return thread, box


def test_settings(base):
    results = Path(engine.results_dir())
    cal_path, rec_path = core.settings_file('calibration'), core.settings_file('reconstruction')
    assert cal_path != rec_path and cal_path.name == 'calibration.json' and rec_path.name == 'reconstruction.json'
    assert cal_path.parent == results / 'capture_settings'
    cal, rec = core.default_settings('calibration'), core.default_settings('reconstruction')
    assert cal['motor_mode'] == 'manual' and rec['motor_mode'] == 'manual'
    assert cal['save_dir'] != rec['save_dir'] and cal['external']['exe'] == ''
    cal.update(count=12, save_dir=str(base / 'cal_out'), settle_s=0.0, direction=-1)
    rec.update(count=7, save_dir=str(base / 'rec_out'), settle_s=0.1, motor_mode='timed')
    assert core.save_settings('calibration', cal) == cal_path
    assert core.save_settings('reconstruction', rec) == rec_path
    cal_loaded, rec_loaded = core.load_settings('calibration'), core.load_settings('reconstruction')
    assert cal_loaded['count'] == 12 and cal_loaded['save_dir'] == str(base / 'cal_out')
    assert cal_loaded['direction'] == -1 and cal_loaded['motor_mode'] == 'manual'
    assert rec_loaded['count'] == 7 and rec_loaded['save_dir'] == str(base / 'rec_out')
    assert rec_loaded['motor_mode'] == 'timed' and rec_loaded['timed']['period_s'] == 3.0
    rec_loaded['count'] = 9
    core.save_settings('reconstruction', rec_loaded)
    assert core.load_settings('calibration')['count'] == 12
    assert core.load_settings('reconstruction')['count'] == 9

    bad = copy.deepcopy(rec_loaded)
    bad['settle_s'], bad['timed']['tolerance_s'] = 3.0, 0.4
    expect_error(lambda: core.save_settings('reconstruction', bad), ValueError)
    assert core.load_settings('reconstruction')['count'] == 9
    bad = copy.deepcopy(cal_loaded)
    bad['direction'] = 0
    expect_error(lambda: core.validate_settings(bad, 'calibration'), ValueError)
    bad = copy.deepcopy(cal_loaded)
    bad['count'] = 0
    expect_error(lambda: core.validate_settings(bad, 'calibration'), ValueError)
    bad = copy.deepcopy(cal_loaded)
    bad['motor_mode'] = 'external'
    expect_error(lambda: core.validate_settings(bad, 'calibration'), ValueError)
    exe = base / 'dummy_tool.exe'
    exe.write_bytes(b'')
    bad['external']['exe'] = str(exe)
    bad['external']['args_template'] = '{unknown}'
    expect_error(lambda: core.validate_settings(bad, 'calibration'), ValueError)
    bad['external']['args_template'] = '"unclosed'
    expect_error(lambda: core.validate_settings(bad, 'calibration'), ValueError)
    bad['external']['args_template'] = '--angle {angle}'
    assert core.validate_settings(bad, 'calibration')['external']['exe'] == str(exe)
    return '两套 JSON 独立持久化、默认手动模式、外部模式未默认启用、非法设置被拒绝'


def test_dirs_and_template(base):
    base_dir = base / 'sessions'
    first = core.create_session_dir(base_dir)
    second = core.create_session_dir(base_dir)
    assert first != second and first.is_dir() and second.is_dir()
    (first / 'keep.txt').write_text('keep', encoding='utf8')
    third = core.create_session_dir(base_dir)
    assert third != first and (first / 'keep.txt').read_text('utf8') == 'keep'
    assert core.tokenize_template(' --angle "a b"  \'c d\' C:\\data\\out  "" ') == [
        '--angle', 'a b', 'c d', 'C:\\data\\out', '']
    expect_error(lambda: core.tokenize_template('"unclosed'), ValueError)
    exe = base / 'motion_tool.exe'
    exe.write_bytes(b'')
    cfg = make_cfg('reconstruction', motor_mode='external', start_angle=5.0, step_deg=10.0, direction=-1)
    cfg['external'].update(
        exe=str(exe),
        args_template='--angle {angle:.2f} --step {step:g} --dir {direction:+d} --delta {delta:+.1f} '
                      '--i {index}/{count} --start {start:g} --path "C:\\data\\out"',
        timeout_s=2.0)
    cmd = core.build_command(cfg, 2)
    assert cmd == [str(exe), '--angle', '-15.00', '--step', '10', '--dir', '-1', '--delta', '-10.0',
                   '--i', '2/36', '--start', '5', '--path', 'C:\\data\\out'], cmd
    cfg['external']['args_template'] = '{bad}'
    expect_error(lambda: core.validate_settings(cfg, 'reconstruction'), ValueError)
    return '新目录防覆盖；模板拆分/占位符格式化正确，未知占位符被拒绝'


def test_manual_pose_camera(base):
    events = []
    FakeCamera.reset(['ok', 'ok'])
    cfg = make_cfg('calibration', width=64, height=48, settle_s=0.0, flush_frames=2, count=5)
    out = core.create_session_dir(base / 'manual_pose')
    session = core.CaptureSession('calibration', 'camera', cfg, out, notify=events.append,
                                  camera_factory=fake_factory)
    thread, box = run_in_thread(session.run)
    assert wait_for(lambda: count_events(events, 'pose_ready') == 1), events
    camera = FakeCamera.instances[-1]
    assert camera.opened and not camera.released
    assert session.control.shoot()
    assert wait_for(lambda: count_events(events, 'frame') == 1 and count_events(events, 'pose_ready') == 2), events
    assert (out / 'frame_0000.png').is_file()
    assert session.control.shoot()
    assert wait_for(lambda: count_events(events, 'frame') == 2 and count_events(events, 'pose_ready') == 3), events
    assert session.control.finish()
    thread.join(5)
    assert not thread.is_alive(), '手动姿态采集线程未结束'
    assert 'error' not in box, box.get('trace')
    result = box['result']
    assert result['complete'] and result['saved_count'] == 2 and result['expected_count'] is None
    meta = core.verify_session(out, 'camera')
    assert [r['file'] for r in meta['frames']] == ['frame_0000.png', 'frame_0001.png']
    assert all(r['angle_deg'] is None for r in meta['frames'])
    assert not (out / 'angles_axis.json').exists() and not (out / 'angles_scan.json').exists()
    assert sorted(p.name for p in out.glob('*.png')) == ['frame_0000.png', 'frame_0001.png']
    assert len(camera.reads) == 2 and all(r['flush_frames'] == 2 for r in camera.reads)
    assert camera.released
    return '相机标定手动变姿态单拍多张，完成前不完整、完成后可校验并释放相机'


def test_axis_manual_scan(base):
    events = []
    FakeCamera.reset(['ok'] * 4)
    cfg = make_cfg('calibration', width=64, height=48, settle_s=0.0, flush_frames=3, motor_mode='manual',
                   start_angle=10.0, step_deg=15.0, direction=-1, count=4)
    out = core.create_session_dir(base / 'axis_manual')
    session = core.CaptureSession('calibration', 'axis', cfg, out, notify=events.append,
                                  camera_factory=fake_factory)
    thread, box = run_in_thread(session.run)
    assert wait_for(lambda: count_events(events, 'frame') >= 1 and count_events(events, 'manual') == 1), events
    types = [event['type'] for event in events]
    assert types.index('frame') < types.index('manual'), '第 0 帧必须先拍，之后才提示第 1 帧'
    first_manual = next(event for event in events if event['type'] == 'manual')
    assert first_manual['index'] == 1 and abs(first_manual['angle_deg'] - (-5.0)) < 1e-9
    assert (out / 'frame_0000.png').is_file() and not (out / 'frame_0001.png').exists()
    assert json.loads((out / 'angles_axis.json').read_text('utf8')) == [10.0]
    for index in range(1, 4):
        assert wait_for(lambda index=index: any(e['type'] == 'manual' and e['index'] == index for e in events)), events
        assert session.control.confirm_manual()
    thread.join(5)
    assert not thread.is_alive(), '转轴手动采集线程未结束'
    assert 'error' not in box, box.get('trace')
    expected_angles = [10.0, -5.0, -20.0, -35.0]
    meta = core.verify_session(out, 'axis')
    assert [r['angle_deg'] for r in meta['frames']] == expected_angles
    assert json.loads((out / 'angles_axis.json').read_text('utf8')) == expected_angles
    expected_files = ['frame_0000.png', 'frame_0001.png', 'frame_0002.png', 'frame_0003.png']
    assert sorted(p.name for p in out.glob('*.png')) == expected_files
    camera = FakeCamera.instances[-1]
    assert len(camera.reads) == 4 and all(r['flush_frames'] == 3 for r in camera.reads) and camera.released
    expect_error(lambda: core.CaptureSession('calibration', 'axis', cfg, out, camera_factory=fake_factory).run(),
                 core.CaptureError)
    return '转轴手动逐步确认：首帧 0 先拍、每帧确认后取新帧、angles_axis.json 逐帧严格对应、非空目录拒绝覆盖'


def test_partial_and_stop(base):
    events = []
    FakeCamera.reset(['ok', 'delay:5'])
    cfg = make_cfg('calibration', width=64, height=48, settle_s=0.0, flush_frames=2,
                   motor_mode='manual', count=3)
    out = core.create_session_dir(base / 'axis_partial')
    session = core.CaptureSession('calibration', 'axis', cfg, out, notify=events.append,
                                  camera_factory=fake_factory)
    thread, box = run_in_thread(session.run)
    assert wait_for(lambda: count_events(events, 'manual') == 1), events
    camera = FakeCamera.instances[-1]
    session.control.request_stop()
    thread.join(3)
    assert not thread.is_alive(), '停止后线程未及时结束'
    assert isinstance(box.get('error'), core.CaptureCancelled), box.get('trace')
    meta = json.loads((out / 'capture.json').read_text('utf8'))
    assert meta['complete'] is False and meta['status'] == 'stopped' and meta['saved_count'] == 1
    assert json.loads((out / 'angles_axis.json').read_text('utf8')) == [0.0]
    assert sorted(p.name for p in out.glob('*.png')) == ['frame_0000.png']
    expect_error(lambda: core.verify_session(out, 'axis'), ValueError)
    assert camera.released
    return '停止后不完整目录仅保留已保存帧与对应角度，camera.release 已调用'


def test_timed_scan(base):
    events = []
    FakeCamera.reset(['ok', 'ok', 'ok'])
    cfg = make_cfg('reconstruction', width=32, height=24, settle_s=0.0, flush_frames=3,
                   grab_timeout_s=0.5, motor_mode='timed', start_angle=5.0, step_deg=15.0,
                   direction=-1, count=3, timed={'period_s': 0.2, 'tolerance_s': 0.08})
    out = core.create_session_dir(base / 'timed_ok')
    session = core.CaptureSession('reconstruction', 'scan', cfg, out, notify=events.append,
                                  camera_factory=fake_factory)
    started = time.monotonic()
    result = session.run()
    elapsed = time.monotonic() - started
    assert elapsed >= 0.36, elapsed
    assert result['complete'] and result['saved_count'] == 3
    assert any('名义值' in warning for warning in result['warnings'])
    meta = core.verify_session(out, 'scan')
    angles = [5.0, -10.0, -25.0]
    assert [r['angle_deg'] for r in meta['frames']] == angles
    assert meta['warnings'] and '名义值' in meta['warnings'][0]
    saved = json.loads((out / 'angles_scan.json').read_text('utf8'))
    assert saved['angles_deg'] == {'frame_0000.png': 5.0, 'frame_0001.png': -10.0, 'frame_0002.png': -25.0}
    camera = FakeCamera.instances[-1]
    assert camera.released and len(camera.reads) == 3
    assert all(r['flush_frames'] == 3 and r['timeout_s'] == 0.5 for r in camera.reads)

    FakeCamera.reset(['ok', 'timeout'])
    cfg_fail = make_cfg('reconstruction', width=32, height=24, settle_s=0.0, flush_frames=2,
                        grab_timeout_s=0.5, motor_mode='timed', count=3,
                        timed={'period_s': 0.05, 'tolerance_s': 0.02})
    out_fail = core.create_session_dir(base / 'timed_timeout')
    session_fail = core.CaptureSession('reconstruction', 'scan', cfg_fail, out_fail,
                                       camera_factory=fake_factory)
    error = expect_error(session_fail.run, core.CaptureTimeout)
    assert '超时' in str(error)
    meta_fail = json.loads((out_fail / 'capture.json').read_text('utf8'))
    assert meta_fail['complete'] is False and meta_fail['status'] == 'failed' and meta_fail['saved_count'] == 1
    assert json.loads((out_fail / 'angles_scan.json').read_text('utf8'))['angles_deg'] == {'frame_0000.png': 0.0}
    assert sorted(p.name for p in out_fail.glob('*.png')) == ['frame_0000.png']
    expect_error(lambda: core.verify_session(out_fail, 'scan'), ValueError)
    assert FakeCamera.instances[-1].released

    FakeCamera.reset(['ok', 'delay:0.12'])
    cfg_late = make_cfg('reconstruction', width=32, height=24, settle_s=0.0, flush_frames=2,
                        grab_timeout_s=0.5, motor_mode='timed', count=2,
                        timed={'period_s': 0.06, 'tolerance_s': 0.02})
    out_late = core.create_session_dir(base / 'timed_late')
    session_late = core.CaptureSession('reconstruction', 'scan', cfg_late, out_late,
                                       camera_factory=fake_factory)
    expect_error(session_late.run, core.CaptureTimeout)
    assert sorted(p.name for p in out_late.glob('*.png')) == ['frame_0000.png']
    assert json.loads((out_late / 'capture.json').read_text('utf8'))['complete'] is False
    assert FakeCamera.instances[-1].released
    return '定时跟拍：周期拍摄、名义角度提示、取帧超时/超出定时窗口即停止且不漏标、释放相机'


def test_external_mode(base):
    exe = base / 'motion_tool.exe'
    exe.write_bytes(b'')
    template = '--angle {angle:g} --step {step:g} --direction {direction:+d} --index {index}'
    cfg = make_cfg('calibration', width=32, height=24, settle_s=0.0, flush_frames=2,
                   grab_timeout_s=0.5, motor_mode='external', start_angle=0.0, step_deg=10.0,
                   direction=-1, count=3)
    cfg['external'].update(exe=str(exe), args_template=template, timeout_s=0.5)

    events = []
    FakeCamera.reset(['ok', 'ok', 'ok'])
    FakePopen.reset(['ok', 'ok'])
    out = core.create_session_dir(base / 'ext_ok')
    session = core.CaptureSession('calibration', 'axis', cfg, out, notify=events.append,
                                  camera_factory=fake_factory, popen_factory=FakePopen)
    result = session.run()
    assert result['complete'] and result['saved_count'] == 3
    meta = core.verify_session(out, 'axis')
    assert [r['angle_deg'] for r in meta['frames']] == [0.0, -10.0, -20.0]
    assert len(FakePopen.instances) == 2, '第 0 帧不应执行外部命令，其余每帧最多一次'
    frame_at = [i for i, e in enumerate(events) if e['type'] == 'frame'][0]
    status_at = [i for i, e in enumerate(events) if e['type'] == 'status' and '启动外部运动程序' in e['text']][0]
    assert frame_at < status_at, '第 0 帧必须先于外部运动命令拍摄'
    first, second = FakePopen.instances
    exe_text = str(exe.resolve())
    assert first.argv == [exe_text, '--angle', '-10', '--step', '10', '--direction', '-1', '--index', '1']
    assert second.argv == [exe_text, '--angle', '-20', '--step', '10', '--direction', '-1', '--index', '2']
    for proc in FakePopen.instances:
        assert proc.kwargs.get('shell') is False
        assert proc.kwargs.get('cwd') == str(exe.resolve().parent)
    assert FakeCamera.instances[-1].released

    FakeCamera.reset(['ok', 'ok'])
    FakePopen.reset(['exit1'])
    out_bad = core.create_session_dir(base / 'ext_exit1')
    session_bad = core.CaptureSession('calibration', 'axis', cfg, out_bad, camera_factory=fake_factory,
                                      popen_factory=FakePopen)
    error = expect_error(session_bad.run, core.CaptureError)
    assert not isinstance(error, core.CaptureTimeout) and '退出码 1' in str(error)
    assert len(FakePopen.instances) == 1, '非零退出不得重发'
    assert sorted(p.name for p in out_bad.glob('*.png')) == ['frame_0000.png']
    assert json.loads((out_bad / 'capture.json').read_text('utf8'))['complete'] is False
    assert FakeCamera.instances[-1].released

    FakeCamera.reset(['ok', 'ok'])
    FakePopen.reset(['timeout'])
    cfg_timeout = copy.deepcopy(cfg)
    cfg_timeout['external']['timeout_s'] = 0.05
    out_timeout = core.create_session_dir(base / 'ext_timeout')
    session_timeout = core.CaptureSession('calibration', 'axis', cfg_timeout, out_timeout,
                                          camera_factory=fake_factory, popen_factory=FakePopen)
    started = time.monotonic()
    expect_error(session_timeout.run, core.CaptureTimeout)
    assert time.monotonic() - started < 1.5
    assert len(FakePopen.instances) == 1 and FakePopen.instances[0].terminated
    assert sorted(p.name for p in out_timeout.glob('*.png')) == ['frame_0000.png']
    assert json.loads((out_timeout / 'capture.json').read_text('utf8'))['complete'] is False
    assert FakeCamera.instances[-1].released

    FakeCamera.reset(['ok', 'ok'])
    FakePopen.reset(['hang'])
    cfg_hang = copy.deepcopy(cfg)
    cfg_hang['external']['timeout_s'] = 5.0
    out_hang = core.create_session_dir(base / 'ext_stop')
    session_hang = core.CaptureSession('calibration', 'axis', cfg_hang, out_hang,
                                       camera_factory=fake_factory, popen_factory=FakePopen)
    thread, box = run_in_thread(session_hang.run)
    assert wait_for(lambda: len(FakePopen.instances) == 1)
    session_hang.control.request_stop()
    thread.join(3)
    assert not thread.is_alive()
    assert isinstance(box.get('error'), core.CaptureCancelled), box.get('trace')
    assert len(FakePopen.instances) == 1 and FakePopen.instances[0].terminated
    assert json.loads((out_hang / 'capture.json').read_text('utf8'))['status'] == 'stopped'
    assert FakeCamera.instances[-1].released
    return '外部命令：shell=False、参数模板正确、退出 0 才继续、超时终止不重发、停止即终止并释放'


def test_ui(base):
    import studio as ui
    from capture_ui import CaptureDialog, CaptureSettingsDialog
    from PyQt5.QtCore import Qt
    from PyQt5.QtWidgets import QScrollArea
    app = ui.application()
    original_camera = core.OpenCVCamera
    core.OpenCVCamera = FakeCamera
    FakeCamera.reset()
    window = None
    try:
        window = ui.Studio()
        window.testing = True
        window.setAttribute(Qt.WA_DontShowOnScreen)
        window.resize(1000, 700)
        window.show()
        pump(app)
        for target in ('camera', 'laser', 'axis', 'scan'):
            assert target in window.captureStartBtns and target in window.captureSettingBtns
            assert window.captureStartBtns[target].text() == '一键采集'
            assert window.captureSettingBtns[target].text() == '采集设置'

        cal_dlg = CaptureSettingsDialog(window, 'calibration', 'camera')
        rec_dlg = CaptureSettingsDialog(window, 'reconstruction', 'scan')
        assert cal_dlg.findChild(QScrollArea) is not None and rec_dlg.findChild(QScrollArea) is not None
        assert cal_dlg.saveDirEdit.text() != rec_dlg.saveDirEdit.text()
        cal_dlg.directionCombo.setCurrentIndex(0)
        cal_dlg.widthBox.setValue(64)
        cal_dlg.heightBox.setValue(48)
        cal_dlg.settleBox.setValue(0.0)
        cal_dlg.flushBox.setValue(2)
        cal_dlg.countBox.setValue(3)
        cal_dlg.saveDirEdit.setText(str(base / 'ui_cal'))
        cal_dlg.modeCombo.setCurrentIndex(0)
        assert cal_dlg.save() is True, cal_dlg.error
        assert FakeCamera.instances == [], '保存设置不得打开相机或启动采集'
        rec_dlg.widthBox.setValue(64)
        rec_dlg.heightBox.setValue(48)
        rec_dlg.settleBox.setValue(0.0)
        rec_dlg.flushBox.setValue(2)
        rec_dlg.countBox.setValue(2)
        rec_dlg.modeCombo.setCurrentIndex(1)
        rec_dlg.periodBox.setValue(0.2)
        rec_dlg.toleranceBox.setValue(0.08)
        rec_dlg.startAngle.setValue(0.0)
        rec_dlg.stepAngle.setValue(10.0)
        rec_dlg.directionCombo.setCurrentIndex(0)
        rec_dlg.saveDirEdit.setText(str(base / 'ui_rec'))
        assert rec_dlg.save() is True, rec_dlg.error
        assert FakeCamera.instances == []
        cal_json = json.loads(core.settings_file('calibration').read_text('utf8'))
        rec_json = json.loads(core.settings_file('reconstruction').read_text('utf8'))
        assert cal_json['save_dir'] == str(base / 'ui_cal') and cal_json['count'] == 3
        assert cal_json['motor_mode'] == 'manual' and cal_json['external']['exe'] == ''
        assert rec_json['save_dir'] == str(base / 'ui_rec') and rec_json['count'] == 2
        assert rec_json['motor_mode'] == 'timed'

        calls = []
        window.calibrate = lambda i, src=None: calls.append((i, str(src)))
        FakeCamera.reset(['ok', 'ok', 'ok'])
        dialog = window.capture_start('camera')
        assert isinstance(dialog, CaptureDialog) and dialog.auto_confirm is True
        assert FakeCamera.instances == [], '打开采集窗口但未确认前不得打开相机'
        dialog.startBtn.click()
        assert wait_for(lambda: bool(FakeCamera.instances) and FakeCamera.instances[-1].opened
                        and not dialog.shootBtn.isHidden() and dialog.shootBtn.isEnabled(), 5.0, app), \
            dialog.statusLabel.text()
        camera = FakeCamera.instances[-1]
        dialog.shootBtn.click()
        assert wait_for(lambda: dialog._saved == 1 and dialog.shootBtn.isEnabled(), 5.0, app), dialog.statusLabel.text()
        dialog.shootBtn.click()
        assert wait_for(lambda: dialog._saved == 2 and dialog.shootBtn.isEnabled(), 5.0, app), dialog.statusLabel.text()
        dialog.finishBtn.click()
        assert wait_for(lambda: len(calls) == 1 and window.capture_dialog is None, 5.0, app), \
            (dialog.statusLabel.text(), calls, window.last_error)
        assert camera.released
        index, source = calls[0]
        camera_dir = Path(source)
        assert index == 0 and camera_dir.is_dir() and camera_dir.parent == base / 'ui_cal'
        assert sorted(p.name for p in camera_dir.glob('*.png')) == ['frame_0000.png', 'frame_0001.png']
        assert core.verify_session(camera_dir, 'camera')['complete'] is True
        assert not (camera_dir / 'angles_axis.json').exists()

        cal_cfg = core.load_settings('calibration')
        cal_cfg.update(count=2, settle_s=0.0, motor_mode='manual')
        core.save_settings('calibration', cal_cfg)
        calls.clear()
        FakeCamera.reset(['ok', 'ok'])
        dialog = window.capture_start('axis')
        dialog.startBtn.click()
        assert wait_for(lambda: bool(FakeCamera.instances) and not dialog.confirmBtn.isHidden()
                        and dialog.confirmBtn.isEnabled(), 5.0, app), dialog.statusLabel.text()
        axis_dir = dialog.out_dir
        assert (axis_dir / 'frame_0000.png').is_file()
        assert json.loads((axis_dir / 'angles_axis.json').read_text('utf8')) == [0.0]
        assert '名义角度 10' in dialog.promptLabel.text()
        dialog.confirmBtn.click()
        assert wait_for(lambda: len(calls) == 1 and window.capture_dialog is None, 5.0, app), \
            (dialog.statusLabel.text(), calls, window.last_error)
        index, source = calls[0]
        assert index == 2 and source == str(axis_dir)
        assert window.axisfile == str(axis_dir / 'angles_axis.json') and Path(window.axisfile).is_file()
        assert window.axislabel.text() == '已选角度表'
        axis_meta = core.verify_session(axis_dir, 'axis')
        assert [r['angle_deg'] for r in axis_meta['frames']] == [0.0, 10.0]
        assert FakeCamera.instances[-1].released

        calls.clear()
        FakeCamera.reset(['ok', 'ok'])
        dialog = window.capture_start('scan')
        dialog.startBtn.click()
        assert wait_for(lambda: len(window.files) == 2 and window.capture_dialog is None, 8.0, app), \
            (dialog.statusLabel.text(), window.last_error)
        assert window.pages.currentIndex() == 4
        assert [p.name for p in window.files] == ['frame_0000.png', 'frame_0001.png']
        assert [window.table.item(i, 1).text() for i in range(2)] == ['0', '10']
        assert window.params is None and '加载设备参数' in window.status.text()
        assert calls == [] and FakeCamera.instances[-1].released
        scan_dirs = list((base / 'ui_rec').iterdir())
        assert len(scan_dirs) == 1 and core.verify_session(scan_dirs[0], 'scan')['saved_count'] == 2

        cal_cfg = core.load_settings('calibration')
        cal_cfg.update(count=3, settle_s=0.0, motor_mode='manual')
        core.save_settings('calibration', cal_cfg)
        calls.clear()
        FakeCamera.reset(['ok'])
        dialog = window.capture_start('axis')
        dialog.startBtn.click()
        assert wait_for(lambda: bool(FakeCamera.instances) and not dialog.confirmBtn.isHidden()
                        and dialog.confirmBtn.isEnabled(), 5.0, app), dialog.statusLabel.text()
        stop_dir = dialog.out_dir
        camera = FakeCamera.instances[-1]
        dialog.close()
        assert wait_for(lambda: window.capture_dialog is None, 5.0, app), window.last_error
        assert camera.released
        assert calls == []
        stopped = json.loads((stop_dir / 'capture.json').read_text('utf8'))
        assert stopped['complete'] is False and stopped['status'] == 'stopped' and stopped['saved_count'] == 1
        assert json.loads((stop_dir / 'angles_axis.json').read_text('utf8')) == [0.0]
        assert sorted(p.name for p in stop_dir.glob('*.png')) == ['frame_0000.png']
        return ('四个页面入口/设置窗口可滚动、两套设置独立保存且不启动采集、手动姿态与转轴确认、'
                '重建定时送入、关闭释放相机')
    finally:
        core.OpenCVCamera = original_camera
        if window is not None:
            active = getattr(window, 'capture_dialog', None)
            if active is not None:
                try:
                    active.shutdown(2000)
                except Exception:
                    pass
            window.close()
            pump(app)


CASES = [
    ('settings', test_settings),
    ('dirs_template', test_dirs_and_template),
    ('manual_pose', test_manual_pose_camera),
    ('axis_manual', test_axis_manual_scan),
    ('partial_stop', test_partial_and_stop),
    ('timed_scan', test_timed_scan),
    ('external_mode', test_external_mode),
    ('ui_mock', test_ui),
]


def main():
    failed = 0
    with tempfile.TemporaryDirectory(prefix='SV020_capture_') as tmp:
        root = Path(tmp)
        with mock.patch.object(engine, 'results_dir', return_value=root / 'results'):
            for name, func in CASES:
                base = root / name
                base.mkdir()
                try:
                    note = func(base)
                    print(f'PASS {name}: {note}', flush=True)
                except Exception as exc:
                    failed += 1
                    print(f'FAIL {name}: {type(exc).__name__}: {exc}', flush=True)
                    traceback.print_exc()
    if failed:
        print(f'SV020 CAPTURE MOCK CHECK FAILED ({failed})', flush=True)
        return 1
    print('SV020 CAPTURE MOCK CHECK OK (未访问真实相机/电机/串口/外部程序)', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
