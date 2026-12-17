"""SV020 电机联动拍照核心（无 Qt 依赖，便于离线与 mock 验证）。

本模块不发送任何串口命令。三种运动方式分别是：
manual   手动逐步确认（默认），每帧由用户移动电机并确认；
timed    定时跟拍，仅适用于可预测的间歇转台，无到位信号，角度为名义值；
external 外部命令联动，用户选择 exe，参数模板逐个参数展开，shell=False。
"""
from __future__ import annotations

import json
import io
import math
import os
import string
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import engine

try:
    import cv2
except ImportError:  # 与主程序一致：缺少 OpenCV 时在打开相机处给出明确错误
    cv2 = None


KINDS = ('calibration', 'reconstruction')
TARGETS = ('camera', 'laser', 'axis', 'scan')
MOTOR_MODES = ('manual', 'timed', 'external', 'uart')
MANUAL_POSE_TARGETS = ('camera', 'laser')
ANGLE_TARGETS = ('axis', 'scan')
PLACEHOLDERS = ('angle', 'step', 'direction', 'delta', 'index', 'count', 'start')
DEFAULT_TEMPLATE = '--angle {angle} --step {step} --direction {direction}'
IMAGE_SUFFIXES = ('.jpg', '.jpeg', '.png', '.bmp', '.tif', '.tiff')


class CaptureError(RuntimeError):
    """采集失败。"""


class CaptureCancelled(CaptureError):
    """用户停止或关闭窗口。"""


class CaptureTimeout(CaptureError):
    """取帧、调度或外部命令超时。"""


def expected_kind(target):
    if target not in TARGETS:
        raise ValueError('未知采集目标：' + str(target))
    return 'calibration' if target in ('camera', 'laser', 'axis') else 'reconstruction'


def default_settings(kind='calibration'):
    if kind not in KINDS:
        raise ValueError('未知采集设置类型：' + str(kind))
    base = Path(engine.results_dir()) / 'capture' / kind
    return {
        'version': 1,
        'save_dir': str(base),
        'camera_index': 0,
        'width': 1280,
        'height': 720,
        'settle_s': 0.2 if kind == 'calibration' else 0.5,
        'flush_frames': 4,
        'motor_mode': 'manual',
        'uart': {'port':'','pps':500,'ppr':3200},
        'start_angle': 0.0,
        'step_deg': 10.0,
        'direction': 1,
        'count': 36,
        'grab_timeout_s': 5.0,
        'timed': {'period_s': 3.0, 'tolerance_s': 0.4},
        'external': {'exe': '', 'args_template': DEFAULT_TEMPLATE, 'timeout_s': 30.0},
    }


def _merge_defaults(base, data):
    if not isinstance(data, dict):
        raise ValueError('采集设置必须是 JSON 对象')
    out = json.loads(json.dumps(base))
    for key, default in base.items():
        if key not in data:
            continue
        value = data[key]
        if isinstance(default, dict):
            if not isinstance(value, dict):
                raise ValueError(f'采集设置 {key} 应为 JSON 对象')
            for sub in default:
                if sub in value:
                    out[key][sub] = value[sub]
        else:
            out[key] = value
    return out


def _number(value, name, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + ' 必须是数字')
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(name + ' 必须是有限数字')
    if low is not None and number < low:
        raise ValueError(f'{name} 不能小于 {low:g}')
    if high is not None and number > high:
        raise ValueError(f'{name} 不能大于 {high:g}')
    return number


def _integer(value, name, low, high):
    if isinstance(value, bool):
        raise ValueError(name + ' 必须是整数')
    if isinstance(value, float) and value.is_integer():
        value = int(value)
    if not isinstance(value, int):
        raise ValueError(name + ' 必须是整数')
    if value < low or value > high:
        raise ValueError(f'{name} 需在 {low} 到 {high} 之间')
    return value


def validate_settings(config, kind='calibration'):
    if kind not in KINDS:
        raise ValueError('未知采集设置类型：' + str(kind))
    if not isinstance(config, dict):
        raise ValueError('采集设置必须是 JSON 对象')
    cfg = _merge_defaults(default_settings(kind), config)
    if cfg['version'] != 1:
        raise ValueError('不支持的采集设置版本')
    if not isinstance(cfg['save_dir'], str):
        raise ValueError('保存位置必须是文本路径')
    cfg['save_dir'] = cfg['save_dir'].strip()
    if not cfg['save_dir']:
        cfg['save_dir'] = default_settings(kind)['save_dir']
    cfg['camera_index'] = _integer(cfg['camera_index'], '相机编号', 0, 64)
    cfg['width'] = _integer(cfg['width'], '图像宽度', 16, 10000)
    cfg['height'] = _integer(cfg['height'], '图像高度', 16, 10000)
    if cfg['width'] * cfg['height'] > 40000000:
        raise ValueError('分辨率过大，单帧不能超过 4000 万像素')
    cfg['settle_s'] = _number(cfg['settle_s'], '稳定等待', 0, 600)
    cfg['flush_frames'] = _integer(cfg['flush_frames'], '丢旧帧数', 1, 30)
    if cfg['motor_mode'] not in MOTOR_MODES:
        raise ValueError('电机模式无效')
    cfg['start_angle'] = _number(cfg['start_angle'], '起始角度', -1000000, 1000000)
    cfg['step_deg'] = _number(cfg['step_deg'], '步长', 0.000001, 3600)
    cfg['direction'] = _integer(cfg['direction'], '方向', -1, 1)
    if cfg['direction'] not in (-1, 1):
        raise ValueError('方向只能是 +1（正向）或 -1（反向）')
    cfg['count'] = _integer(cfg['count'], '张数', 1, 10000)
    if cfg['motor_mode']=='uart':
        import re
        u=cfg['uart']
        u['port']=str(u['port']).strip().upper()
        if not re.fullmatch(r'COM[1-9]\d{0,3}',u['port']):raise ValueError('请先指定串口，如 COM3')
        u['pps']=_integer(u['pps'],'脉冲速度',100,1000)
        u['ppr']=_integer(u['ppr'],'每圈脉冲',1,1000000)
        if not 1 <= cfg['step_deg']*u['ppr']/360 <= 3200:raise ValueError('每步须在 1 至 3200 脉冲内')
        if cfg['step_deg']>360:raise ValueError('单步不超过一圈')
    cfg['grab_timeout_s'] = _number(cfg['grab_timeout_s'], '取帧超时', 0.05, 3600)
    if not isinstance(cfg['timed'], dict) or not isinstance(cfg['external'], dict):
        raise ValueError('模式参数格式无效')
    cfg['timed']['period_s'] = _number(cfg['timed']['period_s'], '定时周期', 0.001, 86400)
    cfg['timed']['tolerance_s'] = _number(cfg['timed']['tolerance_s'], '定时容差', 0, 3600)
    if cfg['motor_mode'] == 'timed':
        if cfg['settle_s'] + cfg['timed']['tolerance_s'] >= cfg['timed']['period_s']:
            raise ValueError('定时跟拍需满足：稳定等待 + 定时容差 < 周期')
    exe = cfg['external']['exe']
    if not isinstance(exe, str):
        raise ValueError('外部程序路径必须是文本')
    cfg['external']['exe'] = exe.strip()
    if not isinstance(cfg['external']['args_template'], str):
        raise ValueError('参数模板必须是文本')
    cfg['external']['timeout_s'] = _number(cfg['external']['timeout_s'], '外部命令超时', 0.05, 86400)
    if cfg['motor_mode'] == 'external':
        if not cfg['external']['exe']:
            raise ValueError('外部命令模式需要选择 exe 程序（该模式默认不启用）')
        if not Path(cfg['external']['exe']).is_file():
            raise ValueError('外部命令程序不存在：' + cfg['external']['exe'])
        build_command(cfg, 1)
    return cfg


def settings_dir():
    return Path(engine.results_dir()) / 'capture_settings'


def settings_file(kind):
    if kind not in KINDS:
        raise ValueError('未知采集设置类型：' + str(kind))
    return settings_dir() / (kind + '.json')


def _atomic_write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
    fd, tmp = tempfile.mkstemp(prefix='.' + path.name + '.', suffix='.tmp', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def load_settings(kind):
    path = settings_file(kind)
    if not path.is_file():
        return default_settings(kind)
    try:
        raw = json.loads(path.read_text('utf-8-sig'))
    except json.JSONDecodeError as exc:
        raise ValueError(f'{path.name} 不是有效 JSON，请检查第 {exc.lineno} 行第 {exc.colno} 列。') from exc
    return validate_settings(raw, kind)


def save_settings(kind, config):
    """只写入对应类型的 JSON；标定与重建文件互不覆盖。"""
    cfg = validate_settings(config, kind)
    path = settings_file(kind)
    _atomic_write_json(path, cfg)
    return path


def resolve_save_dir(config):
    text = str(config.get('save_dir') or '').strip()
    if not text:
        kind = config.get('kind')
        if kind in KINDS:
            text = default_settings(kind)['save_dir']
        else:
            text = str(Path(engine.results_dir()) / 'capture')
    return Path(os.path.expandvars(os.path.expanduser(text)))


def create_session_dir(base):
    """原子地新建目录；已存在的目录无论是否为空都不会复用。"""
    base = Path(base)
    base.mkdir(parents=True, exist_ok=True)
    stem = 'capture_' + time.strftime('%Y%m%d_%H%M%S')
    for number in range(10000):
        name = stem + (f'_{number:03d}' if number else '')
        path = base / name
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise CaptureError('无法创建新的采集目录：' + str(base))


def angle_for(config, index):
    value = float(config['start_angle']) + int(index) * float(config['step_deg']) * int(config['direction'])
    return round(value, 10)


def tokenize_template(template):
    """按空白拆分参数模板，保留引号内空白与 Windows 反斜杠，不经过 shell。"""
    if not isinstance(template, str):
        raise ValueError('参数模板必须是文本')
    tokens = []
    buf = []
    quote = None
    active = False
    for ch in template:
        if quote is not None:
            if ch == quote:
                quote = None
            else:
                buf.append(ch)
        elif ch in ('"', "'"):
            quote = ch
            active = True
        elif ch.isspace():
            if active:
                tokens.append(''.join(buf))
                buf = []
                active = False
        else:
            buf.append(ch)
            active = True
    if quote is not None:
        raise ValueError('参数模板引号未闭合')
    if active:
        tokens.append(''.join(buf))
    return tokens


def _format_template(token, values):
    out = []
    try:
        parts = list(string.Formatter().parse(token))
    except ValueError as exc:
        raise ValueError('参数模板花括号无效：' + str(exc)) from exc
    for literal, field, spec, conversion in parts:
        out.append(literal)
        if field is None:
            continue
        if field not in values:
            raise ValueError('参数模板含不支持的占位符 {' + field + '}，可用：' + '、'.join('{' + x + '}' for x in PLACEHOLDERS))
        if conversion not in (None, 's'):
            raise ValueError('参数模板不支持转换标记 !' + str(conversion))
        try:
            out.append(format(values[field], spec) if spec else str(values[field]))
        except (ValueError, TypeError) as exc:
            raise ValueError('参数模板格式无效：' + token) from exc
    return ''.join(out)


def build_command(config, index):
    """返回 [exe, arg...]；逐参数展开占位符，不执行任何程序。"""
    exe = str(config.get('external', {}).get('exe', '')).strip()
    if not exe:
        raise ValueError('外部命令模式需要选择 exe 程序')
    values = {
        'angle': angle_for(config, index),
        'step': float(config['step_deg']),
        'direction': int(config['direction']),
        'delta': round(float(config['step_deg']) * int(config['direction']), 10),
        'index': int(index),
        'count': int(config['count']),
        'start': float(config['start_angle']),
    }
    template = config.get('external', {}).get('args_template', '')
    args = [_format_template(token, values) for token in tokenize_template(template)]
    return [exe] + args


def frame_name(index, count):
    width = max(4, len(str(max(int(count) - 1, 0))))
    return f'frame_{int(index):0{width}d}.png'


def save_image(path, frame):
    path = Path(path)
    tmp = path.with_name('.' + path.name + '.part.png')
    try:
        if tmp.exists():
            tmp.unlink()
    except OSError:
        pass
    try:
        if cv2 is not None:
            ok, buffer = cv2.imencode('.png', frame, [cv2.IMWRITE_PNG_COMPRESSION, 3])
            if not ok:
                raise CaptureError('图像编码失败：' + path.name)
            payload = buffer.tobytes()
        else:
            from PIL import Image
            array = frame[:, :, ::-1] if getattr(frame, 'ndim', 2) == 3 else frame
            stream = io.BytesIO()
            Image.fromarray(array).save(stream, format='PNG')
            payload = stream.getvalue()
        if not payload:
            raise CaptureError('图像写入失败：' + path.name)
        with tmp.open('wb') as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise


class SessionControl:
    """工作线程与界面之间的线程安全控制与手动确认闸门。"""

    def __init__(self):
        self.stop_event = threading.Event()
        self._confirm = threading.Event()
        self._cond = threading.Condition()
        self._manual = None
        self._pose_action = None
        self._notify = None

    def set_notify(self, notify):
        with self._cond:
            self._notify = notify

    def post(self, event):
        with self._cond:
            notify = self._notify
        if notify is not None:
            try:
                notify(event)
            except Exception:
                pass

    def request_stop(self):
        self.stop_event.set()
        with self._cond:
            self._pose_action = None
            self._cond.notify_all()
        self._confirm.set()

    def request_manual(self, info):
        if self.stop_event.is_set():
            raise CaptureCancelled('用户停止采集')
        with self._cond:
            self._manual = dict(info)
            self._confirm.clear()
        self.post(dict(info, type='manual'))
        while True:
            if self.stop_event.is_set():
                with self._cond:
                    self._manual = None
                raise CaptureCancelled('用户停止采集')
            if self._confirm.wait(0.05):
                break
        with self._cond:
            self._manual = None
        if self.stop_event.is_set():
            raise CaptureCancelled('用户停止采集')

    def confirm_manual(self):
        with self._cond:
            if self._manual is None:
                return False
        self._confirm.set()
        return True

    def wait_pose_action(self):
        with self._cond:
            while self._pose_action is None and not self.stop_event.is_set():
                self._cond.wait(0.05)
            if self.stop_event.is_set():
                raise CaptureCancelled('用户停止采集')
            action = self._pose_action
            self._pose_action = None
            return action

    def shoot(self):
        if self.stop_event.is_set():
            return False
        with self._cond:
            if self._manual is not None:
                return False
            self._pose_action = 'shoot'
            self._cond.notify_all()
            return True

    def finish(self):
        if self.stop_event.is_set():
            return False
        with self._cond:
            if self._manual is not None:
                return False
            self._pose_action = 'finish'
            self._cond.notify_all()
            return True


class OpenCVCamera:
    """OpenCV 相机。取新帧前先丢弃排队的旧帧。"""

    def __init__(self, index, width, height):
        self.index = int(index)
        self.width = int(width)
        self.height = int(height)
        self.cap = None

    def open(self):
        if cv2 is None:
            raise CaptureError('未找到 OpenCV，无法打开相机。请检查运行环境。')
        backend = getattr(cv2, 'CAP_DSHOW', None) if os.name == 'nt' else None
        cap = None
        try:
            if backend is not None:
                try:
                    cap = cv2.VideoCapture(self.index, backend)
                    if not cap.isOpened():
                        cap.release()
                        cap = None
                except Exception:
                    cap = None
            if cap is None:
                cap = cv2.VideoCapture(self.index)
            if not cap.isOpened():
                raise CaptureError(f'无法打开相机 #{self.index}，请检查编号、连接或是否被占用。')
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            self.cap = cap
        except BaseException:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            raise

    def read_fresh(self, flush_frames, timeout_s, stop_event):
        cap = self.cap
        if cap is None:
            raise CaptureError('相机尚未打开')
        deadline = time.monotonic() + max(0.05, float(timeout_s))
        while True:
            if stop_event.is_set():
                raise CaptureCancelled('用户停止采集')
            grabbed = 0
            for _ in range(max(1, int(flush_frames))):
                if not cap.grab():
                    break
                grabbed += 1
            frame = None
            if grabbed:
                ok, frame = cap.retrieve()
                if not ok:
                    frame = None
            else:
                ok, frame = cap.read()
                if not ok:
                    frame = None
            if frame is not None and getattr(frame, 'size', 0):
                return frame
            if time.monotonic() >= deadline:
                raise CaptureTimeout(f'相机取帧超时（{float(timeout_s):g} s）')
            if stop_event.wait(0.02):
                raise CaptureCancelled('用户停止采集')

    def release(self):
        cap, self.cap = self.cap, None
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass

    def __del__(self):
        try:
            self.release()
        except Exception:
            pass


class CaptureSession:
    """一次采集会话：后台线程执行 run()，逐帧保存图片、角度 JSON 与元数据。"""

    def __init__(self, kind, target, config, out_dir, control=None, notify=None,
                 camera_factory=None, popen_factory=None):
        if kind not in KINDS:
            raise ValueError('未知采集设置类型：' + str(kind))
        if target not in TARGETS:
            raise ValueError('未知采集目标：' + str(target))
        if kind != expected_kind(target):
            raise ValueError('采集类型与页面不匹配')
        self.kind = kind
        self.target = target
        self.config = validate_settings(config, kind)
        self.out_dir = Path(out_dir)
        self.control = control if control is not None else SessionControl()
        if notify is not None:
            self.control.set_notify(notify)
        self.camera_factory = camera_factory or (
            lambda cfg: OpenCVCamera(cfg['camera_index'], cfg['width'], cfg['height']))
        self.popen_factory = popen_factory
        self.manual_pose = target in MANUAL_POSE_TARGETS
        self.expected_count = None if self.manual_pose else int(self.config['count'])
        self._created = time.strftime('%Y-%m-%dT%H:%M:%S')
        self._warnings = []
        if self.expected_count is not None and self.config['motor_mode'] == 'timed':
            self._warnings.append('定时跟拍无到位信号，角度为名义值，仅适用于可预测的间歇转台。')

    def _now(self):
        return time.strftime('%Y-%m-%dT%H:%M:%S')

    def _meta(self, records, complete, status, error=None):
        return {
            'version': 1,
            'kind': self.kind,
            'target': self.target,
            'motor_mode': self.config['motor_mode'],
            'complete': bool(complete),
            'status': status,
            'error': error,
            'created_at': self._created,
            'updated_at': self._now(),
            'expected_count': self.expected_count,
            'saved_count': len(records),
            'angle_source': 'nominal' if self.expected_count is not None else None,
            'warnings': list(self._warnings),
            'settings': self.config,
            'frames': [dict(record) for record in records],
        }

    def _write(self, records, complete, status, error=None):
        meta = self._meta(records, complete, status, error)
        if self.target == 'axis':
            _atomic_write_json(self.out_dir / 'angles_axis.json', [record['angle_deg'] for record in records])
        elif self.target == 'scan':
            _atomic_write_json(self.out_dir / 'angles_scan.json',
                               {'angles_deg': {record['file']: record['angle_deg'] for record in records}})
        _atomic_write_json(self.out_dir / 'capture.json', meta)
        return meta

    def _sleep(self, seconds):
        seconds = float(seconds)
        if seconds <= 0:
            if self.control.stop_event.is_set():
                raise CaptureCancelled('用户停止采集')
            return
        if self.control.stop_event.wait(seconds):
            raise CaptureCancelled('用户停止采集')

    def _wait_until(self, target_time):
        while True:
            if self.control.stop_event.is_set():
                raise CaptureCancelled('用户停止采集')
            remaining = target_time - time.monotonic()
            if remaining <= 0:
                return
            if self.control.stop_event.wait(min(remaining, 0.05)):
                raise CaptureCancelled('用户停止采集')

    def _run_external(self, index, angle):
        cfg = self.config
        argv = build_command(cfg, index)
        exe = Path(argv[0])
        if not exe.is_file():
            raise CaptureError('外部命令程序不存在：' + str(exe))
        exe = exe.resolve()
        argv[0] = str(exe)
        timeout = float(cfg['external']['timeout_s'])
        kwargs = dict(cwd=str(exe.parent), shell=False, stdin=subprocess.DEVNULL,
                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if os.name == 'nt':
            kwargs['creationflags'] = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        self.control.post({'type': 'status',
                           'text': f'第 {index} 帧：启动外部运动程序（超时 {timeout:g} s，不重发）…'})
        try:
            proc = (self.popen_factory or subprocess.Popen)(argv, **kwargs)
        except OSError as exc:
            raise CaptureError('无法启动外部命令：' + str(exc)) from exc
        deadline = time.monotonic() + timeout
        try:
            while True:
                code = proc.poll()
                if code is not None:
                    break
                if self.control.stop_event.is_set():
                    raise CaptureCancelled('用户停止采集，已终止外部运动程序。')
                if time.monotonic() >= deadline:
                    raise CaptureTimeout(f'外部命令超时（{timeout:g} s），已终止且不重发。')
                if self.control.stop_event.wait(0.02):
                    raise CaptureCancelled('用户停止采集，已终止外部运动程序。')
            if code != 0:
                raise CaptureError(f'外部命令退出码 {code}（仅 0 视为运动完成）。')
        finally:
            if proc.poll() is None:
                self._terminate(proc)

    @staticmethod
    def _terminate(proc):
        try:
            proc.terminate()
        except Exception:
            pass
        try:
            proc.wait(timeout=1.0)
            return
        except Exception:
            pass
        try:
            proc.kill()
        except Exception:
            pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            pass

    def _save_frame(self, camera, records, index, angle, deadline=None):
        control = self.control
        if control.stop_event.is_set():
            raise CaptureCancelled('用户停止采集')
        frame = camera.read_fresh(int(self.config['flush_frames']),
                                  float(self.config['grab_timeout_s']), control.stop_event)
        if control.stop_event.is_set():
            raise CaptureCancelled('用户停止采集')
        shape = getattr(frame, 'shape', None)
        if shape is None or len(shape) < 2:
            raise CaptureError('相机返回的帧格式无效')
        height, width = int(shape[0]), int(shape[1])
        if len(shape) == 3 and shape[2] not in (1, 3, 4):
            raise CaptureError('不支持的图像通道数')
        if hasattr(frame, 'dtype') and str(frame.dtype) != 'uint8':
            raise CaptureError('相机返回的帧不是 8 位图像')
        want_w, want_h = int(self.config['width']), int(self.config['height'])
        if (width, height) != (want_w, want_h):
            raise CaptureError(f'相机输出分辨率 {width}×{height} 与设置 {want_w}×{want_h} 不一致')
        if deadline is not None:
            now = time.monotonic()
            if now > deadline:
                tol = float(self.config['timed']['tolerance_s'])
                raise CaptureTimeout(f'第 {index} 帧取帧完成时刻超过定时窗口（容差 {tol:g} s），'
                                     '为避免漏拍或角度错位已停止。')
        name = frame_name(index, self.expected_count or int(self.config['count']))
        path = self.out_dir / name
        if path.exists():
            raise CaptureError('文件已存在，拒绝覆盖：' + name)
        save_image(path, frame)
        record = {
            'index': int(index),
            'file': name,
            'angle_deg': None if angle is None else float(angle),
            'saved_at': self._now(),
        }
        records.append(record)
        try:
            self._write(records, False, 'capturing')
        except BaseException:
            records.pop()
            try:
                path.unlink()
            except OSError:
                pass
            raise
        control.post({'type': 'frame', 'record': dict(record), 'saved': len(records),
                      'expected': self.expected_count, 'angle_deg': record['angle_deg'],
                      'out_dir': str(self.out_dir)})
        return record

    def _run_manual_pose(self, camera, records):
        self.control.post({'type': 'pose_ready'})
        while True:
            action = self.control.wait_pose_action()
            if action == 'finish':
                if not records:
                    self.control.post({'type': 'status', 'text': '至少拍摄一张照片后才能完成采集。'})
                    self.control.post({'type': 'pose_ready'})
                    continue
                break
            if action != 'shoot':
                continue
            self._sleep(self.config['settle_s'])
            self._save_frame(camera, records, len(records), None)
            self.control.post({'type': 'pose_ready'})
        return records

    def _run_uart(self,camera,records):
        self._warnings.append('角度按下发的累计脉冲换算，未使用编码器测量。')
        from turntable import Controller,target
        cfg=self.config
        u=cfg['uart']
        ctl=Controller(u['port'],u['pps'],self.control.stop_event.is_set)
        try:
            previous=0
            for i in range(cfg['count']):
                if self.control.stop_event.is_set():raise CaptureCancelled('用户停止采集')
                pos=target(i,cfg['direction']*cfg['step_deg'],u['ppr'])
                if i:
                    self.control.post({'type':'status','text':f'等待控制板完成第 {i} 次转动'})
                    ctl.move(pos-previous)
                previous=pos
                self._sleep(cfg['settle_s'])
                angle=round(cfg['start_angle']+360*pos/u['ppr'],9)
                self._save_frame(camera,records,i,angle)
        finally:
            ctl.close()

    def _run_scan(self, camera, records):
        if self.config['motor_mode']=='uart':return self._run_uart(camera,records)
        cfg = self.config
        mode = cfg['motor_mode']
        count = int(cfg['count'])
        settle = float(cfg['settle_s'])
        if mode == 'external' and count > 1:
            build_command(cfg, 1)
        timed_start = time.monotonic() if mode == 'timed' else None
        # 第 0 帧先拍，不执行任何运动动作。
        self._save_frame(camera, records, 0, angle_for(cfg, 0))
        for index in range(1, count):
            if self.control.stop_event.is_set():
                raise CaptureCancelled('用户停止采集')
            angle = angle_for(cfg, index)
            if mode == 'manual':
                info = {
                    'index': index,
                    'count': count,
                    'angle_deg': angle,
                    'step_deg': float(cfg['step_deg']),
                    'direction': int(cfg['direction']),
                    'message': f'请将电机转至第 {index+1}/{count} 帧（名义角度 {angle:g}°，'
                               f'步长 {float(cfg["step_deg"]):g}°，'
                               f'方向 {"正向" if int(cfg["direction"]) > 0 else "反向"}）。'
                               '到位后点击「确认到位并拍摄」。',
                }
                self.control.request_manual(info)
                self._sleep(settle)
            elif mode == 'timed':
                period = float(cfg['timed']['period_s'])
                tolerance = float(cfg['timed']['tolerance_s'])
                motion_due = timed_start + index * period
                self._wait_until(motion_due)
                now = time.monotonic()
                if now > motion_due + tolerance:
                    raise CaptureTimeout(f'第 {index} 帧开始时刻延迟 {now - motion_due:.3f} s，'
                                         f'超过容差 {tolerance:g} s，可能漏拍，已停止。')
                self._sleep(settle)
                window_end = motion_due + settle + tolerance
                if time.monotonic() > window_end:
                    raise CaptureTimeout(f'第 {index} 帧已超出定时窗口（容差 {tolerance:g} s），已停止。')
                self._save_frame(camera, records, index, angle, deadline=window_end)
                continue
            elif mode == 'external':
                self._run_external(index, angle)
                self._sleep(settle)
            else:
                raise CaptureError('未知电机模式：' + str(mode))
            self._save_frame(camera, records, index, angle)
        if len(records) != count:
            raise CaptureError(f'采集帧数不完整：已保存 {len(records)}/{count} 张。')
        return records

    def run(self):
        if self.out_dir.exists() and any(self.out_dir.iterdir()):
            raise CaptureError('采集目录非空，拒绝覆盖：' + str(self.out_dir))
        self.out_dir.mkdir(parents=True, exist_ok=True)
        records = []
        camera = None
        try:
            camera = self.camera_factory(self.config)
            self.control.post({'type': 'status', 'text': '正在打开相机…'})
            camera.open()
            if self.manual_pose:
                self._run_manual_pose(camera, records)
            else:
                self._run_scan(camera, records)
            meta = self._write(records, True, 'complete')
            return {
                'out_dir': str(self.out_dir),
                'target': self.target,
                'kind': self.kind,
                'saved_count': len(records),
                'expected_count': self.expected_count,
                'complete': True,
                'motor_mode': self.config['motor_mode'],
                'warnings': list(self._warnings),
                'meta': meta,
            }
        except CaptureCancelled as exc:
            try:
                self._write(records, False, 'stopped', str(exc) or '用户停止采集')
            except Exception:
                pass
            raise
        except Exception as exc:
            try:
                self._write(records, False, 'failed', str(exc) or type(exc).__name__)
            except Exception:
                pass
            raise
        finally:
            if camera is not None:
                try:
                    camera.release()
                except Exception:
                    pass


def verify_session(out_dir, target=None):
    """核对采集目录完整性以及图片编号与角度 JSON 的严格对应。"""
    out_dir = Path(out_dir)
    meta_path = out_dir / 'capture.json'
    if not meta_path.is_file():
        raise ValueError('缺少 capture.json')
    try:
        meta = json.loads(meta_path.read_text('utf-8-sig'))
    except json.JSONDecodeError as exc:
        raise ValueError('capture.json 不是有效 JSON') from exc
    if not isinstance(meta, dict):
        raise ValueError('capture.json 格式无效')
    if target is not None and meta.get('target') != target:
        raise ValueError('采集目标与页面不一致')
    if meta.get('complete') is not True or meta.get('status') != 'complete':
        raise ValueError('采集尚未完整完成')
    frames = meta.get('frames')
    if not isinstance(frames, list) or not frames:
        raise ValueError('采集没有已保存的帧')
    kind = meta.get('kind')
    if kind != expected_kind(meta.get('target')):
        raise ValueError('采集类型与目标不匹配')
    if meta.get('saved_count') != len(frames):
        raise ValueError('已保存帧数与记录不一致')
    images = sorted(p.name for p in out_dir.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)
    files = []
    angles = []
    for position, record in enumerate(frames):
        if not isinstance(record, dict):
            raise ValueError('帧记录格式无效')
        if record.get('index') != position:
            raise ValueError(f'帧编号不连续：第 {position} 项为 {record.get("index")}')
        name = record.get('file')
        if not isinstance(name, str) or Path(name).name != name:
            raise ValueError('帧文件名无效')
        path = out_dir / name
        if not path.is_file() or path.stat().st_size == 0:
            raise ValueError('帧文件缺失或为空：' + name)
        if name in files:
            raise ValueError('帧文件名重复：' + name)
        files.append(name)
        if meta.get('target') in ANGLE_TARGETS:
            angle = record.get('angle_deg')
            if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(float(angle)):
                raise ValueError('帧角度无效：' + name)
            angles.append(float(angle))
        else:
            if record.get('angle_deg') is not None:
                raise ValueError('该采集目标不应记录角度')
    if sorted(files) != images:
        raise ValueError('目录图片与帧记录不完全对应')
    expected = meta.get('expected_count')
    if meta.get('target') in ANGLE_TARGETS:
        if expected != len(frames):
            raise ValueError(f'采集张数不完整：{len(frames)}/{expected}')
        if meta.get('target') == 'axis':
            angle_path = out_dir / 'angles_axis.json'
            if not angle_path.is_file():
                raise ValueError('缺少 angles_axis.json')
            saved = json.loads(angle_path.read_text('utf-8-sig'))
            if saved != angles:
                raise ValueError('angles_axis.json 与帧记录不严格对应')
        else:
            angle_path = out_dir / 'angles_scan.json'
            if not angle_path.is_file():
                raise ValueError('缺少 angles_scan.json')
            saved = json.loads(angle_path.read_text('utf-8-sig'))
            mapping = saved.get('angles_deg') if isinstance(saved, dict) else None
            if mapping != {record['file']: float(record['angle_deg']) for record in frames}:
                raise ValueError('angles_scan.json 与帧记录不严格对应')
    else:
        if expected is not None:
            raise ValueError('手动变姿态采集不应有固定预期张数')
    return meta
