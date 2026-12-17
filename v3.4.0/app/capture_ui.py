"""SV020 电机联动拍照 PyQt5 界面：标定/重建两套独立设置窗口与采集控制窗口。"""
from __future__ import annotations

import time
from pathlib import Path

from PyQt5.QtCore import Qt, QThread, pyqtSignal
from PyQt5.QtWidgets import (
    QApplication, QDialog, QDoubleSpinBox, QFileDialog, QHBoxLayout, QLabel,
    QLineEdit, QMessageBox, QPlainTextEdit, QProgressBar, QScrollArea, QSpinBox,
    QStackedWidget, QVBoxLayout, QWidget,
)

import capture_core as core
from design import button, frame, label


TARGET_NAMES = {'camera': '相机标定', 'laser': '激光平面标定', 'axis': '转轴标定', 'scan': '三维重建'}
MODE_NAMES = {'manual': '手动逐步确认', 'timed': '定时跟拍', 'external': '外部命令程序联动','uart':'SV020 串口联动'}


def _screen_size():
    screen = QApplication.primaryScreen()
    if screen is None:
        return 1280, 800
    area = screen.availableGeometry()
    return max(320, area.width()), max(260, area.height())


def _double_box(low, high, value, decimals=3, step=1.0):
    box = QDoubleSpinBox()
    box.setDecimals(decimals)
    box.setRange(low, high)
    box.setSingleStep(step)
    box.setValue(value)
    return box


def _int_box(low, high, value):
    box = QSpinBox()
    box.setRange(low, high)
    box.setValue(value)
    return box


class CaptureSettingsDialog(QDialog):
    """标定采集设置与重建采集设置各用独立 JSON，互不覆盖；保存时不执行任何采集/运动动作。"""

    def __init__(self, parent=None, kind='calibration', target=None):
        super().__init__(parent)
        if kind not in core.KINDS:
            raise ValueError('未知采集设置类型：' + str(kind))
        self.kind = kind
        if target is None:
            target = 'scan' if kind == 'reconstruction' else 'camera'
        if target not in core.TARGETS or core.expected_kind(target) != kind:
            raise ValueError('采集目标与设置窗口不匹配')
        self.target = target
        self.saved = False
        self.saved_path = None
        self.error = None
        self.setWindowTitle('采集设置 · ' + ('标定（相机 / 激光 / 转轴）' if kind == 'calibration' else '三维重建'))
        self.setModal(True)
        self._build()
        self.set_config(core.load_settings(kind))
        width, height = _screen_size()
        self.resize(min(470, width - 40), min(640, height - 90))

    def _build(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(12, 12, 12, 10)
        outer.setSpacing(8)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body = QWidget()
        scroll.setWidget(body)
        self.form = QVBoxLayout(body)
        self.form.setContentsMargins(0, 0, 6, 2)
        self.form.setSpacing(6)
        outer.addWidget(scroll, 1)

        label(self.form, '相机与保存', 'cap')
        row = frame(self.form, '', True, gap=6)
        label(row, '编号', 'muted')
        self.cameraIndex = _int_box(0, 64, 0)
        self.cameraIndex.setFixedWidth(52)
        row.addWidget(self.cameraIndex)
        label(row, '宽', 'muted')
        self.widthBox = _int_box(16, 10000, 1280)
        self.widthBox.setFixedWidth(74)
        row.addWidget(self.widthBox)
        label(row, '× 高', 'muted')
        self.heightBox = _int_box(16, 10000, 720)
        self.heightBox.setFixedWidth(74)
        row.addWidget(self.heightBox)
        row.addStretch()

        row = frame(self.form, '', True, gap=6)
        label(row, '稳定等待 s', 'muted')
        self.settleBox = _double_box(0, 600, 0.5, 2, 0.1)
        self.settleBox.setFixedWidth(74)
        row.addWidget(self.settleBox)
        label(row, '丢旧帧数', 'muted')
        self.flushBox = _int_box(1, 30, 4)
        self.flushBox.setFixedWidth(54)
        row.addWidget(self.flushBox)
        label(row, '取帧超时 s', 'muted')
        self.grabTimeoutBox = _double_box(0.05, 3600, 5.0, 2, 0.5)
        self.grabTimeoutBox.setFixedWidth(66)
        row.addWidget(self.grabTimeoutBox)
        row.addStretch()

        row = frame(self.form, '', True, gap=6)
        label(row, '保存位置', 'muted')
        self.saveDirEdit = QLineEdit()
        row.addWidget(self.saveDirEdit, 1)
        button(row, '浏览', self._browse_dir, 'flat')

        label(self.form, '运动与角度（相机/激光页面不调用电机）', 'cap')
        row = frame(self.form, '', True, gap=6)
        label(row, '电机模式', 'muted')
        self.modeCombo = _combo(row, ['手动逐步确认（默认）', '定时跟拍', '外部命令程序联动','SV020 串口联动（新固件）'])
        self.modeCombo.setToolTip('仅在转轴标定与三维重建采集时使用。串口模式需专用固件。')

        row = frame(self.form, '', True, gap=6)
        label(row, '起始角 °', 'muted')
        self.startAngle = _double_box(-360000, 360000, 0.0, 3, 1.0)
        self.startAngle.setFixedWidth(84)
        row.addWidget(self.startAngle)
        label(row, '步长 °', 'muted')
        self.stepAngle = _double_box(0.001, 3600, 10.0, 3, 1.0)
        self.stepAngle.setFixedWidth(84)
        row.addWidget(self.stepAngle)
        row.addStretch()

        row = frame(self.form, '', True, gap=6)
        label(row, '方向', 'muted')
        self.directionCombo = _combo(row, ['正向 (+1)', '反向 (-1)'])
        self.directionCombo.setFixedWidth(104)
        label(row, '张数', 'muted')
        self.countBox = _int_box(1, 10000, 36)
        self.countBox.setFixedWidth(66)
        row.addWidget(self.countBox)
        row.addStretch()

        self.modeStack = QStackedWidget()
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 0, 2)
        lay.setSpacing(4)
        label(lay, '首帧 0 先拍，不执行运动；之后每帧提示手动操作电机，确认到位后等待稳定、丢旧帧并取新帧。'
                   '适合原 step10。程序不直接驱动电机。', 'muted', True)
        self.modeStack.addWidget(page)

        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 0, 2)
        lay.setSpacing(4)
        row = QHBoxLayout()
        label(row, '周期 s', 'muted')
        self.periodBox = _double_box(0.01, 86400, 3.0, 4, 0.01)
        self.periodBox.setFixedWidth(78)
        row.addWidget(self.periodBox)
        label(row, '容差 s', 'muted')
        self.toleranceBox = _double_box(0.0, 3600, 0.4, 2, 0.1)
        self.toleranceBox.setFixedWidth(78)
        row.addWidget(self.toleranceBox)
        row.addStretch()
        lay.addLayout(row)
        label(lay, '仅适用于可预测的间歇转台；无到位信号，角度记为名义值并提示。由用户手动启动，'
                   '取帧超时或超出定时窗口即停止，避免漏拍或角度错位。需满足：稳定等待 + 容差 < 周期。', 'muted', True)
        self.modeStack.addWidget(page)

        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 0, 2)
        lay.setSpacing(4)
        row = QHBoxLayout()
        label(row, '程序', 'muted')
        self.exeEdit = QLineEdit()
        self.exeEdit.setPlaceholderText('选择 exe 程序（默认不启用）')
        row.addWidget(self.exeEdit, 1)
        button(row, '浏览', self._browse_exe, 'flat')
        lay.addLayout(row)
        row = QHBoxLayout()
        label(row, '参数模板', 'muted')
        self.templateEdit = QLineEdit()
        row.addWidget(self.templateEdit, 1)
        lay.addLayout(row)
        row = QHBoxLayout()
        label(row, '超时 s', 'muted')
        self.timeoutBox = _double_box(0.05, 86400, 30.0, 1, 1.0)
        self.timeoutBox.setFixedWidth(78)
        row.addWidget(self.timeoutBox)
        row.addStretch()
        lay.addLayout(row)
        label(lay, '直接启动所选 exe，shell=False；退出码 0 视为运动完成；超时立即终止且不重发。'
                   '占位符：{angle} 名义角度、{step} 步长、{direction} +1/-1、{delta} 有符号步长、'
                   '{index} 帧号、{count} 总张数、{start} 起始角。', 'muted', True)
        self.modeStack.addWidget(page)
        page = QWidget()
        lay = QVBoxLayout(page)
        row = QHBoxLayout()
        label(row,'串口','muted')
        self.uartName=QLineEdit()
        self.uartName.setPlaceholderText('COM3')
        self.uartName.setMaximumWidth(98)
        row.addWidget(self.uartName)
        def refresh():
            from turntable import ports
            self.portList.setText('可用串口：'+('、'.join(ports()) or '未发现'))
        button(row,'刷新列表',refresh,'flat')
        row.addStretch()
        lay.addLayout(row)
        self.portList=label(lay,'请刷新后填写控制板串口','muted',True)
        row = QHBoxLayout()
        label(row,'脉冲/秒','muted')
        self.rate=_int_box(100,1000,500)
        row.addWidget(self.rate)
        label(row,'转台每圈脉冲','muted')
        self.ppr=_int_box(1,1000000,3200)
        row.addWidget(self.ppr)
        lay.addLayout(row)
        label(lay,'仅适用 xin_sv020 固件 · 115200 8N1。先拍起点，再逐步转动。完成回执只表示脉冲发完。','muted',True)
        self.modeStack.addWidget(page)
        self.form.addWidget(self.modeStack)
        self.form.addStretch()
        self.modeCombo.currentIndexChanged.connect(self.modeStack.setCurrentIndex)

        footer = QHBoxLayout()
        button(footer, '恢复默认', self.reset_defaults, 'flat')
        footer.addStretch()
        button(footer, '取消', self.reject)
        button(footer, '保存设置', self.save, 'accent')
        outer.addLayout(footer)

    def _browse_dir(self):
        start = self.saveDirEdit.text().strip() or str(core.resolve_save_dir(core.default_settings(self.kind)))
        path = QFileDialog.getExistingDirectory(self, '选择采集保存位置', start)
        if path:
            self.saveDirEdit.setText(path)

    def _browse_exe(self):
        path = QFileDialog.getOpenFileName(self, '选择外部运动程序', '', '程序 (*.exe);;所有文件 (*)')[0]
        if path:
            self.exeEdit.setText(path)

    def set_config(self, config):
        cfg = core.validate_settings(config, self.kind)
        self.cameraIndex.setValue(int(cfg['camera_index']))
        self.widthBox.setValue(int(cfg['width']))
        self.heightBox.setValue(int(cfg['height']))
        self.settleBox.setValue(float(cfg['settle_s']))
        self.flushBox.setValue(int(cfg['flush_frames']))
        self.grabTimeoutBox.setValue(float(cfg['grab_timeout_s']))
        self.saveDirEdit.setText(str(cfg['save_dir']))
        index = core.MOTOR_MODES.index(cfg['motor_mode'])
        self.modeCombo.setCurrentIndex(index)
        self.modeStack.setCurrentIndex(index)
        self.startAngle.setValue(float(cfg['start_angle']))
        self.stepAngle.setValue(float(cfg['step_deg']))
        self.directionCombo.setCurrentIndex(0 if int(cfg['direction']) > 0 else 1)
        self.countBox.setValue(int(cfg['count']))
        u=cfg.get('uart',core.default_settings()['uart'])
        self.uartName.setText(u['port'])
        self.rate.setValue(int(u['pps']))
        self.ppr.setValue(int(u['ppr']))
        self.periodBox.setValue(float(cfg['timed']['period_s']))
        self.toleranceBox.setValue(float(cfg['timed']['tolerance_s']))
        self.exeEdit.setText(str(cfg['external']['exe']))
        self.templateEdit.setText(str(cfg['external']['args_template']))
        self.timeoutBox.setValue(float(cfg['external']['timeout_s']))

    def config(self):
        return {
            'version': 1,
            'save_dir': self.saveDirEdit.text().strip(),
            'camera_index': int(self.cameraIndex.value()),
            'width': int(self.widthBox.value()),
            'height': int(self.heightBox.value()),
            'settle_s': float(self.settleBox.value()),
            'flush_frames': int(self.flushBox.value()),
            'uart':dict(port=self.uartName.text().strip(),pps=self.rate.value(),ppr=self.ppr.value()),
            'motor_mode': core.MOTOR_MODES[self.modeCombo.currentIndex()],
            'start_angle': float(self.startAngle.value()),
            'step_deg': float(self.stepAngle.value()),
            'direction': 1 if self.directionCombo.currentIndex() == 0 else -1,
            'count': int(self.countBox.value()),
            'grab_timeout_s': float(self.grabTimeoutBox.value()),
            'timed': {'period_s': float(self.periodBox.value()), 'tolerance_s': float(self.toleranceBox.value())},
            'external': {
                'exe': self.exeEdit.text().strip(),
                'args_template': self.templateEdit.text(),
                'timeout_s': float(self.timeoutBox.value()),
            },
        }

    def reset_defaults(self):
        self.set_config(core.default_settings(self.kind))

    def save(self):
        """校验并写入当前类型的独立 JSON；不打开相机、不执行程序、不启动采集。"""
        try:
            cfg = core.validate_settings(self.config(), self.kind)
            self.saved_path = core.save_settings(self.kind, cfg)
            self.saved = True
            self.error = None
        except Exception as exc:
            self.error = str(exc)
            self.saved = False
            if self.isVisible():
                QMessageBox.warning(self, '采集设置', self.error)
            return False
        self.accept()
        return True


def _combo(parent_layout, items):
    from PyQt5.QtWidgets import QComboBox
    box = QComboBox()
    box.addItems(items)
    parent_layout.addWidget(box)
    return box


class CaptureThread(QThread):
    event = pyqtSignal(object)

    def __init__(self, session, parent=None):
        super().__init__(parent)
        self.session = session

    def run(self):
        try:
            result = self.session.run()
            self.event.emit(dict(result, type='complete'))
        except core.CaptureCancelled as exc:
            self.event.emit({'type': 'cancelled', 'message': str(exc) or '用户停止采集'})
        except Exception as exc:
            self.event.emit({'type': 'failed', 'message': str(exc) or type(exc).__name__})


class CaptureDialog(QDialog):
    """一键采集控制窗口：非阻塞后台采集，手动确认/停止/关闭均会释放相机。"""

    def __init__(self, parent, target, kind, settings, on_complete=None, auto_confirm=False,
                 camera_factory=None, popen_factory=None):
        super().__init__(parent)
        if target not in core.TARGETS:
            raise ValueError('未知采集目标：' + str(target))
        if core.expected_kind(target) != kind:
            raise ValueError('采集目标与页面不匹配')
        self.target = target
        self.kind = kind
        self.settings = core.validate_settings(settings, kind)
        self.on_complete = on_complete
        self.auto_confirm = bool(auto_confirm)
        self.camera_factory = camera_factory
        self.popen_factory = popen_factory
        self.manual_pose = target in core.MANUAL_POSE_TARGETS
        self.control = None
        self.session = None
        self.thread = None
        self.out_dir = None
        self._records = []
        self._saved = 0
        self._completed = False
        self._close_requested = False
        self._close_on_finish = False
        self.setWindowTitle('一键采集 · ' + TARGET_NAMES[target])
        self.setModal(True)
        self._build()
        self._update_summary()
        width, height = _screen_size()
        self.resize(min(530, width - 40), min(440, height - 90))

    def _build(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(12, 12, 12, 10)
        outer.setSpacing(7)
        self.summaryLabel = label(outer, '', 'muted', True)
        self.warnLabel = label(outer, '', 'note', True)
        self.warnLabel.hide()
        self.statusLabel = label(outer, '准备就绪。点击「开始采集」并确认后才会打开相机。', 'soft', True)
        self.promptLabel = label(outer, '', 'note', True)
        self.promptLabel.hide()
        progress_row = QHBoxLayout()
        self.progress = QProgressBar()
        self.progress.setFixedHeight(6)
        self.progress.setTextVisible(False)
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        progress_row.addWidget(self.progress, 1)
        self.countLabel = label(progress_row, '0 张', 'muted')
        outer.addLayout(progress_row)
        self.logView = QPlainTextEdit()
        self.logView.setReadOnly(True)
        self.logView.setMaximumBlockCount(200)
        self.logView.setFixedHeight(74)
        self.logView.hide()
        outer.addWidget(self.logView)
        outer.addStretch()
        row = QHBoxLayout()
        self.startBtn = button(row, '开始采集', self.start_capture, 'accent', 'camera')
        self.shootBtn = button(row, '拍摄一张', self.shoot, '', 'photo')
        self.shootBtn.hide()
        self.finishBtn = button(row, '完成并送入', self.finish, '', 'check')
        self.finishBtn.hide()
        self.confirmBtn = button(row, '确认到位并拍摄', self.confirm_manual, 'accent', 'check')
        self.confirmBtn.hide()
        self.stopBtn = button(row, '停止采集', self._request_stop, 'flat')
        self.stopBtn.setEnabled(False)
        self.closeBtn = button(row, '关闭', self.close, 'flat')
        outer.addLayout(row)

    def _mode_text(self):
        cfg = self.settings
        if self.manual_pose:
            return '手动变姿态单拍多张（不调用电机）'
        mode = cfg['motor_mode']
        direction = '正向' if int(cfg['direction']) > 0 else '反向'
        base = f"{MODE_NAMES[mode]} · {cfg['count']} 张 · 起始 {cfg['start_angle']:g}° · 步长 {cfg['step_deg']:g}° · {direction}"
        if mode == 'timed':
            base += f" · 周期 {cfg['timed']['period_s']:g}s · 容差 {cfg['timed']['tolerance_s']:g}s"
        elif mode=='uart':
            u=cfg['uart']
            base+=f" · {u['port']} · {u['pps']} 脉冲/秒 · 每圈 {u['ppr']} 脉冲"
        elif mode == 'external':
            base += f" · 超时 {cfg['external']['timeout_s']:g}s"
        return base

    def _update_summary(self):
        cfg = self.settings
        mode = self._mode_text()
        self.summaryLabel.setText(
            f"目标：{TARGET_NAMES[self.target]}\n"
            f"相机 #{cfg['camera_index']} · {cfg['width']}×{cfg['height']} · 稳定等待 {cfg['settle_s']:g}s · 丢旧帧 {cfg['flush_frames']}\n"
            f"模式：{mode}\n"
            f"保存到：{core.resolve_save_dir(cfg)}（每次新建子目录，不覆盖）"
        )
        if not self.manual_pose and cfg['motor_mode'] == 'timed':
            self.warnLabel.setText('定时跟拍提示：无到位信号，角度为名义值，仅适用于可预测的间歇转台；'
                                   '开始后第 0 帧立即拍摄，请同步手动启动转台。停止采集无法停下自主转台。')
            self.warnLabel.show()
        elif not self.manual_pose and cfg['motor_mode']=='uart':
            self.warnLabel.setText('仅适用新串口固件。未连接或握手失败将停止。起始角为当前姿态，不自动回零。')
            self.warnLabel.show()
        elif not self.manual_pose and cfg['motor_mode'] == 'external':
            self.warnLabel.setText('外部命令联动：直接启动所选 exe（shell=False），退出码 0 视为运动完成；'
                                   '超时立即终止且不重发。')
            self.warnLabel.show()
        else:
            self.warnLabel.hide()

    def _log(self, text):
        self.logView.appendPlainText(time.strftime('%H:%M:%S') + '    ' + str(text).strip())

    def _confirm_start(self, message):
        if self.auto_confirm:
            return True
        return QMessageBox.question(self, '确认开始采集', message,
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes

    def is_running(self):
        return self.thread is not None and self.thread.isRunning() and not self._completed

    def start_capture(self):
        if self.thread is not None:
            return
        try:
            cfg = core.validate_settings(self.settings, self.kind)
        except Exception as exc:
            self.statusLabel.setText('设置无效：' + str(exc))
            return
        self.settings = cfg
        self._update_summary()
        warnings = []
        if self.manual_pose:
            warnings.append('手动改变标定板姿态，保持相机不动，每次点击「拍摄一张」取一帧；至少 1 张后可完成并送入标定。')
        elif cfg['motor_mode'] == 'manual':
            warnings.append('第 0 帧先拍；之后每帧请手动操作电机，到位后点击「确认到位并拍摄」。程序不发送串口命令。')
        elif cfg['motor_mode']=='uart':
            warnings.append('确认连接的是已烧录 xin_sv020 的控制板，方向及每圈脉冲设置正确。启动后将自动转动，停止采集不等于硬件急停。')
        elif cfg['motor_mode'] == 'timed':
            warnings.append('定时跟拍仅适用于可预测的间歇转台，无到位信号，角度记为名义值；'
                            '取帧超时或超出定时窗口立即停止，避免漏拍。请同步手动启动转台。停止采集无法停下自主转台。')
        else:
            warnings.append('外部命令联动直接启动所选 exe，shell=False；退出码 0 视为完成，超时终止且不重发。')
        if self.target == 'axis':
            warnings.append('完成后生成 angles_axis.json，与图片编号逐帧对应。')
        elif self.target == 'scan':
            warnings.append('完成后生成 angles_scan.json；送入重建页前会再次确认，不覆盖已有运行结果目录。')
        message = (f"即将开始采集：{TARGET_NAMES[self.target]}\n{self._mode_text()}\n相机 #{cfg['camera_index']} · {cfg['width']}×{cfg['height']}\n\n" + '\n'.join('· ' + x for x in warnings) +
                   f"\n\n保存位置：{core.resolve_save_dir(cfg)}\n确认开始？")
        if not self._confirm_start(message):
            return
        try:
            out_dir = core.create_session_dir(core.resolve_save_dir(cfg))
        except Exception as exc:
            self.statusLabel.setText('无法创建采集目录：' + str(exc))
            return
        self.out_dir = out_dir
        self.control = core.SessionControl()
        self.session = core.CaptureSession(
            self.kind, self.target, cfg, out_dir, control=self.control,
            camera_factory=self.camera_factory, popen_factory=self.popen_factory)
        self.thread = CaptureThread(self.session, self)
        self.control.set_notify(self.thread.event.emit)
        self.thread.event.connect(self._on_event)
        self.thread.finished.connect(self._on_thread_finished)
        self._records = []
        self._saved = 0
        self._completed = False
        self._close_requested = False
        self._close_on_finish = False
        self.startBtn.setEnabled(False)
        self.startBtn.hide()
        self.stopBtn.setEnabled(True)
        self.shootBtn.setVisible(self.manual_pose)
        self.shootBtn.setEnabled(False)
        self.finishBtn.setVisible(self.manual_pose)
        self.finishBtn.setEnabled(False)
        self.confirmBtn.hide()
        self.confirmBtn.setEnabled(False)
        self.promptLabel.hide()
        self.logView.clear()
        self.logView.show()
        if self.manual_pose:
            self.progress.setRange(0, 0)
            self.progress.setValue(0)
        else:
            self.progress.setRange(0, int(cfg['count']))
            self.progress.setValue(0)
        self.countLabel.setText('0 张')
        self.statusLabel.setText('正在打开相机…')
        self._log('新建采集目录  ' + str(out_dir))
        self.thread.start()

    def _on_event(self, event):
        if not isinstance(event, dict):
            return
        kind = event.get('type')
        if kind == 'status':
            text = event.get('text', '')
            if text:
                self.statusLabel.setText(text)
                self._log(text)
        elif kind == 'pose_ready':
            if self.manual_pose and not self._completed:
                self.shootBtn.setEnabled(True)
                self.finishBtn.setEnabled(self._saved > 0)
                self.stopBtn.setEnabled(True)
                self.statusLabel.setText(f'就绪：已拍 {self._saved} 张。调整姿态后点击「拍摄一张」，或点击「完成并送入」。')
                self.promptLabel.setText('手动变姿态：每拍一张后移动标定板，保持相机固定，再拍下一张。')
                self.promptLabel.show()
        elif kind == 'manual':
            text = event.get('message', '请将电机移动到目标角度，到位后确认。')
            self.promptLabel.setText(text)
            self.promptLabel.show()
            self.statusLabel.setText(
                f"等待手动操作电机：第 {int(event.get('index', 0)) + 1}/{event.get('count', '?')} 帧，"
                f"名义角度 {float(event.get('angle_deg', 0)):g}°")
            self.confirmBtn.setEnabled(True)
            self.confirmBtn.show()
            self._log(text)
        elif kind == 'frame':
            record = event.get('record') or {}
            self._saved = int(event.get('saved', self._saved + 1))
            self._records.append(dict(record))
            angle = event.get('angle_deg')
            text = f"第 {int(record.get('index', self._saved - 1)) + 1} 帧已保存：{record.get('file', '')}"
            if angle is not None:
                text += f"  名义角度 {float(angle):g}°"
            self._log(text)
            expected = event.get('expected')
            if expected:
                self.progress.setRange(0, int(expected))
                self.progress.setValue(self._saved)
                self.countLabel.setText(f'{self._saved} / {int(expected)} 张')
            else:
                self.countLabel.setText(f'{self._saved} 张')
            self.confirmBtn.hide()
            self.confirmBtn.setEnabled(False)
            if self.manual_pose:
                self.shootBtn.setEnabled(False)
                self.finishBtn.setEnabled(False)
                self.statusLabel.setText('取帧完成，保存中…')
            else:
                self.statusLabel.setText(f"已保存第 {int(record.get('index', 0))} 帧（{self._saved}/{expected or '?'}）")
        elif kind == 'complete':
            self._on_complete(event)
        elif kind in ('cancelled', 'failed'):
            self.confirmBtn.hide()
            self.confirmBtn.setEnabled(False)
            self.shootBtn.setEnabled(False)
            self.finishBtn.setEnabled(False)
            self.stopBtn.setEnabled(False)
            if kind == 'cancelled':
                self.statusLabel.setText('采集已停止。已保存的帧与记录保留在采集目录（未完成，不会送入页面）。')
                self._log('已停止：' + (event.get('message') or ''))
            else:
                self.statusLabel.setText('采集失败：' + (event.get('message') or '未知错误'))
                self._log('失败：' + (event.get('message') or '未知错误'))

    def _on_complete(self, event):
        if self._completed:
            return
        self._completed = True
        self.shootBtn.setEnabled(False)
        self.finishBtn.setEnabled(False)
        self.confirmBtn.hide()
        self.stopBtn.setEnabled(False)
        self.startBtn.setEnabled(False)
        self.promptLabel.hide()
        self.statusLabel.setText(f"采集完成：{event.get('saved_count', self._saved)} 张，目录 {event.get('out_dir', self.out_dir)}")
        self._log('采集完成  ' + str(event.get('out_dir', self.out_dir)))
        self._close_on_finish = True
        self.hide()
        if self.on_complete is not None:
            result = dict(event)
            result.pop('type', None)
            try:
                self.on_complete(self.target, self.out_dir, result)
            except Exception as exc:
                self._log('送入页面失败：' + str(exc))
        if self.thread is None:
            self.accept()

    def _detach_thread(self):
        thread, self.thread = self.thread, None
        if thread is not None:
            try:
                thread.deleteLater()
            except RuntimeError:
                pass

    def _on_thread_finished(self):
        self._detach_thread()
        self.control = None
        self.session = None
        if self._close_on_finish or self._close_requested:
            self.accept()
            return
        if not self._completed and self.isVisible():
            self.startBtn.setText('重新开始')
            self.startBtn.setVisible(True)
            self.startBtn.setEnabled(True)
            self.stopBtn.setEnabled(False)
            self.confirmBtn.hide()

    def shoot(self):
        if self.control is not None and self.control.shoot():
            self.shootBtn.setEnabled(False)
            self.finishBtn.setEnabled(False)
            self.statusLabel.setText('准备取新帧…')

    def finish(self):
        if self._saved < 1:
            return
        if self.control is not None and self.control.finish():
            self.shootBtn.setEnabled(False)
            self.finishBtn.setEnabled(False)
            self.statusLabel.setText('正在完成采集…')

    def confirm_manual(self):
        if self.control is not None and self.control.confirm_manual():
            self.confirmBtn.setEnabled(False)
            self.confirmBtn.hide()
            self.promptLabel.setText('已确认到位，等待稳定后丢弃旧帧并取新帧…')
            self.statusLabel.setText('已确认到位，等待稳定后丢弃旧帧并取新帧…')

    def _request_stop(self):
        if self.control is not None:
            self.control.request_stop()
        self.stopBtn.setEnabled(False)
        self.confirmBtn.hide()
        self.confirmBtn.setEnabled(False)
        self.shootBtn.setEnabled(False)
        self.finishBtn.setEnabled(False)
        if self.thread is not None and self.thread.isRunning() and not self._completed:
            self.statusLabel.setText('正在停止采集并释放相机…')

    def _stop(self):
        self._request_stop()

    def shutdown(self, timeout_ms=3000):
        """主窗口关闭时调用：停止后台线程并等待相机/外部进程释放。"""
        if self.thread is not None and self.thread.isRunning():
            self._close_requested = True
            self._request_stop()
            if not self.thread.wait(int(timeout_ms)):
                return False
            self._detach_thread()
        self.close()
        return True

    def closeEvent(self, event):
        if self.thread is not None and self.thread.isRunning():
            self._close_requested = True
            self._request_stop()
            if self.thread.wait(2500):
                self._detach_thread()
                event.accept()
            else:
                event.ignore()
                self.statusLabel.setText('正在停止采集并释放相机，请稍候…')
            return
        self._detach_thread()
        event.accept()
