"""SV020 多高度纯视觉 PyQt5 对话框（仅离线导入，不访问硬件）。"""
import time
from pathlib import Path

from PyQt5.QtCore import Qt, QThread, pyqtSignal, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (
    QApplication, QDialog, QFileDialog, QLineEdit, QDoubleSpinBox, QSpinBox,
    QPlainTextEdit, QScrollArea, QWidget,
)

from design import box, frame, label, button, toggle
from engine import folder
import multi_core as mc


class _Worker(QThread):
    """在后台线程执行 mc.pose / mc.run，只通过信号更新界面。"""
    notice = pyqtSignal(str)
    succeeded = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self.fn = fn

    def run(self):
        def emit(message):
            self.notice.emit(str(message))

        try:
            result = self.fn(emit)
        except BaseException as exc:
            self.failed.emit(str(exc) or type(exc).__name__)
        else:
            self.succeeded.emit(result)


class MultiHeightDialog(QDialog):
    """多高度纯视觉：A/B 板图位移、单/双层扫描与离线重建。"""
    IMAGE_FILTER = '图片 (*.png *.jpg *.jpeg *.bmp *.tif *.tiff);;所有文件 (*)'
    JSON_FILTER = 'JSON (*.json);;所有文件 (*)'

    def __init__(self, parent=None, camera='', axis=''):
        super().__init__(parent)
        self.setWindowTitle('多高度纯视觉 · 双层重建')
        self.setModal(False)
        self.worker = None
        self._busy = False
        self._building = True
        self._pose_ok = False
        self.out = None
        self.lock_cards = []
        self.b_widgets = []
        self._build(camera, axis)
        self._building = False
        self._connect()
        self._single_changed()

        screen = QApplication.primaryScreen()
        if screen is not None:
            area = screen.availableGeometry()
            self.resize(max(360, min(760, area.width() - 60)),
                        max(300, min(820, area.height() - 80)))
        else:
            self.resize(760, 820)

    # ---------- 界面构建 ----------
    def _build(self, camera, axis):
        outer = box(self, margin=(12, 12, 12, 10), gap=8)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        body = QWidget()
        scroll.setWidget(body)
        outer.addWidget(scroll, 1)
        self.form = box(body, margin=(0, 0, 8, 4), gap=8)

        # 1. 相机与转轴
        c1 = self._card('1. 相机内参与第一高度转轴')
        label(c1, '选择相机内参和 A 高度转轴 NPZ。如果相机 JSON 已含转轴，转轴栏可留空。无需激光参数。', 'muted', True)
        self.camEdit, _, _ = self._path_row(c1, '相机内参', False, '内参 (*.npz *.json);;所有文件 (*)', 'npz 或含 camera 的 JSON')
        self.axisEdit, _, _ = self._path_row(c1, '转轴文件', False, '转轴 (*.npz *.json);;所有文件 (*)', 'npz 或含 turntable 的 JSON')
        if camera:
            self.camEdit.setText(str(camera))
        if axis:
            self.axisEdit.setText(str(axis))
        row = frame(c1, '', True, gap=6)
        label(row, '棋盘内角点列', 'muted')
        self.cols = QSpinBox()
        self.cols.setRange(3, 50)
        self.cols.setValue(4)
        self.cols.setFixedWidth(58)
        row.addWidget(self.cols)
        label(row, '行', 'muted')
        self.rows = QSpinBox()
        self.rows.setRange(3, 50)
        self.rows.setValue(6)
        self.rows.setFixedWidth(58)
        row.addWidget(self.rows)
        label(row, '格长 mm', 'muted')
        self.square = QDoubleSpinBox()
        self.square.setDecimals(2)
        self.square.setRange(0.01, 1000.0)
        self.square.setValue(15.0)
        self.square.setFixedWidth(84)
        row.addWidget(self.square)
        row.addStretch()
        self.lock_cards.append(c1.parentWidget())

        # 2. 板图与流程
        c2 = self._card('2. 棋盘板图与拍摄流程')
        self.single = toggle(c2, '仅 A 单层（默认双层 A+B）', False)
        label(c2,
              '拍完 A 圈后，板底抵住固定台面，手扶拍 A 板图。仅升降相机，停稳拍 B 板图。撤板再拍 B 圈。两圈之间请勿挪动物体。',
              'muted', True)
        label(c2,
              '说明：纯视觉只能根据两张板图估计相机与棋盘的相对位姿变化，无法辨别是手移了棋盘/物体还是升降了相机；'
              'A、B 板图之间棋盘必须靠稳不动，只升降相机，手移、碰触或转动棋盘都会使高度结果失真。',
              'note', True)
        self.boardA, _, _ = self._path_row(c2, 'A 板图', False, self.IMAGE_FILTER, '第一高度棋盘图片')
        self.boardB, btnB, rowB = self._path_row(c2, 'B 板图', False, self.IMAGE_FILTER, '保持不动仅升降相机后拍摄')
        self.b_widgets.extend([rowB,self.boardA.parentWidget()])
        self.lock_cards.append(c2.parentWidget())

        # 3. A 层
        c3 = self._card('3. A 层扫描')
        label(c3, '俯视转台逆时针为正，顺时针为负。两圈共用零位。优先读取所选 JSON 或目录内 angles_scan.json，否则按文件名自然排序。空背景图与棋盘图请放在扫描目录之外。掩膜白物黑底，文件名与照片对应。',
              'muted', True)
        self.folderA, _, _ = self._path_row(c3, 'A 扫描目录', True, '', '选择 A 层扫描图片目录')
        self.bgA, _, _ = self._path_row(c3, 'A 背景图（可选）', False, self.IMAGE_FILTER, '空转台背景图片')
        self.masksA, _, _ = self._path_row(c3, 'A 掩膜目录（可选）', True, '', '同名二值掩膜目录（白物黑底）')
        self.anglesA, _, _ = self._path_row(c3, 'A 角度 JSON（可选）', False, self.JSON_FILTER, '留空自动尝试 angles_scan.json')
        self.startA, self.stepA = self._angle_row(c3, 0.0, 10.0)
        self.lock_cards.append(c3.parentWidget())

        # 4. B 层
        c4 = self._card('4. B 层扫描')
        label(c4, '双层模式下使用；角度 JSON 留空时自动读取目录内 angles_scan.json，否则按文件名自然顺序使用起始角与正负步长。',
              'muted', True)
        self.folderB, _, row = self._path_row(c4, 'B 扫描目录', True, '', '选择 B 层扫描图片目录')
        self.b_widgets.append(row)
        self.bgB, _, row = self._path_row(c4, 'B 背景图（可选）', False, self.IMAGE_FILTER, '空转台背景图片')
        self.b_widgets.append(row)
        self.masksB, _, row = self._path_row(c4, 'B 掩膜目录（可选）', True, '', '同名二值掩膜目录（白物黑底）')
        self.b_widgets.append(row)
        self.anglesB, _, row = self._path_row(c4, 'B 角度 JSON（可选）', False, self.JSON_FILTER, '留空自动尝试 angles_scan.json')
        self.b_widgets.append(row)
        self.startB, self.stepB, angle_row = self._angle_row(c4, 0.0, 10.0, return_row=True)
        self.b_widgets.append(angle_row)
        self.lock_cards.append(c4.parentWidget())

        # 5. 位移、确认与重建
        c5 = self._card('5. 位移计算、确认与重建')
        label(c5, '先单击「计算位移」查看结果；确认板在两张板图间静止、角度已核对后，再执行重建。',
              'muted', True)
        row = frame(c5, '', True, gap=6)
        self.poseBtn = button(row, '计算位移', self.compute_pose, 'action', 'focus')
        self.checkBtn = button(row, '预检轮廓和角度', self.preflight, 'flat')
        self.rebuildBtn = button(row, '执行重建', self.rebuild, 'accent', 'play')
        self.stationary = toggle(c5, '确认棋盘在 A/B 两张板图之间静止（仅升降了相机）', False)
        self.anglesOk = toggle(c5, '确认各层角度与拍摄一致', False)
        label(c5, '位移结果', 'cap')
        self.poseText = label(c5, '尚未计算位移。请先单击「计算位移」。', 'muted', True)
        self.poseText.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.resultText = label(c5, '', 'muted', True)
        self.resultText.setTextInteractionFlags(Qt.TextSelectableByMouse)
        label(c5, '运行日志', 'cap')
        self.logs = QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(1000)
        self.logs.setMinimumHeight(90)
        self.logs.setMaximumHeight(140)
        c5.addWidget(self.logs)
        label(c5, '结果与预览', 'cap')
        row = frame(c5, '', True, gap=6)
        self.openViewerBtn = button(row, '打开展示', lambda: self._open_output('viewer.html'), 'flat', 'cube')
        self.openPreviewBtn = button(row, '分割预览', lambda: self._open_output('preview.png'), 'flat', 'photo')
        self.openFolderBtn = button(row, '结果文件夹', self._open_folder, 'flat', 'open')
        for b in (self.openViewerBtn, self.openPreviewBtn, self.openFolderBtn):
            b.setEnabled(False)
        self.openViewerBtn.setToolTip('打开 viewer.html')
        self.openPreviewBtn.setToolTip('打开 preview.png 预览分割')
        self.openFolderBtn.setToolTip('打开结果文件夹')

        footer = frame(outer, '', True, gap=6)
        self.state = label(footer, '就绪', 'muted', True)
        footer.setStretch(0, 1)
        self.closeBtn = button(footer, '关闭', self.close, 'flat')

    def _card(self, title):
        c = frame(self.form, 'card', False, (12, 10, 12, 10), 6)
        label(c, title, 'cap')
        return c

    def _path_row(self, parent, title, directory, filt, placeholder):
        row = frame(parent, '', True, gap=6)
        lab = label(row, title, 'muted')
        lab.setMinimumWidth(74)
        edit = QLineEdit()
        edit.setPlaceholderText(placeholder)
        edit.setMinimumWidth(0)
        row.addWidget(edit, 1)

        def pick():
            if directory:
                path = QFileDialog.getExistingDirectory(self, '选择' + title)
            else:
                path = QFileDialog.getOpenFileName(self, '选择' + title, '', filt)[0]
            if path:
                edit.setText(path)

        button(row, '选择' if directory else '浏览', pick, 'flat')
        return edit, None, row.parentWidget()

    def _angle_row(self, parent, start_value, step_value, return_row=False):
        row = frame(parent, '', True, gap=6)
        label(row, '起始角 °', 'muted')
        start = QDoubleSpinBox()
        start.setDecimals(3)
        start.setRange(-360000.0, 360000.0)
        start.setSingleStep(1.0)
        start.setValue(start_value)
        start.setFixedWidth(92)
        row.addWidget(start)
        label(row, '步长 °（可负）', 'muted')
        step = QDoubleSpinBox()
        step.setDecimals(3)
        step.setRange(-3600.0, 3600.0)
        step.setSingleStep(1.0)
        step.setValue(step_value)
        step.setFixedWidth(92)
        row.addWidget(step)
        row.addStretch()
        if return_row:
            return start, step, row.parentWidget()
        return start, step

    def _connect(self):
        for edit in (self.camEdit,self.boardA,self.boardB):
            edit.textChanged.connect(self._invalidate_pose)
        for edit in (self.axisEdit,self.folderA, self.bgA, self.masksA, self.anglesA,
                     self.folderB, self.bgB, self.masksB, self.anglesB):
            edit.textChanged.connect(lambda *_: self.anglesOk.setChecked(False))
        for field in (self.startA,self.stepA,self.startB,self.stepB):
            field.valueChanged.connect(lambda *_: self.anglesOk.setChecked(False))
        for spin in (self.cols, self.rows, self.square):
            spin.valueChanged.connect(self._invalidate_pose)
        self.single.toggled.connect(self._single_changed)
        self.stationary.toggled.connect(self._sync_enabled)
        self.anglesOk.toggled.connect(self._sync_enabled)

    # ---------- 状态与配置 ----------
    def _cfg(self):
        single = self.single.isChecked()

        def layer(folder_edit, bg_edit, masks_edit, angles_edit, start, step):
            return dict(folder=folder_edit.text().strip(),
                        bg=bg_edit.text().strip(),
                        masks=masks_edit.text().strip(),
                        angles=angles_edit.text().strip(),
                        start=float(start.value()),
                        step=float(step.value()))

        a = layer(self.folderA, self.bgA, self.masksA, self.anglesA, self.startA, self.stepA)
        b = layer(self.folderB, self.bgB, self.masksB, self.anglesB, self.startB, self.stepB)
        return dict(cam=self.camEdit.text().strip(),
                    axis=self.axisEdit.text().strip(),
                    cols=int(self.cols.value()),
                    rows=int(self.rows.value()),
                    square=float(self.square.value()),
                    board_a=self.boardA.text().strip(),
                    board_b='' if single else self.boardB.text().strip(),
                    layers=[a] if single else [a, b])

    def _validate(self, cfg, need_layers):
        if not cfg['cam']:
            raise ValueError('请选择相机内参文件（npz 或含 camera 的 JSON）。')
        if need_layers and not cfg['axis'] and not cfg['cam'].lower().endswith('.json'):
            raise ValueError('请选择第一高度转轴文件（npz 或含 turntable 的 JSON）。')
        if cfg['cols'] < 1 or cfg['rows'] < 1:
            raise ValueError('棋盘内角点列、行必须为正整数。')
        if not (cfg['square'] > 0):
            raise ValueError('棋盘格长必须大于 0。')
        two = len(cfg['layers']) == 2
        if two and not cfg['board_a']:
            raise ValueError('请选择 A 板图。')
        if two and not cfg['board_b']:
            raise ValueError('双层模式请选择 B 板图；如仅重建 A 层，请勾选「仅 A 单层」。')
        if need_layers:
            for name, layer in zip(('A', 'B'), cfg['layers']):
                if not layer['folder']:
                    raise ValueError(f'请选择 {name} 扫描目录。')

    def _invalidate_pose(self, *_):
        if self._building:
            return
        self._pose_ok = False
        self.poseText.setText(self._default_pose_text())
        self._set_checks(False, False)
        self._sync_enabled()

    def _default_pose_text(self):
        if self.single.isChecked():
            return '仅 A 单层：无需双高度位移计算，勾选角度确认后可执行重建。'
        return '尚未计算位移。请先单击「计算位移」。'

    def _set_checks(self, stationary, angles):
        for widget, value in ((self.stationary, stationary), (self.anglesOk, angles)):
            widget.blockSignals(True)
            widget.setChecked(value)
            widget.blockSignals(False)

    def _single_changed(self, *_):
        if self._building:
            return
        if self.single.isChecked():
            self.stationary.blockSignals(True)
            self.stationary.setChecked(False)
            self.stationary.blockSignals(False)
        self._invalidate_pose()

    def _sync_enabled(self, *_):
        if not hasattr(self, 'rebuildBtn'):
            return
        busy = self._busy
        single = self.single.isChecked()
        for card in self.lock_cards:
            card.setEnabled(not busy)
        for widget in self.b_widgets:
            widget.setEnabled(not single and not busy)
        self.stationary.setEnabled(not single and not busy)
        self.anglesOk.setEnabled(not busy)
        self.poseBtn.setEnabled(not busy and not single)
        self.checkBtn.setEnabled(not busy)
        self.rebuildBtn.setEnabled(
            not busy and self.anglesOk.isChecked()
            and (single or (self._pose_ok and self.stationary.isChecked())))
        self.closeBtn.setEnabled(not busy)

    def _set_busy(self, busy):
        self._busy = busy
        self._sync_enabled()
        self._refresh_outputs()

    def _append_log(self, text):
        message = str(text).strip()
        if message:
            self.logs.appendPlainText(time.strftime('%H:%M:%S') + '    ' + message)

    def _set_state(self, text):
        self.state.setText(str(text))

    def _show_error(self, message):
        self._append_log('错误  ' + str(message))
        self._set_state(str(message))

    # ---------- 后台任务 ----------
    def _start_worker(self, worker, on_ok, on_error):
        self.worker = worker
        worker.notice.connect(self._append_log)
        worker.succeeded.connect(on_ok)
        worker.failed.connect(on_error)
        worker.finished.connect(self._worker_finished)
        worker.start()

    def _worker_finished(self):
        worker = self.worker
        if self.worker is worker:
            self.worker = None
        self._set_busy(False)
        if worker is not None:
            worker.deleteLater()

    def compute_pose(self):
        if self._busy:
            return
        cfg = self._cfg()
        try:
            self._validate(cfg, False)
        except ValueError as exc:
            self.poseText.setText('无法计算位移：' + str(exc))
            self._show_error(str(exc))
            return
        self._pose_ok = False
        self._set_checks(False, False)
        self.poseText.setText('正在计算位移…')
        self._append_log('开始计算位移')
        self._set_state('正在计算位移…')
        self._set_busy(True)
        worker = _Worker(lambda emit: mc.pose(cfg), self)
        self._start_worker(worker, self._pose_succeeded, self._pose_failed)

    def _pose_succeeded(self, result):
        summary = result.get('summary', '') if isinstance(result, dict) else ''
        summary = str(summary)
        self.poseText.setText(summary if summary.strip() else '位移计算完成。')
        self._pose_ok = True
        self._set_checks(False, False)
        self._append_log('位移计算完成')
        self._append_log(summary)
        self._set_state('位移计算完成，请核对结果并勾选确认项。')
        self._sync_enabled()

    def _pose_failed(self, message):
        self._pose_ok = False
        self.poseText.setText('位移计算失败：' + str(message))
        self._append_log('位移计算失败：' + str(message))
        self._set_state('位移计算失败，请检查输入。')
        self._sync_enabled()

    def preflight(self):
        if self._busy:return
        cfg=self._cfg()
        try:
            self._validate(cfg,True)
            self.out=out=folder()
        except Exception as ex:
            self._show_error(ex);return
        self._set_busy(True)
        self._set_state('正在提取各层轮廓与角度…')
        def finished(result):
            self.resultText.setText(result['summary'])
            self._append_log(result['summary'])
            self._set_state('预检完成。打开分割预览，核对结果文件夹内的 angles.txt。')
        self._start_worker(_Worker(lambda emit:mc.run(cfg,out,emit,preview_only=True),self),finished,self._run_failed)

    def rebuild(self):
        if self._busy:
            return
        cfg = self._cfg()
        single = self.single.isChecked()
        try:
            self._validate(cfg, True)
            if not self.anglesOk.isChecked():
                raise ValueError('请先核对各层角度并勾选确认。')
            if not single:
                if not self._pose_ok:
                    raise ValueError('请先单击「计算位移」并核对结果。')
                if not self.stationary.isChecked():
                    raise ValueError('请确认棋盘在两张板图之间静止且仅升降了相机。')
        except ValueError as exc:
            self.resultText.setText('无法重建：' + str(exc))
            self._show_error(str(exc))
            return
        try:
            out = folder()
        except Exception as exc:
            self.resultText.setText('无法创建结果目录：' + str(exc))
            self._show_error('无法创建结果目录：' + str(exc))
            return
        self.out = out
        self.resultText.setText('')
        for b in (self.openViewerBtn, self.openPreviewBtn, self.openFolderBtn):
            b.setEnabled(False)
        self._append_log('结果目录  ' + str(out))
        self._set_state('正在重建…')
        self._set_busy(True)
        worker = _Worker(lambda emit: mc.run(cfg, out, emit), self)
        self._start_worker(worker, self._run_succeeded, self._run_failed)

    def _run_succeeded(self, result):
        summary = result.get('summary', '') if isinstance(result, dict) else ''
        summary = str(summary)
        self.resultText.setText(summary if summary.strip() else '重建完成。')
        self._append_log('重建完成')
        self._append_log(summary)
        self._set_state('重建完成，可打开展示、分割预览或结果文件夹。')

    def _run_failed(self, message):
        self.resultText.setText('重建失败：' + str(message))
        self._append_log('重建失败：' + str(message))
        self._set_state('重建失败，请查看错误信息。')

    def _refresh_outputs(self):
        ready = self.out is not None and not self._busy
        self.openFolderBtn.setEnabled(ready and self.out.exists())
        self.openPreviewBtn.setEnabled(ready and (self.out / 'preview.png').is_file())
        self.openViewerBtn.setEnabled(ready and (self.out / 'viewer.html').is_file())

    # ---------- 输出与关闭 ----------
    def _open_output(self, name):
        if self.out is None:
            self._show_error('尚未生成输出。')
            return
        self._open_path(self.out / name)

    def _open_folder(self):
        if self.out is None:
            self._show_error('尚未生成输出。')
            return
        self._open_path(self.out)

    def _open_path(self, path):
        try:
            target = Path(path)
            if not target.exists():
                self._show_error('找不到文件或目录：' + str(target))
                return
            if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(target))):
                self._show_error('系统未设置打开方式：' + str(target))
        except Exception as exc:
            self._show_error('无法打开：' + str(exc))

    def is_running(self):
        worker = self.worker
        return bool(self._busy or (worker is not None and worker.isRunning()))

    def shutdown(self, timeout=0):
        if self.is_running():
            return False
        self.close()
        return True

    def reject(self):
        if self.is_running():
            self._set_state('任务正在运行，完成后才能关闭。')
            return
        super().reject()

    def closeEvent(self, event):
        if self.is_running():
            self._set_state('任务正在运行，完成后才能关闭。')
            event.ignore()
            return
        super().closeEvent(event)
