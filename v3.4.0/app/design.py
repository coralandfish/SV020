from PyQt5.QtCore import Qt,QSize,QByteArray
from PyQt5.QtGui import QIcon,QPixmap,QPainter
from PyQt5.QtSvg import QSvgRenderer
from PyQt5.QtWidgets import *

paths={
'logo':'M12 2 22 7.5 12 13 2 7.5Z M2 12l10 5.5L22 12M2 16.5 12 22l10-5.5',
'home':'M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z',
'camera':'M3 7h4l2-3h6l2 3h4v13H3zM16 13a4 4 0 1 1-8 0 4 4 0 0 1 8 0',
'laser':'M4 19l7-7m2-2 7-7M3 4l5 5m7 6 5 5M12 2v4m0 12v4M2 12h4m12 0h4',
'axis':'M12 2v20M9 5l3-3 3 3M8 9C-1 10 1 17 12 17 23 17 25 10 16 9m1-2-2 2 2 3',
'cube':'M12 2 21 7v10l-9 5-9-5V7zM3 7l9 5 9-5M12 12v10',
'cloud':'M4 6h.6m7-3h.6m7 3h.6M4 12h.6m7 0h.6m7 0h.6M4 18h.6m7 3h.6m7-3h.6M8 9h.6m7 6h.6M8 15h.6m7-6h.6',
'config':'M3 6h5m4 0h9M8 4h4v4H8zM3 12h11m4 0h3M14 10h4v4h-4zM3 18h3m4 0h11M6 16h4v4H6z',
'open':'M3 19V5h7l2 3h8v3M3 19l3-8h16l-3 8z',
'export':'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
'play':'M6 4v16l13-8z','focus':'M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5M15 12a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
'log':'M4 6l6 6-6 6m9 0h7','check':'M4 12l5 5L20 6',
'grid':'M3 3h18v18H3zM3 9h18M3 15h18M9 3v18M15 3v18',
'photo':'M3 4h18v16H3zM4 17l5-6 4 4 3-3 5 5M17 8a1 1 0 1 1-2 0 1 1 0 0 1 2 0'}
def icon(name,color='#9fb7c9',size=20):
    svg=f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path d="{paths[name]}" stroke="{color}" stroke-width="{2.7 if name=="cloud" else 1.7}" stroke-linecap="round" stroke-linejoin="round" fill="none"/></svg>'
    pix=QPixmap(size*2,size*2);pix.fill(Qt.transparent)
    painter=QPainter(pix);QSvgRenderer(QByteArray(svg.encode())).render(painter);painter.end()
    pix.setDevicePixelRatio(2)
    return QIcon(pix)
def box(parent,h=False,margin=0,gap=8):
    layout=(QHBoxLayout if h else QVBoxLayout)(parent)
    layout.setContentsMargins(*([margin]*4 if isinstance(margin,int) else margin))
    layout.setSpacing(gap)
    return layout
def frame(parent,name='',h=False,margin=0,gap=8,stretch=0):
    f=QFrame();f.setObjectName(name or "plain");parent.addWidget(f,stretch)
    return box(f,h,margin,gap)
class WrapLabel(QLabel):
    def __init__(self,text=''):
        super().__init__(text)
        self.setTextFormat(Qt.PlainText);self.setWordWrap(True)
        policy=self.sizePolicy();policy.setHorizontalPolicy(QSizePolicy.Ignored);policy.setHeightForWidth(True);self.setSizePolicy(policy)
        self.setMinimumWidth(0)
    def fit_height(self):
        width=self.width()
        if width<=0:return
        height=self.heightForWidth(width)
        if height>0 and self.minimumHeight()!=height:self.setMinimumHeight(height)
    def resizeEvent(self,event):
        super().resizeEvent(event);self.fit_height()
    def setText(self,text):
        super().setText(text);self.fit_height()
def label(parent,text,style='',wrap=False):
    w=WrapLabel(text) if wrap else QLabel(text)
    w.setTextFormat(Qt.PlainText);w.setObjectName(style);parent.addWidget(w)
    return w
def button(parent,text,fun,style='',ico=None):
    b=QPushButton(text)
    b.setObjectName(style)
    b.setCursor(Qt.PointingHandCursor)
    if ico:b.setIcon(icon(ico,'#0a242a' if style=='accent' else '#a6bece',17))
    b.clicked.connect(lambda checked=False:fun())
    parent.addWidget(b)
    return b
def combo(parent,options):
    w=QComboBox();w.addItems(options);parent.addWidget(w);return w
def toggle(parent,text,value):
    w=QCheckBox(text);w.setChecked(value);parent.addWidget(w);return w
css="""
QWidget {background:#101820;color:#dbe7f1;font:13px "Microsoft YaHei UI";}
QFrame {border:0;}
QFrame#bar,QFrame#left,QFrame#right,QFrame#tools,QFrame#bottom,QFrame#foot {background:#15202b;}
QFrame#bar {border-bottom:1px solid #2a3946;}
QFrame#left {border-right:1px solid #293947;}
QFrame#right {border-left:1px solid #293947;}
QFrame#tools {border-bottom:1px solid #2b3946;}
QFrame#foot,QFrame#bottom {border-top:1px solid #2a3946;}
QFrame#card {background:#1a2835;border:1px solid #2a3d4c;border-radius:8px;}
QFrame#rule {background:#2a3946;min-height:1px;max-height:1px;}
QLabel,QCheckBox,QStackedWidget,QScrollArea,QScrollArea>QWidget>QWidget {background:transparent;}
QLabel#brand{font: bold 19px "Microsoft YaHei UI";color:#f3f9ff;}
QLabel#version{font:bold 11px "Consolas";color:#49dcca;background:#18383d;border-radius:4px;padding:3px 6px;}
QLabel#heading{font:bold 16px "Microsoft YaHei UI";color:#f1f6fb;}
QLabel#cap{color:#8fa6ba;font:bold 12px "Microsoft YaHei UI";padding:6px 0;}
QLabel#muted{color:#96adbf;font-size:12px;}
QLabel#metric{color:#62e2d3;font:bold 25px "Consolas";}
QLabel#badge {background:#1a3541;color:#76d8e8;border-radius:4px;font-size:12px;padding:4px 8px;}
QPushButton {border:1px solid #34495b;border-radius:5px;background:#1c2b39;color:#d4e1ec;min-height:22px;padding:5px 10px;}
QPushButton:hover {background:#253b4c;border-color:#53748a;}
QPushButton:pressed,QPushButton:checked {background:#1a4146;color:#67ead8;}
QPushButton#accent{background:#53dacc;color:#0c282e;font-weight:bold;border:1px solid #53dacc;padding:7px 12px;}
QPushButton#accent:hover{background:#87f0df;}
QPushButton#nav{border:0;background:transparent;text-align:left;color:#aec1d1;padding:9px 11px;}
QPushButton#nav:hover,QPushButton#flat:hover {background:#203141;}
QPushButton#nav:checked {background:#183c44;color:#66e5d5;font-weight:bold;border-left:3px solid #56dfcd;}
QPushButton#flat{background:transparent;border:0;color:#b8cbd9;padding:3px 7px;}
QPushButton:disabled,QPushButton#accent:disabled{background:#1b2935;color:#60788c;border-color:#273747;}
QLineEdit,QComboBox,QDoubleSpinBox,QSpinBox {background:#0e1923;color:#dceaf1;border:1px solid #344858;border-radius:5px;min-height:24px;padding:3px 7px;}
QComboBox QAbstractItemView {background:#1b2a38;selection-background-color:#1b5055;}
QCheckBox{spacing:8px;min-height:24px;}
QCheckBox::indicator{width:13px;height:13px;border:1px solid #597083;border-radius:3px;background:#101a24;}
QCheckBox::indicator:checked{border:3px solid #203f44;background:#52dfca;width:9px;height:9px;}
QTableWidget,QPlainTextEdit{border:1px solid #283a49;background:#101a24;selection-background-color:#1c514f;gridline-color:#233645;}
QPlainTextEdit{border:0;background:#101a23;color:#abc3d4;padding:3px;font:12px "Microsoft YaHei UI";}
QHeaderView::section{background:#203241;color:#bdd0df;padding:5px;border:0;}
QScrollBar:vertical{width:8px;background:#101a22;}
QScrollBar::handle:vertical{background:#354b60;min-height:22px;border-radius:4px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0;}
QProgressBar{border:0;background:#263646;height:3px;}
QProgressBar::chunk{background:#4ee0cb;}
QToolTip {background:#233b4c;color:#f6fbff;border:1px solid #436576;padding:4px;}
"""

css+="""
QFrame#hero {background:#16323c;border:1px solid #28535a;border-radius:10px;}
QLabel#eyebrow{font:bold 12px "Microsoft YaHei UI";color:#60ded2;letter-spacing:1px;}
QLabel#headline{font:bold 19px "Microsoft YaHei UI";color:#f3fafa;}
QLabel#soft{font:13px "Microsoft YaHei UI";color:#b8d0d9;}
QLabel#note{font:12px "Microsoft YaHei UI";color:#e7c795;padding:5px 0;}
QPushButton#action{background:#1b414a;border:1px solid #2a5962;color:#7befe0;}
QPushButton#action:hover{background:#245253;}
QPushButton#action:disabled{background:#1b2935;color:#60788c;border-color:#273747;}
QTextBrowser{background:#15222d;border:1px solid #283a49;color:#c9dbe6;padding:12px;selection-background-color:#1c514f;}
"""

css+="""
QFrame#plain{background:transparent;}
QPushButton#flat:disabled{color:#617481;}
QCheckBox:disabled {color:#6f8492;}
QLabel#metric {font:bold 26px "Consolas";}
"""
