"""Dark theme QSS matching the approved SAPS Arm Control Studio prototype."""

DARK_QSS = """
QMainWindow {
    background-color: #0d1117;
    color: #e6edf3;
    font-family: "DejaVu Sans", "Ubuntu", "Segoe UI", sans-serif;
    font-size: 12px;
}

QWidget {
    color: #e6edf3;
    font-family: "DejaVu Sans", "Ubuntu", "Segoe UI", sans-serif;
    font-size: 12px;
}

QWidget#CentralRoot, QWidget#ScrollContent {
    background-color: #0d1117;
}

QWidget#PanelContent {
    background-color: #161b22;
}

QScrollArea {
    background-color: #161b22;
    border: none;
}

QLabel, QCheckBox {
    background-color: transparent;
}

QFrame#Panel {
    background-color: #161b22;
    border: 1px solid #30363d;
    border-radius: 8px;
}

QFrame#PanelHeader {
    background-color: #1c2128;
    border-bottom: 1px solid #30363d;
    border-top-left-radius: 8px;
    border-top-right-radius: 8px;
}

QFrame#Card {
    background-color: #0d1117;
    border: 1px solid #30363d;
    border-radius: 6px;
}

QFrame#EstopBanner {
    background-color: rgba(218, 54, 51, 0.22);
    border: 1px solid #f85149;
    border-radius: 8px;
}

QLabel#PanelTitle {
    color: #f0f6fc;
    font-weight: 700;
    font-size: 12px;
}

QLabel#Muted {
    color: #8b949e;
    font-size: 11px;
}

QPushButton {
    background-color: #21262d;
    color: #e6edf3;
    border: 1px solid #30363d;
    border-radius: 5px;
    padding: 5px 10px;
    font-weight: 600;
}
QPushButton:hover {
    background-color: #30363d;
    border-color: #58a6ff;
    color: #ffffff;
}
QPushButton:pressed {
    background-color: #161b22;
}
QPushButton:disabled {
    color: #6e7681;
    background-color: #161b22;
    border-color: #21262d;
}

QPushButton#JogBtn {
    background-color: #21262d;
    color: #e6edf3;
    border: 1px solid #30363d;
    border-radius: 4px;
    padding: 4px 2px;
    font-size: 11px;
    font-weight: 700;
}
QPushButton#JogBtn:hover {
    background-color: #30363d;
    border-color: #58a6ff;
    color: #ffffff;
}

QPushButton#JogZeroBtn {
    background-color: #21262d;
    color: #79c0ff;
    border: 1px solid #30363d;
    border-radius: 4px;
    padding: 4px 2px;
    font-size: 11px;
    font-weight: 700;
}
QPushButton#JogZeroBtn:hover {
    background-color: #30363d;
    border-color: #58a6ff;
}

QPushButton#JogGoBtn {
    background-color: rgba(31, 111, 235, 0.25);
    color: #79c0ff;
    border: 1px solid #388bfd;
    border-radius: 4px;
    padding: 4px 2px;
    font-size: 11px;
    font-weight: 700;
}
QPushButton#JogGoBtn:hover {
    background-color: rgba(31, 111, 235, 0.45);
    color: #ffffff;
}

QPushButton#BtnEstop {
    background-color: #dc2626;
    color: #ffffff;
    border: 2px solid #f87171;
    border-radius: 6px;
    padding: 7px 16px;
    font-size: 13px;
    font-weight: 800;
}
QPushButton#BtnEstop:hover {
    background-color: #ef4444;
    border-color: #fca5a5;
}

QPushButton#BtnTorqueOn {
    background-color: rgba(35, 134, 54, 0.28);
    color: #3fb950;
    border: 1px solid #2ea043;
    border-radius: 6px;
    padding: 7px 12px;
    font-weight: 700;
}
QPushButton#BtnTorqueOn:hover {
    background-color: rgba(35, 134, 54, 0.48);
    color: #ffffff;
}

QPushButton#BtnTorqueOff {
    background-color: rgba(158, 106, 3, 0.30);
    color: #f0b429;
    border: 1px solid #d29922;
    border-radius: 6px;
    padding: 7px 12px;
    font-weight: 700;
}
QPushButton#BtnTorqueOff:hover {
    background-color: rgba(158, 106, 3, 0.50);
}

QPushButton#BtnSetZero {
    background-color: #21262d;
    color: #79c0ff;
    border: 1px solid #388bfd;
    border-radius: 6px;
    padding: 7px 12px;
    font-weight: 700;
}
QPushButton#BtnSetZero:hover {
    background-color: #30363d;
}

QPushButton#BtnPrimary {
    background-color: #1f6feb;
    color: #ffffff;
    border: 1px solid #388bfd;
    border-radius: 6px;
    padding: 8px 14px;
    font-weight: 700;
}
QPushButton#BtnPrimary:hover {
    background-color: #388bfd;
}

QPushButton#BtnStart {
    background-color: rgba(35, 134, 54, 0.25);
    color: #3fb950;
    border: 1px solid #238636;
    padding: 4px 8px;
}
QPushButton#BtnStart:hover {
    background-color: rgba(35, 134, 54, 0.45);
}

QPushButton#BtnStop {
    background-color: rgba(218, 54, 51, 0.22);
    color: #ffa198;
    border: 1px solid #f85149;
    padding: 4px 8px;
}
QPushButton#BtnStop:hover {
    background-color: rgba(218, 54, 51, 0.40);
}

QComboBox, QDoubleSpinBox, QSpinBox, QLineEdit {
    background-color: #161b22;
    color: #f0f6fc;
    border: 1px solid #30363d;
    border-radius: 5px;
    padding: 4px 6px;
}
QComboBox:focus, QDoubleSpinBox:focus, QSpinBox:focus, QLineEdit:focus {
    border-color: #58a6ff;
}
QComboBox::drop-down {
    border: none;
    width: 18px;
}
QComboBox QAbstractItemView {
    background-color: #161b22;
    color: #e6edf3;
    selection-background-color: #1f6feb;
    border: 1px solid #30363d;
}

QCheckBox {
    spacing: 6px;
    color: #e6edf3;
}

QTabWidget::pane {
    border: none;
    background-color: #161b22;
}
QTabBar {
    background-color: #1c2128;
}
QTabBar::tab {
    background-color: #1c2128;
    color: #8b949e;
    padding: 8px 14px;
    font-weight: 700;
    border-bottom: 2px solid transparent;
}
QTabBar::tab:selected {
    color: #58a6ff;
    border-bottom: 2px solid #58a6ff;
    background-color: #161b22;
}
QTabBar::tab:hover:!selected {
    color: #e6edf3;
}

QTableWidget {
    background-color: #0d1117;
    gridline-color: #21262d;
    border: 1px solid #30363d;
    border-radius: 6px;
    selection-background-color: #1f6feb;
}
QHeaderView::section {
    background-color: #1c2128;
    color: #8b949e;
    padding: 5px 6px;
    border: none;
    border-bottom: 1px solid #30363d;
    font-weight: 700;
}

QPlainTextEdit#LogViewer {
    background-color: #0d1117;
    color: #c9d1d9;
    border: none;
    border-bottom-left-radius: 8px;
    border-bottom-right-radius: 8px;
    font-family: "DejaVu Sans Mono", "Ubuntu Mono", monospace;
    font-size: 11.5px;
}

QSlider::groove:horizontal {
    height: 6px;
    background: #21262d;
    border-radius: 3px;
}
QSlider::handle:horizontal {
    background: #58a6ff;
    width: 14px;
    height: 14px;
    margin: -4px 0;
    border-radius: 7px;
}
QSlider::sub-page:horizontal {
    background: #1f6feb;
    border-radius: 3px;
}

QScrollBar:vertical {
    background: #0d1117;
    width: 8px;
    margin: 0px;
}
QScrollBar::handle:vertical {
    background: #30363d;
    min-height: 24px;
    border-radius: 4px;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QSplitter::handle {
    background-color: #21262d;
}
QMessageBox {
    background-color: #161b22;
}
QDialog {
    background-color: #161b22;
}
"""
