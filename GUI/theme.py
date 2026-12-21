"""Modern aerospace/industrial dark theme for the Dual-Axis Turntable UI."""

COLORS = {
    "bg_canvas": "#0E1319",
    "bg_topbar": "#131A22",
    "bg_card": "#161E27",
    "bg_card_alt": "#1B2530",
    "bg_input": "#0C1117",
    "border": "#263342",
    "border_strong": "#36485D",
    "text_primary": "#F1F5F9",
    "text_secondary": "#94A3B8",
    "text_muted": "#64748B",
    "accent_blue": "#2F9BFF",
    "accent_blue_hover": "#49A9FF",
    "accent_cyan": "#38BDF8",
    "accent_green": "#22C55E",
    "accent_green_soft": "#164E38",
    "accent_amber": "#F59E0B",
    "accent_red": "#EF4444",
    "accent_red_hover": "#F87171",
    "accent_red_dark": "#991B1B",
}

APP_STYLESHEET = """
QMainWindow, QDialog {
    background-color: #0E1319;
}

QWidget {
    color: #E2E8F0;
    font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
    font-size: 13px;
}

/* Top Navigation / Command Bar */
QFrame#TopBar {
    background-color: #131A22;
    border-bottom: 1px solid #24303F;
}

QLabel#AppTitle {
    color: #F8FAFC;
    font-size: 15px;
    font-weight: 700;
    letter-spacing: 0.5px;
}

QLabel#AppSubtitle {
    color: #64748B;
    font-size: 11px;
    font-weight: 600;
}

/* Elevated Cards */
QFrame[card="true"] {
    background-color: #161E27;
    border: 1px solid #243140;
    border-radius: 10px;
}

QFrame[subcard="true"] {
    background-color: #111820;
    border: 1px solid #212D3B;
    border-radius: 8px;
}

QLabel[sectionTitle="true"] {
    color: #E2E8F0;
    font-size: 13px;
    font-weight: 700;
}

QLabel[muted="true"] {
    color: #94A3B8;
    font-size: 12px;
}

QLabel[caption="true"] {
    color: #64748B;
    font-size: 11px;
}

/* Big Telemetry Readouts */
QLabel[readoutAz="true"] {
    color: #38BDF8;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 26px;
    font-weight: 700;
}

QLabel[readoutEl="true"] {
    color: #34D399;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 26px;
    font-weight: 700;
}

QLabel[readoutStale="true"] {
    color: #F59E0B;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 26px;
    font-weight: 700;
}

QLabel[monoValue="true"] {
    color: #E2E8F0;
    font-family: "Consolas", "Cascadia Mono", monospace;
    font-size: 12px;
    font-weight: 600;
}

/* Status Pills */
QLabel[pill="ok"] {
    color: #86EFAC;
    background-color: rgba(34, 197, 94, 0.14);
    border: 1px solid rgba(34, 197, 94, 0.40);
    border-radius: 10px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}

QLabel[pill="warn"] {
    color: #FCD34D;
    background-color: rgba(245, 158, 11, 0.14);
    border: 1px solid rgba(245, 158, 11, 0.40);
    border-radius: 10px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}

QLabel[pill="danger"] {
    color: #FCA5A5;
    background-color: rgba(239, 68, 68, 0.18);
    border: 1px solid rgba(239, 68, 68, 0.55);
    border-radius: 10px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 700;
}

QLabel[pill="idle"] {
    color: #94A3B8;
    background-color: rgba(148, 163, 184, 0.10);
    border: 1px solid rgba(148, 163, 184, 0.25);
    border-radius: 10px;
    padding: 2px 10px;
    font-size: 11px;
    font-weight: 600;
}

/* Default Buttons */
QPushButton {
    min-height: 30px;
    padding: 4px 12px;
    color: #E2E8F0;
    background-color: #202C39;
    border: 1px solid #304154;
    border-radius: 6px;
    font-weight: 600;
}

QPushButton:hover {
    background-color: #293848;
    border-color: #465E78;
}

QPushButton:pressed {
    background-color: #1A2430;
}

QPushButton:disabled {
    color: #526273;
    background-color: #161E27;
    border-color: #202A35;
}

/* Primary Button */
QPushButton[variant="primary"] {
    color: #FFFFFF;
    background-color: #1D75C8;
    border: 1px solid #3B95EA;
}

QPushButton[variant="primary"]:hover {
    background-color: #2587E3;
    border-color: #60AEF5;
}

QPushButton[variant="primary"]:pressed {
    background-color: #165FA4;
}

/* Success / Enable Button */
QPushButton[variant="success"] {
    color: #ECFDF5;
    background-color: #15803D;
    border: 1px solid #22C55E;
}

QPushButton[variant="success"]:hover {
    background-color: #16A34A;
}

/* Danger / E-Stop Button */
QPushButton[variant="danger"] {
    color: #FFFFFF;
    background-color: #DC2626;
    border: 1px solid #F87171;
    font-weight: 700;
}

QPushButton[variant="danger"]:hover {
    background-color: #EF4444;
    border-color: #FCA5A5;
}

QPushButton[variant="danger"]:pressed {
    background-color: #B91C1C;
}

/* Subtle / Ghost Button */
QPushButton[variant="ghost"] {
    color: #94A3B8;
    background-color: transparent;
    border: 1px solid #263342;
}

QPushButton[variant="ghost"]:hover {
    color: #F1F5F9;
    background-color: #1E2936;
    border-color: #3A4E64;
}

/* Checkable Toggle / Segmented Buttons */
QPushButton[toggle="true"] {
    min-height: 28px;
    padding: 3px 12px;
    color: #94A3B8;
    background-color: #111820;
    border: 1px solid #263342;
    border-radius: 6px;
}

QPushButton[toggle="true"]:hover {
    color: #E2E8F0;
    border-color: #3B4F66;
}

QPushButton[toggle="true"]:checked {
    color: #FFFFFF;
    background-color: #1D75C8;
    border: 1px solid #4AA3F5;
}

/* Power Toggle Pill */
QPushButton[powerToggle="true"] {
    min-height: 30px;
    padding: 3px 12px;
    color: #CBD5E1;
    background-color: #1C2530;
    border: 1px solid #334355;
    border-radius: 15px;
    font-weight: 600;
}

QPushButton[powerToggle="true"]:hover {
    border-color: #4D647E;
}

QPushButton[powerToggle="true"]:checked {
    color: #ECFDF5;
    background-color: #146C43;
    border: 1px solid #34D399;
}

QPushButton[powerToggle="true"][powerState="wait"] {
    color: #FEF3C7;
    background-color: #784910;
    border: 1px solid #F59E0B;
}

QPushButton[powerToggle="true"][powerState="fault"] {
    color: #FEE2E2;
    background-color: #7F1D1D;
    border: 1px solid #EF4444;
}

/* D-Pad Buttons */
QPushButton[dpad="true"] {
    min-width: 52px;
    min-height: 44px;
    font-size: 16px;
    font-weight: 700;
    color: #E2E8F0;
    background-color: #1D2A38;
    border: 1px solid #31465C;
    border-radius: 8px;
}

QPushButton[dpad="true"]:hover {
    background-color: #25384B;
    border-color: #4EA3F0;
    color: #FFFFFF;
}

QPushButton[dpad="true"]:pressed {
    background-color: #1D75C8;
}

QPushButton[dpadHome="true"] {
    min-width: 52px;
    min-height: 44px;
    font-size: 12px;
    font-weight: 700;
    color: #FDE68A;
    background-color: #2D2618;
    border: 1px solid #8A6D2F;
    border-radius: 8px;
}

QPushButton[dpadHome="true"]:hover {
    background-color: #3F341D;
    border-color: #F59E0B;
}

/* Step Preset Chip */
QPushButton[chip="true"] {
    min-height: 24px;
    padding: 2px 8px;
    font-size: 12px;
    color: #94A3B8;
    background-color: #111820;
    border: 1px solid #243140;
    border-radius: 5px;
}

QPushButton[chip="true"]:hover {
    color: #E2E8F0;
    border-color: #3D5269;
}

QPushButton[chip="true"]:checked {
    color: #38BDF8;
    background-color: rgba(56, 189, 248, 0.14);
    border: 1px solid #38BDF8;
}

/* Virtual Trajectory Amber Chip */
QPushButton[virtualToggle="true"] {
    min-height: 24px;
    padding: 2px 10px;
    font-size: 12px;
    font-weight: 600;
    color: #FCD34D;
    background-color: rgba(245, 158, 11, 0.08);
    border: 1px solid rgba(245, 158, 11, 0.35);
    border-radius: 5px;
}

QPushButton[virtualToggle="true"]:hover {
    background-color: rgba(245, 158, 11, 0.18);
    border-color: #F59E0B;
}

QPushButton[virtualToggle="true"]:checked {
    color: #111827;
    background-color: #F59E0B;
    border: 1px solid #FCD34D;
    font-weight: 700;
}

/* Tool Launcher Buttons */
QPushButton[toolBtn="true"] {
    min-height: 36px;
    padding: 6px 10px;
    color: #E2E8F0;
    background-color: #1B2633;
    border: 1px solid #2D3E50;
    border-radius: 8px;
    font-size: 12px;
    font-weight: 600;
}

QPushButton[toolBtn="true"]:hover {
    background-color: #233244;
    border-color: #4AA3F5;
    color: #FFFFFF;
}

/* Inputs */
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
    min-height: 30px;
    padding: 2px 8px;
    color: #F1F5F9;
    background-color: #0C1117;
    border: 1px solid #293848;
    border-radius: 6px;
    selection-background-color: #1D75C8;
}

QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {
    border-color: #38BDF8;
}

QComboBox::drop-down {
    width: 22px;
    border: none;
}

QComboBox QAbstractItemView {
    color: #E2E8F0;
    background-color: #161E27;
    border: 1px solid #334558;
    selection-color: #FFFFFF;
    selection-background-color: #1D75C8;
    outline: none;
}

/* Tabs */
QTabWidget::pane {
    border: 1px solid #243140;
    border-radius: 8px;
    background-color: #131A22;
    top: -1px;
}

QTabBar::tab {
    color: #94A3B8;
    background-color: #11171F;
    border: 1px solid #243140;
    border-bottom: none;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    padding: 6px 14px;
    margin-right: 4px;
    font-weight: 600;
}

QTabBar::tab:selected {
    color: #F8FAFC;
    background-color: #1B2633;
    border-color: #38BDF8;
}

QTabBar::tab:hover:!selected {
    color: #E2E8F0;
    background-color: #17202B;
}

/* Log Text Area */
QTextEdit#LogConsole {
    color: #A7F3D0;
    background-color: #0B1015;
    border: 1px solid #212E3C;
    border-radius: 6px;
    font-family: "Consolas", "Microsoft YaHei UI", monospace;
    font-size: 12px;
    padding: 4px;
}

/* Tables */
QTableWidget {
    background-color: #0E141B;
    alternate-background-color: #141C25;
    color: #E2E8F0;
    gridline-color: #243242;
    border: 1px solid #283747;
    border-radius: 6px;
    selection-background-color: #1D75C8;
    selection-color: #FFFFFF;
}

QHeaderView::section {
    background-color: #1B2531;
    color: #F1F5F9;
    border: none;
    border-right: 1px solid #2B3A4B;
    border-bottom: 1px solid #2B3A4B;
    padding: 6px 4px;
    font-weight: 600;
}

/* Splitters */
QSplitter::handle {
    background-color: #0E1319;
}

QSplitter::handle:horizontal {
    width: 8px;
}

QSplitter::handle:vertical {
    height: 8px;
}

/* Scrollbars */
QScrollBar:vertical {
    width: 8px;
    background: #0E1319;
    border-radius: 4px;
}

QScrollBar::handle:vertical {
    background: #334355;
    border-radius: 4px;
    min-height: 24px;
}

QScrollBar::handle:vertical:hover {
    background: #4B627A;
}

QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0;
}
"""
