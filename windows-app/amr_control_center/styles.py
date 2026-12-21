STYLESHEET = """
QWidget { color: #e6eef9; }
QMainWindow, QWidget#workspace, QWidget#pages, QScrollArea#pageScroll,
QWidget#pageBody, QScrollArea#pageScroll > QWidget > QWidget { background: #0b111a; }
QFrame#sidebar { background: #101925; border-right: 1px solid #213044; }
QFrame#topbar { background: #101925; border-bottom: 1px solid #213044; }
QFrame#brand { background: #132437; border: 1px solid #294057; border-radius: 11px; }
QLabel#brandTitle { font-size: 16px; font-weight: 750; color: #f0f6ff; }
QPushButton#navButton {
    text-align: left; padding: 9px 10px; color: #b7c6d8; background: transparent;
    border: 1px solid transparent; border-radius: 8px; font-size: 13px; font-weight: 550;
}
QPushButton#navButton:hover { color: #f2f6fd; background: #17263a; }
QPushButton#navButton:checked {
    color: #8af6e8; background: #19343c; border: 1px solid #2b5258; font-weight: 700;
}
QLabel#pageTitle { font-size: 27px; font-weight: 760; color: #f1f6ff; }
QLabel#cardTitle { font-size: 14px; font-weight: 720; color: #eaf2fe; }
QLabel#sectionLabel { color: #a3b7cc; font-size: 11px; font-weight: 640; }
QLabel#muted { color: #9aadc4; font-size: 12px; }
QLabel#value { font-size: 23px; font-weight: 750; color: #f1f6ff; }
QLabel#detailValue { font-size: 13px; font-weight: 600; color: #edf5ff; }
QLabel#stage { font-size: 19px; font-weight: 700; color: #f0f7ff; }
QLabel#mono { font-family: Consolas; font-size: 12px; color: #9db8ce; }
QLabel#tiny { color: #a4b6ca; font-size: 11px; }
QFrame#panel { background: #111b29; border: 1px solid #233349; border-radius: 12px; }
QFrame#inset { background: #0e1724; border: 1px solid #233449; border-radius: 8px; }
QFrame#divider { border: none; background: #243448; min-height: 1px; max-height: 1px; }
QLabel#badge {
    border: 1px solid #294057; border-radius: 7px; padding: 4px 8px;
    color: #a8bed5; background: #142236; font-size: 11px; font-weight: 700;
}
QLabel#badge[tone="good"] { color: #70edca; background: #153532; border-color: #286054; }
QLabel#badge[tone="info"] { color: #9ecbff; background: #182e49; border-color: #355476; }
QLabel#badge[tone="warn"] { color: #ffd69a; background: #3a2b1e; border-color: #62482b; }
QLabel#badge[tone="bad"] { color: #ffacae; background: #42272e; border-color: #79404a; }
QFrame#notice { background: #2d251b; border: 1px solid #62462a; border-radius: 9px; }
QLabel#noticeText { color: #ffdaa4; font-size: 12px; }
QPushButton, QToolButton {
    color: #d9e7f6; background: #18273a; border: 1px solid #314962;
    border-radius: 7px; padding: 7px 11px; font-weight: 650;
}
QPushButton:hover, QToolButton:hover { background: #233a52; border-color: #4d6c88; }
QPushButton:focus, QToolButton:focus, QComboBox:focus, QLineEdit:focus, QDateTimeEdit:focus {
    border: 1px solid #59aaff;
}
QPushButton:pressed, QToolButton:pressed { background: #28475e; }
QPushButton:disabled, QToolButton:disabled { color: #7e93ac; background: #151f2d; border-color: #28374b; }
QPushButton#start { background: #57e3d4; color: #0a2530; border-color: #57e3d4; font-weight: 800; }
QPushButton#start:hover { background: #8bf0e5; }
QPushButton#start:disabled { background: #18363d; color: #91acb5; border-color: #2c4c53; }
QPushButton#stop { background: #42252e; color: #ffb1b6; border-color: #79404a; font-weight: 800; }
QPushButton#stop:hover { background: #643341; border-color: #ac5a67; }
QPushButton#stop:disabled { background: #211e27; color: #9d8491; border-color: #392d3b; }
QLineEdit, QComboBox, QDateTimeEdit {
    background: #0e1724; color: #e6eef9; border: 1px solid #34485f;
    border-radius: 7px; padding: 6px 8px; min-height: 18px;
}
QComboBox QAbstractItemView {
    color: #e6eef9; background: #142236; selection-background-color: #265265;
}
QDateTimeEdit:disabled { color: #8299b2; }
QCheckBox { color: #ccdaeb; spacing: 7px; }
QCheckBox::indicator {
    height: 14px; width: 14px; border: 1px solid #52708e; border-radius: 3px; background: #101925;
}
QCheckBox::indicator:checked { border: 2px solid #112330; background: #57e3d4; }
QProgressBar {
    background: #0a131d; border: 1px solid #29374b; border-radius: 4px; min-height: 7px; max-height: 7px;
}
QProgressBar::chunk { background: #57e3d4; border-radius: 3px; }
QTableWidget {
    background: #101a28; alternate-background-color: #132032; gridline-color: #24364b;
    border: 1px solid #263950; border-radius: 8px; selection-background-color: #24475b;
    selection-color: #f2f7ff; color: #d2e0ef; outline: 0;
}
QTableWidget::item { padding: 3px 7px; }
QHeaderView { background: #18283c; }
QHeaderView::section {
    background: #18283c; color: #aabed3; border: none; border-bottom: 1px solid #2a3d54;
    padding: 7px; font-size: 11px; font-weight: 750;
}
QScrollBar:vertical, QScrollBar:horizontal { background: #0d1622; border: 0; margin: 0; }
QScrollBar:vertical { width: 9px; }
QScrollBar:horizontal { height: 9px; }
QScrollBar::handle:vertical, QScrollBar::handle:horizontal {
    background: #344b65; border-radius: 4px; min-height: 28px; min-width: 25px;
}
QScrollBar::handle:hover { background: #547393; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QToolTip { background: #162638; color: #edf6ff; border: 1px solid #38516b; padding: 4px; }
"""
