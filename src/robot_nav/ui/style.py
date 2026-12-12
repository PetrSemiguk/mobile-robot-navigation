"""Dark theme colours and Qt style sheet."""

COLOR_BG = "#0f1115"
COLOR_PANEL = "#161922"
COLOR_BORDER = "#262a33"
COLOR_TEXT = "#e5e7eb"
COLOR_MUTED = "#8b93a3"
COLOR_ACCENT = "#4f8cff"
COLOR_SUCCESS = "#22c55e"
COLOR_DANGER = "#ef4444"
COLOR_WARNING = "#f59e0b"

STYLE_SHEET = f"""
QMainWindow, QWidget#centralWidget {{
    background-color: {COLOR_BG};
}}
QLabel {{
    color: {COLOR_TEXT};
    font-family: 'Segoe UI', 'Inter', sans-serif;
}}
QLabel#titleLabel {{
    font-size: 18px; font-weight: 700; color: #ffffff; letter-spacing: 0.5px;
}}
QLabel#subtitleLabel {{ font-size: 11px; color: {COLOR_MUTED}; }}
QLabel#sectionLabel {{
    font-size: 10px; font-weight: 700; color: {COLOR_MUTED};
    letter-spacing: 1.5px;
}}
QLabel#helpLabel {{ color: {COLOR_MUTED}; font-size: 11px; }}
QFrame#panel {{
    background-color: {COLOR_PANEL};
    border: 1px solid {COLOR_BORDER};
    border-radius: 14px;
}}
QLabel#videoLabel {{
    background-color: #0b0d11; color: {COLOR_MUTED};
    border: 1px solid {COLOR_BORDER}; border-radius: 14px; font-size: 13px;
}}
QProgressBar {{
    background-color: #1e222b; border: none; border-radius: 8px;
    text-align: center; color: {COLOR_TEXT}; font-weight: 600;
    font-size: 11px; min-height: 20px; max-height: 20px;
}}
QProgressBar::chunk {{ border-radius: 8px; background-color: {COLOR_SUCCESS}; }}
QSlider::groove:horizontal {{
    height: 5px; background: {COLOR_BORDER}; border-radius: 2px;
}}
QSlider::sub-page:horizontal {{ background: {COLOR_ACCENT}; border-radius: 2px; }}
QSlider::handle:horizontal {{
    background: {COLOR_ACCENT}; width: 16px; height: 16px;
    margin: -6px 0; border-radius: 8px;
}}
QSlider::handle:horizontal:hover {{ background: #6ea1ff; }}
QPushButton {{
    background-color: #1c2029; color: {COLOR_TEXT};
    border: 1px solid {COLOR_BORDER}; border-radius: 12px;
    padding: 10px; font-size: 15px; font-weight: 600;
}}
QPushButton:hover {{ background-color: #232834; border-color: {COLOR_ACCENT}; }}
QPushButton:pressed {{ background-color: {COLOR_ACCENT}; color: #0b0d11; }}
QPushButton#stopButton {{
    background-color: {COLOR_DANGER}; color: #ffffff; border: none;
    font-size: 14px; font-weight: 700; padding: 14px; border-radius: 14px;
    letter-spacing: 0.5px;
}}
QPushButton#stopButton:hover {{ background-color: #dc2626; }}
QPushButton#stopButton:pressed {{ background-color: #b91c1c; }}
QPushButton#snapshotButton {{
    background-color: transparent; border: 1px solid {COLOR_ACCENT};
    color: {COLOR_ACCENT}; font-size: 13px; padding: 10px;
}}
QPushButton#snapshotButton:hover {{ background-color: rgba(79,140,255,0.12); }}
QPushButton#snapshotButton:pressed {{ background-color: rgba(79,140,255,0.22); }}
QPushButton#navButton {{
    background-color: transparent; border: 1px solid {COLOR_BORDER};
    color: {COLOR_TEXT}; font-size: 12px; font-weight: 600; padding: 9px;
}}
QPushButton#navButton:hover {{ border-color: {COLOR_ACCENT}; }}
QPushButton#navButton:checked {{
    background-color: {COLOR_ACCENT}; color: #0b0d11;
    border-color: {COLOR_ACCENT};
}}
QPushButton#cancelNavButton {{
    background-color: transparent; border: 1px solid {COLOR_WARNING};
    color: {COLOR_WARNING}; font-size: 12px; font-weight: 600; padding: 9px;
}}
QPushButton#cancelNavButton:hover {{ background-color: rgba(245,158,11,0.12); }}
"""
