"""主窗口样式，与应用全局样式和登录对话框独立。"""

from PyQt5.QtGui import QFontDatabase


def workspace_stylesheet():
    families = set(QFontDatabase().families())
    for family in ("Microsoft YaHei UI", "Microsoft YaHei", "微软雅黑", "Noto Sans SC"):
        if family in families:
            return f'QWidget {{ font-family: "{family}"; }}\n' + WORKSPACE_QSS
    return WORKSPACE_QSS


WORKSPACE_QSS = """
QWidget#Workspace, QDialog#MethodsDialog {
    background: #edf1f5;
    color: #183145;
}
QMenuBar { background: #edf1f5; color: #344d60; padding: 3px 8px; }
QMenuBar::item { padding: 4px 10px; border-radius: 4px; }
QMenuBar::item:selected, QMenu::item:selected { background: #dce8f9; color: #172b48; }
QMenu { background: #ffffff; color: #172b48; border: 1px solid #cbd9eb; padding: 4px; }
QMenu::item { padding: 5px 20px; }

QFrame#WorkspaceHeader {
    background: #ffffff;
    border: 1px solid #d8e2ea;
    border-left: 4px solid #157096;
    border-radius: 9px;
}
QLabel#WorkspaceTitle { color: #183145; font-size: 16pt; font-weight: 700; }
QLabel#ModelName { color: #536c80; font-size: 9pt; }
QFrame#Canvas, QFrame#InputPanel, QFrame#ProcessPanel, QFrame#DocumentSidebar, QTextBrowser {
    background: #ffffff;
    border: 1px solid #d8e2ea;
    border-radius: 9px;
}
QSplitter#WorkspaceSplitter::handle { background: transparent; }
QSplitter#WorkspaceSplitter::handle:hover { background: #a8c4ea; border-radius: 4px; }
QLabel#PanelTitle { color: #183145; font-size: 12pt; font-weight: 700; }
QLabel#ScenarioLabel { color: #506887; font-size: 9pt; }
QFrame#MetricCard { background: #f3f7fa; border: 1px solid #dae5ed; border-radius: 7px; }
QLabel#MetricTitle { color: #506887; font-size: 9pt; }
QLabel#MetricValue { color: #145c7d; font-size: 14pt; font-weight: 700; }

QPushButton {
    background: #ffffff;
    color: #244874;
    border: 1px solid #bacdea;
    border-radius: 7px;
    font-size: 9pt;
    font-weight: 600;
    padding: 5px 12px;
}
QPushButton:hover { background: #e9f1ff; border-color: #8caee2; }
QPushButton:pressed { background: #dbe8ff; }
QPushButton:focus { border-color: #2e6fd1; }
QPushButton:disabled { background: #eff3f8; color: #607489; border-color: #dce4ee; }
QPushButton#HeaderButton { background: #f5f8fa; color: #23536d; border-color: #d7e2ea; }
QPushButton#HeaderButton:hover { background: #e6f1f6; border-color: #87b4cb; }
QPushButton#HeaderButton:pressed { background: #dbeaf2; }
QPushButton#HeaderButton:focus { border-color: #157096; }
QPushButton#HeaderButton:disabled { background: #f5f7f8; color: #6d8091; border-color: #e1e8ed; }
QPushButton#RunButton {
    background: #12698d;
    color: #ffffff;
    border: 1px solid #12698d;
    font-size: 11pt;
}
QPushButton#RunButton:hover { background: #0d597a; border-color: #0d597a; }
QPushButton#RunButton:pressed { background: #084964; }
QPushButton#RunButton:focus { border: 2px solid #8ac4df; }
QPushButton#RunButton:disabled { background: #526f97; border-color: #526f97; }

QScrollArea#FormScroll, QWidget#ConditionForm { background: #ffffff; border: 0; }
QTabWidget#InputTabs::pane { border: 0; }
QTabWidget#InputTabs QTabBar::tab {
    color: #526a7c; background: #f4f7fa; border-bottom: 2px solid #e0e8ee;
    min-width: 0; padding: 7px 8px; font-size: 9pt;
}
QTabWidget#InputTabs QTabBar::tab:hover { background: #eaf3f7; }
QTabWidget#InputTabs QTabBar::tab:selected {
    color: #0c5777; background: #eaf4f8; border-bottom-color: #157096; font-weight: 700;
}
QGroupBox {
    background: #f5f8fd;
    border: 1px solid #dce6f4;
    border-radius: 8px;
    color: #2d4d78;
    font-size: 10pt;
    font-weight: 700;
    margin-top: 10px;
    padding-top: 6px;
}
QGroupBox::title { subcontrol-origin: margin; left: 9px; padding: 0 5px; }
QLabel#FormLabel { color: #365174; font-size: 9pt; }
QLineEdit, QComboBox {
    background: #ffffff;
    color: #172b48;
    border: 1px solid #c6d6ed;
    border-radius: 5px;
    padding: 3px 7px;
    font-size: 9pt;
    selection-background-color: #1d62c7;
    selection-color: #ffffff;
}
QLineEdit:focus, QComboBox:focus { border-color: #2e6fd1; }
QComboBox#ProcessSections { background: #edf4ff; color: #284f80; padding-left: 10px; }
QComboBox#ProcessSections:disabled { color: #506887; border-color: #dce6f4; }
QComboBox QAbstractItemView {
    background: #ffffff;
    color: #172b48;
    border: 1px solid #c6d6ed;
    selection-background-color: #dce8f9;
    selection-color: #193b69;
}
QLabel#SweepPreview {
    background: #f3f7fc;
    border: 1px solid #dce7f5;
    border-radius: 8px;
    color: #506887;
    font-size: 10pt;
}
QTextBrowser { color: #283d59; font-size: 11pt; }
QTextBrowser#CalculationText { border: 0; border-radius: 0; }
QTextBrowser#MethodArticle { font-size: 11pt; }
QLabel#DocumentNavTitle { color: #536c80; margin: 0 6px; font-size: 9pt; font-weight: 700; }
QListWidget#DocumentLibrary {
    border: 0; background: #ffffff; color: #294459; font-size: 10pt; outline: 0;
}
QListWidget#DocumentLibrary::item { padding: 7px 9px; border-radius: 5px; }
QListWidget#DocumentLibrary::item:hover { background: #f1f6fa; }
QListWidget#DocumentLibrary::item:selected { background: #e2f0f6; color: #0c5777; }
QListWidget#DocumentLibrary::item:focus { border: 1px solid #8ab9ce; }
QLabel#DocumentFeedback { color: #526a7c; font-size: 9pt; }
QScrollBar:vertical { border: 0; background: #eaf0f8; width: 8px; }
QScrollBar::handle:vertical { background: #aec2df; min-height: 24px; border-radius: 4px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""
