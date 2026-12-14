#pragma once

#include <QApplication>
#include <QColor>
#include <QPalette>
#include <QString>

// PARK / 01 visual system. The six anchor colours are supplied by the user.
// Secondary neutrals are reserved for surfaces, borders and readable text.
namespace ParkTheme {
inline constexpr const char* ink = "#1A2730";
inline constexpr const char* graphite = "#424048";
inline constexpr const char* slate = "#45586C";
inline constexpr const char* ice = "#B0CEE2";
inline constexpr const char* rust = "#A63E1B";
inline constexpr const char* orange = "#F95D2C";
inline constexpr const char* paper = "#F8FAFC";
inline constexpr const char* floor = "#E9EFF3";
inline constexpr const char* border = "#CCD6DF";
inline constexpr const char* subtle = "#617181";
inline constexpr const char* frost = "#E0EDF6";

inline void applyPalette(QApplication& app) {
    QPalette palette;
    palette.setColor(QPalette::Window, QColor(paper));
    palette.setColor(QPalette::WindowText, QColor(ink));
    palette.setColor(QPalette::Base, QColor("#FFFFFF"));
    palette.setColor(QPalette::AlternateBase, QColor(floor));
    palette.setColor(QPalette::Text, QColor(ink));
    palette.setColor(QPalette::Button, QColor(paper));
    palette.setColor(QPalette::ButtonText, QColor(ink));
    palette.setColor(QPalette::Highlight, QColor(ice));
    palette.setColor(QPalette::HighlightedText, QColor(ink));
    palette.setColor(QPalette::ToolTipBase, QColor(paper));
    palette.setColor(QPalette::ToolTipText, QColor(ink));
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#8797A5"));
    palette.setColor(QPalette::Disabled, QPalette::Text, QColor("#8797A5"));
    app.setPalette(palette);
}

inline QString windowStyle() {
    return QStringLiteral(R"QSS(
        QWidget { font-size: 13px; color: #1A2730; }
        QWidget#shell { background: #E9EFF3; }
        QWidget#rail { background: #1A2730; }
        QWidget#topbar { background: #F8FAFC; border-bottom: 1px solid #CCD6DF; }
        QWidget#workArea { background: #E9EFF3; }
        QWidget#inspectorSurface { background: #F8FAFC; }
        QLabel#brand { color: #B0CEE2; font-size: 30px; font-weight: 700; }
        QLabel#railText { color: #B0CEE2; font-size: 11px; font-weight: 600; }
        QLabel#railNumber { color: #FFFFFF; font-size: 19px; font-weight: 700; }
        QLabel#pageTitle { color: #1A2730; font-size: 27px; font-weight: 700; }
        QLabel#pageSubtitle { color: #617181; font-size: 11px; font-weight: 600; }
        QLabel#metricLabel { color: #617181; font-size: 10px; font-weight: 700; }
        QLabel#metricNumber { color: #1A2730; font-size: 23px; font-weight: 700; }
        QLabel#caption { color: #45586C; font-size: 11px; font-weight: 700; }
        QLabel#smallNote { color: #617181; font-size: 11px; }
        QLabel#sectionTitle { color: #1A2730; font-size: 17px; font-weight: 700; }
        QLabel#bayNumber { color: #1A2730; font-size: 65px; font-weight: 700; }
        QLabel#bayType { color: #617181; font-size: 12px; font-weight: 700; }
        QLabel#bayState { color: #45586C; font-size: 13px; font-weight: 700; }
        QLabel#bayPlate { color: #1A2730; font-size: 20px; font-weight: 700; }
        QLabel#activityMessage { color: #424048; font-size: 12px; }
        QLabel#emptyRegistry { color: #617181; font-size: 12px; }
        QLabel#actionHint { color: #617181; font-size: 11px; }
        QLabel#registryPlate { color: #1A2730; font-size: 13px; font-weight: 700; }
        QLabel#registryType { color: #45586C; font-size: 10px; font-weight: 700; }
        QLabel#registryLocation { color: #617181; font-size: 11px; }
        QFrame#separator { background: #CCD6DF; border: 0; }
        QPushButton { background: #FFFFFF; color: #1A2730; border: 1px solid #BECBD5;
            border-radius: 5px; padding: 10px 12px; font-weight: 600; min-height: 21px; }
        QPushButton:hover { background: #E0EDF6; border-color: #45586C; }
        QPushButton:pressed { background: #B0CEE2; }
        QPushButton:focus { border: 2px solid #45586C; }
        QPushButton:disabled { background: #EEF2F5; color: #8293A0; border-color: #DAE2E8; }
        QPushButton#primary { background: #1A2730; border-color: #1A2730; color: #FFFFFF; }
        QPushButton#primary:hover { background: #45586C; border-color: #45586C; }
        QPushButton#primary:disabled { background: #E5EAF0; color: #92A0AD; border-color: #E5EAF0; }
        QPushButton#quiet { background: transparent; color: #45586C; border: none; text-align: left; padding: 7px 2px; }
        QPushButton#quiet:hover { background: #E0EDF6; color: #1A2730; }
        QPushButton#charging { background: #F95D2C; color: #1A2730; border-color: #F95D2C; }
        QPushButton#charging:hover { background: #E85525; }
        QPushButton#charging:disabled { background: #EEF2F5; color: #8293A0; border-color: #DAE2E8; }
        QListWidget { background: #FFFFFF; color: #1A2730; border: 1px solid #CCD6DF;
            border-radius: 5px; outline: 0; padding: 3px; }
        QListWidget::item { background: #FFFFFF; border-bottom: 1px solid #E7EDF1; margin: 1px 0; padding: 2px 4px; }
        QListWidget::item:selected { background: #DCEAF5; border-left: 3px solid #45586C; }
        QListWidget::item:hover { background: #EDF4F8; }
        QScrollArea#inspector { background: #F8FAFC; border: none; border-left: 1px solid #CCD6DF; }
        QScrollBar:vertical { background: #EEF3F6; width: 9px; margin: 0; }
        QScrollBar::handle:vertical { background: #B0C2D1; min-height: 28px; border-radius: 4px; }
        QScrollBar::handle:vertical:hover { background: #45586C; }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
        QStatusBar { background: #F8FAFC; color: #45586C; border-top: 1px solid #CCD6DF; font-size: 11px; }
    )QSS");
}

inline QString dialogStyle() {
    return QStringLiteral(R"QSS(
        QDialog#registerDialog { background-color: #F8FAFC; color: #1A2730; }
        QLabel { background: transparent; color: #1A2730; }
        QLabel#small { color: #45586C; font-size: 11px; font-weight: 700; }
        QLabel#heading { color: #1A2730; font-size: 27px; font-weight: 700; }
        QLabel#helper { color: #617181; font-size: 12px; }
        QLabel#fieldLabel { color: #424048; font-size: 11px; font-weight: 700; }
        QLineEdit, QComboBox { background-color: #FFFFFF; color: #1A2730; font-size: 14px;
            border: 1px solid #B9C8D4; border-radius: 5px; padding: 11px 12px; min-height: 25px;
            selection-background-color: #B0CEE2; selection-color: #1A2730; }
        QLineEdit:focus, QComboBox:focus { border: 2px solid #45586C; }
        QComboBox::drop-down { border: none; width: 34px; }
        QComboBox QAbstractItemView { background-color: #FFFFFF; color: #1A2730;
            border: 1px solid #B9C8D4; selection-background-color: #B0CEE2;
            selection-color: #1A2730; outline: 0; padding: 2px; }
        QComboBox QAbstractItemView::item { color: #1A2730; min-height: 32px; padding: 8px; }
        QComboBox QAbstractItemView::item:selected { background: #B0CEE2; color: #1A2730; }
        QPushButton { background: #FFFFFF; color: #1A2730; font-size: 12px; font-weight: 700;
            border: 1px solid #BCCAD5; border-radius: 5px; min-height: 24px; padding: 10px 17px; }
        QPushButton:hover { background: #E0EDF6; }
        QPushButton:focus { border: 2px solid #45586C; }
        QPushButton#save { background: #1A2730; color: #FFFFFF; border-color: #1A2730; }
        QPushButton#save:hover { background: #45586C; }
        QPushButton#save:disabled { background: #E5EAF0; color: #8293A0; border-color: #E5EAF0; }
        QFrame#separator { background: #CCD6DF; border: 0; }
    )QSS");
}

inline QString messageStyle() {
    return QStringLiteral(R"QSS(
        QMessageBox { background-color: #F8FAFC; }
        QMessageBox QLabel { background: transparent; color: #1A2730; font-size: 13px; }
        QMessageBox QLabel#qt_msgbox_label { min-width: 290px; }
        QMessageBox QPushButton { background: #1A2730; color: #FFFFFF; border: 1px solid #1A2730;
            border-radius: 5px; min-width: 76px; min-height: 27px; padding: 6px 14px; }
        QMessageBox QPushButton:hover { background: #45586C; }
    )QSS");
}
} // namespace ParkTheme
