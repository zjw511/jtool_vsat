#include "main_window.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    auto* central = new QWidget(this);
    auto* root_layout = new QHBoxLayout(central);

    target_list_ = new QListWidget(central);
    target_list_->addItem("Target 1 - 11.820 GHz");
    target_list_->addItem("Target 2 - 12.140 GHz");

    detail_view_ = new QTextEdit(central);
    detail_view_->setReadOnly(true);
    detail_view_->setPlainText(
        "Qt viewer placeholder\n\n"
        "Planned capabilities:\n"
        "1. Spectrum and waterfall preview\n"
        "2. Detection result list\n"
        "3. Parameter and modulation summary\n"
        "4. Offline playback and export");

    auto* left_layout = new QVBoxLayout();
    left_layout->addWidget(new QLabel("Detected Targets", central));
    left_layout->addWidget(target_list_);

    auto* left_panel = new QWidget(central);
    left_panel->setLayout(left_layout);

    root_layout->addWidget(left_panel, 1);
    root_layout->addWidget(detail_view_, 2);

    setCentralWidget(central);
    setWindowTitle("VSAT Qt Viewer");
    resize(960, 540);
}

