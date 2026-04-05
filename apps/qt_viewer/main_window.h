#pragma once

#include <QMainWindow>

class QListWidget;
class QTextEdit;

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);

private:
    QListWidget* target_list_ = nullptr;
    QTextEdit* detail_view_ = nullptr;
};

