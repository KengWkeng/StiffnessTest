#pragma once
#include <QDialog>
class QLabel;
class QPlainTextEdit;
// 只负责显示已由后台确认写盘的模拟事件；隐藏窗口不影响worker。
class SimulationLogWindow final : public QDialog {
public:
    explicit SimulationLogWindow(QWidget *parent=nullptr);
    void append(const QString &line);
    void setPath(const QString &path);
private:
    QLabel *m_path;
    QPlainTextEdit *m_text;
};
